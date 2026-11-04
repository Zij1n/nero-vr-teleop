"""NERO URDF nonlinear IK (CasADi/IPOPT) and Ruckig online trajectories.

Uses the position/orientation + previous-solution formulation of AgileX's
QuestArmTeleop NERO stack, built directly from our pinned URDF metadata so
the browser and solver have identical frames and limits.
"""
import os
os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import json
from pathlib import Path
import struct
import time

import casadi as ca
import numpy as np
from ruckig import Ruckig, InputParameter, OutputParameter, Result

ROOT = Path(__file__).resolve().parents[1]
SOLVER_VERSION = 'nero-ipopt-direct-v4'


def origin(item):
    r, p, y = item['rpy']
    cr, cp, cy = np.cos([r, p, y])
    sr, sp, sy = np.sin([r, p, y])
    t = np.eye(4)
    t[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                  [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    t[:3, 3] = item['xyz']
    return t


def pose_matrix(position, quaternion):
    p, q = np.asarray(position, dtype=float), np.asarray(quaternion, dtype=float)
    if p.shape != (3,) or q.shape != (4,) or not np.all(np.isfinite(np.r_[p, q])):
        raise ValueError('A finite position[3] and quaternion[4] are required')
    length = np.linalg.norm(q)
    if length < 1e-8:
        raise ValueError('Invalid target pose')
    x, y, z, w = q / length
    t = np.eye(4)
    t[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                  [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    t[:3, 3] = p
    return t


class NeroSolver:
    def __init__(self):
        self.model = json.loads((ROOT / 'web/assets/nero/model.json').read_text())
        self.names = self.model['armJoints']
        arms = {j['name']: j for j in self.model['joints'] if j['name'] in self.names}
        self.lower = np.array([arms[n]['limit']['lower'] for n in self.names])
        self.upper = np.array([arms[n]['limit']['upper'] for n in self.names])
        q = ca.SX.sym('q', 7)
        target = ca.SX.sym('target', 4, 4)
        previous = ca.SX.sym('previous', 7)
        closure = ca.SX.sym('closure')
        frames = {'world': ca.SX.eye(4)}
        joint_paths = {'world': []}
        joint_axes = {}
        values = {n: q[i] for i, n in enumerate(self.names)}
        values['gripper'] = 0.1 * (1-closure)
        for j in self.model['joints']:
            t = frames[j['parent']] @ ca.DM(origin(j))
            value = values.get(j['name'], 0)
            if 'mimic' in j:
                m = j['mimic']
                value = values[m['joint']] * m['multiplier'] + m['offset']
            motion = ca.SX.eye(4)
            if j['type'] == 'revolute':
                # All seven axes in the pinned NERO URDF are local +Z.
                if j['axis'] != [0.0, 0.0, 1.0]:
                    raise ValueError('Unexpected NERO joint axis')
                if j['name'] in self.names:joint_axes[j['name']]=t[:3,2]
                c, s = ca.cos(value), ca.sin(value)
                motion[:3, :3] = ca.vertcat(ca.horzcat(c, -s, 0), ca.horzcat(s, c, 0), ca.horzcat(0, 0, 1))
            elif j['type'] == 'prismatic':
                motion[:3, 3] = ca.DM(j['axis']) * value
            frames[j['child']] = t @ motion
            joint_paths[j['child']] = joint_paths[j['parent']] + [j]
        tcp = frames[self.model['tcp']['parent']] @ ca.DM(origin(self.model['tcp']))
        self.fk_fn = ca.Function('nero_fk', [q], [tcp])
        self.twist_jacobian_fn=ca.Function('nero_twist_jacobian',[q],[ca.vertcat(
            ca.jacobian(tcp[:3,3],q),ca.horzcat(*[joint_axes[n] for n in self.names]))])
        # Geometry is retained for diagnostics only. The external station guard
        # owns clearance enforcement; IK and command generation do not use it.
        heights, sphere_centers, sphere_radii, local_bounds, joint_reaches = [], [], [], [], []
        for link in self.model['links']:
            for visual in link['visuals']:
                raw = (ROOT / 'web' / visual['mesh']).read_bytes()
                count = struct.unpack_from('<I', raw, 80)[0]
                vertices = np.ndarray((count, 12), dtype='<f4', buffer=raw, offset=84, strides=(50, 4))[:, 3:].reshape(-1, 3)
                low, high = vertices.min(0), vertices.max(0)
                center = frames[link['name']] @ ca.DM(origin(visual)) @ ca.DM(np.r_[(low+high)/2, 1])
                # Include every gripper opening in the same envelope. Its two
                # fingers each translate at most 50 mm across the full stroke.
                sphere_centers.append(ca.substitute(center[:3], closure, .5))
                sphere_radii.append(float(np.linalg.norm(high-low)/2) +
                                    (.05 if link['name'].startswith('gripper_link') else 0))
                local_bounds.append(float(np.linalg.norm((low+high)/2) +
                                          np.linalg.norm(visual['xyz'])) + sphere_radii[-1])
                # Triangle-inequality bound from each influencing revolute axis
                # to this sphere center, independent of the downstream angles.
                # Later joints cannot move an earlier link. Include the full
                # gripper stroke when bounding downstream prismatic offsets.
                local_center = origin(visual) @ np.r_[(low+high)/2, 1]
                reach = float(np.linalg.norm(local_center[:3]))
                bounds = np.zeros(7)
                for joint in reversed(joint_paths[link['name']]):
                    if joint['name'] in self.names:
                        bounds[self.names.index(joint['name'])] = reach
                    reach += float(np.linalg.norm(joint['xyz']))
                    if joint['type'] == 'prismatic':
                        limits = joint.get('limit', {})
                        reach += max(.1, abs(limits.get('lower',0)), abs(limits.get('upper',0)))
                joint_reaches.append(bounds)
                if link['name'] == 'base_link':
                    continue
                corners = np.array([[x, y, z, 1] for x in (low[0], high[0]) for y in (low[1], high[1]) for z in (low[2], high[2])]).T
                points = frames[link['name']] @ ca.DM(origin(visual)) @ ca.DM(corners)
                heights += [points[2, i] for i in range(8)]
        g = ca.vertcat(*heights)
        self.height_fn = ca.Function('nero_clearance', [q, closure], [g])
        self.sphere_centers_fn = ca.Function('nero_link_centers', [q], [ca.horzcat(*sphere_centers)])
        self.sphere_radii = np.asarray(sphere_radii)
        self.sphere_joint_reach_m = np.asarray(joint_reaches)
        self.sweep_reach_m = (sum(float(np.linalg.norm(j['xyz'])) for j in self.model['joints']) +
                              max(local_bounds))
        position_cost = ca.sumsqr(tcp[:3, 3] - target[:3, 3])
        rotation_cost = ca.sumsqr(tcp[:3, :3] - target[:3, :3])
        objective = 5000*position_cost + 80*rotation_cost + 0.025*ca.sumsqr(q-previous) + 1e-6*ca.sumsqr(q)
        self.nlp = ca.nlpsol('nero_ik', 'ipopt', {
            'x': q, 'p': ca.vertcat(ca.vec(target), previous, closure), 'f': objective,
        }, {'print_time': False, 'ipopt.print_level': 0, 'ipopt.sb': 'yes',
            'ipopt.max_iter': 80, 'ipopt.tol': 1e-6, 'ipopt.acceptable_tol': 1e-4,
            'ipopt.bound_relax_factor': 0, 'ipopt.max_cpu_time': 0.035})

    def fk(self, q):
        return np.asarray(self.fk_fn(q), dtype=float)

    def clearance(self, q, closure=0):
        return float(np.min(np.asarray(self.height_fn(q, closure))))

    def errors(self, q, target):
        actual = self.fk(q)
        position = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
        c = np.clip((np.trace(actual[:3, :3].T @ target[:3, :3])-1)/2, -1, 1)
        return position, float(np.arccos(c))

    @staticmethod
    def rotation_vector(rotation):
        cosine=np.clip((np.trace(rotation)-1)/2,-1,1)
        angle=float(np.arccos(cosine))
        skew=np.array([rotation[2,1]-rotation[1,2],rotation[0,2]-rotation[2,0],
                       rotation[1,0]-rotation[0,1]])*.5
        if angle<1e-6:return skew
        if angle>np.pi-.01:return None
        return skew*(angle/np.sin(angle))

    def local_solve(self,target,current,seed,closure):
        """Small, fully checked corrections before the nonlinear fallback."""
        lower=np.maximum(self.lower,current-.3)
        upper=np.minimum(self.upper,current+.3)
        if np.any(lower>upper):return None
        q=np.clip(seed,lower,upper)
        weights=np.array([1.,1.,1.,.15,.15,.15])
        def error(point):
            actual=self.fk(point)
            rotation=self.rotation_vector(target[:3,:3]@actual[:3,:3].T)
            if rotation is None:return None
            return np.r_[target[:3,3]-actual[:3,3],rotation]
        for _ in range(6):
            delta=error(q)
            if delta is None:return None
            ep=float(np.linalg.norm(delta[:3]));er=float(np.linalg.norm(delta[3:]))
            if ep<.001 and er<.008:
                return {'q':q.tolist(),'position_error':ep,'angle_error':er,
                        'status':'tracking','method':'local_jacobian'}
            if ep>.1 or er>.65:return None
            jac=np.asarray(self.twist_jacobian_fn(q))*weights[:,None]
            residual=delta*weights
            try:step=jac.T@np.linalg.solve(jac@jac.T+np.eye(6)*1e-4,residual)
            except np.linalg.LinAlgError:return None
            step*=min(1.,.06/max(1e-12,float(np.max(abs(step)))))
            cost=float(residual@residual)
            for scale in (1.,.5,.25):
                candidate=np.clip(q+scale*step,lower,upper)
                other=error(candidate)
                if other is not None and np.linalg.norm(other*weights)**2<cost-1e-12:
                    q=candidate;break
            else:return None
        return None

    def solve(self, target, current, previous_goal=None, closure=0):
        started = time.perf_counter()
        current = np.asarray(current, dtype=float)
        ep, er = self.errors(current, target)
        if ep < 1e-5 and er < 1e-4:
            return {'q': current.tolist(), 'position_error': ep, 'angle_error': er, 'solve_ms': 0, 'status': 'tracking'}
        seeds = [current if previous_goal is None else np.asarray(previous_goal)]
        fast=self.local_solve(target,current,seeds[0],closure)
        if fast is not None:
            fast['solve_ms']=1000*(time.perf_counter()-started)
            return fast
        # Break the straight-arm singularity with actual NERO bends; zero remains
        # the startup state, never silently replaced by a bent home pose.
        if np.linalg.norm(current) < 0.12:
            seeds += [np.array([0, -.15, 0, .3, 0, -.15, 0]),
                      np.array([0, .15, 0, -.3, 0, .15, 0])]
        best = None
        params = np.r_[target.flatten(order='F'), current, closure]
        for seed in seeds:
            try:
                out = self.nlp(x0=np.clip(seed, self.lower+1e-6, self.upper-1e-6), p=params,
                               lbx=self.lower, ubx=self.upper)
                candidate = np.asarray(out['x']).ravel()
                p_error, r_error = self.errors(candidate, target)
                valid = (np.all(np.isfinite(candidate)) and np.all(candidate >= self.lower-1e-7)
                         and np.all(candidate <= self.upper+1e-7))
                if not valid:
                    continue
                score = 5000*p_error*p_error + 160*(1-np.cos(r_error)) + .025*np.sum((candidate-current)**2)
                if best is None or score < best[0]:
                    best = (score, candidate, p_error, r_error)
                if p_error < .001 and r_error < .008:
                    break
            except (RuntimeError, ValueError):
                continue
        if best is None:
            return {'q': current.tolist(), 'position_error': ep, 'angle_error': er,
                    'solve_ms': 1000*(time.perf_counter()-started), 'status': 'no feasible pose'}
        _, q, ep, er = best
        return {'q': q.tolist(), 'position_error': ep, 'angle_error': er,
                'solve_ms': 1000*(time.perf_counter()-started),
                'status': 'tracking' if ep < .015 and er < .12 else 'reach / joint limit'}


class JointTrajectory:
    """Ruckig jerk-limited trajectory, interrupted immediately by the clutch."""
    DT = 1/90

    def __init__(self, solver, rate_hz=90):
        if not np.isfinite(rate_hz) or not 30 <= rate_hz <= 200:
            raise ValueError('Trajectory rate must be between 30 and 200 Hz')
        self.DT = 1.0 / rate_hz
        self.solver = solver
        self.generator = Ruckig(7, self.DT)
        self.input = InputParameter(7)
        self.output = OutputParameter(7)
        self.input.max_velocity = [.9]*7
        self.input.max_acceleration = [3.0]*7
        self.input.max_jerk = [20.0]*7
        self.reset(np.zeros(7))

    def reset(self, q=None):
        if q is None:
            q = self.q.copy()
        self.q = np.asarray(q).copy()
        self.velocity = np.zeros(7)
        self.acceleration = np.zeros(7)
        self.goal = self.q.copy()
        self.input.current_position = self.q.tolist()
        self.input.current_velocity = [0.0]*7
        self.input.current_acceleration = [0.0]*7
        self.input.target_position = self.q.tolist()
        self.input.target_velocity = [0.0]*7
        self.input.target_acceleration = [0.0]*7

    def tick(self, goal, closure=0, recover_limits=False):
        self.goal = np.clip(goal, self.solver.lower, self.solver.upper)
        self.input.target_position = self.goal.tolist()
        try:
            result = self.generator.update(self.input, self.output)
        except RuntimeError:
            self.reset()
            return 'trajectory stopped'
        q = np.array(self.output.new_position)
        old_excess = np.maximum(self.solver.lower-self.q, 0) + np.maximum(self.q-self.solver.upper, 0)
        new_excess = np.maximum(self.solver.lower-q, 0) + np.maximum(q-self.solver.upper, 0)
        valid_limits = np.all(new_excess <= old_excess+1e-7) if recover_limits else np.all(new_excess <= 1e-7)
        if result < Result.Working or not valid_limits:
            self.reset()
            return 'joint limit'
        self.q = q
        self.velocity = np.array(self.output.new_velocity)
        self.acceleration = np.array(self.output.new_acceleration)
        self.output.pass_to_input(self.input)
        return 'tracking'

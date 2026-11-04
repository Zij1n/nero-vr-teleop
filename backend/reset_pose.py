"""Validated, slow return to a saved pose; never clears an emergency stop."""
import time
from contextlib import nullcontext
import numpy as np
from .solver import JointTrajectory
from .motion_limits import motion_profile


class ResetPose:
    def __init__(self, hardware):
        self.h=hardware
        self.profile=motion_profile(hardware.config,'reset_motion')
        goal=hardware.config.get('reset_pose')
        self.goal=None if goal is None else np.asarray(goal,dtype=float)
        if self.goal is not None and (self.goal.shape!=(7,) or not np.all(np.isfinite(self.goal)) or
                np.any(self.goal<hardware.solver.lower) or np.any(self.goal>hardware.solver.upper)):
            raise ValueError('Saved reset pose must be finite and inside every joint limit')
        self.active=False
        self.started=False
        self.settled=None
        self.reserved=False
        self.owner=None
        self.serial=0
        self.prepared=None
        self.phase='idle'
        self.planned_duration_s=None

    def blockers(self):
        if self.goal is None: return ['No saved reset pose configured']
        return self.h.blockers(allow_disabled=True,allow_recovery=True)

    def request(self, owner):
        if self.active: raise RuntimeError('Reset already in progress; use Stop to interrupt')
        if self.h.owner not in (None,owner): raise RuntimeError('Another browser owns this arm')
        reasons=self.blockers()
        if reasons: raise RuntimeError('; '.join(reasons))
        self.serial+=1
        self.prepared=None
        self.phase='waiting'
        self.planned_duration_s=None
        self.h.hold(owner,reason='Returning to saved reset pose',source='reset_pose')
        self.active=True
        self.started=False
        self.settled=None
        self.owner=owner

    def cancel(self):
        guard=getattr(self.h,'pair_guard',None)
        with guard.lock if guard is not None else nullcontext():
            with self.h.mutex:
                self.serial+=1
                self.prepared=None
                self.phase='cancelled'
                self.active=self.started=False
                if self.reserved and hasattr(self.h,'release_reset'):self.h.release_reset(self.owner)
                self.reserved=False

    def trajectory(self,q,rate_hz=None):
        t=JointTrajectory(self.h.solver,rate_hz=rate_hz or self.h.config.get('control_hz',90))
        self.profile.configure(t)
        t.reset(q)
        return t

    def _check_serial(self,serial):
        if not self.active or self.serial!=serial:
            raise RuntimeError('Reset cancelled before arming')

    def prepare(self,owner,expected_serial=None):
        """Validate without enabling motors; safe to run in a background task."""
        serial=self.serial if expected_serial is None else expected_serial
        guard=getattr(self.h,'pair_guard',None)
        with guard.lock if guard is not None else nullcontext():
            with self.h.mutex:
                self._check_serial(serial)
                if hasattr(self.h,'reserve_reset') and not self.h.reserve_reset(owner):return False
                self.reserved=True
                self.phase='checking path'
        try:
            reasons=self.blockers()
            if reasons:raise RuntimeError('; '.join(reasons))
            q=self.h.feedback.snapshot()['q']
            bounded=np.clip(q,self.h.solver.lower,self.h.solver.upper)
            # Clearance is enforced by the external station guard. This
            # preflight checks finite joint trajectories and cancellation.
            t=self.trajectory(q,rate_hz=30)
            path=[q.copy(),bounded]
            last=q.copy()
            for step in range(int(120/t.DT)):
                if step%32==0:self._check_serial(serial)
                if t.tick(self.goal,recover_limits=True)!='tracking':
                    raise RuntimeError('Reset path violates a joint limit')
                path.append(t.q.copy());last=t.q.copy()
                if np.max(abs(t.q-self.goal))<1e-7 and np.max(abs(t.velocity))<1e-6:break
            else:raise RuntimeError('Reset path exceeds two minutes')
            def checked_path():
                for point in path:
                    self._check_serial(serial)
                    yield point
            if hasattr(self.h,'validate_reset_path'):self.h.validate_reset_path(checked_path())
            with guard.lock if guard is not None else nullcontext():
                with self.h.mutex:
                    self._check_serial(serial)
                    self.prepared={'serial':serial,'q':q.copy(),'duration_s':(step+1)*t.DT}
                    self.planned_duration_s=self.prepared['duration_s']
                    self.phase='ready'
            return True
        except BaseException:
            with guard.lock if guard is not None else nullcontext():
                with self.h.mutex:
                    if self.serial==serial:
                        self.phase='failed'
                        if self.reserved and hasattr(self.h,'release_reset'):self.h.release_reset(owner)
                        self.reserved=False
            raise

    def activate(self,owner,still_authorized=None):
        guard=getattr(self.h,'pair_guard',None)
        with guard.lock if guard is not None else nullcontext():
            with self.h.mutex:
                plan=self.prepared
                if plan is None:raise RuntimeError('No validated reset plan')
                self._check_serial(plan['serial'])
                if still_authorized is not None and not still_authorized():
                    raise RuntimeError('Reset client disconnected before arming')
                if np.max(abs(self.h.feedback.snapshot()['q']-plan['q']))>.005:
                    raise RuntimeError('Arm moved during reset preflight')
                actual=self.h.arm(owner,recover_limits=True,speed_percent=self.profile.speed_percent,
                                  still_authorized=still_authorized)
                self.t=self.trajectory(actual)
                self.start_q=actual.copy()
                self.deadline=time.monotonic()+2*plan['duration_s']+10
                self.started=True
                self.phase='moving'
                return True

    def start(self,owner):
        # Synchronous maintenance/test helper. WebSocket service uses separate
        # prepare/activate stages so heartbeats and Stop stay responsive.
        try:
            if not self.prepare(owner):return False
            return self.activate(owner)
        except BaseException:
            self.cancel()
            raise

    def tick(self,owner):
        if time.monotonic()>self.deadline:raise RuntimeError('Saved-pose reset timed out')
        if self.t.tick(self.goal,recover_limits=True)!='tracking':
            raise RuntimeError('Saved-pose trajectory rejected')
        self.h.command(owner,self.t.q)
        actual=self.h.feedback.snapshot()['q']
        if (np.any(actual<np.minimum(self.start_q,self.goal)-.015) or
                np.any(actual>np.maximum(self.start_q,self.goal)+.015)):
            raise RuntimeError('Measured joints left the validated reset interval')
        if np.max(abs(actual-self.goal))<.004 and np.max(abs(self.t.q-self.goal))<1e-6:
            self.settled=time.monotonic() if self.settled is None else self.settled
            if time.monotonic()-self.settled>.4:
                self.h.finish_homing(owner)
                # A pose reset finishes in a powered hold regardless of whether
                # teleop was already on. Start/Stop are separate operator actions.
                with self.h.mutex:
                    reasons=self.h.blockers()
                    if reasons:raise RuntimeError('; '.join(reasons))
                    self.h.sdk.set_speed_percent(self.h.config['speed_percent'])
                self.h.hold(owner,reason='Reset complete; release grip',source='reset_pose')
                self.cancel()
                self.phase='holding'
                return True
        else:self.settled=None
        return False

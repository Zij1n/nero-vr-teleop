"""One-time bounded NERO limit recovery; dry-run unless explicitly enabled.

Uses the installed teleop bridge's existing recovery gates. Never changes the
deployed config, resets an E-stop, homes to zero, or changes firmware limits.
"""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import numpy as np
from backend.hardware import HardwareBridge
from backend.solver import JointTrajectory, NeroSolver

PLAN = Path('/tmp/quest-nero-recovery-plan.json')


def trajectory(solver, q):
    t = JointTrajectory(solver)
    t.input.max_velocity = [.05] * 7
    t.input.max_acceleration = [.1] * 7
    t.input.max_jerk = [.4] * 7
    t.reset(q)
    return t


def make_plan(solver, q):
    q = np.asarray(q, dtype=float)
    if q.shape != (7,) or not np.all(np.isfinite(q)):
        raise RuntimeError('Invalid measured joints')
    excess = np.maximum(solver.lower-q, 0) + np.maximum(q-solver.upper, 0)
    if np.max(excess) > .2:
        raise RuntimeError('Outside existing 0.2 rad recovery envelope')
    indices = np.flatnonzero(excess > 0)
    if len(indices) > 3:
        raise RuntimeError('More than three joints need recovery; requires separate review')
    goal = q.copy()
    goal[indices] = np.clip(q, solver.lower+np.deg2rad(1), solver.upper-np.deg2rad(1))[indices]
    t = trajectory(solver, q)
    for step in range(1800):
        if t.tick(goal, recover_limits=True) != 'tracking':
            raise RuntimeError('Recovery trajectory failed validation')
        if np.max(abs(t.q-goal)) < 1e-7 and np.max(abs(t.velocity)) < 1e-6:
            break
    else:
        raise RuntimeError('Recovery plan exceeds 20 seconds')
    return dict(q_start=q.tolist(), q_goal=goal.tolist(),
                before_degrees=np.rad2deg(q).tolist(),
                after_degrees=np.rad2deg(goal).tolist(),
                change_degrees=np.rad2deg(goal-q).tolist(),
                moving_joints=(indices+1).tolist(),
                planned_duration_s=(step+1)*t.DT,
                clearance_checks_enabled=False,
                firmware_speed_percent=1)


def run_recovery(bridge, plan):
    solver = bridge.solver
    q0, goal = np.array(plan['q_start']), np.array(plan['q_goal'])
    owner = 'one-time-quest-limit-recovery'
    if not plan['moving_joints']:
        return bridge.snapshot()
    # Query/verify firmware and limits before any enable or motion command.
    bridge._connect_sdk()
    if np.max(abs(bridge.feedback.snapshot()['q']-q0)) > .005:
        raise RuntimeError('Arm moved since planning; no motion sent')
    try:
        measured = bridge.arm(owner)
        t = trajectory(solver, measured)
        started = next_tick = last_tick = time.monotonic()
        settled_at = None
        last_print = 0
        while time.monotonic()-started < 20:
            now = time.monotonic()
            gap = now-last_tick
            last_tick = now
            if gap > .15:
                raise RuntimeError('Recovery control loop stalled')
            if t.tick(goal, recover_limits=True) != 'tracking':
                raise RuntimeError('Recovery trajectory rejected')
            bridge.command(owner, t.q)
            state = bridge.snapshot()
            actual = np.array(state['q'])
            # Limit the complete movement, including the four held joints, to
            # the preflighted joint interval with a small feedback tolerance.
            if np.any(actual < np.minimum(q0, goal)-.01) or np.any(actual > np.maximum(q0, goal)+.01):
                raise RuntimeError('Measured joints left the validated recovery region')
            if now-last_print > .5:
                print(json.dumps({'elapsed_s':round(now-started, 2),
                                  'joint_degrees':np.rad2deg(actual).round(3).tolist()}), flush=True)
                last_print = now
            at_goal = (np.max(abs(actual-goal)) < .004 and
                       np.max(abs(t.q-goal)) < 1e-6 and
                       not bridge.blockers())
            if at_goal:
                settled_at = now if settled_at is None else settled_at
                if now-settled_at > .5:
                    bridge.finish_homing(owner)
                    bridge.stop(owner, reason='Joint-limit recovery completed', source='limit_recovery')
                    return bridge.snapshot()
            else:
                settled_at = None
            next_tick = max(next_tick+t.DT, time.monotonic())
            time.sleep(max(0, next_tick-time.monotonic()))
        raise RuntimeError('Recovery timed out; stopping')
    except BaseException as error:
        bridge.stop(owner, reason=f'Limit recovery failed: {error}', source='limit_recovery')
        raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--area-clear-and-supervised', action='store_true')
    args = parser.parse_args()
    if args.execute and not args.area_clear_and_supervised:
        parser.error('Execution requires confirmed physical supervision and a clear movement area')
    approved = json.loads(PLAN.read_text()) if args.execute else None
    config = json.loads((ROOT/'config/nero_real.json').read_text())
    # Use the existing recovery gates in this maintenance process only.
    config.update(home_on_start=True, speed_percent=1,
                  event_log_path=str(ROOT/'logs/real-arm-events.jsonl'))
    solver = NeroSolver()
    for i, limits in enumerate(config['queried_joint_limits']):
        solver.lower[i] = max(solver.lower[i], limits['lower'])
        solver.upper[i] = min(solver.upper[i], limits['upper'])
    bridge = HardwareBridge(config, solver, allow_motion=True)
    try:
        if args.execute:
            bridge.start()  # exclusive CAN lease; fails while web server owns it
        else:
            bridge.feedback.start()  # passive CAN only: no SDK or transmit
        deadline = time.monotonic()+3
        while bridge.blockers(allow_disabled=True, allow_recovery=True):
            if time.monotonic() > deadline:
                raise RuntimeError('; '.join(bridge.blockers(allow_disabled=True, allow_recovery=True)))
            time.sleep(.02)
        first = bridge.feedback.snapshot()['q']
        time.sleep(.3)
        q = bridge.feedback.snapshot()['q']
        if np.max(abs(q-first)) > .003:
            raise RuntimeError('Arm is moving; recovery requires a stationary starting pose')
        if args.execute and np.max(abs(q-np.array(approved['q_start']))) > .005:
            raise RuntimeError('Pose changed since reviewed plan; run a new dry-run')
        plan = make_plan(solver, q)
        if bridge.blockers(allow_disabled=True, allow_recovery=True):
            raise RuntimeError('Readiness changed during planning')
        print(json.dumps(plan, indent=2), flush=True)
        if not args.execute:
            PLAN.write_text(json.dumps(plan, indent=2)+'\n')
            print('Dry-run only: no enable, reset, or motion commands sent.', flush=True)
        else:
            state = run_recovery(bridge, plan)
            Path('/tmp/quest-nero-recovery-result.json').write_text(json.dumps(state, indent=2)+'\n')
            print(json.dumps({'completed':True, 'state':state}), flush=True)
    finally:
        bridge.close()


if __name__ == '__main__':
    main()

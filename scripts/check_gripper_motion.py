#!/usr/bin/env python3
"""Read the gripper by default; optionally test 5 mm travel and return.

Execution requires a stopped teleop server and --execute --jaws-clear. The arm
receives no enable, reset, or joint motion commands. Gripper force is 1 N.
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
from backend.solver import NeroSolver


def check_state(bridge, snapshot, starting_q=None):
    if bridge.identity_issue():
        raise RuntimeError(bridge.identity_issue())
    arm = snapshot['status']
    if arm is None or arm['control_mode'] != 1 or arm['arm_status'] != 0 or arm['errors']:
        raise RuntimeError('Arm must be stationary and fault-free for the gripper test')
    if max(snapshot['joint_age']) > .15 or snapshot['status_age'] > .15:
        raise RuntimeError('Arm feedback is stale')
    grip = snapshot.get('gripper')
    if grip is None or snapshot.get('gripper_age', 99) > .2 or grip['mode'] != 'width' or grip['flags'] & 0x3f:
        raise RuntimeError('Gripper feedback is stale, wrong-mode, or faulted')
    if not 0 <= grip['width_m'] <= bridge.gripper.open_width+.002:
        raise RuntimeError('Unexpected gripper width')
    if starting_q is not None and max(abs(snapshot['q']-starting_q)) > .01:
        raise RuntimeError('Arm moved during gripper-only operation')
    return grip['width_m']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--jaws-clear', action='store_true')
    args = parser.parse_args()
    if args.execute and not args.jaws_clear:
        parser.error('Physical test requires --jaws-clear confirmation')
    config = json.loads((ROOT/'config/nero_real.json').read_text())
    bridge = HardwareBridge(config, NeroSolver(), allow_motion=False)
    report = {'executed':args.execute, 'passed':False, 'arm_motion_commands':0, 'force_n':1.0}
    try:
        if args.execute:
            bridge.start()
        else:
            bridge.feedback.start()
        time.sleep(.25)
        state = bridge.feedback.snapshot()
        starting_q = state['q'].copy()
        initial = check_state(bridge, state)
        waypoint = initial-.005 if initial >= .006 else initial+.005
        if not bridge.gripper.closed_width <= waypoint <= bridge.gripper.open_width:
            raise RuntimeError('Proposed test is outside verified gripper travel')
        report.update(initial_width_m=initial, test_width_m=waypoint,
                      return_width_m=initial, speed_m_s=bridge.gripper.speed)
        print(json.dumps(report), flush=True)
        if args.execute:
            bridge._connect_sdk()  # identification/read queries and effector binding only
            samples = []
            for target in (waypoint, initial):
                closure = (bridge.gripper.open_width-target)/(bridge.gripper.open_width-bridge.gripper.closed_width)
                bridge.gripper.request(closure)
                deadline, settled = time.monotonic()+4, None
                while True:
                    state = bridge.feedback.snapshot()
                    width = check_state(bridge, state, starting_q)
                    bridge.gripper.step(state)
                    samples.append({'t':time.monotonic(),'width_m':width,'target_m':target})
                    if abs(width-target) < .001:
                        settled = time.monotonic() if settled is None else settled
                        if time.monotonic()-settled >= .2:
                            break
                    else:
                        settled = None
                    if time.monotonic() > deadline:
                        raise RuntimeError('Gripper did not reach the 5 mm test position')
                    time.sleep(.02)
                bridge.gripper.hold(state)
            report.update(passed=True, samples=samples,
                          final_width_m=bridge.feedback.snapshot()['gripper']['width_m'],
                          gripper_commands=bridge.gripper.commands)
        else:
            report['result'] = 'Preview only: no commands sent'
    except Exception as error:
        report['error'] = str(error)
    finally:
        if args.execute:
            bridge.gripper.hold(bridge.feedback.snapshot())
        bridge.close()
        path = ROOT/'artifacts'/('gripper-motion-check.json' if args.execute else 'gripper-motion-preview.json')
        path.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k != 'samples'},indent=2),flush=True)
    return 0 if not report.get('error') else 1


if __name__ == '__main__':
    raise SystemExit(main())

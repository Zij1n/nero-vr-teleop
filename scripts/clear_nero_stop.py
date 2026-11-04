#!/usr/bin/env python3
"""Clear a NERO electronic stop only after physical support is confirmed.

The SDK reset cuts motor power. This command never enables or moves the arm.
The real monitor must be stopped first so the CAN ownership lock is available.
"""
import argparse
import fcntl
import json
from pathlib import Path
import time
from pyAgxArm import AgxArmFactory, ArmModel, NeroFW, create_agx_arm_config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--can', default='can0')
    parser.add_argument('--arm-supported-and-area-clear', action='store_true')
    args = parser.parse_args()
    if not args.arm_supported_and_area_clear:
        parser.error('Physical support and a clear work area must be confirmed; reset removes motor power')
    lock = (Path('/tmp') / f'vr_teleop_{args.can}.lock').open('a+')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    arm = AgxArmFactory.create_arm(create_agx_arm_config(robot=ArmModel.NERO,
        firmeware_version=NeroFW.V121, channel=args.can))
    arm.connect()
    try:
        time.sleep(.15)
        firmware = arm.get_firmware(timeout=1)
        if firmware is None or firmware['software_version'] != '1.22':
            raise RuntimeError('Firmware is not the verified NERO 1.22')
        before = arm.get_arm_status()
        if before is None or time.time()-before.timestamp > .2:
            raise RuntimeError('No fresh arm status; reset was not sent')
        if int(before.msg.arm_status) != 1:
            print(json.dumps({'reset_sent':False,'arm_status':int(before.msg.arm_status),
                              'reason':'Arm is not in the emergency-stop state'}))
            return
        arm.reset()
        time.sleep(.4)
        after = arm.get_arm_status()
        report = {'reset_sent':True,'motors_enabled_by_script':False,
                  'arm_status':None if after is None else int(after.msg.arm_status),
                  'motor_enabled':arm.get_joints_enable_status_list(),
                  'joint_positions_rad':None if arm.get_joint_angles() is None else list(arm.get_joint_angles().msg)}
        output = Path(__file__).resolve().parents[1] / 'artifacts/clear-stop-result.json'
        output.write_text(json.dumps(report,indent=2)+'\n')
        print(json.dumps(report,indent=2))
        if report['arm_status'] != 0:
            raise RuntimeError('Arm still reports a stop/fault; check the physical latch. No enable or move command was sent.')
    finally:
        arm.disconnect()
        lock.close()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Query identification and limits only. Never enables, resets, or moves motors."""
import argparse
import json
from pathlib import Path
import time

from pyAgxArm import AgxArmFactory, ArmModel, create_agx_arm_config


def probe(channel):
    arm = AgxArmFactory.create_arm(create_agx_arm_config(robot=ArmModel.NERO, channel=channel))
    arm.connect()
    try:
        time.sleep(.1)
        firmware = arm.get_firmware(timeout=1)
        limits = []
        for joint in range(1, 8):
            result = arm.get_joint_angle_vel_limits(joint, timeout=.4)
            if result is None:
                raise RuntimeError(f'No limit response from joint {joint}')
            m = result.msg
            limits.append({'joint': joint, 'lower': m.min_angle_limit,
                           'upper': m.max_angle_limit, 'velocity': m.max_joint_spd})
        angles, status = arm.get_joint_angles(), arm.get_arm_status()
        if angles is None or status is None or firmware is None:
            raise RuntimeError('Incomplete identification or feedback')
        return {'channel': channel, 'queried_at': time.time(), 'read_queries_only': True,
            'firmware': firmware['software_version'], 'limits': limits,
            'joint_positions_rad': list(angles.msg),
            'status': {'control_mode': int(status.msg.ctrl_mode),
                       'arm_status': int(status.msg.arm_status),
                       'motion_mode': int(status.msg.mode_feedback)}}
    finally:
        arm.disconnect()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--can', default='can0')
    parser.add_argument('--output', default='artifacts/nero-identification.json')
    args = parser.parse_args()
    report = probe(args.can)
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))

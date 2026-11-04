#!/usr/bin/env python3
"""Stop NERO teleop and disable both arms' seven joint drives. Grippers stay as-is."""
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT))

EXPECTED = {
    'left': ('can1', '004F00324648571020363032'),
    'right': ('can0', '002100404648570A20303731'),
}


def serials(channel):
    device = (Path('/sys/class/net') / channel / 'device').resolve()
    return [(p / 'serial').read_text().strip() for p in (device, *device.parents)
            if (p / 'serial').is_file()]


def stop_servers():
    roots = {PROJECT.resolve(), Path('/home/gl/vr_teleop').resolve()}
    stopped = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            args = [v.decode() for v in (entry / 'cmdline').read_bytes().split(b'\0') if v]
            if len(args) < 2 or not Path(args[0]).name.startswith('python'):
                continue
            if '--mode' not in args or args[args.index('--mode') + 1] != 'real':
                continue
            script = next((Path(v) for v in args[1:] if Path(v).name == 'serve.py'), None)
            if script is None:
                continue
            if not script.is_absolute():
                script = (entry / 'cwd').resolve() / script
            if script.parent.resolve() not in roots:
                continue
            os.kill(int(entry.name), signal.SIGTERM)
            stopped.append(int(entry.name))
        except (FileNotFoundError, ProcessLookupError):
            continue
    deadline = time.monotonic() + 8
    for pid in stopped:
        while True:
            try:
                if Path(f'/proc/{pid}/stat').read_text().split()[2] == 'Z':
                    break
            except FileNotFoundError:
                break
            if time.monotonic() > deadline:
                raise RuntimeError(f'NERO server {pid} has not stopped')
            time.sleep(.05)
    return stopped


def assessment(snapshot):
    flags = snapshot['driver_flags']
    ages = snapshot['driver_age']
    fresh = (len(flags) == 7 and len(ages) == 7 and
             all(math.isfinite(float(age)) and 0 <= age <= .3 for age in ages))
    joints_fresh = (len(snapshot['joint_age']) == 7 and
                    all(math.isfinite(float(age)) and 0 <= age <= .15
                        for age in snapshot['joint_age']))
    enabled = [i + 1 for i, flag in enumerate(flags) if int(flag) & 0x40] if fresh else None
    return {'joint_drives_off': bool(fresh and joints_fresh and not enabled),
            'enabled_joints': enabled, 'driver_feedback_fresh': bool(fresh),
            'joint_feedback_fresh': bool(joints_fresh)}


def main():
    from can import Message
    from can.interfaces.socketcan import SocketcanBus
    from backend.hardware import PassiveNero

    buses, readers, leases = {}, {}, []
    report = {'arms': {}, 'stopped_server_pids': [], 'grippers_changed': False}
    try:
        # Open the hardware before stopping anything: a sandbox failure must
        # not leave the station server stopped without a way to disable drives.
        for side, (channel, expected) in EXPECTED.items():
            try:
                if expected not in serials(channel):
                    raise RuntimeError(f'{channel}: USB adapter identity mismatch or missing')
                buses[side] = SocketcanBus(channel=channel)
                readers[side] = PassiveNero(channel)
            except Exception as error:
                report['arms'][side] = {'joint_drives_off': False, 'error': str(error)}
        if not buses:
            return report
        report['stopped_server_pids'] = stop_servers()
        for side in list(buses):
            channel, _ = EXPECTED[side]
            lease = Path(f'/tmp/vr_teleop_{channel}.lock').open('a+')
            try:
                fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
                leases.append(lease)
            except OSError:
                lease.close()
                report['arms'][side] = {'joint_drives_off': False,
                    'error': 'Another controller still owns this arm'}
                buses.pop(side).shutdown()
        deadline = time.monotonic() + 3
        next_send, off_since = {}, {}
        while buses and time.monotonic() < deadline:
            for side, bus in buses.items():
                now = time.monotonic()
                channel, expected = EXPECTED[side]
                if now >= next_send.get(side, 0):
                    try:
                        if expected not in serials(channel):
                            raise RuntimeError('USB adapter identity changed')
                        # Official NERO protocol: joint index 8 = all seven,
                        # enable_flag 1 = disable. No pose/reset/gripper writes.
                        bus.send(Message(arbitration_id=0x471,
                            data=bytes([8, 1, 0, 0, 0, 0, 0, 0]),
                            is_extended_id=False), timeout=.2)
                        next_send[side] = now + .1
                    except Exception as error:
                        report['arms'][side] = {'joint_drives_off': False, 'error': str(error)}
                        next_send[side] = float('inf')
                try:
                    frame = bus.recv(timeout=.002)
                    if frame and not (frame.is_extended_id or frame.is_remote_frame or frame.is_error_frame):
                        readers[side].feed(frame.arbitration_id, bytes(frame.data))
                    state = assessment(readers[side].snapshot())
                    if 'error' not in report['arms'].get(side, {}):
                        report['arms'][side] = state
                    if state['joint_drives_off']:
                        off_since.setdefault(side, now)
                    else:
                        off_since.pop(side, None)
                except Exception as error:
                    report['arms'][side] = {'joint_drives_off': False, 'error': str(error)}
            if all(side in off_since and time.monotonic() - off_since[side] >= .2 for side in buses):
                break
        return report
    finally:
        for bus in buses.values():
            bus.shutdown()
        for lease in leases:
            lease.close()


if __name__ == '__main__':
    try:
        result = main()
    except Exception as error:
        result = {'ok': False, 'error': str(error)}
    result['ok'] = all(result.get('arms', {}).get(side, {}).get('joint_drives_off') is True
                       for side in EXPECTED)
    print(json.dumps(result, indent=2))
    sys.exit(0 if result['ok'] else 1)

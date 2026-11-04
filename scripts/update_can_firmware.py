#!/usr/bin/env python3
"""Install the reviewed NERO candleLight firmware, or restore its saved backup.

Defaults to a dry run. Stop teleoperation and physically stop the arm first.
The adapter must still be in the ROM bootloader entered by the backup script.
Only the identified USB port is selected. Firmware is read back and compared
before success is reported; the adapter stays in DFU until manually replugged.
This script never enables, resets, or sends commands to the arm.
"""
import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'artifacts/candlelight-fix-85e5b335'
DFU = PACKAGE / 'tools/dfu-tool/usr/bin/dfu-util'
IMAGE = PACKAGE / 'candleLight_fw.bin'
BACKUP = ROOT / 'artifacts/nero-can-original-20261030T235815Z.bin'
IMAGE_HASH = '49b67b5aa6fc1ab54a6ce78e1714a0291443d4d8320b0dfbbe9781d0e35d67aa'
BACKUP_HASH = 'f4e16e505687494ef26088ce6de6fc9db238ad76005c3b59d34f1272118c9d4e'
TOOL_HASH = 'f5e7cdb80161b76c7fcd7c25420a0ccde80e21854affeb4259b133bc585220f0'
RUNTIME_SERIAL = '002100404648570A20303731'
BOOT_SERIAL = 'FFFFFFFEFFFF'
USB_PORT = '3-2.1.3'
FLASH_SIZE = 131072
PAGE_SIZE = 2048


def checked_file(path, expected_hash, expected_size=None):
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != expected_hash:
        raise RuntimeError(f'Checksum mismatch: {path}')
    if expected_size is not None and len(data) != expected_size:
        raise RuntimeError(f'Unexpected file size: {path}')
    return data


def validate_files():
    checked_file(DFU, TOOL_HASH)
    image = checked_file(IMAGE, IMAGE_HASH, 23696)
    backup = checked_file(BACKUP, BACKUP_HASH, FLASH_SIZE)
    for name, data in [('update', image), ('backup', backup)]:
        stack, reset = struct.unpack_from('<II', data)
        if stack != 0x20004000 or not reset & 1 or not 0x08000000 <= reset < 0x08000000 + FLASH_SIZE:
            raise RuntimeError(f'{name} has unexpected STM32F072 vectors')
    config = json.loads((ROOT / 'config/nero_real.json').read_text())
    if config['usb_adapter_serial'] != RUNTIME_SERIAL or config['can_interface'] != 'can0':
        raise RuntimeError('NERO configuration changed since this update was prepared')
    return image, backup


def validate_device(base=Path('/sys/bus/usb/devices')):
    device = base / USB_PORT
    expected = {'idVendor': '0483', 'idProduct': 'df11', 'serial': BOOT_SERIAL}
    for attribute, value in expected.items():
        if (device / attribute).read_text().strip() != value:
            raise RuntimeError('Expected NERO ROM bootloader is not at its recorded USB port')
    return device


def dfu_command(direction, path, size=None):
    if direction not in ('-U', '-D'):
        raise ValueError('Only flash upload/download operations are supported')
    address = '0x08000000' if direction == '-D' else f'0x08000000:{size}'
    return [str(DFU), '-p', USB_PORT, '-d', '0483:df11', '-S', BOOT_SERIAL,
            '-a', '0', '-s', address, direction, str(path)]


def expected_readback(before, target):
    # dfu-util erases only pages touched by the image. Check erased padding
    # and all untouched flash too, not just the new executable bytes.
    if len(before) != FLASH_SIZE or not 0 < len(target) <= FLASH_SIZE:
        raise RuntimeError('Invalid flash comparison size')
    boundary = (len(target) + PAGE_SIZE - 1) // PAGE_SIZE * PAGE_SIZE
    return target + b'\xff' * (boundary - len(target)) + before[boundary:]


def acquire_lease():
    lock = Path('/tmp/vr_teleop_can0.lock')
    try:
        fd = os.open(lock, os.O_RDWR | os.O_CLOEXEC | os.O_NOFOLLOW)
    except FileNotFoundError:
        fd = os.open(lock, os.O_RDWR | os.O_CREAT | os.O_EXCL |
                     os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
        owner = ROOT.stat()
        os.fchown(fd, owner.st_uid, owner.st_gid)
    lease = os.fdopen(fd, 'r+')
    try:
        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        lease.close()
        raise RuntimeError('Teleoperation or another CAN maintenance process is running')
    return lease


def run(command, report):
    entry = {'argv': command, 'started': True}
    report['operations'].append(entry)
    try:
        result = subprocess.run(command, text=True, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, timeout=120)
    except subprocess.TimeoutExpired as error:
        entry['error'] = 'Timed out; flash state must be treated as unknown'
        raise RuntimeError(entry['error']) from error
    entry.update(returncode=result.returncode, output=result.stdout)
    print(result.stdout, end='', flush=True)
    if result.returncode:
        raise RuntimeError('DFU operation failed; keep the arm stopped and preserve the report')
    return result.stdout


def execute_update(target, original, restore, directory, report):
    # Recheck identity before each operation; -p and -S also bind every dfu-util
    # invocation to this physical port and ROM serial, including the write.
    validate_device()
    listing = run([str(DFU), '-p', USB_PORT, '-d', '0483:df11', '-S', BOOT_SERIAL,
                   '-a', '0', '-l'], report)
    if '@Internal Flash  /0x08000000/064*0002Kg' not in listing:
        raise RuntimeError('ROM flash map no longer matches the saved 128 KiB device')
    before_path = directory / 'before.bin'
    run(dfu_command('-U', before_path, FLASH_SIZE), report)
    before = before_path.read_bytes()
    if len(before) != FLASH_SIZE:
        raise RuntimeError('Incomplete pre-update readback')
    if not restore and before != original:
        raise RuntimeError('Current flash differs from the original backup; refusing update')
    source = directory / 'target.bin'
    source.write_bytes(target)
    validate_device()
    # Mark uncertainty BEFORE starting any write, including a failed write.
    report['firmware_write_attempted'] = True
    run(dfu_command('-D', source), report)
    validate_device()
    after_path = directory / 'after.bin'
    run(dfu_command('-U', after_path, FLASH_SIZE), report)
    after = after_path.read_bytes()
    expected = expected_readback(before, target)
    if after != expected:
        raise RuntimeError('Full flash readback did not match; do not boot or enable the arm')
    report.update(passed=True, readback_verified=True,
                  full_readback_sha256=hashlib.sha256(after).hexdigest(),
                  result='Verified. Unplug/replug only the NERO adapter to boot; keep the arm stopped.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true', help='Authorize the reviewed flash write')
    parser.add_argument('--arm-stopped', action='store_true', help='Confirm the arm is physically stopped')
    parser.add_argument('--restore-backup', action='store_true', help='Restore original firmware instead')
    args = parser.parse_args()
    if args.execute and (os.geteuid() != 0 or not args.arm_stopped):
        parser.error('Execution requires sudo and --arm-stopped; default mode only previews')
    image, original = validate_files()
    validate_device()
    target = original if args.restore_backup else image
    report = {
        'action': 'restore-original' if args.restore_backup else 'install-update',
        'dry_run': not args.execute, 'passed': False, 'firmware_write_attempted': False,
        'adapter_serial': RUNTIME_SERIAL, 'bootloader_serial': BOOT_SERIAL,
        'usb_port': USB_PORT, 'target_sha256': hashlib.sha256(target).hexdigest(),
        'target_size': len(target), 'backup': str(BACKUP), 'backup_sha256': BACKUP_HASH,
        'source_commit': '85e5b3352db7f051aa879eeb71555dfce664c44c', 'operations': [],
    }
    if not args.execute:
        report['proposed_write'] = dfu_command('-D', BACKUP if args.restore_backup else IMAGE)
        print(json.dumps(report, indent=2))
        return 0
    os.umask(0o022)
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
    directory = ROOT / 'artifacts' / f'nero-can-{report["action"]}-{stamp}'
    directory.mkdir()
    lease = None
    try:
        lease = acquire_lease()
        execute_update(target, original, args.restore_backup, directory, report)
    except Exception as error:
        report['error'] = str(error)
    finally:
        if lease is not None:
            lease.close()
        report_path = directory / 'report.json'
        report_path.write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2), flush=True)
        print(f'Report saved: {report_path}', flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

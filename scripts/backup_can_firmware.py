#!/usr/bin/env python3
"""Back up the configured NERO USB-CAN firmware without flashing or erasing it.

Requires local root access and a physically stopped arm. The teleop server must
be stopped first. This takes only the identified USB adapter offline, clears
queued CAN traffic, enters its ROM bootloader and reads flash. No robot motion,
enable, E-stop reset, firmware download, or erase command is issued.
"""
import argparse
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import struct
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT/'artifacts/candlelight-fix-85e5b335/tools'
DFU = PACKAGE/'dfu-tool/usr/bin/dfu-util'
REPORT = Path('/tmp/nero-firmware-backup.json')


def find_adapter(serial, base=Path('/sys/bus/usb/devices')):
    matches = []
    for path in base.iterdir():
        try:
            if (path/'serial').read_text().strip() == serial:
                matches.append(path)
        except OSError:
            pass
    if len(matches) != 1:
        raise RuntimeError(f'Expected one adapter with serial {serial}; found {len(matches)}')
    return matches[0]


def flash_size(listing):
    match = re.search(r'@Internal Flash\s*/0x08000000/([^"\n]+)', listing)
    if match is None:
        raise RuntimeError('No unambiguous STM32 internal-flash map; not reading arbitrary memory')
    segments = re.findall(r'(\d+)\*(\d+)([KkMmBb])', match.group(1))
    size = sum(int(count)*int(amount)*{'k':1024,'m':1024**2,'b':1}[unit.lower()]
               for count, amount, unit in segments)
    if not 16*1024 <= size <= 512*1024:
        raise RuntimeError(f'Unexpected flash size {size}; backup aborted')
    return size


def upload_command(serial, size, destination):
    return [str(DFU), '-d', '0483:df11', '-S', serial, '-a', '0',
            '-s', f'0x08000000:{size}', '-U', str(destination)]


def run(command, report):
    result = subprocess.run(command, text=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, timeout=90)
    report.setdefault('operations', []).append({'argv':command,'returncode':result.returncode,
                                               'output':result.stdout})
    print(result.stdout, end='', flush=True)
    if result.returncode:
        raise RuntimeError('Command failed; no erase or firmware-writing recovery will be attempted')
    return result.stdout


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--arm-stopped', action='store_true')
    args = parser.parse_args()
    if os.geteuid() != 0 or not args.arm_stopped:
        parser.error('Run with sudo and --arm-stopped only after physically stopping the arm')
    os.umask(0o022)
    config = json.loads((ROOT/'config/nero_real.json').read_text())
    channel, serial = config['can_interface'], config['usb_adapter_serial']
    report = {'adapter_serial':serial,'firmware_write_performed':False,'passed':False}
    lease = None
    try:
        if not re.fullmatch(r'[A-Za-z0-9_]+', channel):
            raise RuntimeError('Invalid configured interface name')
        lock_path = Path('/tmp')/f'vr_teleop_{channel}.lock'
        # Open the existing user-owned lease without O_CREAT: Linux's
        # protected_regular policy can reject root O_CREAT in sticky /tmp.
        try:
            lock_fd = os.open(lock_path, os.O_RDWR | os.O_CLOEXEC | os.O_NOFOLLOW)
        except FileNotFoundError:
            lock_fd = os.open(lock_path, os.O_RDWR | os.O_CREAT | os.O_EXCL |
                              os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
            owner = ROOT.stat()
            os.fchown(lock_fd, owner.st_uid, owner.st_gid)
        lease = os.fdopen(lock_fd, 'r+')
        fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        # Verify the packaged, offline dfu-util has not changed.
        manifest = json.loads((PACKAGE/'manifest.json').read_text())
        deb = PACKAGE/manifest['dfu_util_package']
        if hashlib.sha256(deb.read_bytes()).hexdigest() != manifest['sha256']:
            raise RuntimeError('dfu-util package checksum mismatch')
        expected_tool = manifest.get('executable_sha256')
        if expected_tool is None or hashlib.sha256(DFU.read_bytes()).hexdigest() != expected_tool:
            raise RuntimeError('dfu-util executable checksum mismatch')
        device = find_adapter(serial)
        if (device/'idVendor').read_text().strip() != '1d50' or (device/'idProduct').read_text().strip() != '606f':
            raise RuntimeError('USB identity differs from the inspected adapter')
        bound = Path('/sys/class/net')/channel/'device'
        if bound.resolve().parent != device.resolve():
            raise RuntimeError('CAN interface is bound to another USB adapter')
        report['usb_port'] = device.name
        ip = shutil.which('ip')
        if not ip:
            raise RuntimeError('ip command not found')
        run([ip, 'link', 'set', 'dev', channel, 'down'], report)
        run([str(DFU), '-d', '1d50:606f', '-S', serial, '-i', '1', '-e'], report)
        # Select the bootloader only at the same physical USB port, never a
        # different adapter's DFU interface.
        deadline = time.monotonic()+15
        while True:
            try:
                if ((device/'idVendor').read_text().strip(), (device/'idProduct').read_text().strip()) == ('0483','df11'):
                    boot_serial = (device/'serial').read_text().strip()
                    break
            except OSError:
                pass
            if time.monotonic() > deadline:
                raise RuntimeError('Identified adapter did not enter its ROM bootloader')
            time.sleep(.1)
        report['bootloader_serial'] = boot_serial
        listing = run([str(DFU), '-d', '0483:df11', '-S', boot_serial, '-l'], report)
        size = flash_size(listing)
        stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        destination = ROOT/'artifacts'/f'nero-can-original-{stamp}.bin'
        if destination.exists():
            raise RuntimeError('Backup filename already exists; refusing to overwrite')
        run(upload_command(boot_serial, size, destination), report)
        data = destination.read_bytes()
        if len(data) != size:
            raise RuntimeError('Incomplete firmware readback')
        os.chmod(destination,0o644)
        stack, reset = struct.unpack_from('<II',data)
        strings = [s.decode('ascii') for s in re.findall(rb'[ -~]{6,}',data)
                   if re.search(rb'(?i)candle|canable|fw_|version|stm32',s)]
        report.update(passed=True,backup=str(destination),size_bytes=size,
                      sha256=hashlib.sha256(data).hexdigest(),
                      initial_stack_pointer=hex(stack),reset_vector=hex(reset),
                      firmware_strings=strings)
    except Exception as error:
        report['error'] = str(error)
    finally:
        if lease is not None:
            lease.close()
        temporary = REPORT.with_suffix('.json.tmp')
        temporary.write_text(json.dumps(report,indent=2)+'\n')
        os.chmod(temporary,0o644)
        temporary.replace(REPORT)
        print(json.dumps(report,indent=2),flush=True)
        print('No firmware was flashed or erased. If the adapter is in bootloader mode, unplug/replug its USB cable to restore the original firmware.',flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

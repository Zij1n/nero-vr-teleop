#!/usr/bin/env python3
"""Read NERO USB descriptors and firmware metadata. Never resets or sends CAN.

Only USB control requests with the IN (device-to-host) direction are used.
Linux requires write permission on the USB device node even for these reads.
"""
import argparse
import ctypes
import fcntl
import json
import os
from pathlib import Path
import struct
import sys

ROOT = Path(__file__).resolve().parents[1]


class Control(ctypes.Structure):
    _fields_ = [('request_type', ctypes.c_uint8), ('request', ctypes.c_uint8),
                ('value', ctypes.c_uint16), ('index', ctypes.c_uint16),
                ('length', ctypes.c_uint16), ('timeout', ctypes.c_uint32),
                ('data', ctypes.c_void_p)]


def read_control(fd, request_type, request, value=0, index=0, length=255):
    if not request_type & 0x80:
        raise ValueError('This inspection tool only permits USB IN requests')
    buffer = ctypes.create_string_buffer(length)
    control = Control(request_type, request, value, index, length, 1000,
                      ctypes.addressof(buffer))
    ioctl = (3 << 30) | (ctypes.sizeof(Control) << 16) | (ord('U') << 8)
    # A mutable argument makes fcntl return the syscall's integer byte count;
    # with immutable bytes it returns a copied argument buffer instead.
    count = fcntl.ioctl(fd, ioctl, bytearray(bytes(control)), True)
    return buffer.raw[:count]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('/tmp/nero-usb-inspection.json'))
    args = parser.parse_args()
    config = json.loads((ROOT/'config/nero_real.json').read_text())
    serial = config['usb_adapter_serial']
    matches = []
    for entry in Path('/sys/bus/usb/devices').iterdir():
        try:
            if (entry/'serial').read_text().strip() == serial:
                matches.append(entry)
        except OSError:
            pass
    if len(matches) != 1:
        raise SystemExit(f'Expected one USB adapter with serial {serial}; found {len(matches)}')
    device = matches[0]
    fields = ['manufacturer', 'product', 'serial', 'configuration', 'bcdDevice',
              'idVendor', 'idProduct', 'busnum', 'devnum', 'speed']
    report = {'kernel': os.uname().release, 'usb_sysfs_path': str(device.resolve()),
              'read_only': True, 'descriptors': {}, 'queries': {}}
    for key in fields:
        try:
            report['descriptors'][key] = (device/key).read_text().strip()
        except OSError:
            pass
    node = '/dev/bus/usb/{:03}/{:03}'.format(
        int(report['descriptors']['busnum']), int(report['descriptors']['devnum']))
    report['device_node'] = node
    try:
        fd = os.open(node, os.O_RDWR | os.O_CLOEXEC)
    except PermissionError:
        print(json.dumps(report, indent=2))
        raise SystemExit('USB metadata reads require local sudo: sudo /usr/bin/python3 '+str(Path(__file__).resolve()))
    try:
        queries = [('configuration_string', 0x80, 6, 0x0304, 0x0409, 255),
                   ('dfu_interface_string', 0x80, 6, 0x03E0, 0x0409, 255),
                   ('gs_usb_device_config', 0xC1, 5, 1, 0, 12),
                   ('gs_usb_capabilities', 0xC1, 4, 0, 0, 40)]
        for name, request_type, request, value, index, length in queries:
            try:
                data = read_control(fd, request_type, request, value, index, length)
                item = {'hex': data.hex()}
                if name.endswith('_string'):
                    item['text'] = data[2:].decode('utf-16le', errors='replace')
                elif name == 'gs_usb_device_config' and len(data) == 12:
                    item.update(channels=data[3]+1,
                                software_version=struct.unpack_from('<I', data, 4)[0],
                                hardware_version=struct.unpack_from('<I', data, 8)[0])
                elif name == 'gs_usb_capabilities' and len(data) >= 8:
                    item.update(features=struct.unpack_from('<I', data)[0],
                                clock_hz=struct.unpack_from('<I', data, 4)[0])
                report['queries'][name] = item
            except OSError as error:
                report['queries'][name] = {'error': str(error), 'errno': error.errno}
    finally:
        os.close(fd)
    encoded = json.dumps(report, indent=2)+'\n'
    output = os.open(args.output, os.O_WRONLY | os.O_CREAT | os.O_TRUNC | os.O_NOFOLLOW, 0o644)
    with os.fdopen(output, 'w') as stream:
        stream.write(encoded)
    print(encoded, end='')
    print('Report saved to '+str(args.output), file=sys.stderr)


if __name__ == '__main__':
    main()

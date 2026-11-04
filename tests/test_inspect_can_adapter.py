"""Exercise USB inspection against fake ioctl calls; never opens USB hardware."""
import ctypes
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('inspect_can_adapter',
    Path(__file__).resolve().parents[1]/'scripts/inspect_can_adapter.py')
inspection = importlib.util.module_from_spec(spec)
spec.loader.exec_module(inspection)


class InspectionTests(unittest.TestCase):
    def test_ioctl_uses_mutable_argument_and_honors_returned_length(self):
        response = b'\x08\x03A\x00B\x00C\x00'
        def ioctl(fd, request, argument, mutate):
            self.assertIsInstance(argument, bytearray)
            self.assertTrue(mutate)
            control = inspection.Control.from_buffer(argument)
            self.assertEqual(control.request_type, 0x80)
            ctypes.memmove(control.data, response, len(response))
            return len(response)
        with patch.object(inspection.fcntl, 'ioctl', side_effect=ioctl):
            self.assertEqual(inspection.read_control(1, 0x80, 6), response)

    def test_output_usb_requests_are_rejected_before_ioctl(self):
        with patch.object(inspection.fcntl, 'ioctl') as ioctl:
            with self.assertRaises(ValueError):
                inspection.read_control(1, 0x40, 0)
            ioctl.assert_not_called()

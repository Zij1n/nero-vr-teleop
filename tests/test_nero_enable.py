"""Exercise the standalone enable script using a fake arm; never open CAN."""
import contextlib
import importlib.util
import io
from pathlib import Path
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('nero_enable', Path.home() / 'nero_enable.py')
enable_script = importlib.util.module_from_spec(spec)
spec.loader.exec_module(enable_script)


class Arm:
    def __init__(self, status=0):
        self.status = status
        self.mode = 3
        self.q = [0.0] * 7
        self.calls = []
        self.missing = False
        self.stale = False
    def connect(self): self.calls.append('connect')
    def disconnect(self): self.calls.append('disconnect')
    def get_arm_status(self):
        if self.missing: return None
        return SimpleNamespace(timestamp=time.time() - (10 if self.stale else 0),
                               msg=SimpleNamespace(ctrl_mode=self.mode, arm_status=self.status))
    def get_joint_angles(self):
        return SimpleNamespace(timestamp=time.time(), msg=list(self.q))
    def get_joints_enable_status_list(self): return ['enable' in self.calls] * 7
    def reset(self):
        self.calls.append('reset')
        self.status = 6
        self.q[4] += .04
    def enable(self):
        self.calls.append('enable')
        self.status = 0
        self.mode = 1
        return True


class EnableTests(unittest.TestCase):
    def run_arm(self, arm, **kwargs):
        output = io.StringIO()
        with patch.object(enable_script.time, 'sleep'), \
             patch.object(enable_script, 'exclusive_control', return_value=contextlib.nullcontext()), \
             contextlib.redirect_stdout(output), contextlib.redirect_stderr(output):
            result = enable_script.enable(arm, **kwargs)
        return result, output.getvalue()

    def test_missing_feedback_sends_nothing_and_disconnects(self):
        arm = Arm(); arm.missing = True
        with self.assertRaisesRegex(RuntimeError, 'No live CAN feedback'):
            self.run_arm(arm, reset=True)
        self.assertEqual(arm.calls, ['connect', 'disconnect'])

    def test_stale_feedback_sends_nothing(self):
        arm = Arm(); arm.stale = True
        with self.assertRaisesRegex(RuntimeError, 'stale'):
            self.run_arm(arm)
        self.assertEqual(arm.calls, ['connect', 'disconnect'])

    def test_estop_requires_explicit_reset_flag(self):
        arm = Arm(status=1)
        result, output = self.run_arm(arm)
        self.assertEqual(result, 2)
        self.assertIn('--reset', output)
        self.assertEqual(arm.calls, ['connect', 'disconnect'])

    def test_authorized_reset_enables_and_reports_shift(self):
        arm = Arm(status=1)
        result, output = self.run_arm(arm, reset=True)
        self.assertEqual(result, 0)
        self.assertEqual(arm.calls, ['connect', 'reset', 'enable', 'disconnect'])
        self.assertIn('J5', output)
        self.assertIn('joint change', output)

    def test_normal_start_switches_ethernet_mode_to_can(self):
        arm = Arm()
        result, _ = self.run_arm(arm)
        self.assertEqual(result, 0)
        self.assertEqual(arm.mode, 1)
        self.assertEqual(arm.calls, ['connect', 'enable', 'disconnect'])

    def test_timeout_reports_enabled_state(self):
        arm = Arm()
        result, output = self.run_arm(arm, timeout=0)
        self.assertEqual(result, 3)
        self.assertIn('timed out', output)
        self.assertIn('False', output)
        self.assertEqual(arm.calls, ['connect', 'disconnect'])

    def test_check_only_does_not_enable_or_reset(self):
        arm = Arm(status=1)
        result, _ = self.run_arm(arm, check=True, reset=True)
        self.assertEqual(result, 0)
        self.assertEqual(arm.calls, ['connect', 'disconnect'])

    def test_joint_fault_is_not_enabled(self):
        arm = Arm(status=5)
        with self.assertRaisesRegex(RuntimeError, 'not enabling'):
            self.run_arm(arm, reset=True)
        self.assertEqual(arm.calls, ['connect', 'disconnect'])

    def test_yam_interface_is_rejected_before_sdk_creation(self):
        with patch.object(enable_script, 'create_robot') as factory, contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit): enable_script.main(['can_left'])
            factory.assert_not_called()

"""Exercise firmware write guards using fake files and fake DFU operations."""
import contextlib
import importlib.util
import io
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('can_update', Path(__file__).resolve().parents[1] / 'scripts/update_can_firmware.py')
update = importlib.util.module_from_spec(spec)
spec.loader.exec_module(update)


class UpdateTests(unittest.TestCase):
    def test_every_operation_is_scoped_to_exact_device_and_internal_flash(self):
        for direction in ('-U', '-D'):
            command = update.dfu_command(direction, Path('/tmp/image.bin'), update.FLASH_SIZE)
            self.assertEqual(command[command.index('-p') + 1], update.USB_PORT)
            self.assertEqual(command[command.index('-S') + 1], update.BOOT_SERIAL)
            self.assertEqual(command[command.index('-d') + 1], '0483:df11')
            self.assertEqual(command[command.index('-a') + 1], '0')
            self.assertNotIn('leave', ' '.join(command))
            self.assertNotIn('mass-erase', ' '.join(command))
        with self.assertRaises(ValueError):
            update.dfu_command('-e', Path('/tmp/image.bin'))

    def test_readback_checks_erased_page_padding_and_preserved_tail(self):
        before = b'\x12' * update.FLASH_SIZE
        target = b'\x34' * 23696
        expected = update.expected_readback(before, target)
        self.assertEqual(len(expected), update.FLASH_SIZE)
        self.assertEqual(expected[:23696], target)
        self.assertEqual(expected[23696:24576], b'\xff' * 880)
        self.assertEqual(expected[24576:], before[24576:])
        self.assertEqual(update.expected_readback(before, before), before)

    def test_wrong_bootloader_identity_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            device = base / update.USB_PORT
            device.mkdir()
            for key, value in [('idVendor', '0483'), ('idProduct', 'df11'), ('serial', 'wrong')]:
                (device / key).write_text(value)
            with self.assertRaises(RuntimeError):
                update.validate_device(base)
            (device / 'serial').write_text(update.BOOT_SERIAL)
            self.assertEqual(update.validate_device(base), device)

    def fake_operation(self, before, after, calls):
        def operation(command, report):
            calls.append(command)
            if '-l' in command:
                return '@Internal Flash  /0x08000000/064*0002Kg'
            if '-U' in command:
                destination = Path(command[-1])
                destination.write_bytes(before if destination.name == 'before.bin' else after)
            return ''
        return operation

    def test_changed_flash_prevents_all_writes(self):
        before, original = b'B' * update.FLASH_SIZE, b'A' * update.FLASH_SIZE
        calls, report = [], {'firmware_write_attempted': False}
        with tempfile.TemporaryDirectory() as tmp, patch.object(update, 'validate_device'), patch.object(update, 'run', self.fake_operation(before, b'', calls)):
            with self.assertRaisesRegex(RuntimeError, 'differs from the original'):
                update.execute_update(b'new', original, False, Path(tmp), report)
        self.assertFalse(any('-D' in command for command in calls))
        self.assertFalse(report['firmware_write_attempted'])

    def test_update_succeeds_only_after_full_readback(self):
        before, target = b'A' * update.FLASH_SIZE, b'new' * 500
        expected = update.expected_readback(before, target)
        calls, report = [], {'firmware_write_attempted': False}
        with tempfile.TemporaryDirectory() as tmp, patch.object(update, 'validate_device'), patch.object(update, 'run', self.fake_operation(before, expected, calls)):
            update.execute_update(target, before, False, Path(tmp), report)
        self.assertTrue(report['firmware_write_attempted'])
        self.assertTrue(report['readback_verified'])
        self.assertTrue(report['passed'])
        self.assertEqual([command[-2] for command in calls[1:]], ['-U', '-D', '-U'])

    def test_mismatch_preserves_uncertain_write_state_and_never_reports_success(self):
        before = b'A' * update.FLASH_SIZE
        calls, report = [], {'firmware_write_attempted': False, 'passed': False}
        with tempfile.TemporaryDirectory() as tmp, patch.object(update, 'validate_device'), patch.object(update, 'run', self.fake_operation(before, before, calls)):
            with self.assertRaisesRegex(RuntimeError, 'Full flash readback'):
                update.execute_update(b'new', before, False, Path(tmp), report)
        self.assertTrue(report['firmware_write_attempted'])
        self.assertFalse(report['passed'])

    def test_rollback_accepts_partial_firmware_and_verifies_original(self):
        partial, original = b'X' * update.FLASH_SIZE, b'A' * update.FLASH_SIZE
        calls, report = [], {'firmware_write_attempted': False}
        with tempfile.TemporaryDirectory() as tmp, patch.object(update, 'validate_device'), patch.object(update, 'run', self.fake_operation(partial, original, calls)):
            update.execute_update(original, original, True, Path(tmp), report)
        self.assertTrue(report['passed'])

    def test_dry_run_never_opens_dfu(self):
        with patch('sys.argv', ['update_can_firmware.py']), patch.object(update, 'validate_files', return_value=(b'new', b'old')), patch.object(update, 'validate_device'), patch.object(update, 'run') as run, patch.object(update, 'acquire_lease') as acquire, contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(update.main(), 0)
        run.assert_not_called()
        acquire.assert_not_called()

    def test_execute_requires_root_and_physical_stop_confirmation(self):
        for argv, uid in [(['--execute'], 0), (['--execute', '--arm-stopped'], 1000)]:
            with patch('sys.argv', ['update_can_firmware.py'] + argv), patch.object(update.os, 'geteuid', return_value=uid), contextlib.redirect_stderr(io.StringIO()):
                with self.assertRaises(SystemExit) as error:
                    update.main()
                self.assertEqual(error.exception.code, 2)

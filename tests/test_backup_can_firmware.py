"""Check readback selection and bounds without touching USB or network devices."""
import importlib.util
from pathlib import Path
import tempfile
import unittest

spec=importlib.util.spec_from_file_location('can_backup',Path(__file__).resolve().parents[1]/'scripts/backup_can_firmware.py')
backup=importlib.util.module_from_spec(spec);spec.loader.exec_module(backup)


class BackupTests(unittest.TestCase):
    def test_flash_map_sizes(self):
        self.assertEqual(backup.flash_size('name="@Internal Flash /0x08000000/064*0002Kg"'),131072)
        self.assertEqual(backup.flash_size('name="@Internal Flash /0x08000000/016*0002Kg"'),32768)
        for listing in ('name="@Option Bytes /0x1ffff800/01*016 e"',
                        'name="@Internal Flash /0x08000000/001*0001Kg"'):
            with self.assertRaises(RuntimeError):backup.flash_size(listing)

    def test_upload_command_never_downloads_or_erases(self):
        command=backup.upload_command('BOOT123',32768,Path('/tmp/test-backup.bin'))
        self.assertIn('-U',command)
        self.assertNotIn('-D',command)
        self.assertFalse(any('erase' in arg for arg in command))
        self.assertEqual(command[command.index('-S')+1],'BOOT123')

    def test_only_exact_serial_is_selected(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            for name,serial in [('port1','wanted'),('port2','other')]:
                (root/name).mkdir();(root/name/'serial').write_text(serial)
            self.assertEqual(backup.find_adapter('wanted',root),root/'port1')
            with self.assertRaises(RuntimeError):backup.find_adapter('absent',root)

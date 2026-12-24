"""验证 Flavor 始终使用本次 SDK，且成功和失败后均恢复原配置。"""
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location('release_sdk', Path(__file__).resolve().parents[1] / 'cmake/ReleaseSdk.py')
release = importlib.util.module_from_spec(spec)
spec.loader.exec_module(release)


class FlavorSdkSelectionTest(unittest.TestCase):
    def test_version_selection(self):
        self.assertEqual(release.select_version('1.0.6'), '1.0.7')
        self.assertEqual(release.select_version('1.0.6', '1.0.6'), '1.0.6')
        self.assertEqual(release.select_version('1.0.6', '2.1.0'), '2.1.0')
        for value in ('1.0', 'v1.0.6', '1.0.6-rc1', '01.0.6', '../x'):
            with self.assertRaises(ValueError):
                release.select_version('1.0.6', value)
        with self.assertRaises(ValueError):
            release.select_version('1.0.6', '1.0.6', True)

    def test_wrapper_version_policy(self):
        for requested, expected in ((None, '--auto-upgrade-version'), ('1.0.6', '--no-auto-upgrade-version')):
            with self.subTest(requested=requested):
                command = release.wrapper_command(Path('wrapper'), Path('sdk.zip'), Path('notes.md'), requested)
                self.assertEqual(command[-1], expected)
                self.assertEqual(command[command.index('--sdk-archive') + 1], Path('sdk.zip'))

    def test_output_backup(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'sdk.zip'
            path.write_bytes(b'previous release')
            release.backup_output(path)
            self.assertFalse(path.exists())
            backups = list(Path(directory).glob('sdk.zip.backup-*'))
            self.assertEqual(len(backups), 1)
            self.assertEqual(backups[0].read_bytes(), b'previous release')

    def test_replace_only_target_draft(self):
        text = "intro\n### 1.0.5（draft）\nold draft\n### 1.0.4（released）\nhistory\n"
        result = release.remove_version_entry(text, '1.0.5', 3)
        self.assertEqual(result, "intro\n### 1.0.4（released）\nhistory\n")
        self.assertEqual(release.remove_version_entry(result, '1.0.5', 3), result)
        notes = "intro\n## 1.0.5\n### Details\ndraft\n## 1.0.4\nhistory\n"
        self.assertEqual(release.remove_version_entry(notes, '1.0.5', 2), "intro\n## 1.0.4\nhistory\n")


    def test_selected_archive_and_config_restoration(self):
        for fail in (False, True):
            with self.subTest(fail=fail), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                config = root / 'frontend/config/device-sdk.json'
                config.parent.mkdir(parents=True)
                original = b'{"backend":"legacy","terraSdkZip":"old.zip","other":42}\r\n'
                config.write_bytes(original)
                archive = root / 'new-sdk.zip'
                def fake_run(command, cwd=None, env=None):
                    selected = json.loads(config.read_text(encoding='utf-8'))
                    self.assertEqual(selected['backend'], 'terra')
                    self.assertEqual(Path(selected['terraSdkZip']), archive.resolve())
                    self.assertEqual(selected['other'], 42)
                    if fail:
                        raise subprocess.CalledProcessError(1, command)
                with patch.object(release, 'run', fake_run), patch.object(release.shutil, 'which', return_value='npm'):
                    if fail:
                        with self.assertRaises(subprocess.CalledProcessError):
                            release.build_flavor(root, archive, {})
                    else:
                        release.build_flavor(root, archive, {})
                self.assertEqual(config.read_bytes(), original)


if __name__ == '__main__':
    unittest.main()

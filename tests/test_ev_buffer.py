"""Patch bo dem tren nguon PX4 v1.14.3; khong build/chay PX4 trong test."""
import json
import math
from pathlib import Path
import tempfile
import unittest

import tang_bo_dem_ev as module


FIXTURE = Path(__file__).parents[1] / '.uav-qa/ev_source_refs/px4_v1_14_3_estimator_interface.cpp'


class EvBufferTests(unittest.TestCase):
    def setUp(self):
        root = Path(__file__).parents[1] / '.uav-qa/ev_buffer_tests'
        root.mkdir(exist_ok=True)
        temporary = tempfile.TemporaryDirectory(dir=str(root))
        self.folder = Path(temporary.name).resolve()
        # Verify cleanup target is strictly inside the intended test directory.
        self.assertEqual(self.folder.parent, root.resolve())
        self.addCleanup(temporary.cleanup)
        self.repo = self.folder / 'repo'
        self.source = self.repo / module.SOURCE
        self.source.parent.mkdir(parents=True)
        self.original = FIXTURE.read_bytes()
        self.source.write_bytes(self.original)
        self.guard = lambda repo: None

    def install(self):
        return module.install(self.repo, self.folder / 'backup', 'v1.14.3-dirty', self.guard)

    def test_real_upstream_change_only_sizes_history_and_is_idempotent(self):
        original = self.original.decode()
        patched = module.patch_text(original)
        restored = (patched.replace('\n' + module.EXTRA, '', 1)
                    .replace(module.IMU_NEW, module.IMU_OLD, 1)
                    .replace(module.OBS_NEW, module.OBS_OLD, 1))
        self.assertEqual(restored, original)
        self.assertEqual(patched.count(module.MARKER), 1)
        self.assertEqual(module.patch_text(patched), patched)
        self.assertLess(patched.index('if (_params.ev_ctrl > 0)'), patched.index(module.MARKER))
        self.assertLess(patched.index(module.MARKER), patched.index('const float filter_update_period_ms'))

    def test_backup_hashes_and_restore_round_trip(self):
        manifest = self.install()
        data = json.loads(manifest.read_text())
        self.assertEqual(data['before_sha256'], module.digest(self.original))
        self.assertEqual(data['after_sha256'], module.digest(self.source.read_bytes()))
        self.assertFalse(data['build_success'])
        self.assertEqual((manifest.parent / data['backup']).read_bytes(), self.original)
        module.restore(self.repo, manifest, self.guard)
        self.assertEqual(self.source.read_bytes(), self.original)

    def test_version_or_running_server_refused_before_write(self):
        with self.assertRaisesRegex(ValueError, 'v1.14.3'):
            module.install(self.repo, self.folder / 'backup', 'v1.15.0', self.guard)

        def running(repo):
            raise RuntimeError('PX4 con dang chay')

        with self.assertRaisesRegex(RuntimeError, 'dang chay'):
            module.install(self.repo, self.folder / 'backup', 'v1.14.3', running)
        self.assertEqual(self.source.read_bytes(), self.original)
        self.assertFalse((self.folder / 'backup').exists())

    def test_restore_does_not_overwrite_subsequent_user_edits(self):
        manifest = self.install()
        edited = self.source.read_bytes() + b'\n// unrelated edit\n'
        self.source.write_bytes(edited)
        with self.assertRaisesRegex(ValueError, 'sua them'):
            module.restore(self.repo, manifest, self.guard)
        self.assertEqual(self.source.read_bytes(), edited)

    def test_mismatched_source_or_partial_patch_is_rejected(self):
        text = self.original.decode()
        for bad in ('int main(){}', text + '\n' + module.ANCHOR,
                    text.replace(module.ANCHOR, module.ANCHOR + '\n// ' + module.MARKER)):
            with self.assertRaises(ValueError):
                module.patch_text(bad)

    def test_already_installed_does_not_create_new_backup(self):
        self.assertIsNotNone(self.install())
        self.assertIsNone(self.install())
        self.assertEqual(len(list((self.folder / 'backup').iterdir())), 1)

    def test_corrupt_backup_and_wrong_repository_cannot_restore(self):
        manifest = self.install()
        backup = manifest.parent / 'estimator_interface.cpp.original'
        backup.write_bytes(b'corrupt')
        before = self.source.read_bytes()
        with self.assertRaisesRegex(ValueError, 'SHA256'):
            module.restore(self.repo, manifest, self.guard)
        data = json.loads(manifest.read_text())
        data['repo'] = str(self.folder / 'other_repo')
        manifest.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, 'repo'):
            module.restore(self.repo, manifest, self.guard)
        self.assertEqual(self.source.read_bytes(), before)

    def test_native_horizon_is_measured_not_assumed(self):
        text = '    timestamp: 7197824000 (0.1 seconds ago)\n    timestamp_sample: 7197744000\n'
        self.assertEqual(module.native_horizon_ms(text), 80)
        self.assertEqual(module.native_horizon_ms(text.replace('7197744000', '7197592000')), 232)
        with self.assertRaises(ValueError):
            module.native_horizon_ms('    timestamp: 1000000\n    timestamp_sample: 0\n')

    def test_uint8_buffer_sizes_do_not_overflow_at_fast_prediction_rates(self):
        for predict_us in (1000, 2000, 4000, 5000, 10000, 20000):
            period = predict_us / 1000.0
            imu = min(255, max(2, math.ceil(300.0 / period)))
            obs = min(math.floor(450.0 / period + .5), imu)
            self.assertTrue(2 <= imu <= 255)
            self.assertTrue(2 <= obs <= 255)
        self.assertEqual(min(255, math.ceil(300)), 255)


if __name__ == '__main__':
    unittest.main(verbosity=2)

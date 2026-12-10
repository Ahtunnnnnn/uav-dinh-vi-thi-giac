import ast
from pathlib import Path
import tempfile
import unittest

import chuan_bi_khong_gps as prep
import sua_xac_minh_gps_rong as fix


ORIGINAL = Path(r'D:\doantotnghiep\.uav-qa\ev_source_refs\chuan_bi_no_gps_guest_before_fix.py')


def native_with(raw, selected):
    native = prep.Native.__new__(prep.Native)

    def command(module, name, *args, **kwargs):
        value = {'sensor_gps': raw, 'vehicle_gps_position': selected}[name]
        if isinstance(value, Exception):
            raise value
        return value

    native.command = command
    return native


class GPSEmptyVerificationTests(unittest.TestCase):
    def test_exact_reported_case_is_supported_without_claiming_alias_never_published(self):
        result, raw = prep.check_gps_absence(native_with('never published\n', '\nTOPIC: vehicle_gps_position\n'))
        self.assertEqual(result['sensor_gps'], 'never published')
        self.assertEqual(result['vehicle_gps_position'], 'advertised_without_sample')
        self.assertEqual(raw['vehicle_gps_position'], '\nTOPIC: vehicle_gps_position\n')

    def test_both_never_published_is_supported(self):
        result, _ = prep.check_gps_absence(native_with('never published\n', 'never published\n'))
        self.assertEqual(set(result.values()), {'never published'})

    def test_raw_sensor_data_blocks_even_if_selected_alias_is_empty(self):
        native = native_with('TOPIC: sensor_gps\n  timestamp: 1000 (0.01 seconds ago)\n',
                             'TOPIC: vehicle_gps_position\n')
        with self.assertRaisesRegex(ValueError, 'da nhan GPS'):
            prep.check_gps_absence(native)

    def test_selected_gps_data_blocks_even_if_old(self):
        native = native_with('never published\n',
                             'TOPIC: vehicle_gps_position\n  timestamp: 1000 (1000 seconds ago)\n')
        with self.assertRaisesRegex(ValueError, 'da nhan GPS'):
            prep.check_gps_absence(native)

    def test_missing_malformed_or_error_output_cannot_pass(self):
        for output in ('', 'TOPIC: vehicle_gps_position\nERROR: failed\n',
                       'Topic vehicle_gps_position did not match any known topics',
                       'TOPIC: vehicle_gps_position\n  timestamp: 0\n'):
            with self.subTest(output=output), self.assertRaises(ValueError):
                prep.check_gps_absence(native_with('never published\n', output))

    def test_command_failure_or_timeout_cannot_pass(self):
        for error in (ValueError('nonzero return code'), TimeoutError('listener timeout')):
            with self.subTest(error=error), self.assertRaises(type(error)):
                prep.check_gps_absence(native_with('never published\n', error))

    def test_generic_topic_does_not_accept_empty_flags_as_valid_data(self):
        native = prep.Native.__new__(prep.Native)
        native.command = lambda *args, **kwargs: 'TOPIC: estimator_status_flags\n'
        with self.assertRaises(ValueError):
            native.topic('estimator_status_flags')

    def test_patch_preserves_all_model_parameter_and_flight_guards(self):
        before = ORIGINAL.read_text(encoding='utf-8')
        after = fix.patched_text(before)
        self.assertEqual(after, fix.patched_text(after))
        self.assertEqual(after, Path(prep.__file__).read_text(encoding='utf-8'))
        before_tree, after_tree = ast.parse(before), ast.parse(after)
        for name in ('make_models', 'prepare', 'verify_files', 'running_server', 'require_ground',
                     'Ground', 'rollback', 'apply_profile', 'restore', 'main'):
            def node(tree):
                return next(x for x in tree.body if getattr(x, 'name', None) == name)
            self.assertEqual(ast.dump(node(before_tree)), ast.dump(node(after_tree)), name)

    def test_patcher_backs_up_guest_exact_file_and_refuses_unknown_version(self):
        before = ORIGINAL.read_bytes()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'chuan_bi_khong_gps.py'
            path.write_bytes(before)
            backup = fix.install(path)
            self.assertEqual(backup.read_bytes(), before)
            self.assertIsNone(fix.install(path))
            path.write_text('unknown custom script')
            with self.assertRaises(ValueError):
                fix.install(path)
            self.assertEqual(path.read_text(), 'unknown custom script')


if __name__ == '__main__':
    unittest.main(verbosity=2)

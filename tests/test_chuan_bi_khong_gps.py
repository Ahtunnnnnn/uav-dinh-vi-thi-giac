import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET

import chuan_bi_khong_gps as prep


ASSETS = (Path(r'D:\Filetailieu\Minh_chung_ngat_GPS_30s_20261208\Cau_hinh_Gazebo') /
          'Tools/simulation/gazebo-classic/sitl_gazebo-classic/models')


class FakeGround:
    def __init__(self):
        self.armed = False

    def check(self):
        prep.require_ground(SimpleNamespace(connected=True, armed=self.armed),
                            SimpleNamespace(landed_state=1), 0.1, True)

    def wait_update(self):
        self.check()


class FakeNative:
    def __init__(self, values, fail=None, ground=None):
        self.values, self.fail, self.ground = dict(values), fail, ground
        self.writes, self.saves = [], 0

    def read(self, name):
        return self.values[name]

    def write(self, name, value):
        if self.ground:
            self.ground.check()
        self.values[name] = value
        self.writes.append((name, value))
        if name == self.fail:
            self.fail = None
            raise TimeoutError('PX4 applied the value but its reply timed out')

    def save(self):
        self.saves += 1
        return 'saved'


def baseline():
    return dict(prep.TARGETS, EKF2_GPS_CTRL=7, COM_ARM_WO_GPS=0,
                COM_RC_IN_MODE=4, SDLOG_PROFILE=259)


class GroundProfileTests(unittest.TestCase):
    def test_actual_model_removes_only_gps_and_preserves_structure(self):
        before_base = (ASSETS / 'iris/iris.sdf').read_bytes()
        before_flow = (ASSETS / 'iris_opt_flow/iris_opt_flow.sdf').read_bytes()
        new_base, new_flow, removed = prep.make_models(before_base, before_flow)
        self.assertEqual(removed, dict(include_uri='model://gps', include_name='gps0',
                                       joint_name='gps0_joint'))
        original, clone = ET.fromstring(before_base), ET.fromstring(new_base)
        original_model = original.find('model')
        for item in list(original_model):
            if (item.tag == 'include' and item.findtext('uri') == 'model://gps') or (
                    item.tag == 'joint' and item.get('name') == 'gps0_joint'):
                original_model.remove(item)
        original_model.set('name', prep.MODEL)
        self.assertEqual(ET.tostring(original), ET.tostring(clone))
        flow = ET.fromstring(new_flow)
        root = flow.find('model')
        self.assertEqual(root.get('name'), 'iris_opt_flow')
        includes = root.findall('include')
        self.assertEqual([x.findtext('uri') for x in includes],
                         ['model://' + prep.MODEL, 'model://px4flow', 'model://lidar'])
        self.assertEqual(includes[0].findtext('name'), 'iris')
        for joint in root.findall('joint'):
            self.assertEqual(joint.findtext('parent'), 'iris::base_link')
        # The original sensor/physics source bytes were never rewritten.
        self.assertEqual((ASSETS / 'iris/iris.sdf').read_bytes(), before_base)

    def test_rejects_missing_or_ambiguous_gps_attachment(self):
        iris = (ASSETS / 'iris/iris.sdf').read_bytes()
        flow = (ASSETS / 'iris_opt_flow/iris_opt_flow.sdf').read_bytes()
        for bad in (iris.replace(b'model://gps', b'model://other'),
                    iris.replace(b'gps0::link', b'other::link')):
            with self.subTest(bad=bad[-20:]), self.assertRaises(ValueError):
                prep.make_models(bad, flow)

    def test_prepare_is_repeatable_and_refuses_modified_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            repo, folder = root / 'repo', root / 'uav_kiem_chung'
            models = repo / 'Tools/simulation/gazebo-classic/sitl_gazebo-classic/models'
            for relative in ('iris/iris.sdf', 'iris_opt_flow/iris_opt_flow.sdf'):
                path = models / relative
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes((ASSETS / relative).read_bytes())
            folder.mkdir()
            (folder / 'mo_phong_dong_ho_chung.sh').write_text(
                'exec roslaunch mo_phong_dong_ho_chung.launch vehicle:=iris_opt_flow "$@"')
            manifest, profile = prep.prepare(repo, folder)
            self.assertEqual(prep.verify_files(profile), manifest)
            self.assertEqual(prep.prepare(repo, folder)[0], manifest)
            Path(manifest['sdf']).write_text('unexpected user edit')
            with self.assertRaises(ValueError):
                prep.prepare(repo, folder)
            with self.assertRaises(ValueError):
                prep.verify_files(profile)

    def test_refuses_ground_guard_failures(self):
        for armed, landed, age, sim in [(True, 1, 0, True), (False, 2, 0, True),
                                        (False, 1, 7, True), (False, 1, 0, False)]:
            with self.subTest(armed=armed, landed=landed, age=age, sim=sim):
                with self.assertRaises(ValueError):
                    prep.require_ground(SimpleNamespace(connected=True, armed=armed),
                                        SimpleNamespace(landed_state=landed), age, sim)

    def test_apply_preserves_log_bits_saves_and_restore_returns_baseline(self):
        before = baseline()
        ground, native = FakeGround(), FakeNative(before)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            backup = prep.apply_profile(native, ground, folder, folder, dict(pid=10, start_ticks='100'))
            self.assertEqual(native.values['EKF2_GPS_CTRL'], 0)
            self.assertEqual(native.values['SDLOG_PROFILE'], 387)
            self.assertEqual(native.saves, 1)
            journal = json.loads(backup.read_text())
            self.assertEqual(journal['status'], 'applied')
            self.assertEqual(journal['before'], before)
            prep.restore(native, ground, backup)
            self.assertEqual(native.values, before)

    def test_timeout_after_write_rolls_back_pending_gps_value(self):
        before = baseline()
        ground = FakeGround()
        native = FakeNative(before, fail='EKF2_GPS_CTRL')
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            with self.assertRaises(ValueError):
                prep.apply_profile(native, ground, folder, folder, dict(pid=10, start_ticks='100'))
            self.assertEqual(native.values, before)
            journal = json.loads(next(folder.glob('sao_luu*.json')).read_text())
            self.assertIn('EKF2_GPS_CTRL', journal['attempted'])
            self.assertEqual(journal['status'], 'rolled_back')

    def test_armed_guard_prevents_any_parameter_write(self):
        ground, native = FakeGround(), FakeNative(baseline())
        ground.armed = True
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                prep.apply_profile(native, ground, Path(tmp), Path(tmp), {})
        self.assertEqual(native.writes, [])

    def test_restore_does_not_clobber_a_concurrent_parameter_change(self):
        before = baseline()
        ground, native = FakeGround(), FakeNative(before)
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            backup = prep.apply_profile(native, ground, folder, folder, {})
            native.values['EKF2_GPS_CTRL'] = 5
            with self.assertRaises(ValueError):
                prep.restore(native, ground, backup)
            self.assertEqual(native.values['EKF2_GPS_CTRL'], 5)
            journal = json.loads(backup.read_text())
            self.assertEqual(journal['status'], 'rollback_incomplete')
            self.assertIn('EKF2_GPS_CTRL', journal['rollback_errors'])

    def test_repeat_apply_keeps_first_backup(self):
        ground, native = FakeGround(), FakeNative(baseline())
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            first = prep.apply_profile(native, ground, folder, folder, {})
            saved = first.read_bytes()
            writes = list(native.writes)
            second = prep.apply_profile(native, ground, folder, folder, {})
            self.assertEqual(first, second)
            self.assertEqual(first.read_bytes(), saved)
            self.assertEqual(native.writes, writes)
            self.assertEqual(len(list(folder.glob('sao_luu*.json'))), 1)

    def test_native_requires_explicit_not_published_and_reads_fresh_flags(self):
        values = prep.parse_native('''\n estimator_status_flags\n   timestamp: 2000000 (0.2 seconds ago)
   timestamp_sample: 1764000 (236000 us before timestamp)
   cs_gps: False\n   cs_ev_vel: True\n''')
        self.assertFalse(values['cs_gps'])
        self.assertTrue(values['cs_ev_vel'])
        self.assertEqual(values['timestamp_age_s'], 0.2)
        prep.require_fresh_native(values, 'flags', 1.5)
        with self.assertRaises(ValueError):
            prep.require_fresh_native(dict(values, timestamp_age_s=10), 'flags', 1.5)

    def test_native_integer_restore_uses_integer_cli_syntax(self):
        native = prep.Native.__new__(prep.Native)
        calls = []
        native.command = lambda *args: calls.append(args)
        native.read = lambda name: 7.0
        native.write('EKF2_GPS_CTRL', 7.0)
        self.assertEqual(calls, [('param', 'set', 'EKF2_GPS_CTRL', '7', 'fail')])
        with self.assertRaises(ValueError):
            native.write('EKF2_GPS_CTRL', 7.5)


if __name__ == '__main__':
    unittest.main(verbosity=2)

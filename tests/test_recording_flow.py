from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import chay_va_ghi_thu as wrapper


class RecordingFlowTests(unittest.TestCase):
    def test_recorder_stays_open_until_trial_finishes(self):
        with TemporaryDirectory() as temporary:
            folder = Path(temporary)
            for name in ('thu_chuyen_dong_nho.py','phan_tich_bag.py'):
                (folder/name).write_text('# fixture',encoding='utf-8')
            events = []
            recorder = SimpleNamespace(pid=101,returncode=None,alive=True)
            trial = SimpleNamespace(pid=202,returncode=None,polls=0)
            recorder.poll = lambda:None if recorder.alive else 0

            def trial_poll():
                trial.polls += 1
                if trial.polls>=3:
                    if trial.returncode is None:
                        events.append('trial_finished')
                    trial.returncode = 0
                    return 0
                self.assertTrue(recorder.alive)
                return None
            trial.poll = trial_poll

            def popen(command,**kwargs):
                self.assertTrue(kwargs['start_new_session'])
                if command[0]=='rosbag':
                    events.append('record_started')
                    recorder.path = Path(command[command.index('-O')+1])
                    recorder.active = Path(str(recorder.path)+'.active')
                    recorder.active.write_bytes(b'fixture')
                    return recorder
                events.append('trial_started')
                self.assertTrue(recorder.active.exists())
                return trial

            def killpg(pid,signal):
                self.assertEqual(pid,recorder.pid)  # Khong ngat chuong trinh dieu khien da ket thuc.
                self.assertEqual(events[-1],'trial_finished')
                recorder.alive = False
                recorder.active.rename(recorder.path)
                events.append('record_closed')

            def run(command,**kwargs):
                if command[0]=='rosnode':
                    return SimpleNamespace(returncode=0,stdout='/gazebo\n/mavros\n/camera_velocity_check\n')
                self.assertEqual(events[-1],'record_closed')
                self.assertTrue(recorder.path.exists())
                events.append('analysed')
                return SimpleNamespace(returncode=0)

            with patch.object(wrapper,'__file__',str(folder/'chay_va_ghi_thu.py')), \
                 patch.object(wrapper,'os',SimpleNamespace(name='posix',killpg=killpg)), \
                 patch.object(wrapper.subprocess,'Popen',side_effect=popen), \
                 patch.object(wrapper.subprocess,'run',side_effect=run), \
                 patch.object(wrapper.time,'sleep',return_value=None):
                result = wrapper.main()
            self.assertEqual(result,0)
            self.assertEqual(events,['record_started','trial_started','trial_finished','record_closed','analysed'])


if __name__=='__main__':
    unittest.main(verbosity=2)

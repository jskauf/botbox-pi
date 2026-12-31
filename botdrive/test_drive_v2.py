"""Pure unit tests. No motor thread, hardware, HTTP or socket connections."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock, call, patch, mock_open

ROOT = Path(__file__).resolve().parent


def load(path, modules):
    spec = importlib.util.spec_from_file_location(Path(path).stem, ROOT / path)
    module = importlib.util.module_from_spec(spec)
    with patch.dict('sys.modules', modules), patch('builtins.open', mock_open(read_data=b'{}')):
        spec.loader.exec_module(module)
    return module


class DriveTests(unittest.TestCase):
    def setUp(self):
        self.d = load('botdrive.py', {'can': SimpleNamespace(CanError=OSError)})
        self.t = 10.
        self.d.time = SimpleNamespace(monotonic=lambda:self.t, monotonic_ns=lambda:int(self.t*1e9),
                                      time_ns=lambda:int(self.t*1e9))
        c = self.c = self.d.Controller()
        c.online = True
        c.stop_pending = False
        c.battery.observe(26.8, self.t-.5, parked=True)
        c.arm(dashboard=True)
        c.armed = True
        c.rpm_at = self.t
        c.set_level(1)
        self.source = 'web:session001'
        self.base = dict(follow='nonce1', arm_session=c.web_arm_session)
        self.sink = Mock()

    def packet(self, seq, v=0, w=0, source=None, **fields):
        data = dict(self.base, seq=seq, v=v, w=w, deadline_ms=self.t*1000+250)
        data.update(fields)
        return self.c.follow_command(source or self.source, data)

    def acquire(self):
        self.assertTrue(self.packet(0, start_follow=True))
        self.assertTrue(self.c.snapshot()['follow_active'])
        self.assertEqual(self.c.snapshot()['driver'], self.source)

    def test_start_gates(self):
        self.assertTrue(self.c.snapshot()['follow_capable'])
        self.assertFalse(self.packet(1, .52))
        for change in [dict(v=.1), dict(follow=''), dict(arm_session='old'),
                       dict(deadline_ms=float('nan')), dict(deadline_ms=self.t*1000+501)]:
            self.assertFalse(self.packet(0, start_follow=True, **change))
        self.c.set_level(0)
        self.assertFalse(self.packet(0, start_follow=True))
        self.c.set_level(1)
        self.c.actual = [.1, 0]
        self.assertFalse(self.packet(0, start_follow=True))
        self.c.actual = [0, 0]
        self.t += .4
        self.assertFalse(self.packet(0, start_follow=True))

    def test_safety_interlocks(self):
        for field, unsafe in [('armed', False), ('online', False), ('estop', True), ('fault', 8),
                              ('scan_deadline', 80.), ('want_armed', False), ('stop_pending', True)]:
            with patch.object(self.c, field, unsafe):
                self.assertFalse(self.packet(0, start_follow=True), field)
        self.acquire()
        self.assertFalse(self.packet(1, .1, arm_session='old'))
        self.assertFalse(self.packet(1, .1, source='web:other'))
        self.assertFalse(self.packet(1, .1, follow='other'))
        self.assertTrue(self.packet(1, .145, -.625))
        self.assertTrue(self.packet(2, .52, 0))
        for seq, pair in enumerate([(.52,.1), (-.1,0), (.6,0), (0,.626), (float('nan'),0),
                                    (0,float('inf')), (True,0)], 3):
            self.assertFalse(self.packet(seq, *pair))
            self.assertEqual((self.c.v,self.c.w), (0,0))

    def test_no_reordering_or_resurrection(self):
        self.acquire()
        self.assertTrue(self.packet(1,.25))
        self.assertTrue(self.packet(4))
        self.assertFalse(self.packet(3,.25))
        self.assertFalse(self.packet(4,.25))
        self.assertFalse(self.packet(6,.25,deadline_ms=self.t*1000))
        self.assertFalse(self.packet(5,.25))
        self.assertTrue(self.packet(7,.25))
        self.assertTrue(self.packet(0, end_follow=True, deadline_ms=0))
        self.assertEqual(self.c.v, 0)
        self.assertFalse(self.packet(8,.25))
        self.assertFalse(self.packet(0, start_follow=True))
        self.assertTrue(self.packet(0, follow='next', start_follow=True))
        self.assertTrue(self.packet(0, end_follow=True))
        self.assertTrue(self.packet(1,.12,follow='next'))

    def test_end_precedes_delayed_start(self):
        self.assertTrue(self.packet(0, end_follow=True))
        self.assertFalse(self.packet(0, start_follow=True))

    def test_deadline_checked_at_output(self):
        self.acquire()
        self.assertTrue(self.packet(1, .3))
        self.c.cur = [12.,12.]
        self.t += .251
        self.c._send_output(self.sink, [12.,12.], self.c.cmd_t, self.t)
        self.sink.set_rpm.assert_called_once_with(0,0)
        self.assertTrue(self.packet(2, .3))
        self.t += .501
        self.assertFalse(self.packet(3, .3))
        self.assertFalse(self.packet(0,start_follow=True))
        self.assertFalse(self.c.snapshot()['follow_active'])

    def test_speed_change_inserts_zero_before_new_command(self):
        self.acquire()
        self.assertTrue(self.packet(1,.52))
        self.c.set_level(2)
        self.assertEqual(self.c.v, 0)
        self.assertFalse(self.packet(2,.3))
        self.assertTrue(self.c.command(self.source, .5, 0))
        last = self.c._send_output(self.sink, [6.,6.], self.c.cmd_t, 0)
        self.c._send_output(self.sink, [6.,6.], self.c.cmd_t, last)
        self.assertEqual(self.sink.set_rpm.call_args_list,[call(0,0),call(6,-6)])
        self.c.set_level(1)
        self.assertFalse(self.packet(3,.1))

    def test_manual_owner_lease_and_release(self):
        self.acquire()
        self.assertTrue(self.packet(1,.15))
        self.assertFalse(self.c.command('remote',0,0))
        self.assertTrue(self.c.command(self.source, 0, .4))
        self.assertFalse(self.packet(2,.15))
        self.assertEqual(self.c.snapshot()['driver'], self.source)
        self.t += 1.01
        self.assertIsNone(self.c.snapshot()['driver'])
        self.assertTrue(self.c.command('remote',.1,0))
        self.assertFalse(self.c.command(self.source,0,0))
        self.assertEqual(self.c.v,.1)

    def test_stop_rearm_invalidates_lease(self):
        self.acquire()
        self.c.stop()
        self.assertFalse(self.packet(1,.25))
        self.c.stop_pending = False
        self.t += .01
        self.c.arm(dashboard=True)
        self.assertFalse(self.packet(0,start_follow=True))
        self.assertFalse(self.packet(2,.25))

    def test_armed_voltage_and_fault_reads_alternate_and_wheels_stay_paired(self):
        self.sink.status.return_value = (0x27, 0x27)
        self.sink.read.side_effect = lambda idx, sub: (2450 if idx==0x2035 else 0).to_bytes(4, 'little')
        reads = []
        for index in range(80):
            self.t = 10 + index * .025
            self.sink.read.reset_mock()
            self.c._poll_feedback(self.sink,self.t,self.t-.025)
            batch = self.sink.read.call_args_list
            self.assertEqual(batch[-2:], [call(0x606C,1),call(0x606C,2)])
            self.assertLessEqual(len(batch),3)
            if len(batch)==3:
                reads.append((index,batch[0].args[0]))
        self.assertEqual(reads, [(i,0x2035 if i%20 else 0x603F) for i in range(0,80,10)])
        self.assertEqual(self.c.rpm_sample_id,80)
        snap = self.c.snapshot()
        self.assertEqual(snap['volts'], 24.5)
        self.assertEqual(snap['volts_sample_id'], 5)  # one parked and four armed
        self.assertEqual(snap['volts_mono_ms'], 11750)

    def test_parked_voltage_sample_is_timed_at_read_and_survives_failed_polls(self):
        self.c = self.d.Controller()
        self.sink.status.return_value = (0x21, 0x21)

        def voltage():
            snap = self.c.snapshot()
            return snap['volts'], snap['volts_sample_id'], snap['volts_mono_ms']

        def read(index, sub):
            self.t += .001
            return (2450 if index == 0x2035 else 0).to_bytes(4, 'little')

        self.assertEqual(voltage(), (None, 0, None))
        self.sink.read.side_effect = read
        self.c._poll_feedback(self.sink, self.t, self.t-.025)
        v, n, stamp = first = voltage()
        self.assertEqual((v, n), (24.5, 1))
        self.assertAlmostEqual(stamp, 10002, places=5)
        self.t += .1
        self.c._poll_feedback(self.sink, self.t, self.t-.025)
        self.assertEqual(voltage(), first)
        for failure in ([bytes(4), TimeoutError()],  # voltage read
                        [bytes(4), bytes(4), bytes(4), TimeoutError()]):  # second wheel
            self.t += .5
            self.sink.read.side_effect = failure
            with self.assertRaises(TimeoutError):
                self.c._poll_feedback(self.sink, self.t, self.t-.025)
            self.assertEqual(voltage(), first)

    def test_voltage_cannot_delay_fault_on_a_missed_slot(self):
        self.sink.status.return_value = (0x27, 0x27)
        self.sink.read.return_value = bytes(4)
        self.c._poll_feedback(self.sink,self.t,self.t-.025)
        self.sink.read.reset_mock()
        self.sink.read.side_effect = lambda idx, sub: (9 if idx==0x603F else 0).to_bytes(4,'little')
        self.t += .50
        self.c._poll_feedback(self.sink,self.t,self.t-.025)
        self.assertEqual(self.sink.read.call_args_list[0],call(0x603F,0))
        self.assertNotIn(call(0x2035,0),self.sink.read.call_args_list)
        self.assertEqual(self.c.fault,9)
        self.assertFalse(self.c.want_armed)

    def test_stop_on_voltage_read_does_not_commit_partial_pair(self):
        self.sink.status.return_value = (0x27, 0x27)
        self.sink.read.return_value = bytes(4)
        self.c._poll_feedback(self.sink,self.t,self.t-.025)
        self.t += .25
        def stop(idx,sub):
            self.assertEqual(idx,0x2035)
            self.c.stop()
            return bytes(4)
        self.sink.read.side_effect = stop
        self.c._poll_feedback(self.sink,self.t,self.t-.025)
        self.assertEqual(self.c.rpm_sample_id,1)
        self.assertEqual(self.c.snapshot()['volts_sample_id'], 1)
        self.assertFalse(self.c.want_armed)

    def test_fast_feedback_updates_only_complete_samples(self):
        self.sink.status.return_value = (0x27, 0x27)
        self.sink.read.side_effect = lambda i, sub: (2680 if i==0x2035 else 0).to_bytes(4, 'little')
        for n in range(40):
            self.t = 10 + n*.025
            self.c._poll_feedback(self.sink, self.t, self.t-.025)
        self.assertEqual(self.c.rpm_sample_id, 40)
        self.assertEqual(self.sink.status.call_count, 40)
        self.assertEqual(self.sink.read.call_args_list.count(call(0x603F,0)), 2)
        self.assertEqual(self.sink.read.call_args_list.count(call(0x606C,1)), 40)
        self.assertEqual(self.sink.read.call_args_list.count(call(0x606C,2)), 40)
        self.t += .025
        self.sink.read.side_effect = [bytes(4), bytes(4), TimeoutError()]
        with self.assertRaises(TimeoutError):
            self.c._poll_feedback(self.sink, self.t, self.t-.051)
        self.assertEqual(self.c.rpm_sample_id, 40)

    def test_odometry_preserves_driver_precision(self):
        self.sink.status.return_value = (0x27, 0x27)
        pair = [4*self.d.CFG['left_sign'], -16*self.d.CFG['right_sign']]
        self.sink.read.side_effect = [bytes(4)] + [
            v.to_bytes(4, 'little', signed=True) for v in pair]
        self.c._poll_feedback(self.sink, self.t, self.t-.025)
        snap = self.c.snapshot()
        self.assertEqual(snap['rpm'], [0, -2])
        self.assertEqual(snap['odom_rpm'], [.4, -1.6])
        self.assertEqual(snap['rpm_sample_id'], 1)

    def test_estop_revokes_and_disable_requires_parked_feedback(self):
        self.acquire()
        self.sink.status.return_value = (0x8027, 0x27)
        self.sink.read.return_value = bytes(4)
        self.c._poll_feedback(self.sink, self.t, self.t-.05)
        self.assertTrue(self.c.estop)
        self.assertFalse(self.c.want_armed)
        self.assertFalse(self.c.snapshot()['follow_active'])
        self.assertFalse(self.c.stopped.is_set())
        self.c.armed = False
        self.sink.status.return_value = (0x1421,0x1421)
        self.c._poll_feedback(self.sink, self.t, self.t-.05)
        self.assertTrue(self.c.stopped.is_set())

    def test_slow_feedback_aborts_before_stacking_timeouts(self):
        def delayed_status():
            self.t += .19
            return 0x27, 0x27
        self.sink.status.side_effect = delayed_status
        with self.assertRaises(TimeoutError):
            self.c._poll_feedback(self.sink, self.t, self.t-.05)
        self.sink.read.assert_not_called()
        self.assertEqual(self.c.rpm_sample_id, 0)


if __name__ == '__main__':
    unittest.main()

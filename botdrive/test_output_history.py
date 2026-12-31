"""No devices. Exercise the installed tick path with fake CAN and concurrent input."""
import unittest
from unittest.mock import Mock
import threading
from test_drive_v2 import load
from types import SimpleNamespace

class TickTests(unittest.TestCase):
    def setUp(self):
        d = self.d = load('botdrive.py', {'can':SimpleNamespace(CanError=OSError)})
        c = self.c = d.Controller()
        c.online = True
        c.stop_pending = False
        c.battery.observe(26.8, d.time.monotonic(), parked=True)
        c.arm(dashboard=True)
        c.armed = True
        c.cur = [12, 12]
        self.sink = Mock()
        self.issue()

    def issue(self, v=.58, w=-.008443938547735619):
        self.assertTrue(self.c.command('web:ab', v, w))

    def tick(self):
        return self.c._send_output(self.sink,None,None,0,elapsed_ns=25000000)

    def test_equal_refresh_during_ramp(self):
        entered = threading.Event()
        accepted = threading.Event()
        def replace():
            if entered.wait(1):
                self.issue()
                accepted.set()
        th = threading.Thread(target=replace)
        old = self.c._ramp_locked
        def ramp(elapsed):
            entered.set()
            self.assertFalse(accepted.wait(.015))
            return old(elapsed)
        self.c._ramp_locked = ramp
        th.start()
        self.tick()
        th.join(1)
        self.assertTrue(accepted.is_set())
        self.c._ramp_locked = old
        self.tick()
        self.assertEqual(self.c.output_cmd_seq,2)
        self.assertEqual([call.args for call in self.sink.set_rpm.call_args_list],[(11,-12)]*2)

    def test_latest_turn_speed_and_zero_win(self):
        self.issue(.2,0)
        self.tick()
        self.sink.set_rpm.assert_called_with(4,-4)
        self.issue(0,0)
        self.tick()
        self.sink.set_rpm.assert_called_with(0,0)
        self.assertEqual(self.c.ramp_carry,[0.,0.])

    def test_stop_during_io_never_waits_on_can(self):
        def stopping(*args):
            th=threading.Thread(target=self.c.stop)
            th.start()
            th.join(.5)
            self.assertFalse(th.is_alive())
        self.sink.set_rpm.side_effect=stopping
        self.tick()
        self.sink.set_rpm.side_effect=None
        self.tick()
        self.sink.set_rpm.assert_called_with(0,0)
        self.assertFalse(self.c.want_armed)

    def test_limits_rechecked(self):
        for k,v in [('estop',True),('fault',3),('stop_pending',True),('online',False),
                    ('armed',False),('cmd_t',self.c.cmd_t-1),('scan_deadline',0)]:
            with self.subTest(k=k):
                prev=getattr(self.c,k)
                setattr(self.c,k,v)
                self.tick()
                self.sink.set_rpm.assert_called_with(0,0)
                setattr(self.c,k,prev)

    def test_history_is_bounded_and_local(self):
        d,c=self.d,self.c
        c.output_history=d.OutputHistory(3)
        for _ in range(5): self.tick()
        def request(cursor):
            return d.motor_reply(c,dict(path='/outputs',expires_ns=1,data=dict(after=cursor)),0)
        for v in (True,-1,None,1.2):self.assertEqual(request(v)[0],400)
        code,body=request(0)
        self.assertEqual(code,200)
        self.assertEqual((body['first'],body['last']),(3,5))
        self.assertEqual(request(4)[1]['rows'][0][0],5)
        self.assertEqual(request(5)[1]['rows'],[])
        self.assertNotIn('rows',c.snapshot())
        self.assertNotIn(c.web_arm_session,str(body))

    def test_every_write_including_disable_and_failure(self):
        dev=self.d.Zlac.__new__(self.d.Zlac)
        dev.output_history=self.c.output_history
        dev.write=Mock()
        dev.set_rpm(5,-6)
        dev.disable()
        dev.write.side_effect=TimeoutError()
        with self.assertRaises(TimeoutError):dev.set_rpm(1,-2)
        rows=dev.output_history.page(0)['rows']
        self.assertEqual([(r[2],r[4],r[5]) for r in rows],
                         [('write',5,-6),('write',0,0),('failed',1,-2)])

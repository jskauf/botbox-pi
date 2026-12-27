"""Motor timing regressions using only the fake CAN driver."""
import unittest
from bench_motor import Harness, MS, load

class Drive40(unittest.TestCase):
    def test_default_tick_ramp_and_expiry(self):
        h=Harness(hz=40,jitter=False,work=False)
        self.assertEqual(h.mod.TICK,load().TICK)
        def silence():
            if len(h.ticks)==3:
                h.auto_command=False
        h.on_tick=silence
        h.run(32)
        self.assertEqual(h.starts[1]-h.starts[0],25*MS)
        self.assertEqual(h.outputs[-1],(h.starts[2]+500*MS,0,0))
        self.assertTrue(any(x[1]>0 for x in h.outputs))
        self.assertLessEqual(max(b[1]-a[1] for a,b in zip(h.outputs,h.outputs[1:])),3)
        self.assertEqual(h.c.snapshot()['drive_ticks'],31)
    def test_40hz_skip_and_no_catchup(self):
        h=Harness(hz=40,jitter=False,work=False)
        def lag():
            if len(h.ticks)==4:h.clock+=80*MS
        h.on_tick=lag
        h.run(12)
        self.assertEqual(h.c.skipped_slots,3)
        self.assertEqual(h.starts[4]-h.starts[3],100*MS)
        self.assertEqual(h.starts[5]-h.starts[4],25*MS)
        self.assertLessEqual(max(b[1]-a[1] for a,b in zip(h.outputs,h.outputs[1:])),3)
    def test_40hz_brake_mid_sample(self):
        h=Harness(hz=40,jitter=False,work=False)
        def stop():
            if len(h.starts)==9:
                h.auto_command=False
                h.c.stop()
        h.on_read=stop
        h.run(15)
        self.assertTrue(h.c.stopped.is_set())
        self.assertTrue(all(l==r==0 for t,l,r in h.outputs if t>=h.starts[8]))

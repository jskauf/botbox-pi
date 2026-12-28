"""Exercise the actual scheduler with fake time, CAN and watchdog calls."""
import concurrent.futures
import contextlib
import io
import math
import random
import unittest

from bench_motor import Harness, MS, benchmark, load


class TimingTests(unittest.TestCase):
    def test_steady_bench(self):
        candidate, faster = benchmark().values()
        for case, hz in ((candidate, 20), (faster, 40)):
            self.assertAlmostEqual(case["loop"]["hz"], hz, places=2)
            # The 20 Hz reference loop misses its first read during enable.
            self.assertAlmostEqual(case["wheel"]["hz"], hz, delta=.01)
            self.assertAlmostEqual(case["health"]["hz"], 2, places=2)
        self.assertEqual(load().TICK, .025)

    def test_armed_wheel_pair_every_tick(self):
        h = Harness(hz=40, jitter=False, work=False).run(81)
        # The driver confirms disabled outputs on slot 0 and arms on slot 1.
        self.assertEqual(h.feedback, h.starts[:1]+h.starts[2:])
        self.assertEqual(h.full, h.starts[::20])
        self.assertEqual(h.c.skipped_slots, 0)

    def test_missed_motor_slot_temporarily_limits_feedback_only(self):
        h = Harness(hz=40, jitter=False, work=False)
        def slow_io():
            if len(h.ticks)==5:
                h.clock += 26 * MS
        h.on_tick = slow_io
        h.run(88)
        self.assertEqual(h.c.skipped_slots, 1)
        self.assertEqual(h.c.snapshot()['wheel_overruns'], 1)
        timing=h.c.snapshot()['last_feedback_overrun']
        self.assertEqual(timing['skipped'],1)
        self.assertEqual(timing['after_us'],26000)
        self.assertEqual(sum(timing[k] for k in ('before_us','status_us','health_us','left_us','right_us','after_us')),timing['elapsed_us'])
        self.assertEqual(h.c.snapshot()['wheel_target_hz'], 40)
        self.assertTrue(all(y-x == 25*MS for x,y in zip(h.starts[5:], h.starts[6:])))
        gaps = [y-x for x,y in zip(h.feedback,h.feedback[1:])]
        self.assertGreaterEqual(gaps.count(50*MS), 19)
        self.assertEqual(gaps[-15:], [25*MS]*15)
        self.assertEqual(h.full, [h.starts[0]+i*500*MS for i in range(5)])

    def test_disarmed_keeps_low_poll_rate(self):
        h = Harness(moving=False).run(201)
        self.assertEqual(h.c.snapshot()['wheel_target_hz'], 2)
        self.assertEqual(len(h.feedback), 21)
        self.assertEqual(len(h.full), 21)
        self.assertEqual(h.c.rpm_sample_id, 21)
        self.assertTrue(h.c.stopped.is_set())
        self.assertEqual(h.c.skipped_slots, 0)

    def test_overrun_skips_whole_slots_on_original_grid(self):
        for cost_ms, next_ms, missed in [(49, 50, 0), (50, 100, 1), (107, 150, 2)]:
            with self.subTest(cost=cost_ms):
                h = Harness(jitter=False, work=False)
                def overrun():
                    if len(h.ticks) == 4:
                        h.clock += cost_ms * MS
                h.on_tick = overrun
                h.run(7)
                self.assertEqual(h.starts[4]-h.starts[3], next_ms * MS)
                self.assertEqual(h.starts[5]-h.starts[4], 50 * MS)
                self.assertEqual(h.c.skipped_slots, missed)
                self.assertTrue(all(s > 0 for s in h.sleeps))
                self.assertLessEqual(max(b[1]-a[1] for a,b in zip(h.outputs,h.outputs[1:])), 6)

    def test_oversleep_then_short_recovery_has_no_acceleration_burst(self):
        h = Harness(jitter=False, work=False)
        def oversleep():
            if len(h.sleeps) == 3:
                h.clock += 140 * MS
        h.on_sleep = oversleep
        h.run(7)
        self.assertEqual([(t-h.starts[0])//MS for t in h.starts],
                         [0, 50, 100, 290, 300, 350, 400])
        self.assertEqual([l for t,l,r in h.outputs], [0, 0, 6, 12, 13, 19, 25])
        self.assertEqual(h.c.skipped_slots, 2)

    def test_no_early_tick_when_sleep_returns_early(self):
        h = Harness(jitter=False, work=False)
        def early():
            if len(h.sleeps) == 2:
                h.clock -= 12 * MS
        h.on_sleep = early
        h.run(5)
        self.assertEqual(h.sleeps, [.05, .05, .012, .05, .05])
        self.assertEqual(h.starts[2] - h.starts[1], 50 * MS)

    def test_randomized_acceleration_bounds_and_fractional_carry(self):
        d = load()
        rng = random.Random(32051)
        for sign in (-1, 1):
            for hz in (20,40):
                for rate in (120, 7):
                    budget = cur = carry = 0
                    for _ in range(1000):
                        dt = rng.uniform(0, 1.4 / hz)
                        step = min(dt, 1 / hz) * rate
                        budget += step
                        new, carry = d.ramp_rpm(cur, sign*100000, step, carry)
                        self.assertEqual(abs(new), math.floor(budget))
                        self.assertLessEqual(abs(new-cur), math.ceil(rate/hz))
                        self.assertLess(abs(carry), 1)
                        cur = new

    def test_ramp_reset_on_reduction_zero_reversal_and_target(self):
        ramp = load().ramp_rpm
        self.assertEqual(ramp(10, 2, 1, .9), (2, 0))
        self.assertEqual(ramp(-10, 0, 1, -.9), (0, 0))
        self.assertEqual(ramp(1, -2, 1.3, .9), (0, 0))
        self.assertEqual(ramp(10, 11, 1.3, .9), (11, 0))
        self.assertEqual(ramp(-9, 15, .25, -.9), (-9, .25))
        self.assertEqual(ramp(-2, 10, 3, .9), (1, 0))

    def test_stop_during_feedback_skips_second_read_and_never_publishes_partial_pair(self):
        h = Harness(jitter=False, work=False)
        cutoff = []
        def stop_during_pair():
            if len(h.starts) == 5:
                cutoff.append(h.clock)
                h.auto_command = False
                h.c.stop()
        h.on_read = stop_during_pair
        h.run(6)
        self.assertEqual(len(cutoff), 1)
        self.assertEqual(h.c.rpm_sample_id, 4)  # three good pairs and disabled confirmation
        self.assertTrue(h.c.stopped.is_set())
        self.assertIsNone(h.c.owner)
        self.assertTrue(all((l,r) == (0,0) for t,l,r in h.outputs if t >= cutoff[0]))

    def test_slow_enable_earns_no_acceleration_credit(self):
        h = Harness(jitter=False, work=False)
        def delay():
            h.clock += 342 * MS
        h.on_enable = delay
        h.run(5)
        self.assertEqual([l for t,l,r in h.outputs], [0,0,6,12])
        self.assertEqual(h.c.skipped_slots, 6)
        self.assertEqual(h.starts[2]-h.starts[1], 350 * MS)

    def test_stale_command_zeroes_at_timeout(self):
        h = Harness(jitter=False, work=False)
        def silence():
            if len(h.ticks) == 2:
                h.auto_command = False
        h.on_tick = silence
        h.run(14)
        self.assertEqual(h.outputs[-1], (h.starts[1]+500*MS, 0, 0))
        self.assertGreater(h.outputs[-2][1], 0)
        self.assertEqual(h.c.ramp_carry, [0,0])

    def test_feedback_failure_attempts_zero_and_disable_without_watchdog(self):
        h = Harness(jitter=False, work=False)
        def inject_fault():
            if len(h.starts) == 5:
                h.auto_command = False
                raise TimeoutError("synthetic")
        h.on_read = inject_fault
        with contextlib.redirect_stdout(io.StringIO()):
            h.run(6)
        self.assertEqual(len(h.shutdowns), 1)
        self.assertNotIn(h.starts[4], h.ticks)
        self.assertEqual(len(h.starts), 7)
        self.assertFalse(h.c.want_armed)
        self.assertFalse(h.enabled)
        self.assertTrue(h.c.stopped.is_set())
        self.assertEqual(h.outputs[-1][1:], (0,0))

    def test_long_loop_gap_forces_stop(self):
        h = Harness(jitter=False, work=False)
        def oversleep():
            if len(h.sleeps) == 3:
                h.auto_command = False
                h.clock += 500 * MS
        h.on_sleep = oversleep
        with contextlib.redirect_stdout(io.StringIO()):
            h.run(6)
        self.assertFalse(h.enabled)
        self.assertFalse(h.c.want_armed)
        self.assertIsNone(h.c.owner)
        self.assertEqual(h.outputs[-1][1:], (0,0))

    def test_snapshot_order_and_sample_age_are_independent(self):
        h = Harness()
        first = h.c.snapshot()
        self.assertIsNone(first["rpm_mono_ms"])
        h.run(35)
        with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
            reads = list(pool.map(lambda _: h.c.snapshot(), range(200)))
        self.assertEqual(sorted(s["drive_seq"] for s in reads), list(range(2,202)))
        self.assertEqual({s["drive_generation"] for s in reads}, {first["drive_generation"]})
        self.assertNotEqual(load().DRIVE_GENERATION, first["drive_generation"])
        self.assertEqual({s["rpm_sample_id"] for s in reads}, {len(h.feedback)})
        self.assertAlmostEqual(reads[-1]["rpm_mono_ms"], h.feedback[-1]/MS)
        self.assertEqual(reads[-1]["rpm_stamp_ms"], 1_700_000_000_000+h.feedback[-1]//MS)


if __name__ == "__main__":
    unittest.main()

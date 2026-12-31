"""End-to-end motor loop checks with virtual time and simulated CAN."""
import unittest

from bench_motor import Harness, MS


class GuardTests(unittest.TestCase):
    def test_autonomous_cutoff_zeroes_and_disables_without_dashboard(self):
        for voltage, cutoff_ms in ((22.4, 250), (23.6, 1250), (0, 250)):
            with self.subTest(voltage=voltage):
                h = Harness(hz=40, jitter=False, work=False)
                start = h.clock

                def discharge():
                    h.volts = voltage
                    if h.clock - start >= (cutoff_ms - 25)*MS:
                        h.auto_command = False

                h.on_tick = discharge
                h.run(90)
                self.assertFalse(h.enabled)
                self.assertFalse(h.c.want_armed)
                self.assertIsNone(h.c.web_arm_session)
                self.assertTrue(h.c.stopped.is_set())
                self.assertTrue(any(left for _, left, _ in h.outputs))
                self.assertEqual(h.outputs[-1], (start + cutoff_ms*MS, 0, 0))
                self.assertEqual(h.c.snapshot()["battery"]["state"], "critical")
                self.assertFalse(h.c.arm())

    def test_reserve_brakes_gamepad_and_cannot_rearm(self):
        h = Harness(hz=40, jitter=False, work=False)
        def discharge():
            h.volts = 25.3
            if len(h.ticks) == 90:
                h.auto_command = False
        h.on_tick = discharge
        h.run(95)
        self.assertEqual(h.c.snapshot()["battery"]["state"], "reserve")
        self.assertTrue(h.enabled)
        self.assertTrue(h.c.want_armed)
        self.assertFalse(h.c.arm(dashboard=True))
        self.assertFalse(h.c.command("remote", 1, 0))
        self.assertEqual(h.outputs[-1][1:], (0, 0))
        self.assertEqual(h.outputs[-1][0], h.starts[0] + 2250*MS)

    def test_stale_cuts_drive_even_with_live_wheel_feedback(self):
        h = Harness(hz=40, jitter=False, work=False)
        start = h.clock
        def skip_voltage_only():
            h.c.voltage_due_ns = None
            if h.clock - start == 1975*MS:
                h.auto_command = False
        h.on_tick = skip_voltage_only
        h.run(81)
        self.assertEqual(h.c.snapshot()["battery"]["state"], "stale")
        self.assertEqual(h.outputs[-1], (start + 2000*MS, 0, 0))
        self.assertFalse(h.enabled)
        self.assertEqual(h.feedback[-1], start + 2000*MS)

    def test_critical_recovery_does_not_rearm(self):
        h = Harness(hz=40, jitter=False, work=False)
        def discharge_then_rebound():
            h.volts = 22.3 if len(h.ticks) <= 10 else 26.9
            if len(h.ticks) == 10:
                h.auto_command = False
        h.on_tick = discharge_then_rebound
        h.run(660)
        self.assertEqual(h.c.snapshot()["battery"]["state"], "normal")
        self.assertFalse(h.c.want_armed)
        self.assertFalse(h.enabled)
        self.assertIsNone(h.c.web_arm_session)
        self.assertEqual(h.outputs[-1][1:], (0, 0))

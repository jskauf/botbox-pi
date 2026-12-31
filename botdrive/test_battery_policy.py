"""Synthetic readings only. No CAN or network access."""
import json
import unittest
from types import SimpleNamespace

from battery_policy import BatteryPolicy
from test_drive_v2 import load


class BatteryTests(unittest.TestCase):
    def setUp(self):
        self.b = BatteryPolicy({})

    def feed(self, volts, start, count, *, parked=False):
        for i in range(count):
            self.b.observe(volts, start + i / 2, parked=parked)
        return self.b.snapshot(self.b.at)

    def test_config(self):
        cfg = BatteryPolicy({"auto_return": False, "warn_v": 25.9}).snapshot(10)
        self.assertFalse(cfg["auto_return"])
        self.assertEqual(cfg["warn_v"], 25.9)
        self.assertEqual(cfg["return_v"], 25.4)
        for invalid in (None, [], {"return": 24}, {"auto_return": 1}, {"critical_v": True},
                        {"warn_v": "25.8"}, {"return_v": 25.8}, {"emergency_v": 19.9},
                        {"critical_v": 22}, {"recover_v": 30}, {"return_v": float("nan")},
                        {"recover_v": float("inf")}):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                BatteryPolicy(invalid)

    def test_startup_and_arming_including_scan_and_remote(self):
        d = load("botdrive.py", {"can": SimpleNamespace(CanError=OSError)})
        d.time = SimpleNamespace(monotonic=lambda: 10.)
        c = d.Controller()
        c.online, c.stop_pending = True, False
        first = c.snapshot()
        self.assertEqual(first["volts_sample_id"], 0)
        self.assertIsNone(first["volts_mono_ms"])
        self.assertEqual(first["battery"]["state"], "unknown")
        self.assertIsNone(first["battery"]["volts"])
        for sample_at, volts in ((None, None), (8, 27), (9, 25.4)):
            if sample_at is not None:
                c.battery.observe(volts, sample_at, parked=True)
            self.assertTrue(c.snapshot()["battery"]["locked"])
            self.assertFalse(c.arm())
            self.assertFalse(c.arm(scan=True))
            self.assertFalse(c.arm(dashboard=True))
            self.assertFalse(c.want_armed)
        c.battery.observe(25.7, 10, parked=True)
        self.assertFalse(c.want_armed)
        c.arm()
        self.assertTrue(c.want_armed)

    def test_low_and_recovery_ignore_chatter(self):
        for i in range(20):
            self.assertEqual(self.feed(25.81 if i%2 else 25.79, i/2, 1)["state"], "normal")
        self.assertEqual(self.feed(25.8, 10, 6)["state"], "normal")
        low = self.feed(25.8, 13, 1)
        self.assertEqual(low["state"], "low")
        self.assertFalse(low["locked"])
        self.assertEqual(self.feed(26, 13.5, 6)["state"], "low")
        self.assertEqual(self.feed(26, 16.5, 1)["state"], "normal")

    def test_reserve_latches_and_needs_continuous_parked_recovery(self):
        for i in range(16):
            snap = self.feed(25.39 if i%2==0 else 25.41, i/2, 1)
            self.assertEqual(snap["locked"], i%2==0)
            self.assertNotEqual(snap["state"], "reserve")
        self.assertNotEqual(self.feed(25.4, 8, 4)["state"], "reserve")
        self.assertEqual(self.feed(25.4, 10, 1)["state"], "reserve")
        self.assertTrue(self.feed(27, 10.5, 34)["locked"])   # still armed
        self.assertTrue(self.feed(27, 27.5, 30, parked=True)["locked"])
        self.assertTrue(self.feed(26.4, 42.5, 1, parked=True)["locked"])
        self.assertTrue(self.feed(27, 43, 30, parked=True)["locked"])
        self.assertFalse(self.feed(27, 58, 1, parked=True)["locked"])

    def test_critical_escalation_stale_gaps_and_duplicate_samples(self):
        self.assertEqual(self.feed(25, 0, 5)["state"], "reserve")
        self.assertEqual(self.feed(23.6, 2.5, 2)["state"], "reserve")
        self.b.observe(21, 3, parked=False)  # duplicate and out-of-order
        self.b.observe(21, 2, parked=False)
        self.assertEqual(self.b.sample_id, 7)
        self.assertEqual(self.b.snapshot(4)["state"], "reserve")  # time alone never escalates
        self.assertEqual(self.b.snapshot(5)["state"], "stale")
        self.assertEqual(self.feed(23.6, 5, 2)["state"], "reserve")
        self.assertEqual(self.feed(23.6, 6, 1)["state"], "critical")
        self.assertEqual(self.feed(27, 6.5, 30, parked=True)["state"], "critical")
        self.assertEqual(self.feed(27, 23, 30, parked=True)["state"], "critical")
        self.b.interrupt()  # I/O failure interrupts recovery even if briefly disconnected
        self.assertEqual(self.feed(27, 38, 30, parked=True)["state"], "critical")
        self.assertEqual(self.feed(27, 53, 1, parked=True)["state"], "normal")

    def test_generation_and_status_have_no_effect_on_each_other(self):
        module = lambda: load("botdrive.py", {"can": SimpleNamespace(CanError=OSError)})
        old, new = module(), module()
        old.CTRL.battery.observe(22.4, old.time.monotonic(), parked=True)
        a = old.CTRL.snapshot()
        b = new.CTRL.snapshot()
        self.assertNotEqual(a["drive_generation"], b["drive_generation"])
        self.assertEqual((a["volts_sample_id"], a["battery"]["state"]), (1, "critical"))
        self.assertEqual((b["volts_sample_id"], b["battery"]["state"]), (0, "unknown"))
        self.assertTrue(b["battery"]["locked"])
        self.assertEqual(json.loads(json.dumps(a, allow_nan=False))["battery"]["profile"], "8S LiFePO₄")

    def test_trend_uses_recent_time_not_snapshot_count(self):
        self.assertIsNone(self.feed(27, 0, 20)["trend_v_min"])
        for i in range(61):
            self.b.observe(26 - .01*i, 10 + i*.5, parked=False)
        self.assertEqual(self.b.snapshot(40)["trend_v_min"], -1.2)
        for i in range(61):
            self.b.observe(25.4 + .005*i, 40.5 + i*.5, parked=False)
        self.assertEqual(self.b.snapshot(70.5)["trend_v_min"], .6)
        self.assertIsNone(self.b.snapshot(72.5)["trend_v_min"])
        self.assertIsNone(self.feed(27, 73, 1)["trend_v_min"])

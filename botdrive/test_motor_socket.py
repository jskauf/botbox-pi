"""Offline motor channel tests using a temporary Unix socket and fake CAN."""
import importlib.util
import json
import os
from pathlib import Path
import socket
import stat
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, mock_open, patch


class MotorChannel(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location("offline_drive", Path(__file__).with_name("botdrive.py"))
        d = self.d = importlib.util.module_from_spec(spec)
        with patch.dict("sys.modules", {"can": SimpleNamespace(CanError=OSError)}), \
                patch("builtins.open", mock_open(read_data=b"{}")):
            spec.loader.exec_module(d)
        self.ctrl = c = d.Controller()
        c.online, c.stop_pending = True, False
        c.battery.observe(26.8, time.monotonic(), parked=True)
        c.arm(dashboard=True)
        c.armed, c.rpm_at = True, time.monotonic()
        c.set_level(1)
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = str(Path(folder.name, "private", "motor.sock"))

    def serve(self):
        server = self.d.MotorServer(self.ctrl, self.path)
        thread = threading.Thread(target=server.serve_forever, args=(.01,), daemon=True)
        thread.start()
        self.addCleanup(server.server_close)
        self.addCleanup(thread.join, 1)
        self.addCleanup(server.shutdown)
        return server

    def connect(self):
        client = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.addCleanup(client.close)
        client.settimeout(1)
        client.connect(self.path)
        stream = client.makefile("rb")
        self.addCleanup(stream.close)

        def send(path="/status", data=None, expires=None, raw=None):
            if raw is None:
                raw = json.dumps(dict(path=path, data=data,
                                      expires_ns=time.monotonic_ns()+100_000_000 if expires is None else expires)).encode()
            client.sendall(raw + b"\n")
            return json.loads(stream.readline())

        return send

    def test_persistent_socket_permissions_stale_recovery_and_peer(self):
        folder = os.path.dirname(self.path)
        os.mkdir(folder, 0o755)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as stale:
            stale.bind(self.path)
        server = self.serve()
        self.assertEqual(stat.S_IMODE(os.stat(folder).st_mode), 0o700)
        self.assertEqual(stat.S_IMODE(os.stat(self.path).st_mode), 0o600)
        with self.assertRaises(FileExistsError):
            self.d.MotorServer(self.ctrl, self.path)
        with patch.object(self.d, "_peer_uid", return_value=os.geteuid()+1):
            self.assertFalse(server.verify_request(None, ""))
        clients = [self.connect() for _ in range(32)]
        for i, send in enumerate(clients):
            self.assertEqual(send()["body"]["drive_seq"], i+1)
        self.assertEqual(clients[0]()["body"]["drive_seq"], 33)

    def test_no_replacement_of_files_or_symlinks(self):
        path = Path(self.path)
        path.parent.mkdir()
        path.write_text("keep")
        with self.assertRaises(PermissionError):
            self.d.MotorServer(self.ctrl, self.path)
        self.assertEqual(path.read_text(), "keep")
        path.unlink()
        path.symlink_to("unknown")
        with self.assertRaises(PermissionError):
            self.d.MotorServer(self.ctrl, self.path)
        self.assertTrue(path.is_symlink())

    def reserve(self):
        c = self.ctrl
        t = time.monotonic()
        with c.lock:
            c.battery = self.d.BatteryPolicy(c.battery.cfg)
            for i in range(5):
                c.battery.observe(25.3, t-2+.5*i, parked=False)
            self.assertEqual(c.snapshot()["battery"]["state"], "reserve")

    def test_reserve_brakes_race_and_allows_only_pinned_private_home(self):
        self.serve()
        send, c = self.connect(), self.ctrl
        c.set_level(0)
        data = dict(id="route1234567", arm_session=c.web_arm_session, v=.5, w=0)
        home = dict(data, battery_home=True)
        self.assertFalse(send("/cmd", home)["body"]["mine"])
        self.assertTrue(send("/cmd", data)["body"]["mine"])
        self.reserve()
        self.assertEqual(c.v, 0)
        self.assertFalse(c.command("remote", .5, 0))
        for local in (False, True):
            self.assertFalse(self.d._command_reply(c, home, local=local)[1]["mine"])
        for bad in (dict(home, arm_session=""), dict(home, arm_session="other"),
                    dict(home, id=data["id"]+"x"), dict(home, id="other"),
                    dict(home, battery_home=1), dict(home, battery_home="true"),
                    {k:v for k,v in home.items() if k!="arm_session"}):
            self.assertFalse(send("/cmd", bad)["body"].get("mine"))
            self.assertEqual((c.v, c.w), (0., 0.))
        raced = send("/cmd", data)["body"]
        self.assertTrue(raced["mine"] and raced["battery_braked"])
        self.assertEqual((c.v, c.w), (0., 0.))
        self.assertTrue(send("/cmd", home)["body"]["mine"])
        sink = Mock()
        last = c._send_output(sink, [10., 10.], c.cmd_t, 0, target_seq=c.target_seq)
        sink.set_rpm.assert_called_once_with(0, 0)
        c._send_output(sink, [10., 10.], c.cmd_t, last, target_seq=c.target_seq)
        sink.set_rpm.assert_called_with(10, -10)
        self.assertTrue(send("/cmd", dict(id=data["id"], v=0, w=0))["body"]["mine"])
        c.owner_t -= 2
        self.assertFalse(send("/cmd", dict(home, id="other"))["body"]["mine"])
        self.assertTrue(send("/cmd", home)["body"]["mine"])
        c.set_level(1)
        c.set_level(0)
        self.assertFalse(send("/cmd", home)["body"]["mine"])
        self.assertEqual(c.v, 0)

    def test_reserve_does_not_grant_home_to_ineligible_owner(self):
        self.serve()
        send, c = self.connect(), self.ctrl
        for case in ("idle", "expired", "scan", "medium", "disabled", "http", "no_session"):
            with self.subTest(case=case):
                c.battery = self.d.BatteryPolicy({"auto_return":case!="disabled"})
                c.battery.observe(27, time.monotonic(), parked=True)
                c.stop()
                c.stop_pending = c.armed = False
                c.arm(dashboard=True, scan=case=="scan")
                c.armed = True
                c.set_level(1 if case=="medium" else 0)
                data = dict(id="route", v=.3, w=0, arm_session=c.web_arm_session)
                if case=="http":
                    self.assertTrue(self.d._command_reply(c, data, local=True)[1]["mine"])
                elif case!="idle":
                    req = dict(data)
                    if case=="no_session":
                        del req["arm_session"]
                    self.assertTrue(send("/cmd", req)["body"]["mine"])
                if case=="expired":
                    c.owner_t -= 2
                self.reserve()
                self.assertFalse(send("/cmd", dict(data, battery_home=True))["body"]["mine"])
                self.assertEqual(c.v, 0.)

    def test_reserve_revokes_follow_and_accepts_end(self):
        self.serve()
        send, c = self.connect(), self.ctrl
        start = dict(id="owner", follow="test", arm_session=c.web_arm_session, seq=0,
                     v=0, w=0, start_follow=True, deadline_ms=time.monotonic()*1000+400)
        self.assertTrue(send("/cmd", start)["body"]["mine"])
        moving = dict(start, v=.2, start_follow=False, seq=1)
        self.assertTrue(send("/cmd", moving)["body"]["mine"])
        self.reserve()
        self.assertIsNone(c.follow)
        self.assertFalse(send("/cmd", dict(moving, seq=2))["body"]["mine"])
        self.assertTrue(send("/cmd", dict(moving, end_follow=True))["body"]["mine"])
        self.assertFalse(send("/cmd", dict(start, follow="new"))["body"]["mine"])
        self.assertEqual(c.v, 0.)

    def test_status_and_command_report_the_same_voltage_sample(self):
        self.serve()
        send = self.connect()
        self.assertEqual(send()["body"]["volts_sample_id"], 1)
        drive = Mock()
        drive.status.return_value = (0x27, 0x27)
        drive.read.side_effect = lambda i, sub: (2410 if i == 0x2035 else 0).to_bytes(4, "little")
        now = time.monotonic()
        for offset in (0, .25):
            self.ctrl._poll_feedback(drive, now, now, slot_ns=round((now+offset)*1e9))
        public = self.ctrl.snapshot()
        self.assertEqual(public["volts_sample_id"], 2)
        self.assertEqual(public["volts"], 24.1)
        self.assertGreater(public["volts_mono_ms"], 0)
        for reply in (send(), send("/cmd", dict(id="route", v=0, w=0))):
            self.assertEqual(reply["code"], 200)
            for key in ("volts", "volts_sample_id", "volts_mono_ms", "drive_generation", "battery"):
                self.assertEqual(reply["body"][key], public[key])

    def test_malformed_bounded_and_no_arm_or_stop_endpoints(self):
        self.serve()
        send = self.connect()
        for raw in [b"{", b"\xff", b"[]", b'{"path":"/cmd","data":{},"expires_ns":true}']:
            self.assertEqual(send(raw=raw)["code"], 400)
        self.assertEqual(send("/cmd", [])["code"], 400)
        for path in ["/arm", "/stop", "/speed", "/led"]:
            self.assertEqual(send(path, {})["code"], 404)
        self.assertEqual(send(raw=b" " * self.d.MAX_MOTOR_REQUEST)["code"], 400)
        self.assertTrue(self.ctrl.want_armed)
        self.assertEqual(self.ctrl.cmd_seq, 0)
        self.assertEqual(self.connect()()["code"], 200)

    def test_pin_ownership_stop_rearm_and_public_snapshot(self):
        self.d.CFG["pin"] = "synthetic"
        self.serve()
        send, c = self.connect(), self.ctrl
        body = dict(id="route", v=.25, w=0, arm_session=c.web_arm_session)
        self.assertEqual(send("/cmd", body)["code"], 403)
        body["pin"] = self.d.CFG["pin"]
        result = send("/cmd", body)["body"]
        self.assertTrue(result["mine"])
        self.assertLessEqual(result["motor_received_ns"], result["motor_lock_ns"])
        self.assertLessEqual(result["motor_lock_ns"], result["cmd_accepted_ns"])
        self.assertEqual(result["cmd_seq"], 1)
        self.assertLessEqual(result["cmd_accepted_ns"], result["motor_ready_ns"])
        self.assertIn("drive_ticks",result)
        self.assertIn("drive_skipped_slots",result)
        self.assertNotIn("led",result)
        self.assertIn("led",send()["body"])
        self.assertIn("led",c.snapshot())
        self.assertFalse(send("/cmd", dict(body, id="another"))["body"]["mine"])
        self.assertEqual(c.cmd_seq, 1)
        self.assertFalse(set(c.snapshot()) & {"cmd_seq", "cmd_accepted_ns", "output_cmd_seq",
                         "output_tick_ns", "output_write_ns", "motor_received_ns", "motor_lock_ns"})
        c.stop()
        self.assertEqual(c.v, 0)
        c.stop_pending = False
        c.arm(dashboard=True)
        self.assertEqual(send("/cmd", body)["code"], 409)
        self.assertEqual(c.v, 0)

    def test_expiry_while_waiting_for_lock_and_late_zero(self):
        self.serve()
        send, c = self.connect(), self.ctrl
        self.assertTrue(send("/cmd", dict(id="a", v=.2))["body"]["mine"])
        # Hold admission until after the deadline, even though the complete
        # line had already reached the worker.
        entered = threading.Event()
        original = self.d.motor_reply
        result = {}
        def notify(*args):
            entered.set()
            return original(*args)
        def submit():
            result.update(send("/cmd", dict(id="a", v=.4), deadline))
        with patch.object(self.d, "motor_reply", notify):
            with c.lock:
                deadline = time.monotonic_ns() + 75_000_000
                thread = threading.Thread(target=submit)
                thread.start()
                self.assertTrue(entered.wait(.5))
                self.assertLess(time.monotonic_ns(), deadline)
                time.sleep(.08)
            thread.join(1)
        self.assertEqual(result["code"], 408)
        self.assertEqual((c.cmd_seq, c.v), (1, .2))
        self.assertTrue(send("/cmd", dict(id="a", v=0), 0)["body"]["mine"])
        self.assertEqual((c.cmd_seq, c.v), (2, 0))

    def test_follow_lease_order_deadlines_revoke_and_scan_exclusion(self):
        self.serve()
        send, c = self.connect(), self.ctrl
        start = dict(id="a", follow="token", arm_session=c.web_arm_session, seq=0, v=0, w=0,
                     deadline_ms=time.monotonic()*1000+300, start_follow=True)
        with patch.object(c, "scan_deadline", time.monotonic()+1):
            self.assertFalse(send("/cmd", start)["body"]["mine"])
        self.assertTrue(send("/cmd", start)["body"]["mine"])
        packet = dict(start, start_follow=False, seq=2, v=.2)
        self.assertTrue(send("/cmd", packet)["body"]["mine"])
        self.assertFalse(send("/cmd", dict(packet, seq=1))["body"]["mine"])
        self.assertFalse(send("/cmd", dict(packet, seq=3, deadline_ms=0))["body"]["mine"])
        self.assertEqual(c.v, 0)
        self.assertTrue(send("/cmd", dict(packet, seq=4))["body"]["mine"])
        self.assertEqual(send("/cmd", dict(packet, seq=6), 0)["code"], 408)
        self.assertFalse(send("/cmd", dict(packet, seq=5))["body"]["mine"])
        self.assertEqual(c.v, 0)
        self.assertTrue(send("/cmd", dict(packet, end_follow=True), 0)["body"]["mine"])
        self.assertFalse(send("/cmd", start)["body"]["mine"])
        self.assertIsNone(c.follow)

    def test_old_request_cannot_replace_newer_zero_or_move_after_stop_and_rearm(self):
        c = self.ctrl
        request = dict(path="/cmd", data=dict(id="a", v=.2), expires_ns=time.monotonic_ns()+500_000_000)
        self.assertTrue(c.command("web:a", .2, 0))
        first = time.monotonic_ns()
        self.assertTrue(c.command("web:a", 0, 0))
        self.assertEqual(self.d.motor_reply(c, request, first)[0], 409)
        second = time.monotonic_ns()
        c.stop()
        c.stop_pending = False
        c.arm(dashboard=True)
        self.assertEqual(self.d.motor_reply(c, request, second)[0], 409)
        self.assertEqual((c.v, c.cmd_seq), (0, 2))

    def test_fragmented_request_and_disconnect_never_dispatch_partial_or_repeat(self):
        self.serve()
        send = self.connect()
        line = json.dumps(dict(path="/cmd", data=dict(id="a", v=.2),
                               expires_ns=time.monotonic_ns()+500_000_000)).encode()
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as stalled:
            stalled.connect(self.path)
            stalled.sendall(line)
            self.assertEqual(send()["body"]["cmd_seq"], 0)
            stalled.sendall(b"\n")
            stalled.settimeout(1)
            self.assertTrue(stalled.recv(1))
        self.assertEqual(send()["body"]["cmd_seq"], 1)
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as abandoned:
            abandoned.connect(self.path)
            abandoned.sendall(line)
        self.assertEqual(send()["body"]["cmd_seq"], 1)

    def test_first_output_unchanged_ramp_and_superseded_targets(self):
        self.serve()
        send, c, sink = self.connect(), self.ctrl, Mock()
        first = send("/cmd", dict(id="a", v=.3))["body"]
        last = c._send_output(sink, [3,3], c.cmd_t, 0)
        status = send()["body"]
        self.assertEqual(status["output_cmd_seq"], first["cmd_seq"])
        self.assertLessEqual(first["cmd_accepted_ns"], status["output_tick_ns"])
        self.assertLessEqual(status["output_tick_ns"], status["output_write_ns"])
        last = c._send_output(sink, [6,6], c.cmd_t, last)
        self.assertEqual(send()["body"]["output_write_ns"], status["output_write_ns"])
        second = send("/cmd", dict(id="a", v=.15))["body"]
        last = c._send_output(sink, [6,6], c.cmd_t, last)
        status = send()["body"]
        self.assertEqual(status["output_cmd_seq"], second["cmd_seq"])
        self.assertIsNone(status["output_write_ns"])
        old = send("/cmd", dict(id="a", v=.2))["body"]
        stamp = c.cmd_t
        tick = time.monotonic_ns()
        newer = send("/cmd", dict(id="a", v=.1))["body"]
        last = c._send_output(sink, [8,8], stamp, last, target_seq=old["cmd_seq"], tick_ns=tick)
        sink.set_rpm.assert_called_with(0,0)
        self.assertEqual(send()["body"]["output_cmd_seq"], second["cmd_seq"])
        sink.set_rpm.side_effect = lambda *_: c.command("web:a", .4, 0)
        c._send_output(sink, [3,3], c.cmd_t, last)
        status = send()["body"]
        self.assertEqual(status["output_cmd_seq"], newer["cmd_seq"])
        self.assertEqual(status["cmd_seq"], newer["cmd_seq"] + 1)

    def test_failed_write_brake_and_stop_never_ack_motion(self):
        c, sink = self.ctrl, Mock()
        c.command("web:a", .2, 0)
        sink.set_rpm.side_effect = TimeoutError()
        with self.assertRaises(TimeoutError):
            c._send_output(sink, [2,2], c.cmd_t, 0)
        self.assertEqual(c.output_cmd_seq, 0)
        sink.set_rpm.side_effect = None
        c.set_level(0)
        c.command("web:a", .2, 0)
        c._send_output(sink, [2,2], c.cmd_t, 0)
        sink.set_rpm.assert_called_with(0,0)
        self.assertEqual(c.output_cmd_seq, 0)
        c.stop()
        c._send_output(sink, [2,2], c.cmd_t, 0)
        sink.set_rpm.assert_called_with(0,0)
        self.assertEqual(c.output_cmd_seq, 0)


if __name__ == "__main__":
    unittest.main()

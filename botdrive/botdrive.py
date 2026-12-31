#!/usr/bin/env python3
"""swope-bot drive service.

One process owns the CAN bus to the ZLAC8015D wheel driver and takes drive
commands from two places:
  * a web page (phone/laptop joystick, keyboard, or a gamepad paired to the phone)
  * a Bluetooth/USB gamepad paired directly to the Pi

Safety rules built in:
  * wheels only move while "armed" (Start on the page / Start on the remote)
  * if commands stop arriving for CMD_TIMEOUT seconds the wheels are zeroed
  * Stop from anyone always wins and disarms
  * auto-disarm after IDLE_DISARM seconds standing still
  * refuses to arm while the drive reports the external E-stop or a fault
  * refuses to arm on reserve, stops on critical or stale battery feedback
"""

import json
from collections import deque
from itertools import islice
import math
import os
import struct
import socket
import socketserver
import stat
import subprocess
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import can

if __package__:
    from .battery_policy import BatteryPolicy
else:
    from battery_policy import BatteryPolicy

HERE = os.path.dirname(os.path.abspath(__file__))

CFG = {
    "port": 80,
    "can_interface": "can0",
    "node_id": 1,
    "left_sign": 1,          # flip to -1 if the left wheel runs backwards
    "right_sign": -1,        # wheels are mirrored, so one side is negative
    "swap_turn": False,      # set true if left/right steering is reversed
    "speed_levels_rpm": [20, 40, 70],
    "speed_names": ["Slow", "Medium", "Fast"],
    "turn_gain": 0.6,
    "accel_rpm_per_s": 120,
    # Remote paired to the Pi. An axis is its evdev name plus the direction that
    # counts as positive, e.g. "ABS_X-" = pushing the stick toward X-minus.
    "remote": {
        # 8BitDo Micro in Switch mode ("Pro Controller", hid-nintendo), held upright.
        # Layout chosen by Momo 2026-12-11. Face-button codes assume hid-nintendo's
        # positional mapping (Y = left button = BTN_WEST, X = top = BTN_NORTH,
        # B = bottom = BTN_SOUTH) - confirm by pressing before trusting Y as stop.
        "forward": "ABS_X-",     # Momo holds it rotated (2026-12-11): d-pad LEFT = forward, right = back
        "right": "ABS_Y-",       # d-pad UP = turn right, down = turn left
        "stop": ["BTN_WEST"],    # Y = stop
        "arm": ["BTN_START", "BTN_MODE"],  # + (Start) or Home arms
        "faster": ["BTN_NORTH"], # X = faster
        "slower": ["BTN_SOUTH"], # B = slower
        "led": ["BTN_TL"],       # L = lights on/off
        "led_next": ["BTN_TL2"], # L2 (ZL) = next light colour
    },
    # NeoPixel strip, driven by led.py under robot-venv (pin and count are from
    # the owner's led_cycle_V1.py test script).
    "led": {
        "python": "/home/demobot/robot-venv/bin/python",
        "pin": "D5",
        "count": 17,
        "brightness": 0.4,
        "colour": "Yellow",
        "pattern": "solid",
        "on_at_start": True,
        "patterns": ["solid", "breathe", "blink", "chase", "rainbow"],
        "colours": {
            "Yellow": [255, 180, 0], "White": [255, 255, 255], "Red": [255, 0, 0],
            "Orange": [255, 80, 0], "Green": [0, 255, 0], "Cyan": [0, 255, 255],
            "Blue": [0, 0, 255], "Purple": [160, 0, 255], "Pink": [255, 40, 120],
        },
    },
    "pin": "",               # empty = no PIN needed
    "name": "swope-bot",
}
try:
    with open(os.path.join(HERE, "config.json")) as fh:
        CFG.update(json.load(fh))
except FileNotFoundError:
    pass

CMD_TIMEOUT = 0.5
IDLE_DISARM = 120.0
OWNER_HOLD = 1.0
TICK = 1 / 40  # seconds, independent of feedback and health polling
SCAN_LIMIT = 48.0
MAX_LOOP_GAP = 0.45
WHEEL_INTERVAL = TICK  # One complete wheel pair per armed slot.
WHEEL_BACKOFF = 1 / 20  # Reduce read traffic briefly after a motor deadline miss.
STATUS_INTERVAL = 0.50
SDO_TIMEOUT = 0.25
DRIVE_GENERATION = uuid.uuid4().hex
MOTOR_SOCKET = os.path.join(HERE, ".onboard", "motor.sock")
MAX_MOTOR_REQUEST = 4096


class _StopPending(Exception):
    """Abandon a partial feedback sample and service a concurrent stop."""


def next_slot_ns(slot_ns, now_ns, period_ns):
    """First future slot on this timeline. Never replay missed iterations."""
    return slot_ns + (1 + max(0, now_ns - slot_ns) // period_ns) * period_ns


def ramp_rpm(cur, target, step, carry):
    """Quantize the bounded ramp, retaining only fractional RPM in its direction."""
    target = round(target)
    if cur * target >= 0 and abs(target) <= abs(cur):
        return target, 0.0  # Same-direction slowing and zero are immediate.
    direction = 1 if target > cur else -1
    budget = step + max(0.0, direction * carry)
    delta = int(budget)
    if delta >= abs(target - cur):
        return target, 0.0
    new = cur + direction * delta
    remainder = 0.0 if cur and cur * new <= 0 else direction * (budget - delta)
    return new, remainder


def watchdog_tick():
    # Only completed control iterations can keep the service alive.
    address = os.environ.get("NOTIFY_SOCKET")
    if address and os.environ.get("WATCHDOG_USEC"):
        if address.startswith("@"):
            address = chr(0) + address[1:]
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as sock:
            sock.settimeout(.02)
            sock.sendto(b"WATCHDOG=1", address)



class OutputHistory:
    """Bounded RAM history. Single CAN writer. No disk I/O in the motor loop."""
    def __init__(self, capacity=32768):
        self.rows = deque(maxlen=capacity)
        self.last = 0
        self.lock = threading.Lock()

    def add(self, kind, *fields):
        with self.lock:
            self.last += 1
            self.rows.append((self.last, time.monotonic_ns(), kind, *fields))

    def page(self, after):
        # Copy references only. A reader never encodes while holding the lock.
        with self.lock:
            first = self.last - len(self.rows) + 1
            offset = max(0, after + 1 - first)
            rows = list(islice(self.rows, min(offset,len(self.rows)), min(offset+96,len(self.rows))))
            return dict(first=first, last=self.last, rows=rows, generation=DRIVE_GENERATION)


class Zlac:
    """Minimal CANopen SDO client for the ZLAC8015D (same frames as the BringUp scripts)."""

    def __init__(self, channel, node_id, timeout=SDO_TIMEOUT):
        self.output_history = None
        self.tx_id = 0x600 + node_id
        self.rx_id = 0x580 + node_id
        self.node_id = node_id
        self.timeout = timeout
        self.bus = can.Bus(channel=channel, interface="socketcan")

    def _wait(self, index_bytes, sub):
        deadline = time.monotonic() + self.timeout
        while time.monotonic() < deadline:
            r = self.bus.recv(timeout=max(0.0, deadline - time.monotonic()))
            if r is None or r.arbitration_id != self.rx_id or len(r.data) < 4:
                continue
            if bytes(r.data[1:3]) != index_bytes or r.data[3] != sub:
                continue
            return bytes(r.data).ljust(8, b"\x00")
        raise TimeoutError("drive did not answer")

    def write(self, index, sub, data, command):
        ib = struct.pack("<H", index)
        payload = (bytes((command, ib[0], ib[1], sub)) + data).ljust(8, b"\x00")
        self.bus.send(can.Message(arbitration_id=self.tx_id, data=payload, is_extended_id=False))
        r = self._wait(ib, sub)
        if r[0] == 0x80:
            raise RuntimeError("drive rejected write 0x%04X (0x%08X)" % (index, struct.unpack("<I", r[4:8])[0]))

    def read(self, index, sub):
        ib = struct.pack("<H", index)
        self.bus.send(can.Message(arbitration_id=self.tx_id,
                                  data=bytes((0x40, ib[0], ib[1], sub, 0, 0, 0, 0)), is_extended_id=False))
        r = self._wait(ib, sub)
        if r[0] == 0x80:
            raise RuntimeError("drive rejected read 0x%04X" % index)
        return r[4:8]

    def status(self):
        raw = int.from_bytes(self.read(0x6041, 0), "little")
        return raw & 0xFFFF, (raw >> 16) & 0xFFFF

    def enable(self):
        self.bus.send(can.Message(arbitration_id=0, data=bytes((0x01, self.node_id)), is_extended_id=False))
        time.sleep(0.05)
        self.write(0x6040, 0, struct.pack("<H", 0x0080), 0x2B)   # clear fault
        time.sleep(0.05)
        self.write(0x6060, 0, struct.pack("b", 3), 0x2F)         # profile velocity
        time.sleep(0.05)
        self.set_rpm(0, 0)
        for cw in (0x0006, 0x0007, 0x000F):
            self.write(0x6040, 0, struct.pack("<H", cw), 0x2B)
            time.sleep(0.05)
        left, right = self.status()
        if (left | right) & 0x8000:
            raise RuntimeError("E-stop button is pressed")
        if (left & 0x6F) != 0x27 or (right & 0x6F) != 0x27:
            raise RuntimeError("drive would not enable (status %04X/%04X)" % (left, right))

    def set_rpm(self, left, right):
        started = time.monotonic_ns()
        try:
            self.write(0x60FF, 3, struct.pack("<hh", int(left), int(right)), 0x23)
        except Exception:
            if self.output_history is not None:
                self.output_history.add("failed", started, left, right)
            raise
        if self.output_history is not None:
            self.output_history.add("write", started, left, right)

    def disable(self):
        self.set_rpm(0, 0)
        self.write(0x6040, 0, struct.pack("<H", 0x0006), 0x2B)


class Controller(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        # Local command acceptance and its diagnostic snapshot share a single
        # critical section. Socket I/O and serialization stay outside it.
        self.lock = threading.RLock()
        self.want_armed = False
        self.web_arm_session = None
        self.armed = False
        self.v = 0.0
        self.w = 0.0
        self.cmd_t = 0.0
        self.cmd_seq = self.cmd_accepted_ns = self.last_stop_ns = 0
        self.target_seq = None
        self.output_cmd_seq = self.output_tick_ns = 0
        self.output_write_ns = None
        self.output_history = OutputHistory()
        self.owner = None
        self.owner_t = 0.0
        self.level = 0
        self.message = "starting"
        self.online = False
        self.battery = BatteryPolicy(CFG.get("battery", {}))
        self.home_lease = None
        self.reserve_braked = False
        self.estop = False
        self.fault = 0
        self.cur = [0.0, 0.0]
        self.actual = [0.0, 0.0]
        self.remote = None
        self.rpm_stamp_ms = None
        self.rpm_sample_id = 0
        self.drive_seq = 0
        self.ramp_carry = [0.0, 0.0]
        self.skipped_slots = 0
        self.control_ticks = 0
        self.feedback_backoff_ns = 0
        self.feedback_overruns = 0
        self.voltage_due_ns = None
        self.last_feedback_overrun = None
        self.feedback_timing = None
        self.scan_deadline = None
        self.stop_pending = True
        self.stopped = threading.Event()
        self.rpm_at = self.status_due_ns = self.wheels_due_ns = None
        self.follow = None
        self.follow_seq = -1
        self.follow_deadline = None
        self.used_follows = set()
        self.brake_generation = self.brake_sent = 0

    def _accept_locked(self, v, w, now):
        self.v, self.w, self.cmd_t = v, w, now
        self.cmd_seq += 1
        self.target_seq = self.cmd_seq
        self.cmd_accepted_ns = time.monotonic_ns()

    def _brake_locked(self, *, reserve=False):
        # A newer command may arrive before the next motor tick. Still
        # require a zero output before a different speed or owner takes over.
        if self.armed and (reserve or self.v or self.w or any(self.cur)):
            self.brake_generation += 1
        if not reserve:
            self.home_lease = None
        self.v = self.w = 0.0
        self.target_seq = None
        if self.follow is not None:
            self.follow = self.follow_deadline = self.owner = None
            self.follow_seq = -1

    def _battery_guard_locked(self, now):
        if not self.want_armed:
            return
        if not self.battery.fresh(now):
            self.stop("Battery voltage unavailable")
        elif self.battery.latch == "critical":
            self.stop("Critical battery voltage")
        elif not self.armed and self.battery.locked(now):
            # Feedback can change between the user's request and drive.enable().
            self.stop("Battery reserve")
        elif self.battery.latch == "reserve" and not self.reserve_braked:
            # Freeze the current private Slow lease. Even an immediate diversion
            # must pass through one zero CAN output before it can move.
            self.reserve_braked = True
            if (now - self.owner_t > OWNER_HOLD or self.follow is not None
                    or self.scan_deadline is not None or self.level != 0
                    or not self.battery.cfg["auto_return"]):
                self.home_lease = None
            self._brake_locked(reserve=True)

    def _expire_locked(self, now):
        self._battery_guard_locked(now)
        if self.follow is not None:
            if now - self.cmd_t >= CMD_TIMEOUT:
                self._brake_locked()
            elif now >= self.follow_deadline:
                # A frame deadline ends motion, not the operator's session.
                self.v = self.w = 0.0
                self.target_seq = None

    def follow_command(self, source, data):
        """Pi-only sequenced lease. Acquisition cannot itself move the robot."""
        token = data.get("follow")
        if not isinstance(token, str) or not 0 < len(token) <= 128:
            return False
        v, w = data.get("v"), data.get("w")
        with self.lock:
            now = time.monotonic()
            self._expire_locked(now)
            if not self.web_arm_session or self.web_arm_session != data.get("arm_session"):
                return False
            matching = self.follow == token and self.owner == source
            # Revocation wins even when a deadline elapsed or packets crossed.
            # Retire tokens cancelled before their start request was delivered.
            if data.get("end_follow") is True:
                if self.follow == token and not matching:
                    return False
                self.used_follows.add(token)
                if matching:
                    self._brake_locked()
                return True
            if (not self.want_armed or not self.armed or self.stop_pending or
                    not self.online or self.estop or self.fault or self.scan_deadline is not None
                    or self.battery.latch is not None
                    or self.level != 1 or CFG["speed_levels_rpm"][1] != 40 or CFG["turn_gain"] != .6):
                return False
            start = data.get("start_follow", False)
            seq = data.get("seq")
            deadline = data.get("deadline_ms")
            if (type(start) is not bool or type(seq) is not int or seq < 0 or
                    (not start and (not matching or seq <= self.follow_seq))):
                return False
            if start:
                if (v != 0 or w != 0 or seq != 0 or self.follow is not None or
                        token in self.used_follows or any(self.actual) or any(self.cur) or
                        self.rpm_at is None or not 0 <= now - self.rpm_at <= .35 or
                        ((self.v or self.w) and now - self.cmd_t < CMD_TIMEOUT) or
                        (self.owner not in (None, source) and now - self.owner_t <= OWNER_HOLD)):
                    return False
            else:
                # Never apply an older packet after observing a newer stale one.
                self.follow_seq = seq
            if (type(deadline) not in (float, int) or not now*1000 < deadline <= (now+CMD_TIMEOUT)*1000 or
                    type(v) not in (int,float) or type(w) not in (int,float) or
                    not 0 <= v <= .52 or not abs(w) <= .625 or v + .6*abs(w) > .520000001):
                if matching:
                    self.v = self.w = 0.0
                    self.target_seq = None
                return False
            if start:
                self.used_follows.add(token)
                self.follow = token
                self.home_lease = None
            self.follow_seq = seq
            self.follow_deadline = deadline / 1000
            self._accept_locked(v, w, now)
            self.owner, self.owner_t = source, now
            return True

    # ---- called from web / gamepad threads -------------------------------
    def command(self, source, v, w, *, private_session=None, battery_home=False):
        if not all(type(x) in (int, float) and math.isfinite(x) for x in (v, w)):
            return False
        v = max(-1.0, min(1.0, float(v)))
        w = max(-1.0, min(1.0, float(w)))
        active = abs(v) > 0.02 or abs(w) > 0.02
        with self.lock:
            now = time.monotonic()
            self._expire_locked(now)
            if self.stop_pending or not self.want_armed:
                return False
            if v or w:
                if self.battery.latch == "reserve":
                    if (not self.armed or not self.online or self.estop or self.fault
                            or self.level != 0 or not self.battery.cfg["auto_return"]
                            or self.scan_deadline is not None or self.follow is not None
                            or self.owner != source or not private_session
                            or private_session != self.web_arm_session
                            or self.home_lease != (source, private_session)):
                        return False
                    if battery_home is False:
                        # The route can race the first reserve sample. Keep its
                        # session and acknowledge a brake, never the old motion.
                        self._accept_locked(0., 0., now)
                        return True
                    if battery_home is not True:
                        return False
                elif battery_home is not False:
                    return False
            free = self.owner is None or now - self.owner_t > OWNER_HOLD
            if self.owner != source and not (free and active):
                return self.owner == source
            if active or self.owner == source:
                if self.follow is not None:
                    self._brake_locked()
                if active:
                    self.owner, self.owner_t = source, now
                if (v or w) and self.battery.latch is None:
                    self.home_lease = ((source, private_session) if self.armed and self.level == 0
                                       and private_session and private_session == self.web_arm_session
                                       and self.scan_deadline is None else None)
                self._accept_locked(v, w, now)
            return True

    def arm(self, *, dashboard=False, scan=False):
        with self.lock:
            if self.stop_pending or not self.online or self.estop or self.fault:
                return False
            if self.battery.locked(time.monotonic()):
                return False
            if self.scan_deadline is not None or (scan and (self.armed or self.want_armed)):
                return False
            self._brake_locked()
            self.reserve_braked = False
            self.stopped.clear()
            if scan:
                self.scan_deadline = time.monotonic() + SCAN_LIMIT
            # Bind a dashboard tab to this arm cycle. Stop and idle expiry revoke it.
            if dashboard and self.web_arm_session is None:
                self.web_arm_session = str(time.monotonic_ns())
            self.want_armed = True
            self.v = self.w = 0.0

    def stop(self, why="stopped"):
        with self.lock:
            self.last_stop_ns = time.monotonic_ns()
            self._brake_locked()
            self.used_follows.clear()
            self.want_armed = False
            self.web_arm_session = None
            self.v = self.w = 0.0
            self.owner = None
            self.scan_deadline = None
            self.stop_pending = True
            self.stopped.clear()
            self.message = why

    def set_level(self, level):
        with self.lock:
            level = max(0, min(len(CFG["speed_levels_rpm"]) - 1, int(level)))
            if self.level != level:
                self._brake_locked()
                self.level = level

    def snapshot(self, *, display=True):
        with self.lock:
            now = time.monotonic()
            self._expire_locked(now)
            self.drive_seq += 1
            return {
                "drive_generation": DRIVE_GENERATION, "drive_seq": self.drive_seq,
                "drive_skipped_slots": self.skipped_slots, "drive_ticks": self.control_ticks,
                "wheel_target_hz": round(1 / self._wheel_interval(round(now * 1e9))) if self.armed else round(1 / STATUS_INTERVAL),
                "wheel_armed_hz": round(1 / WHEEL_INTERVAL),
                "wheel_overruns": self.feedback_overruns,
                **({"last_feedback_overrun": self.last_feedback_overrun} if display else {}),
                "name": CFG["name"], "armed": self.armed, "online": self.online,
                "estop": self.estop, "fault": self.fault, "volts": self.battery.volts,
                "volts_sample_id": self.battery.sample_id,
                "volts_mono_ms": None if self.battery.at is None else self.battery.at * 1000,
                "battery": self.battery.snapshot(now),
                "level": self.level, "levels": CFG["speed_names"],
                "message": self.message, "driver": self.owner if now-self.owner_t <= OWNER_HOLD else None,
                "follow_capable": True, "follow_active": self.follow is not None,
                "web_arm_session": self.web_arm_session,
                "rpm": [round(x) for x in self.actual],
                "odom_rpm": list(self.actual),  # Tenths of an RPM, same pair and timestamp.
                "rpm_stamp_ms": self.rpm_stamp_ms, "rpm_sample_id": self.rpm_sample_id,
                "rpm_mono_ms": None if self.rpm_at is None else self.rpm_at * 1000,
                "remote": self.remote,
                "pin": bool(CFG["pin"]),
                **({"led": LED.snapshot()} if display else {}),
            }

    def _ramp_locked(self, elapsed_ns):
        w = (-self.w if CFG["swap_turn"] else self.w) * CFG["turn_gain"]
        left, right = self.v + w, self.v - w
        scale = max(1.0, abs(left), abs(right))
        top = CFG["speed_levels_rpm"][self.level]
        step = CFG["accel_rpm_per_s"] * elapsed_ns / 1e9
        new = []
        for i, value in enumerate((left, right)):
            rpm, self.ramp_carry[i] = ramp_rpm(self.cur[i], value / scale * top,
                                               step, self.ramp_carry[i])
            new.append(rpm)
        return new

    def _send_output(self, drive, new, stamp, last_send, *, target_seq=None, tick_ns=None, elapsed_ns=None):
        # Take one fresh command AFTER feedback. Selection, ramp and final
        # validation share one critical section. CAN transactions stay outside.
        with self.lock:
            self._expire_locked(time.monotonic())
            if elapsed_ns is not None:
                tick_ns = time.monotonic_ns()
                stamp, target_seq = self.cmd_t, self.target_seq
                new = self._ramp_locked(elapsed_ns)
            now = time.monotonic()
            self._expire_locked(now)
            barrier = self.brake_generation
            braking = barrier != self.brake_sent
            if tick_ns is None:
                tick_ns = time.monotonic_ns()
                target_seq = self.target_seq
            reason = "target"
            if braking:
                reason = "brake"
            elif not self.want_armed or self.stop_pending or self.estop or self.fault or not self.armed or not self.online:
                reason = "interlock"
            elif now - stamp >= CMD_TIMEOUT:
                reason = "expired"
            elif self.scan_deadline is not None and now >= self.scan_deadline:
                reason = "scan_deadline"
            elif target_seq is None or stamp != self.cmd_t or target_seq != self.target_seq:
                reason = "superseded"
            if reason != "target":
                target_seq = None
            elif self.v == self.w == 0:
                reason = "zero"
            if reason != "target":
                new = [0.0, 0.0]
                self.ramp_carry = [0.0, 0.0]
            command = self.cmd_seq
            requested = (self.v, self.w)
        write_ns = None
        send = braking or new != self.cur or now - last_send > .25
        self.output_history.add("tick", tick_ns, command, target_seq, reason, *requested, *new,
                         send, self.control_ticks, self.skipped_slots)
        if send:
            drive.set_rpm(round(new[0]) * CFG["left_sign"], round(new[1]) * CFG["right_sign"])
            write_ns = time.monotonic_ns()
            last_send = now
        with self.lock:
            self.brake_sent = barrier
            self.cur = new
            # Store only the first processed tick, even when ramping, refreshing
            # unchanged RPM, or a new command arrived during the driver write.
            if target_seq is not None and target_seq != self.output_cmd_seq:
                self.output_cmd_seq = target_seq
                self.output_tick_ns = tick_ns
                self.output_write_ns = write_ns
        return last_send

    def _wheel_interval(self, slot_ns):
        return WHEEL_BACKOFF if slot_ns < self.feedback_backoff_ns else WHEEL_INTERVAL

    def _poll_feedback(self, drive, now, last_tick, slot_ns=None):
        # Use scheduled slots for cadence, actual times for safety and sample age.
        # A few microseconds of early/late wake-up must not cost a whole tick.
        if slot_ns is None:
            slot_ns = round(now * 1e9)
        self.feedback_timing = None
        confirming = self.stop_pending and not self.armed
        full_status = confirming or self.status_due_ns is None or slot_ns >= self.status_due_ns
        if not full_status and (not self.armed or slot_ns < self.wheels_due_ns):
            return
        if self.armed and self.stop_pending:
            return
        if self.armed and now - last_tick > MAX_LOOP_GAP - SDO_TIMEOUT:
            raise TimeoutError("Drive feedback delayed")
        self.wheels_due_ns = slot_ns + round(self._wheel_interval(slot_ns) * 1e9)
        # The voltage display can wait for the midpoint between fault polls.
        # Never add a feedback slot, delay a fault read or double up to catch up.
        voltage = (not self.armed if full_status else
                   self.voltage_due_ns is not None and slot_ns >= self.voltage_due_ns)
        before = time.monotonic_ns()
        left, right = drive.status()
        status_at = time.monotonic_ns()
        # Keep the original slow health poll. While armed, sample
        # the status word and wheel pair more often on this same
        # CAN thread. Never stack several transport timeout windows.
        def read(index, sub):
            if self.armed and self.stop_pending:
                raise _StopPending
            if self.armed and time.monotonic() - last_tick > MAX_LOOP_GAP - SDO_TIMEOUT:
                raise TimeoutError("Drive feedback delayed")
            return drive.read(index, sub)
        try:
            if full_status:
                self.status_due_ns = slot_ns + round(STATUS_INTERVAL * 1e9)
                self.voltage_due_ns = slot_ns + round(STATUS_INTERVAL * 1e9 / 2)
                fault = int.from_bytes(read(0x603F, 0), "little")
            if voltage:
                volts = int.from_bytes(read(0x2035, 0)[:2], "little") / 100.0
                if not full_status:
                    self.voltage_due_ns = None
            health_at = time.monotonic_ns()
            rpm_stamp_ms = time.time_ns() // 1_000_000
            rpm_at = time.monotonic()
            actual_left = struct.unpack("<i", read(0x606C, 1))[0] / 10.0
            left_at = time.monotonic_ns()
            actual = [actual_left, struct.unpack("<i", read(0x606C, 2))[0] / 10.0]
            self.feedback_timing = (before, status_at, health_at, left_at,
                                    time.monotonic_ns(), full_status, voltage)
        except _StopPending:
            return
        with self.lock:
            self.online = True
            if voltage:
                # health_at was captured just after the voltage read, before wheel I/O.
                sample_at = health_at / 1e9
                # An overdue poll must not mask an expired battery watchdog.
                self._battery_guard_locked(sample_at)
                self.battery.observe(volts, sample_at, parked=not (self.armed or self.want_armed)
                                     and not any(actual) and not ((left | right) & 4))
                self._battery_guard_locked(sample_at)
            if full_status:
                self.fault = fault
            self.estop = bool((left | right) & 0x8000)
            self.actual = [actual[0] * CFG["left_sign"], actual[1] * CFG["right_sign"]]
            self.rpm_stamp_ms = rpm_stamp_ms
            self.rpm_at = rpm_at
            self.rpm_sample_id += 1
            if confirming and not self.want_armed:
                disabled = all((word & 4) == 0 for word in (left, right))
                if disabled and actual == [0.0, 0.0]:
                    self.stop_pending = False
                    self.stopped.set()
                elif not disabled:
                    raise RuntimeError("Disable not confirmed")
            if self.message in ("starting", "motor driver not answering"):
                self.message = "ready"
        if self.armed and (self.estop or self.fault or (left & 0x6F) != 0x27 or (right & 0x6F) != 0x27):
            self.stop("E-stop pressed" if self.estop else "motor driver dropped out")

    # ---- control loop ------------------------------------------------------
    def run(self):
        drive = None
        last_send = idle_since = 0.0
        last_tick = time.monotonic()
        period_ns = round(TICK * 1e9)
        slot_ns = last_ramp_ns = time.monotonic_ns()
        while True:
            try:
                # Account for scheduler oversleep as well as slow CAN transactions.
                missed = max(0, time.monotonic_ns() - slot_ns) // period_ns
                slot_ns += missed * period_ns
                self.skipped_slots += missed
                if drive is None:
                    drive = Zlac(CFG["can_interface"], CFG["node_id"])
                    drive.output_history = self.output_history
                    drive.disable()
                    self.cur = [0.0, 0.0]
                now = time.monotonic()
                if self.stop_pending and self.armed:
                    drive.disable()
                    self.armed = False
                    self.cur = [0.0, 0.0]
                armed_at_start = self.armed
                self._poll_feedback(drive, now, last_tick, slot_ns)

                # Polling and enabling can block. Never reuse a pre-I/O timestamp.
                now = time.monotonic()
                if self.armed and now - last_tick > MAX_LOOP_GAP:
                    self.stop("Drive loop delayed")
                with self.lock:
                    self._battery_guard_locked(now)
                    want = self.want_armed
                if want and not self.armed:
                    drive.enable()
                    self.armed = True
                    idle_since = time.monotonic()
                    last_ramp_ns = time.monotonic_ns()
                    self.ramp_carry = [0.0, 0.0]
                    with self.lock:
                        if self.want_armed:
                            self.message = "armed"
                now = time.monotonic()
                with self.lock:
                    expired = self.scan_deadline is not None and (
                        now >= self.scan_deadline or
                        (self.w != 0 and now - self.cmd_t >= CMD_TIMEOUT))
                if expired:
                    self.stop("Scan deadline expired")
                with self.lock:
                    self._expire_locked(time.monotonic())
                    want = self.want_armed
                if not want and self.armed:
                    drive.disable()
                    self.armed = False
                    self.cur = [0.0, 0.0]
                if self.armed:
                    ramp_ns = time.monotonic_ns()
                    elapsed_ns = min(period_ns, max(0, ramp_ns - last_ramp_ns))
                    last_ramp_ns = ramp_ns
                    last_send = self._send_output(drive, None, None, last_send, elapsed_ns=elapsed_ns)
                    if any(abs(x) > 0.5 for x in self.cur):
                        idle_since = now
                    elif now - idle_since > IDLE_DISARM:
                        self.stop("auto-stopped after standing still")
                watchdog_tick()
                self.control_ticks += 1
                last_tick = time.monotonic()
                finished_ns = time.monotonic_ns()
                due_ns = next_slot_ns(slot_ns, finished_ns, period_ns)
                skipped = (due_ns - slot_ns) // period_ns - 1
                self.skipped_slots += skipped
                # Never add work to catch up. If armed I/O ran past a slot,
                # use the former feedback rate for two health windows. The
                # next scheduled read still runs. The first enable includes
                # deliberate delays, so it is excluded from this accounting.
                if skipped and armed_at_start and self.armed:
                    self.feedback_overruns += 1
                    # Publish a completed record only on a miss. The clock
                    # includes time off CPU, not just bus transaction time.
                    detail = dict(slot_ns=slot_ns, skipped=skipped,
                                  elapsed_us=(finished_ns-slot_ns)//1000)
                    if self.feedback_timing:
                        start, status, health, left, right, faults, voltage = self.feedback_timing
                        detail.update(fault_poll=faults, voltage_poll=voltage,
                                      before_us=(start-slot_ns)//1000, status_us=(status-start)//1000,
                                      health_us=(health-status)//1000, left_us=(left-health)//1000,
                                      right_us=(right-left)//1000, after_us=(finished_ns-right)//1000)
                    self.last_feedback_overrun = detail
                    self.feedback_backoff_ns = due_ns + round(2 * STATUS_INTERVAL * 1e9)
                slot_ns = due_ns
                while (remaining_ns := slot_ns - time.monotonic_ns()) > 0:
                    time.sleep(remaining_ns / 1e9)
            except Exception as exc:
                # Revoke ownership and attempt both outputs even if the first fails.
                self.stop("Drive I/O fault")
                print("Drive loop fault:", repr(exc), flush=True)
                if drive is not None:
                    try:
                        drive.set_rpm(0, 0)
                    except Exception as error:
                        print("Zero output failed:", repr(error), flush=True)
                    try:
                        drive.write(0x6040, 0, struct.pack("<H", 6), 0x2B)
                    except Exception as error:
                        print("Disable failed:", repr(error), flush=True)
                self.armed = False
                self.cur = [0.0, 0.0]
                with self.lock:
                    self.online = False
                    self.battery.interrupt()
                    self.want_armed = False
                    self.web_arm_session = None
                    self.message = "motor driver not answering" if isinstance(exc, (TimeoutError, OSError, can.CanError)) else str(exc)
                try:
                    if drive is not None:
                        drive.bus.shutdown()
                except Exception:
                    pass
                drive = None
                # Without a successful tick systemd also runs ExecStopPost.
                time.sleep(.1)
                slot_ns = time.monotonic_ns()


CTRL = Controller()


class Led:
    """On/off switch for the LED strip. Talks to the led.py helper over a pipe
    and restarts the helper if it has died."""

    def __init__(self):
        self.lock = threading.Lock()
        self.proc = None
        self.on = False
        self.pattern = CFG["led"]["pattern"]
        self.colour = CFG["led"]["colour"]

    def _send(self, line):
        c = CFG["led"]
        for _ in range(2):
            try:
                if self.proc is None or self.proc.poll() is not None:
                    self.proc = subprocess.Popen(
                        [c["python"], os.path.join(HERE, "led.py"), c["pin"], str(c["count"]), str(c["brightness"])],
                        stdin=subprocess.PIPE, text=True)
                self.proc.stdin.write(line + "\n")
                self.proc.stdin.flush()
                return True
            except (OSError, ValueError):
                self.proc = None
        return False

    def set(self, on=None, pattern=None, colour=None):
        c = CFG["led"]
        with self.lock:
            on = self.on if on is None else bool(on)
            pattern = pattern if pattern in c["patterns"] else self.pattern
            colour = colour if colour in c["colours"] else self.colour
            line = "%s %d %d %d" % ((pattern,) + tuple(c["colours"][colour])) if on else "off"
            if self._send(line):
                self.on, self.pattern, self.colour = on, pattern, colour

    def toggle(self):
        self.set(on=not self.on)

    def next_colour(self):
        names = list(CFG["led"]["colours"])
        i = names.index(self.colour) if self.colour in names else -1
        self.set(on=True, colour=names[(i + 1) % len(names)])

    def snapshot(self):
        c = CFG["led"]
        return {"on": self.on, "pattern": self.pattern, "colour": self.colour,
                "patterns": c["patterns"], "colours": c["colours"]}


LED = Led()


def gamepad_loop():
    """Drive from a gamepad paired to the Pi. Left stick or d-pad drives;
    which buttons arm/stop/change speed/lights is set in CFG["remote"]."""
    try:
        import evdev
        from evdev import ecodes as e
    except ImportError:
        return
    rc = CFG["remote"]
    arm_keys = {getattr(e, n) for n in rc["arm"]}
    stop_keys = {getattr(e, n) for n in rc["stop"]}
    up_keys = {getattr(e, n) for n in rc["faster"]}
    down_keys = {getattr(e, n) for n in rc["slower"]}
    led_keys = {getattr(e, n) for n in rc.get("led", [])}
    led_next_keys = {getattr(e, n) for n in rc.get("led_next", [])}
    hats = {"ABS_X": "ABS_HAT0X", "ABS_Y": "ABS_HAT0Y"}

    def axis(spec):
        name, sign = spec[:-1], (-1.0 if spec.endswith("-") else 1.0)
        return getattr(e, name), getattr(e, hats.get(name, name)), sign

    fwd_axis, fwd_hat, fwd_sign = axis(rc["forward"])
    turn_axis, turn_hat, turn_sign = axis(rc["right"])
    while True:
        dev = None
        for path in evdev.list_devices():
            try:
                d = evdev.InputDevice(path)
                caps = d.capabilities()
                if e.EV_ABS in caps and e.BTN_SOUTH in caps.get(e.EV_KEY, []):
                    dev = d
                    break
                d.close()
            except OSError:
                continue
        if dev is None:
            with CTRL.lock:
                CTRL.remote = None
            time.sleep(2.0)
            continue
        with CTRL.lock:
            CTRL.remote = dev.name
        info = {code: ai for code, ai in dev.capabilities().get(e.EV_ABS, [])}
        axes = {}

        def norm(code):
            ai = info.get(code)
            if ai is None or code not in axes:
                return 0.0
            mid = (ai.max + ai.min) / 2.0
            half = (ai.max - ai.min) / 2.0 or 1.0
            x = (axes[code] - mid) / half
            return 0.0 if abs(x) < 0.15 else x

        try:
            while True:
                ev = dev.read_one()
                while ev is not None:
                    if ev.type == e.EV_ABS:
                        axes[ev.code] = ev.value
                    elif ev.type == e.EV_KEY and ev.value == 1:
                        if ev.code in stop_keys:
                            CTRL.stop("stopped from remote")
                        elif ev.code in arm_keys:
                            CTRL.arm()
                        elif ev.code in up_keys:
                            CTRL.set_level(CTRL.level + 1)
                        elif ev.code in down_keys:
                            CTRL.set_level(CTRL.level - 1)
                        elif ev.code in led_keys:
                            LED.toggle()
                        elif ev.code in led_next_keys:
                            LED.next_colour()
                    ev = dev.read_one()
                v = fwd_sign * (norm(fwd_axis) or norm(fwd_hat))
                w = turn_sign * (norm(turn_axis) or norm(turn_hat))
                CTRL.command("remote", v, w)
                time.sleep(0.05)
        except OSError:
            CTRL.command("remote", 0, 0)
            time.sleep(1.0)


with open(os.path.join(HERE, "page.html"), "rb") as fh:
    PAGE = fh.read()


def _pin_ok(data):
    return not CFG["pin"] or str(data.get("pin", "")) == str(CFG["pin"])


def _command_reply(controller, data, *, local, private=False):
    source = "web:" + str(data.get("id", "?"))[:12]
    battery_braked = False
    if any(k in data for k in ("follow", "start_follow", "end_follow")):
        if not local:
            return 403, {"error": "Follow commands require the local dashboard"}
        mine = controller.follow_command(source, data)
    else:
        v, w = data.get("v", 0), data.get("w", 0)
        if private:
            # Only motor_reply, under the controller lock, can grant this.
            # The HTTP handler (including localhost) never sets private.
            identity = data.get("id")
            session = data.get("arm_session") if isinstance(identity, str) and 0 < len(identity) <= 12 else None
            home = data.get("battery_home", False)
            mine = controller.command(source, v, w, private_session=session, battery_home=home)
            battery_braked = mine and (v or w) and home is False and controller.battery.latch == "reserve"
        else:
            mine = controller.command(source, v, w)
    # Local command consumers never use the display's LED palette. Keep
    # complete ownership, session, drive and feedback state in every reply.
    snap = controller.snapshot(display=not local)
    snap["mine"] = mine
    if battery_braked:
        snap["battery_braked"] = True
    return 200, snap


def motor_reply(controller, request, received_ns):
    """Admit a single local request with an absolute same-host deadline."""
    if not isinstance(request, dict) or type(request.get("expires_ns")) is not int:
        return 400, {"error": "bad request"}
    path, data = request.get("path"), request.get("data")
    if path == "/outputs":
        if (not isinstance(data,dict) or type(data.get("after")) is not int
                or not 0 <= data["after"] < 2**63):
            return 400, {"error": "Invalid history cursor"}
        return 200, controller.output_history.page(data["after"])
    if path == "/cmd":
        if not isinstance(data, dict):
            return 400, {"error": "bad request"}
        if not _pin_ok(data):
            return 403, {"error": "wrong PIN"}
    elif path != "/status":
        return 404, {"error": "not found"}
    elif data is not None:
        return 400, {"error": "bad request"}
    with controller.lock:
        locked_ns = time.monotonic_ns()
        if path == "/status":
            code, body = 200, controller.snapshot()
        else:
            # Never discard a brake or token revocation merely because the
            # sender timed out. All requests still pass the normal owner gates.
            if (data.get("v") or data.get("w")) and data.get("end_follow") is not True:
                if locked_ns >= request["expires_ns"]:
                    if "follow" in data:
                        # Apply the sequenced lease's stale-frame rule too.
                        # This retires a matching sequence without admitting
                        # motion or letting an older in-flight frame resume it.
                        controller.follow_command("web:" + str(data.get("id", "?"))[:12],
                                                  dict(data, deadline_ms=0))
                    return 408, {"error": "Drive command expired"}
                if (received_ns < max(controller.last_stop_ns, controller.cmd_accepted_ns) or
                        ("arm_session" in data and data["arm_session"] != controller.web_arm_session)):
                    return 409, {"error": "Drive command superseded"}
            code, body = _command_reply(controller, data, local=True, private=True)
        body.update(motor_received_ns=received_ns, motor_lock_ns=locked_ns,
                    cmd_seq=controller.cmd_seq, cmd_accepted_ns=controller.cmd_accepted_ns,
                    output_cmd_seq=controller.output_cmd_seq, output_tick_ns=controller.output_tick_ns,
                    output_write_ns=controller.output_write_ns)
        return code, body


class MotorHandler(socketserver.StreamRequestHandler):
    def handle(self):
        try:
            while True:
                raw = self.rfile.readline(MAX_MOTOR_REQUEST + 1)
                received_ns = time.monotonic_ns()
                if not raw:
                    return
                if len(raw) > MAX_MOTOR_REQUEST or not raw.endswith(b"\n"):
                    self.wfile.write(b'{"code":400,"body":{"error":"bad request"}}\n')
                    return
                try:
                    request = json.loads(raw.decode("utf-8"))
                    code, body = motor_reply(self.server.controller, request, received_ns)
                except (ValueError, OverflowError, RecursionError, TypeError):
                    code, body = 400, {"error": "bad request"}
                if code == 200 and request.get("path") == "/cmd":
                    body["motor_ready_ns"] = time.monotonic_ns()
                self.wfile.write(json.dumps({"code": code, "body": body}, separators=(",", ":")).encode() + b"\n")
        except OSError:
            # A failed reply is never retried. The command watchdog continues
            # independently of this connection.
            return


def _peer_uid(sock):
    if hasattr(socket, "SO_PEERCRED"):
        peer = sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize("iII"))
        return struct.unpack("iII", peer)[1]
    if hasattr(socket, "LOCAL_PEERCRED"):  # BSD xucred
        peer = sock.getsockopt(getattr(socket, "SOL_LOCAL", 0), socket.LOCAL_PEERCRED, 128)
        return struct.unpack_from("II", peer)[1]
    raise OSError("No local peer credential support")


class MotorServer(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    """Private local control channel. No arming, speed or session management."""
    request_queue_size = 48
    daemon_threads = True

    def __init__(self, controller, path=MOTOR_SOCKET):
        self.controller = controller
        self._slots = threading.BoundedSemaphore(self.request_queue_size)
        self._identity = None
        super().__init__(path, MotorHandler)

    def server_bind(self):
        path = self.server_address
        parent = os.path.dirname(path)
        os.makedirs(parent, mode=0o700, exist_ok=True)
        info = os.lstat(parent)
        if not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid():
            raise PermissionError("Unsafe motor socket directory")
        os.chmod(parent, 0o700)
        if os.path.lexists(path):
            info = os.lstat(path)
            if not stat.S_ISSOCK(info.st_mode) or info.st_uid != os.geteuid():
                raise PermissionError("Unsafe motor socket path")
            # A crashed process can leave a socket. Never steal a live one.
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
                probe.settimeout(.05)
                try:
                    probe.connect(path)
                except ConnectionRefusedError:
                    if not os.path.samestat(info, os.lstat(path)):
                        raise
                    os.unlink(path)
                else:
                    raise FileExistsError("Motor socket in use")
        super().server_bind()
        self._identity = os.lstat(path)
        os.chmod(path, 0o600)

    def server_close(self):
        super().server_close()
        if self._identity is not None:
            try:
                if os.path.samestat(self._identity, os.lstat(self.server_address)):
                    os.unlink(self.server_address)
            except FileNotFoundError:
                pass
            self._identity = None

    def verify_request(self, request, client_address):
        try:
            return _peer_uid(request) == os.geteuid()
        except (OSError, struct.error):
            return False

    def process_request(self, request, client_address):
        if not self._slots.acquire(blocking=False):
            return self.shutdown_request(request)
        try:
            super().process_request(request, client_address)
        except Exception:
            self._slots.release()
            raise

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self._slots.release()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def _send(self, code, body, ctype="application/json"):
        if not isinstance(body, bytes):
            body = json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.split("?")[0] == "/status":
            self._send(200, CTRL.snapshot())
        elif self.path.split("?")[0] in ("/", "/index.html"):
            self._send(200, PAGE, "text/html; charset=utf-8")
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        try:
            n = int(self.headers.get("Content-Length", 0))
            data = json.loads(self.rfile.read(n) or b"{}") if n < 4096 else {}
        except (ValueError, json.JSONDecodeError):
            return self._send(400, {"error": "bad request"})
        if self.path == "/stop":                      # stop never needs a PIN
            CTRL.stop("stopped")
            confirmed = CTRL.stopped.wait(.22)
            snap = CTRL.snapshot()
            if not confirmed or snap["armed"] or not snap["online"] or snap["rpm"] != [0, 0]:
                return self._send(503, {"error": "Stop not confirmed"})
            return self._send(200, snap)
        if not _pin_ok(data):
            return self._send(403, {"error": "wrong PIN"})
        if self.path == "/cmd":
            return self._send(*_command_reply(CTRL, data, local=self.client_address[0] == "127.0.0.1"))
        if self.path == "/arm":
            local = self.client_address[0] == "127.0.0.1"
            # The deployed map sweep sends a local empty arm request.
            if CTRL.arm(dashboard=local and data.get("dashboard") is True,
                        scan=local and data == {}) is False:
                return self._send(409, {"error": "Drive not ready"})
        elif self.path == "/speed":
            CTRL.set_level(data.get("level", 0))
        elif self.path == "/led":
            LED.set(data.get("on"), data.get("pattern"), data.get("colour"))
        else:
            return self._send(404, {"error": "not found"})
        self._send(200, CTRL.snapshot())


def main():
    motor_server = MotorServer(CTRL)
    CTRL.start()
    if CFG["led"].get("on_at_start"):
        LED.set(on=True)
    threading.Thread(target=gamepad_loop, daemon=True).start()
    server = ThreadingHTTPServer(("0.0.0.0", CFG["port"]), Handler)
    server.daemon_threads = True
    threading.Thread(target=motor_server.serve_forever, args=(.05,), daemon=True).start()
    try:
        server.serve_forever()
    finally:
        CTRL.stop("service stopping")
        motor_server.shutdown()
        motor_server.server_close()
        time.sleep(0.3)


if __name__ == "__main__":
    main()

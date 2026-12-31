"""Run both controller loops in virtual time. No real CAN, config, network or threads."""
import importlib.util
import json
import sys
from pathlib import Path
from statistics import mean, median
from types import SimpleNamespace
from unittest.mock import patch, mock_open


ROOT = Path(__file__).resolve().parents[1]
MS = 1_000_000


def load():
    path = ROOT / 'botdrive.py'
    spec = importlib.util.spec_from_file_location('sim_drive', path)
    mod = importlib.util.module_from_spec(spec)
    with patch.object(sys, 'path', [str(ROOT), *sys.path]), \
            patch.dict('sys.modules', {'can': SimpleNamespace(CanError=OSError)}), \
            patch('builtins.open', mock_open(read_data=b'{}')):
        spec.loader.exec_module(mod)
    mod.CFG.update(speed_levels_rpm=[20, 40, 100])
    return mod


class Done(BaseException):
    pass


class Harness:
    """Execute the actual Controller.run synchronously against a deterministic fake driver."""
    def __init__(self, hz=20, jitter=True, work=True, moving=True):
        self.clock = 10_000 * MS
        self.mod = load()
        self.mod.TICK = 1 / hz
        self.mod.time = self
        self.mod.Zlac = lambda *_: self
        self.mod.watchdog_tick = self.watchdog
        self.c = self.mod.Controller()
        self.c.set_level(2)
        self.jitter = jitter
        self.work = work
        self.moving = moving
        self.auto_command = moving
        self.feedback = []
        self.full = []
        self.starts = []
        self.outputs = []
        self.ticks = []
        self.sleeps = []
        self.shutdowns = []
        self.bus = self
        self.enabled = False
        self.volts = 26.8
        self.on_tick = self.on_read = self.on_sleep = self.on_write = lambda: None
        self.on_enable = lambda: None
        poll_feedback = self.c._poll_feedback

        def poll(*args):
            self.starts.append(self.clock)
            poll_feedback(*args)
        self.c._poll_feedback = poll

    def monotonic_ns(self):
        return self.clock

    def monotonic(self):
        return self.clock / 1e9

    def time_ns(self):
        return self.clock + 1_700_000_000_000_000_000

    def sleep(self, delay):
        self.sleeps.append(delay)
        self.clock += round(delay * 1e9)
        if self.jitter:
            self.clock += [40, 120, 510, 65, 200, 850, 110, 45, 250, 120][len(self.sleeps) % 10] * 1000
        self.on_sleep()

    def cost(self, ns):
        if self.work:
            self.clock += ns

    def status(self):
        self.cost(850_000)
        return (0x27, 0x27) if self.enabled else (0x1421, 0x1421)

    def read(self, index, sub):
        if index == 0x606C and sub == 1:
            self.feedback.append(self.clock)
        if index == 0x603F:
            self.full.append(self.clock)
        self.on_read()
        self.cost(850_000)
        return (round(self.volts * 100) if index == 0x2035 else 0).to_bytes(4, "little")

    def set_rpm(self, left, right):
        self.outputs.append((self.clock, left, right))
        self.on_write()
        self.cost(320_000)

    def write(self, *_):
        self.enabled = False

    def shutdown(self):
        self.shutdowns.append(self.clock)

    def disable(self):
        self.set_rpm(0, 0)
        self.enabled = False

    def enable(self):
        self.on_enable()
        self.enabled = True

    def watchdog(self):
        self.ticks.append(self.clock)
        if self.moving and len(self.ticks) == 1:
            assert self.c.arm(dashboard=True) is not False
        if self.auto_command:
            assert self.c.command('remote', 1, 0)
        self.on_tick()
        self.cost(900_000)
        if len(self.ticks) >= self.limit:
            raise Done

    def run(self, ticks):
        self.limit = ticks
        try:
            self.c.run()
        except Done:
            return self


def distribution(times):
    intervals = sorted((b-a) / MS for a, b in zip(times, times[1:]))
    return {'count': len(times), 'hz': round(1000/mean(intervals), 3),
            'median_ms': round(median(intervals), 3),
            'p95_ms': round(intervals[(95*len(intervals)-1)//100], 3),
            'max_ms': round(max(intervals), 3)}


def benchmark():
    report = {}
    for label, hz in [('control_20', 20),
                                ('control_40', 40)]:
        h = Harness(hz=hz).run(120 * hz + 1)
        report[label] = dict(loop=distribution(h.starts), wheel=distribution(h.feedback),
                             health=distribution(h.full))
    return report


if __name__ == '__main__':
    print(json.dumps(benchmark(), indent=2))

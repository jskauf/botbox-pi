"""Measure the host Python scheduler with a simulated CAN driver. No robot I/O."""
import json
import platform
import time

from bench_motor import Harness, distribution


class HostHarness(Harness):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.mod.time = time

    @property
    def clock(self):
        return time.monotonic_ns()

    @clock.setter
    def clock(self, _):
        # The parent initializes a virtual clock. Use the host clock exclusively.
        pass

    def cost(self, ns):
        time.sleep(ns / 1e9)


def main():
    print(json.dumps({
        "environment": f"{platform.system()} {platform.machine()} Python {platform.python_version()}",
        "source": "host monotonic time with simulated driver and watchdog latency",
        "cases": {
            label: describe(HostHarness(hz=hz).run(8 * hz + 1))
            for label, hz in [('control_20', 20),
                                      ('control_40', 40)]
        }
    }, indent=2))


def describe(h):
    return dict(loop=distribution(h.starts), wheel=distribution(h.feedback),
                health=distribution(h.full))


if __name__ == '__main__':
    main()

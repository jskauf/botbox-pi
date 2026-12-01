#!/usr/bin/env python3
"""LED strip helper for botdrive. Runs under robot-venv (the Pi 5 NeoPixel
driver lives there, not in the system Python) and takes one command per line
on stdin:
    off
    <pattern> R G B        pattern = solid | breathe | blink | chase | rainbow
Run: led.py <board pin, e.g. D5> <pixel count> <brightness 0..1>
"""
import math
import sys
import threading
import time

import board
import neopixel

pin, N, brightness = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
pixels = neopixel.NeoPixel(getattr(board, pin), N, brightness=brightness,
                           auto_write=False, pixel_order=neopixel.GRB)
state = {"pattern": "off", "rgb": (0, 0, 0), "dirty": True}


def reader():
    for line in sys.stdin:
        parts = line.split()
        if not parts:
            continue
        try:
            rgb = tuple(max(0, min(255, int(x))) for x in parts[1:4]) if len(parts) >= 4 else state["rgb"]
            state.update(pattern=parts[0], rgb=rgb, dirty=True)
        except ValueError:
            pass
    state.update(pattern="quit", dirty=True)


def wheel(p):
    p %= 256
    if p < 85:
        return 255 - p * 3, p * 3, 0
    if p < 170:
        p -= 85
        return 0, 255 - p * 3, p * 3
    p -= 170
    return p * 3, 0, 255 - p * 3


def scale(rgb, k):
    return tuple(int(c * k) for c in rgb)


threading.Thread(target=reader, daemon=True).start()
t0 = time.monotonic()
while True:
    pat, rgb = state["pattern"], state["rgb"]
    t = time.monotonic() - t0
    try:
        if pat == "quit":
            break
        if pat in ("off", "solid"):
            if state["dirty"]:
                state["dirty"] = False
                pixels.fill(rgb if pat == "solid" else (0, 0, 0))
                pixels.show()
            time.sleep(0.05)
            continue
        if pat == "breathe":
            pixels.fill(scale(rgb, 0.08 + 0.92 * (0.5 - 0.5 * math.cos(t * 2 * math.pi / 3.0))))
        elif pat == "blink":
            pixels.fill(rgb if int(t * 2) % 2 == 0 else (0, 0, 0))
        elif pat == "chase":
            head = (t * 14) % N
            for i in range(N):
                d = (head - i) % N
                pixels[i] = scale(rgb, max(0.0, 1.0 - d / 5.0))
        elif pat == "rainbow":
            for i in range(N):
                pixels[i] = wheel(int(i * 256 / N + t * 80))
        else:
            pixels.fill((0, 0, 0))
        pixels.show()
    except Exception as exc:
        print("led:", exc, file=sys.stderr, flush=True)
        time.sleep(0.5)
    time.sleep(0.03)

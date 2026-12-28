"""The ticking for the drop: it says when to let go of the ball so that it lands in step with the swinging paddle.

    t = Ticks(folder, every)     # makes the whole track (s between ticks) and plays it from start(); began: time.perf_counter() of its first sample, to a few ms
    t.start(seconds); t.stop()

The track runs on by itself, so the control loop never has to beep on time. What is left (the loudspeaker's own delay, how late the person lets go) is the same for every ball and learned from
where the balls land against the swing (Bouncer.off_beat): the swing is moved, not the ticks."""
from __future__ import annotations

import time
import wave
from pathlib import Path

import numpy as np

RATE = 44100


def track(every, seconds, loud=.8, rate=RATE):
    """three soft ticks and a high one, the high one is the moment to let go: tick, tick, tick, TOCK -> int16 samples. every: s from one high tick to the next"""
    x = np.zeros(int(seconds * rate) + rate); n = int(.03 * rate); k = np.arange(n) / rate; i = 0
    for i in range(int(seconds / every * 4)):
        high = i % 4 == 0; a = int(round(i * every / 4 * rate)); x[a:a + n] += (1.0 if high else .28) * np.exp(-k / (.008 if high else .004)) * np.sin(2 * np.pi * (1760 if high else 880) * k)
    return (np.clip(x * loud, -1, 1) * 32767).astype(np.int16)


class Ticks:
    def __init__(self, folder, every, seconds, loud=.8):
        self.file = Path(folder) / "ticks.wav"; self.every = every; self.began = None
        with wave.open(str(self.file), "wb") as w:
            w.setnchannels(1); w.setsampwidth(2); w.setframerate(RATE); w.writeframes(track(every, seconds, loud).tobytes())
        from AppKit import NSSound
        self.s = NSSound.alloc().initWithContentsOfFile_byReference_(str(self.file), True)

    def start(self):
        if not self.s.play():
            raise RuntimeError("the ticks cannot be played")
        got = []; t = time.perf_counter()
        while time.perf_counter() - t < .8:              # where the track is by now -> when it began
            a = time.perf_counter(); p = self.s.currentTime(); b = time.perf_counter()
            if p > .05:
                got.append((a + b) / 2 - p)
            time.sleep(.01)
        if not got:
            raise RuntimeError("the ticks do not start")
        self.began = float(np.median(got)); self.spread = float(np.ptp(got)); return self.began

    def stop(self):
        self.s.stop()

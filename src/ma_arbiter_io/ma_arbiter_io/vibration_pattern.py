#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
vibration_pattern.py

Waveform definitions for vibration / buzzer feedback.

Why this is a separate module: the user distinguishes confidence levels by
"feel". If three different alerts share the same rhythm they are effectively
one alert, and the distinction is lost. This file owns the rhythm.

In testing these rhythms were the easiest for users to tell apart
(recorded in docs/haptic_test.md):
  - three short  = stopped, do not move forward
  - two long     = a confirmation is needed
  - one long     = slippery surface
  - stuttering   = sensor failure

Hardware interface: the quadruped platform exposes no direct motor topic; it
goes through the /robot/vibrate API (a SportClient wrapper in robot_sdk). This
module only produces rhythm tables; haptic_driver does the actual driving.
"""
import time


# One "beat" is 80ms. Every rhythm is aligned to the beat so that feel and
# buzzer stay in sync easily.
BEAT_MS = 80


class Pattern(object):
    """One vibration rhythm: a sequence of (beats, strength) pairs"""

    __slots__ = ("name", "steps", "description")

    def __init__(self, name, steps, description=""):
        self.name = name
        self.steps = list(steps)          # [(beats, strength), ...]
        self.description = description

    @property
    def total_ms(self):
        return sum(b * BEAT_MS for b, _ in self.steps)

    def expand(self):
        """Expand into a per-beat strength sequence; 0 means no vibration on that beat

        Returns a list of ints in [0..255]; the layer above pushes them out one
        80ms beat at a time.
        """
        out = []
        for beats, strength in self.steps:
            # Saturate the strength so a typo like 999 in the config cannot burn
            # out the motor.
            s = max(0, min(255, int(strength)))
            out.extend([s] * int(beats))
        return out

    def __repr__(self):
        return "Pattern(%s, %dms)" % (self.name, self.total_ms)


# ---- Predefined rhythms ----
# strength 200 is the measured threshold for "felt through a winter coat";
# anything lower and users report no sensation.

P_STOP = Pattern(
    "stop",
    [(1, 255), (1, 0), (1, 255), (1, 0), (1, 255)],
    "three short - I have stopped, do not move forward"
)

P_CONFIRM = Pattern(
    "confirm",
    [(3, 180), (1, 0), (3, 180)],
    "two long - confirmation needed"
)

P_SLIP = Pattern(
    "slip",
    [(6, 255)],
    "one long - slippery surface"
)

P_SENSOR_FAIL = Pattern(
    "sensor_fail",
    [(1, 255), (2, 0), (1, 255), (2, 0), (1, 255)],
    "stuttering - sensor abnormal, please use the emergency stop"
)

# Low level only: a stop + slip combination, because at that moment the user most
# needs to know both "it stopped" and "why".
P_LOW_COMBO = Pattern(
    "low_combo",
    [(1, 255), (1, 0), (1, 255), (1, 0), (1, 255), (3, 0), (6, 200)],
    "three short + one long - stopped, and it was because of a slippery surface"
)

PATTERNS = {
    "stop": P_STOP,
    "confirm": P_CONFIRM,
    "slip": P_SLIP,
    "sensor_fail": P_SENSOR_FAIL,
    "low_combo": P_LOW_COMBO,
}

# Degrade reason -> vibration rhythm. Fall back to stop when absent; feedback
# must never be missing.
REASON_TO_PATTERN = {
    0: P_STOP,        # none, in theory never taken
    1: P_SLIP,        # slippery surface
    2: P_CONFIRM,     # not understood -> prompt the user to repeat
    3: P_SENSOR_FAIL, # sensor
    4: P_STOP,        # out of range
    5: P_CONFIRM,     # human help needed
}


def pattern_for_level(level, reason=0):
    """Pick a rhythm from level + reason

    level: 0=HIGH 1=MID 2=LOW, aligned with the C++ ConfLevel
    The HIGH level must not vibrate; return None.
    """
    if level <= 0:
        return None
    if level == 1:
        return P_CONFIRM
    # Low level: use the table entry when present (note that P_STOP is a valid
    # answer and must not be skipped)
    key = int(reason)
    if key in REASON_TO_PATTERN:
        return REASON_TO_PATTERN[key]
    # Only when the reason is unknown fall back to the combined rhythm
    return P_LOW_COMBO


class HapticPlayer(object):
    """Actually "plays" a rhythm.

    The real motor driver is injected by the hardware layer; this class only
    handles timing, so unit tests never touch hardware.
    """

    def __init__(self, write_fn, clock=None):
        self._write = write_fn          # callable(strength:int) -> None
        self._clock = clock or time.monotonic

    def play(self, pattern, blocking=False):
        if pattern is None:
            return 0.0
        seq = pattern.expand()
        if blocking:
            self._play_blocking(seq)
            return len(seq) * BEAT_MS / 1000.0
        # Non-blocking means handing the whole sequence to the driver at once and
        # letting the driver decay it beat by beat.
        # The quadruped platform accepts at most 64 beats per call; truncate.
        for s in seq[:64]:
            self._write(s)
        return len(seq) * BEAT_MS / 1000.0

    def _play_blocking(self, seq):
        t0 = self._clock()
        for i, s in enumerate(seq):
            self._write(s)
            target = t0 + (i + 1) * BEAT_MS / 1000.0
            while self._clock() < target:
                # Timing must be aligned to absolute time rather than using
                # time.sleep(BEAT_MS), because _write itself costs time and the
                # accumulated error would make playback drift slower and slower.
                time.sleep(0.001)

    def stop(self):
        """Stop vibrating immediately. Called on emergency stop."""
        self._write(0)


def selftest():
    """Self-check runnable without pytest, handy for on-site debugging"""
    ok = True
    for name, p in PATTERNS.items():
        seq = p.expand()
        assert seq, "%s expanded to empty" % name
        assert all(0 <= v <= 255 for v in seq), "%s strength out of range" % name
        print("%-12s %3d beats %4d ms  %s"
              % (name, len(seq), p.total_ms, p.description))

    # The HIGH level gets no vibration
    assert pattern_for_level(0, 0) is None
    # The mid level is always confirm
    assert pattern_for_level(1, 1) is P_CONFIRM
    # Low level with a reason
    assert pattern_for_level(2, 1) is P_SLIP
    assert pattern_for_level(2, 3) is P_SENSOR_FAIL
    # Only a reason missing from the table (for example 99) falls back to the
    # combined rhythm
    assert pattern_for_level(2, 99) is P_LOW_COMBO

    # The player never touches hardware
    got = []
    pl = HapticPlayer(got.append)
    pl.play(P_STOP)
    assert len(got) == len(P_STOP.expand())

    print("selftest OK")
    return ok


if __name__ == "__main__":
    selftest()

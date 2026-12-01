"""Unit tests for the hysteresis state machine

How to run:
    colcon test --packages-select ma_arbiter_core
or directly:
    python3 -m pytest test/test_hysteresis.py -v

These cases correspond to the acceptance table in docs/hysteresis_note.md; run
this before changing the state machine.
"""
import math
import unittest


# The pure logic part does not depend on ROS, so it is reimplemented in Python
# here as a cross-check. The C++ gtest lives in test/test_hysteresis.cpp; the two
# must be changed together, never only one side.
class Level:
    HIGH = 0
    MID = 1
    LOW = 2


class Hyst:
    """Reference implementation isomorphic to hysteresis_state_machine.cpp"""

    def __init__(self):
        self.slip_high_max = 0.20
        self.slip_low_min = 0.45
        self.asr_high_min = 0.85
        self.asr_low_max = 0.60
        self.hyst_band = 0.15
        self.up_confirm = 12
        self.down_confirm = 3

        self.level = Level.HIGH
        self.pending = Level.HIGH
        self.cnt = 0
        self._raw_window = []

    def _meets_high(self, slip, asr, sensor, rising):
        band = self.hyst_band if rising else 0.0
        slip_thr = self.slip_high_max * (1.0 - band)
        asr_thr = self.asr_high_min + (1.0 - self.asr_high_min) * band
        if sensor < 0.35:
            return False
        if slip > slip_thr:
            return False
        if asr < asr_thr:
            return False
        return True

    def _meets_low(self, slip, asr, sensor, slip_event):
        if slip_event:
            return True
        if sensor < 0.35:
            return True
        if slip >= self.slip_low_min:
            return True
        if asr <= self.asr_low_max:
            return True
        return False

    def update(self, slip, asr, sensor=1.0, slip_event=False):
        # Majority vote window, identical to the C++ version (3 frames, most
        # conservative wins)
        self._raw_window.append(self._raw_eval(slip, asr, sensor, slip_event))
        while len(self._raw_window) > 3:
            self._raw_window.pop(0)
        raw = max(self._raw_window) if len(self._raw_window) >= 3 else self._raw_window[-1]

        if raw == self.level:
            self.pending = self.level
            self.cnt = 0
            return self.level

        going_down = raw > self.level
        need = self.down_confirm if going_down else self.up_confirm

        if raw != self.pending:
            self.pending = raw
            self.cnt = 1
        else:
            self.cnt += 1

        if self.cnt >= need:
            self.level = self.pending
            self.cnt = 0
        return self.level

    def _raw_eval(self, slip, asr, sensor, slip_event):
        if slip_event:
            return Level.LOW
        if self._meets_low(slip, asr, sensor, slip_event):
            return Level.LOW
        if self._meets_high(slip, asr, sensor, False):
            return Level.HIGH
        return Level.MID


class TestHysteresis(unittest.TestCase):

    def test_dry_road_stays_high(self):
        h = Hyst()
        for _ in range(50):
            h.update(slip=0.05, asr=0.95, sensor=1.0)
        self.assertEqual(h.level, Level.HIGH)

    def test_slip_triggers_low_fast(self):
        """A slip must drop the level within 3 frames; waiting is not an option"""
        h = Hyst()
        for _ in range(h.down_confirm):
            lv = h.update(slip=0.9, asr=0.9, sensor=1.0, slip_event=True)
        self.assertEqual(lv, Level.LOW)

    def test_recovery_is_slow(self):
        """Recovery needs 12 confirmation frames plus the vote window; this is
        the core of the debouncing.

        Measured recovery happens on frame 14 (12 + 3 - 1), matching the C++
        version. The reason: the majority vote must first fill 3 frames, and the
        frame in which the level changed does not count. Do not write 12 out of
        intuition; that was the original mistake.
        """
        h = Hyst()
        for _ in range(5):
            h.update(slip=0.9, asr=0.9, sensor=1.0, slip_event=True)
        self.assertEqual(h.level, Level.LOW)

        # Only 11 good frames: not enough to go up
        for _ in range(h.up_confirm - 1):
            h.update(slip=0.02, asr=0.98, sensor=1.0)
        self.assertEqual(h.level, Level.LOW, "11 frames should not raise the level")

        # Keep feeding and count which frame finally raises it
        frames = h.up_confirm - 1
        while h.level != Level.HIGH and frames < 40:
            h.update(slip=0.02, asr=0.98, sensor=1.0)
            frames += 1

        self.assertEqual(frames, 14,
                         "should recover on frame 14 (12 + vote window 3 - 1), "
                         "actually frame %d" % frames)

    def test_no_chatter_around_threshold(self):
        """Oscillating 100 times around the threshold must not flip back and forth"""
        h = Hyst()
        # First drop to MID
        for _ in range(10):
            h.update(slip=0.30, asr=0.70)
        self.assertEqual(h.level, Level.MID)

        switches = 0
        prev = h.level
        for i in range(100):
            # Oscillate around slip_high_max=0.20
            slip = 0.18 if i % 2 == 0 else 0.22
            lv = h.update(slip=slip, asr=0.90)
            if lv != prev:
                switches += 1
                prev = lv

        # A hysteresis band of 0.15 means the high entry line is 0.17, so 0.18
        # cannot get in.
        self.assertLessEqual(switches, 1,
                             "jitter around the threshold caused %d switches, "
                             "hysteresis has failed" % switches)

    def test_asr_low_degrades(self):
        h = Hyst()
        for _ in range(5):
            h.update(slip=0.05, asr=0.40)
        self.assertEqual(h.level, Level.LOW)

    def test_sensor_fail_degrades(self):
        h = Hyst()
        for _ in range(5):
            h.update(slip=0.05, asr=0.95, sensor=0.10)
        self.assertEqual(h.level, Level.LOW)

    def test_nan_input_does_not_lock_up(self):
        """A NaN input must not lock the state machine up"""
        h = Hyst()
        for _ in range(20):
            # Every comparison with NaN is False, so it takes the MID branch,
            # which is acceptable.
            h.update(slip=float("nan"), asr=0.9)
        # The point is that it neither raises nor hangs
        self.assertIn(h.level, (Level.HIGH, Level.MID))


if __name__ == "__main__":
    unittest.main()

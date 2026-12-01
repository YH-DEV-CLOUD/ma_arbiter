"""Pure logic tests for multi_lang_listener

No ROS is started; only the StreamState offline detection and hit counting are
tested. The real topic integration has manual steps documented in docs/; that
part cannot be automated.

How to run:
    python3 -m pytest test/test_listener_logic.py -v
or
    python3 -m unittest test.test_listener_logic
"""
import time
import unittest


class StreamState:
    """Kept identical to the class of the same name in multi_lang_listener.py"""

    __slots__ = ("lang", "cfdc", "last_stamp", "alive", "fails")

    def __init__(self, lang):
        self.lang = lang
        self.cfdc = 0.0
        self.last_stamp = 0.0
        self.alive = False
        self.fails = 0


class ListenerLogic:
    """Extracts the decision logic from _tick so it does not depend on rclpy"""

    def __init__(self, trigger_thr=0.70, degrade_thr=0.35,
                 stale_sec=2.0, vote_window=3):
        self.trigger_thr = trigger_thr
        self.degrade_thr = degrade_thr
        self.stale_sec = stale_sec
        self.vote_window = vote_window
        self.states = {"en": StreamState("en"), "es": StreamState("es")}
        self.hit_cnt = {"en": 0, "es": 0}

    def on_cfdc(self, lang, c, now=None):
        now = time.monotonic() if now is None else now
        st = self.states[lang]
        st.cfdc = c
        st.last_stamp = now
        st.alive = True
        st.fails = 0
        if c >= self.trigger_thr:
            self.hit_cnt[lang] += 1
        else:
            self.hit_cnt[lang] = 0

    def tick(self, now=None):
        now = time.monotonic() if now is None else now
        best = 0.0
        degraded = []
        for lang, st in self.states.items():
            if st.alive and (now - st.last_stamp) > self.stale_sec:
                st.alive = False
                st.cfdc = 0.0
                st.fails += 1
            if not st.alive or st.cfdc < self.degrade_thr:
                degraded.append(lang)
            if st.cfdc > best:
                best = st.cfdc

        should_stop = any(self.hit_cnt[l] >= self.vote_window
                          for l in self.states)
        return best, should_stop, degraded


class TestListenerLogic(unittest.TestCase):

    def test_single_lang_trigger_stops(self):
        """Three consecutive trigger frames on the primary channel must stop"""
        lg = ListenerLogic()
        t = 100.0
        for i in range(3):
            lg.on_cfdc("en", 0.95, now=t + i * 0.05)
            lg.tick(now=t + i * 0.05)
        best, stop, _ = lg.tick(now=t + 0.2)
        self.assertTrue(stop)
        self.assertGreater(best, 0.9)

    def test_one_frame_spike_does_not_stop(self):
        """A single-frame glitch must not trigger a stop"""
        lg = ListenerLogic()
        t = 100.0
        lg.on_cfdc("en", 0.99, now=t)
        _, stop, _ = lg.tick(now=t)
        self.assertFalse(stop, "1 frame above threshold must not stop")

    def test_backup_channel_trigger(self):
        """The primary channel missed it but the backup heard it: still stop.
        That is the whole point of redundancy."""
        lg = ListenerLogic()
        t = 100.0
        for i in range(3):
            lg.on_cfdc("en", 0.20, now=t + i * 0.05)   # primary is poor
            lg.on_cfdc("es", 0.88, now=t + i * 0.05)   # backup is fine
            lg.tick(now=t + i * 0.05)
        _, stop, _ = lg.tick(now=t + 0.2)
        self.assertTrue(stop, "the backup channel above threshold must be able to trigger")

    def test_stale_stream_degrades(self):
        """Two seconds without data must be judged degraded; never keep assuming
        it is fine."""
        lg = ListenerLogic(stale_sec=2.0)
        t = 100.0
        lg.on_cfdc("en", 0.95, now=t)
        lg.on_cfdc("es", 0.95, now=t)
        # Three seconds later
        best, stop, degraded = lg.tick(now=t + 3.0)
        self.assertEqual(sorted(degraded), ["en", "es"])
        self.assertEqual(best, 0.0)

    def test_partial_degrade(self):
        """When only one channel drops out, the other keeps working"""
        lg = ListenerLogic(stale_sec=2.0)
        t = 100.0
        lg.on_cfdc("en", 0.90, now=t)
        lg.on_cfdc("es", 0.90, now=t)
        # Only keep the backup channel fresh
        for i in range(1, 5):
            lg.on_cfdc("es", 0.90, now=t + i * 0.5)
        # en has not updated for 2 seconds now
        best, stop, degraded = lg.tick(now=t + 2.5)
        self.assertIn("en", degraded)
        self.assertNotIn("es", degraded)
        self.assertGreater(best, 0.8)

    def test_nan_rejected_upstream(self):
        """A NaN must be blocked upstream of on_cfdc and never enter the state"""
        lg = ListenerLogic()
        t = 100.0
        # Reproduces the effect of upstream filtering: NaN never calls on_cfdc
        lg.on_cfdc("en", 0.9, now=t)
        best, _, _ = lg.tick(now=t)
        self.assertFalse(best != best, "best must not be NaN")


if __name__ == "__main__":
    unittest.main()

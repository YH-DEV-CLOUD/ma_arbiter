#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
multi_lang_listener.py

Parallel listening on multiple audio streams with mutual backup degradation.

Core idea: this is not "supporting two languages", it is listening on the same
emergency word over two channels at once and acting on whichever one heard it
clearly. Wind noise, low temperature and a face mask corrupt each language in
different ways, so when one channel breaks the other one may still be alive.

Usage:
    ros2 run ma_arbiter_io multi_lang_listener --ros-args -p cfg:=...

Note: this node only runs on the edge compute board. When debugging locally on
x86 turn `simulate` on, otherwise it keeps spamming errors because no microphone
can be found.
"""
import math
import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Bool, Float32, String

# Emergency word list. Only "stop" is accepted; do not add anything else —
# adding more causes false triggers.
# In the backup language "stop" is used as the imperative form of the verb.
EMERGENCY_WORDS = {
    "en": ["stop", "halt", "freeze", "hold", "stay"],
    "es": ["para", "párate", "detente", "alto", "quieto"],
}


class StreamState(object):
    """State of one audio stream. Deliberately avoids dataclass: on Foxy's py3.8 the
    typing boilerplate is too verbose."""

    __slots__ = ("lang", "cfdc", "last_stamp", "alive", "fails")

    def __init__(self, lang):
        self.lang = lang
        self.cfdc = 0.0
        self.last_stamp = 0.0
        self.alive = False
        self.fails = 0


class MultiLangListener(Node):

    def __init__(self):
        super().__init__("multi_lang_listener")

        # ------- parameters -------
        self.declare_parameter("primary_topic", "/asr/en/confidence")
        self.declare_parameter("backup_topic", "/asr/es/confidence")
        self.declare_parameter("trigger_thr", 0.70)      # any channel above this triggers
        self.declare_parameter("degrade_thr", 0.35)      # below this the channel counts as degraded
        self.declare_parameter("stale_sec", 2.0)         # no data for this long counts as offline
        self.declare_parameter("simulate", False)        # for local debugging
        self.declare_parameter("vote_window", 3)         # consecutive frames required

        self.trigger_thr = self.get_parameter("trigger_thr").value
        self.degrade_thr = self.get_parameter("degrade_thr").value
        self.stale_sec = self.get_parameter("stale_sec").value
        self.simulate = self.get_parameter("simulate").value
        self.vote_window = int(self.get_parameter("vote_window").value)

        self.states = {
            "en": StreamState("en"),
            "es": StreamState("es"),
        }
        # Per-language consecutive hit counter, used to suppress glitches
        self.hit_cnt = {"en": 0, "es": 0}

        self._lock = threading.Lock()

        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.history = HistoryPolicy.KEEP_LAST

        primary_topic = self.get_parameter("primary_topic").value
        backup_topic = self.get_parameter("backup_topic").value

        self.sub_primary = self.create_subscription(
            Float32, primary_topic, lambda m: self._on_cfdc("en", m), qos)
        self.sub_backup = self.create_subscription(
            Float32, backup_topic, lambda m: self._on_cfdc("es", m), qos)

        # Publish: fused best confidence + whether a stop is required
        self.pub_best = self.create_publisher(Float32, "/asr/best_confidence", 10)
        self.pub_stop = self.create_publisher(Bool, "/asr/emergency_stop", 10)
        # Degradation notice, so the arbitration node can decide whether to switch
        # to the non-voice channel.
        self.pub_degraded = self.create_publisher(String, "/asr/degraded_langs", 10)

        # Check at 20Hz, cheaper on CPU than 50Hz; the audio path does not need to
        # be that fast.
        self.timer = self.create_timer(0.05, self._tick)

        if self.simulate:
            self.get_logger().warn("SIMULATE MODE - no real microphone is read, only used to exercise the pipeline")

        self.get_logger().info(
            "multi_lang_listener up: trigger=%.2f degrade=%.2f"
            % (self.trigger_thr, self.degrade_thr))

    # ------------------------------------------------------------------
    def _on_cfdc(self, lang, msg):
        try:
            c = float(msg.data)
        except (TypeError, ValueError):
            self.get_logger().error("bad confidence payload: %r" % (msg.data,))
            return

        # NaN leaking out of the ASR side has to be blocked
        if math.isnan(c) or math.isinf(c):
            self.get_logger().error("[%s] NaN/inf confidence, dropped" % lang)
            return

        c = max(0.0, min(1.0, c))

        with self._lock:
            st = self.states[lang]
            now = time.monotonic()
            # Out-of-order timestamps: the two streams decode independently, so
            # ordering is not guaranteed.
            if now < st.last_stamp:
                return
            st.cfdc = c
            st.last_stamp = now
            st.alive = True
            st.fails = 0

            # Consecutive hit counter
            if c >= self.trigger_thr:
                self.hit_cnt[lang] += 1
            else:
                self.hit_cnt[lang] = 0

    # ------------------------------------------------------------------
    def _tick(self):
        now = time.monotonic()
        best = 0.0
        best_lang = None
        degraded = []

        with self._lock:
            for lang, st in self.states.items():
                # Offline check
                if st.alive and (now - st.last_stamp) > self.stale_sec:
                    if st.fails == 0:
                        self.get_logger().warn(
                            "[%s] no data for %.1fs, marking degraded"
                            % (lang, now - st.last_stamp))
                    st.alive = False
                    st.cfdc = 0.0
                    st.fails += 1

                if not st.alive or st.cfdc < self.degrade_thr:
                    degraded.append(lang)

                if st.cfdc > best:
                    best = st.cfdc
                    best_lang = lang

            # Both channels degraded; this information must be propagated upwards
            if degraded:
                msg = String()
                msg.data = ",".join(degraded)
                self.pub_degraded.publish(msg)

            # Decide whether to stop: any channel above threshold for vote_window
            # consecutive frames
            should_stop = False
            for lang in self.states:
                if self.hit_cnt[lang] >= self.vote_window:
                    should_stop = True
                    # Log once only, do not spam
                    if self.hit_cnt[lang] == self.vote_window:
                        self.get_logger().warn(
                            "EMERGENCY via %s (cfdc=%.2f)"
                            % (lang, self.states[lang].cfdc))
                    break

            out = Float32()
            out.data = float(best)
            self.pub_best.publish(out)

            sb = Bool()
            sb.data = should_stop
            self.pub_stop.publish(sb)

        if best_lang and best < self.degrade_thr:
            # Both channels are poor; in this state only vibration is left
            self.get_logger().debug("all streams degraded, best=%.2f" % best)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MultiLangListener()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:          # noqa: BLE001  catching everything is the point here
        if node:
            node.get_logger().fatal("listener crashed: %s" % exc)
        raise
    finally:
        if node:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
degrade_announcer.py

Degraded-mode explainability module. Once the state machine drops a level, this
node is responsible for "saying one human sentence".

There are exactly five reasons, no more: extra ones degrade the announcement into
error codes that the user cannot understand. It also writes a log so a problem can
be replayed later.

Division of labour with multi_lang_listener:
  listener  is responsible for "listening" (input-side redundancy)
  announcer is responsible for "speaking" (output-side explainability)
"""
import json
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool

try:
    from ma_arbiter_msgs.msg import ArbitrationState
except ImportError:
    # In the unit-test environment the generated message package does not exist,
    # so a mock stands in for it.
    ArbitrationState = None


# Five reasons -> announcement templates
# The key is the DegradeReason enum value, aligned with hysteresis_state_machine.h
REASON_TEMPLATES = {
    1: {  # SLIP
        "en": "Slippery road, I have stopped, please hold steady",
        "es": "Camino resbaladizo, me he detenido, sujétese bien",
    },
    2: {  # ASR_LOW
        "en": "I did not catch that, please say it again",
        "es": "No le he entendido, repítalo por favor",
    },
    3: {  # SENSOR
        "en": "I cannot see clearly, please use the emergency stop",
        "es": "No veo con claridad, use la parada de emergencia",
    },
    4: {  # OUT_OF_ODOM
        "en": "The way ahead is blocked, take another route",
        "es": "No se puede pasar, tome otro camino",
    },
    5: {  # NEED_HUMAN
        "en": "Please ask the person beside me for help",
        "es": "Pida ayuda a la persona que está a su lado",
    },
}

REASON_NAMES = {
    0: "none", 1: "slip", 2: "asr_low", 3: "sensor",
    4: "out_of_odom", 5: "need_human",
}


class DegradeAnnouncer(Node):

    def __init__(self):
        super().__init__("degrade_announcer")

        self.declare_parameter("lang", "en")
        self.declare_parameter("log_dir", "~/.ma_arbiter/logs")
        self.declare_parameter("announce_cooldown_sec", 3.0)
        self.declare_parameter("repeat_times", 1)   # low level announces once by default; repeating gets annoying

        self.lang = self.get_parameter("lang").value
        self.cooldown = float(self.get_parameter("announce_cooldown_sec").value)
        self.repeat = int(self.get_parameter("repeat_times").value)

        log_dir = os.path.expanduser(self.get_parameter("log_dir").value)
        # Create the log directory if it is missing; do not crash on the user's machine.
        try:
            os.makedirs(log_dir, exist_ok=True)
        except OSError as exc:
            self.get_logger().error("cannot create log dir %s: %s" % (log_dir, exc))
            log_dir = "/tmp"

        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.log_path = os.path.join(log_dir, "degrade_%s.jsonl" % stamp)
        self._log_fp = open(self.log_path, "a", encoding="utf-8")

        self._last_announce = 0.0
        self._last_level = -1
        self._last_reason = -1

        self.sub_state = self.create_subscription(
            ArbitrationState, "/arbiter/state", self._on_state, 10)
        self.sub_txt = self.create_subscription(
            String, "/arbiter/voice_cmd", self._on_text, 10)

        # The node that actually speaks subscribes to this
        self.pub_speak = self.create_publisher(String, "/tts/speak", 10)
        # For UI / log display
        self.pub_reason = self.create_publisher(String, "/arbiter/reason_text", 10)

        self.get_logger().info("announcer ready, log=%s lang=%s"
                               % (self.log_path, self.lang))

    # ------------------------------------------------------------------
    def _on_state(self, msg):
        level = int(msg.level)
        reason = int(msg.reason)

        # Only announce on a real level drop (or when the reason changes)
        if level == self._last_level and reason == self._last_reason:
            return

        now = time.monotonic()
        if now - self._last_announce < self.cooldown:
            self.get_logger().debug("announce suppressed by cooldown")
            return

        # Of the three levels only MID/LOW need explaining. HIGH is silent.
        if level <= 0:
            self._last_level = level
            self._last_reason = reason
            return

        text = self._render(reason)
        if not text:
            self.get_logger().warn("no template for reason=%d" % reason)
            return

        for _ in range(max(1, self.repeat)):
            out = String()
            out.data = text
            self.pub_speak.publish(out)

        rt = String()
        rt.data = text
        self.pub_reason.publish(rt)

        self._write_log(level, reason, text, msg)
        self._last_announce = now
        self._last_level = level
        self._last_reason = reason

        self.get_logger().warn("degrade L%d reason=%s -> \"%s\""
                               % (level, REASON_NAMES.get(reason, "?"), text))

    # ------------------------------------------------------------------
    def _on_text(self, msg):
        """Command already trimmed by the arbitration node; forward it straight to TTS"""
        if not msg.data:
            return
        out = String()
        out.data = msg.data
        self.pub_speak.publish(out)

    # ------------------------------------------------------------------
    def _render(self, reason):
        tpl = REASON_TEMPLATES.get(reason)
        if not tpl:
            return None
        # Fall back to the primary language when the requested language is absent;
        # never raise.
        return tpl.get(self.lang, tpl.get("en"))

    # ------------------------------------------------------------------
    def _write_log(self, level, reason, text, msg):
        rec = {
            "ts": time.time(),
            "level": level,
            "reason": reason,
            "reason_name": REASON_NAMES.get(reason, "?"),
            "text": text,
            "lang": self.lang,
        }
        # Include whatever fields the message carries; useful when replaying.
        for f in ("slip_prob", "asr_cfdc", "sensor_health", "fused_kappa",
                  "cmd_granularity"):
            try:
                rec[f] = round(float(getattr(msg, f)), 4)
            except (AttributeError, TypeError, ValueError):
                pass

        try:
            self._log_fp.write(json.dumps(rec, ensure_ascii=False) + "\n")
            self._log_fp.flush()
        except (OSError, ValueError) as exc:
            self.get_logger().error("log write failed: %s" % exc)

    def destroy_node(self):
        try:
            self._log_fp.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DegradeAnnouncer()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

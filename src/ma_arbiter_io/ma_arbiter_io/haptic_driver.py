#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
haptic_driver.py

The actual driving node for vibration / buzzer output.

The arbitration node only publishes Bool flags (haptic / buzzer on-off); this
node turns them into genuinely rhythmic vibration. A continuous "always
buzzing" output only tells the user "something is buzzing" and cannot convey
what happened. Rhythm is what carries information.

Hardware interface notes:
  The vibration motor on the quadruped platform is driven through SportClient
  in robot_sdk2, not through a ROS topic. A replaceable backend abstraction is
  used here: RobotBackend on the real robot, LogBackend for local debugging so
  the node can start without a robot platform present.
"""
import time
import threading

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

from ma_arbiter_io.vibration_pattern import (
    BEAT_MS,
    pattern_for_level,
    P_STOP,
    P_SENSOR_FAIL,
)

try:
    from ma_arbiter_msgs.msg import ArbitrationState
except ImportError:
    ArbitrationState = None


class HapticBackend(object):
    """Hardware backend interface. Subclasses implement _write(strength)"""

    def _write(self, strength):
        raise NotImplementedError

    def close(self):
        pass


class LogBackend(HapticBackend):
    """Fake backend that only logs. Used on local x86."""

    def __init__(self, logger, verbose=False):
        self._logger = logger
        self._verbose = verbose
        self._last = None

    def _write(self, strength):
        if self._verbose:
            self._logger.info("vib=%3d" % strength)
        elif strength != self._last:
            # Log only on change, otherwise it prints one line every 80ms
            self._logger.info("vib level -> %d" % strength)
            self._last = strength


class RobotBackend(HapticBackend):
    """Real robot backend.

    Note: robot_sdk is installed only on the edge compute board and importing it
    locally fails, so the import is deferred inside the function instead of
    being placed at module top level.
    """

    def __init__(self, logger, iface="eth0"):
        self._logger = logger
        try:
            from robot_sdk.core.channel import ChannelFactoryInitialize
            from robot_sdk.platform.sport import SportClient

            ChannelFactoryInitialize(0, iface)
            self._client = SportClient()
            self._client.SetTimeout(10.0)
            self._client.Init()
            self._ok = True
            logger.info("robot haptic backend ready on %s" % iface)
        except Exception as exc:      # noqa: BLE001
            # Fall back to logging when it cannot start; never crash the node
            logger.error("robot backend init failed: %s, fallback to log" % exc)
            self._client = None
            self._ok = False

    def _write(self, strength):
        if not self._ok or self._client is None:
            return
        try:
            # 0~255 maps onto the SDK amplitude parameter
            self._client.SetVibrate(int(strength) // 25)
        except Exception as exc:      # noqa: BLE001
            self._logger.warn("SetVibrate failed: %s" % exc)

    def close(self):
        try:
            if self._ok and self._client:
                self._client.SetVibrate(0)
        except Exception:
            pass


class HapticDriver(Node):

    def __init__(self):
        super().__init__("haptic_driver")

        self.declare_parameter("backend", "log")     # log | robot
        self.declare_parameter("iface", "eth0")
        self.declare_parameter("verbose", False)
        self.declare_parameter("max_queue", 2)

        backend_name = self.get_parameter("backend").value
        verbose = self.get_parameter("verbose").value
        iface = self.get_parameter("iface").value

        if backend_name == "robot":
            self.backend = RobotBackend(self.get_logger(), iface)
        else:
            self.backend = LogBackend(self.get_logger(), verbose)

        # Playback is blocking (it delays per beat), so it runs on its own thread.
        # Sleeping inside a ROS callback would stall the executor.
        self._queue = []
        self._q_lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._worker = threading.Thread(target=self._run, daemon=True)
        self._running = True
        self._worker.start()

        self.sub_state = self.create_subscription(
            ArbitrationState, "/arbiter/state", self._on_state, 10)
        # Emergency stop travels on its own topic, bypassing the state machine
        self.sub_estop = self.create_subscription(
            Bool, "/safe/estop", self._on_estop, 10)

        self.get_logger().info("haptic driver up, backend=%s" % backend_name)

    # ------------------------------------------------------------------
    def _on_state(self, msg):
        # Only emit a rhythm on a level change; do not repeat while the level
        # stays the same.
        if not msg.changed:
            return
        pat = pattern_for_level(int(msg.level), int(msg.reason))
        if pat is None:
            return

        with self._q_lock:
            # A long queue means playback cannot keep up; drop the old and keep
            # the new.
            maxq = int(self.get_parameter("max_queue").value)
            if len(self._queue) >= maxq:
                dropped = self._queue.pop(0)
                self.get_logger().warn("haptic queue full, dropped %s" % dropped.name)
            self._queue.append(pat)

        self.get_logger().info("enqueue pattern %s (level=%d reason=%d)"
                               % (pat.name, msg.level, msg.reason))

    def _on_estop(self, msg):
        if not msg.data:
            return
        # Emergency stop wins: clear the queue and go straight to three short
        with self._q_lock:
            self._queue = [P_STOP]
        self.get_logger().error("ESTOP -> force stop pattern")

    # ------------------------------------------------------------------
    def _run(self):
        while self._running:
            pat = None
            with self._q_lock:
                if self._queue:
                    pat = self._queue.pop(0)
            if pat is None:
                time.sleep(0.02)
                continue
            try:
                self._play_blocking(pat)
            except Exception as exc:    # noqa: BLE001
                self.get_logger().error("play %s failed: %s" % (pat.name, exc))

    def _play_blocking(self, pat):
        seq = pat.expand()
        t0 = time.monotonic()
        for i, s in enumerate(seq):
            if not self._running:
                break
            self.backend._write(s)
            target = t0 + (i + 1) * BEAT_MS / 1000.0
            # Align to absolute time; never accumulate sleep(BEAT_MS)
            while True:
                now = time.monotonic()
                if now >= target:
                    break
                time.sleep(min(0.005, target - now))
        self.backend._write(0)

    def destroy_node(self):
        self._running = False
        self._stop_evt.set()
        if self._worker.is_alive():
            self._worker.join(timeout=1.0)
        try:
            self.backend.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = HapticDriver()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

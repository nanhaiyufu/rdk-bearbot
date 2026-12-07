#!/usr/bin/env python3
"""Listen for robot BMS shutdown intent, then force-poweroff this development PC."""

from __future__ import annotations

import argparse
import logging
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from aimdk_msgs.msg import Bms

BMS_TOPIC = "/aima/hal/bms/state"
BIT_NORMAL_SHUTDOWN = 1 << 27
BIT_LONG_PRESS_SHUTDOWN = 1 << 28
POWER_REQUEST_SHUTDOWN = {1, 2}

# Immediate / forced poweroff (ignores inhibitors; second --force skips sync/umount wait).
DEFAULT_POWEROFF_CMD = [
    "sudo",
    "-n",
    "systemctl",
    "poweroff",
    "--force",
    "--force",
]


def _flush_logs() -> None:
    """Best-effort flush so intent/exec lines survive an immediate force poweroff."""
    try:
        for name in ("", "pc_force_shutdown_guard", "rosout"):
            for handler in logging.getLogger(name).handlers:
                try:
                    handler.flush()
                except Exception:  # noqa: BLE001
                    pass
    except Exception:  # noqa: BLE001
        pass
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.flush()
        except Exception:  # noqa: BLE001
            pass
    try:
        os.sync()
    except Exception:  # noqa: BLE001
        pass


class PcForceShutdownGuard(Node):
    def __init__(self, dry_run: bool = False, delay_sec: float = 1.0) -> None:
        super().__init__("pc_force_shutdown_guard")
        self._dry_run = dry_run
        self._delay_sec = max(0.0, delay_sec)
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._triggered = False

        self.create_subscription(
            Bms,
            BMS_TOPIC,
            self._on_bms,
            qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        mode = "DRY-RUN" if dry_run else "LIVE force poweroff"
        self.get_logger().info(
            f"Watching {BMS_TOPIC}; on shutdown intent → {mode} "
            f"(delay={self._delay_sec:.1f}s)"
        )
        _flush_logs()

    @staticmethod
    def _is_shutdown_intent(msg: Bms) -> tuple[bool, str]:
        if msg.power_request in POWER_REQUEST_SHUTDOWN:
            return True, f"power_request={msg.power_request}"
        if msg.status & BIT_NORMAL_SHUTDOWN:
            return True, "status.bit27=normalShutdown"
        if msg.status & BIT_LONG_PRESS_SHUTDOWN:
            return True, "status.bit28=longPressShutdown"
        return False, ""

    def _emit(self, level: str, message: str) -> None:
        """Log via ROS and plain print so redirected logs get a durable line."""
        log = self.get_logger()
        if level == "error":
            log.error(message)
        elif level == "warn":
            log.warn(message)
        else:
            log.info(message)
        # Duplicate to stdio (line-buffered / -u) — survives force poweroff better.
        print(f"[pc_force_shutdown] {message}", flush=True)
        _flush_logs()

    def _on_bms(self, msg: Bms) -> None:
        hit, reason = self._is_shutdown_intent(msg)
        if hit:
            self.trigger_poweroff(reason=reason)

    def trigger_poweroff(self, reason: str = "manual") -> None:
        with self._lock:
            if self._triggered:
                return
            self._triggered = True

        self._emit(
            "error",
            f"Robot shutdown intent ({reason}); "
            f"{'DRY-RUN would' if self._dry_run else 'will'} force poweroff this PC",
        )
        if self._delay_sec > 0:
            time.sleep(self._delay_sec)

        if self._dry_run:
            self._emit("warn", "DRY-RUN: skip systemctl poweroff")
            return

        cmd = list(DEFAULT_POWEROFF_CMD)
        env_cmd = os.environ.get("PC_FORCE_SHUTDOWN_CMD", "").strip()
        if env_cmd:
            cmd = env_cmd.split()

        self._emit("error", f"Executing: {' '.join(cmd)}")
        try:
            subprocess.Popen(cmd)  # noqa: S603 — intentional local poweroff
        except OSError as exc:
            self._emit("error", f"Failed to launch poweroff: {exc}")
            with self._lock:
                self._triggered = False


def main(args=None) -> int:
    parser = argparse.ArgumentParser(
        description="Force-poweroff this PC when robot BMS reports shutdown intent"
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Log only; do not power off",
    )
    parser.add_argument(
        "--delay",
        type=float,
        default=float(os.environ.get("PC_FORCE_SHUTDOWN_DELAY", "1.0")),
        help="Seconds to wait after intent before poweroff (default: 1)",
    )
    parsed, ros_args = parser.parse_known_args(args=args)

    dry = parsed.dry_run or os.environ.get("PC_FORCE_SHUTDOWN_DRY_RUN", "") in (
        "1",
        "true",
        "TRUE",
        "yes",
    )

    rclpy.init(args=ros_args)
    node = PcForceShutdownGuard(dry_run=dry, delay_sec=parsed.delay)
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    def _on_signal(signum, _frame):
        node.get_logger().info(f"Caught {signal.Signals(signum).name}; exit")
        executor.shutdown()

    signal.signal(signal.SIGTERM, _on_signal)
    signal.signal(signal.SIGINT, _on_signal)

    try:
        executor.spin()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

#!/usr/bin/env python3
"""Subscribe BMS shutdown intent and cut XT30 (SetExt12vPower enable=false)."""

from __future__ import annotations

import signal
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, qos_profile_services_default

from aimdk_msgs.msg import Bms
from aimdk_msgs.srv import SetExt12vPower

BMS_TOPIC = "/aima/hal/bms/state"
EXT12V_SERVICE = "/aimdk_5Fmsgs/srv/SetExt12vPower"

BIT_NORMAL_SHUTDOWN = 1 << 27
BIT_LONG_PRESS_SHUTDOWN = 1 << 28
POWER_REQUEST_SHUTDOWN = {1, 2}


class ShutdownXt30Guard(Node):
    def __init__(self) -> None:
        super().__init__("shutdown_xt30_guard")
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._xt30_cut = False
        self._inflight = False

        self._client = self.create_client(
            SetExt12vPower,
            EXT12V_SERVICE,
            qos_profile=qos_profile_services_default,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Bms,
            BMS_TOPIC,
            self._on_bms,
            qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        self.get_logger().info(
            f"Watching {BMS_TOPIC}; will call {EXT12V_SERVICE} "
            "enable=false on shutdown intent"
        )

    @staticmethod
    def _is_shutdown_intent(msg: Bms) -> tuple[bool, str]:
        if msg.power_request in POWER_REQUEST_SHUTDOWN:
            return True, f"power_request={msg.power_request}"
        if msg.status & BIT_NORMAL_SHUTDOWN:
            return True, "status.bit27=normalShutdown"
        if msg.status & BIT_LONG_PRESS_SHUTDOWN:
            return True, "status.bit28=longPressShutdown"
        return False, ""

    def _on_bms(self, msg: Bms) -> None:
        hit, reason = self._is_shutdown_intent(msg)
        if hit:
            self.get_logger().warn(
                f"Shutdown intent detected ({reason}); cutting XT30 power"
            )
            self.cut_xt30(reason=reason)

    def cut_xt30(self, reason: str = "manual") -> bool:
        """Best-effort XT30 OFF; safe from BMS callback / signal handler thread."""
        with self._lock:
            if self._xt30_cut or self._inflight:
                return self._xt30_cut
            self._inflight = True

        ok = False
        try:
            deadline = time.time() + 2.0
            while rclpy.ok() and not self._client.service_is_ready():
                if time.time() >= deadline:
                    self.get_logger().error(
                        f"Service {EXT12V_SERVICE} not available"
                    )
                    return False
                time.sleep(0.05)

            request = SetExt12vPower.Request()
            request.enable = False

            for attempt in range(1, 4):
                future = self._client.call_async(request)
                done = threading.Event()

                def _done_cb(fut, ev=done):
                    ev.set()

                future.add_done_callback(_done_cb)
                if not done.wait(timeout=3.0):
                    self.get_logger().warn(
                        f"SetExt12vPower timeout ({attempt}/3), reason={reason}"
                    )
                    continue
                try:
                    response = future.result()
                except Exception as exc:  # noqa: BLE001
                    self.get_logger().warn(
                        f"SetExt12vPower future error ({attempt}/3): {exc}"
                    )
                    continue
                if response is None:
                    self.get_logger().warn(
                        f"SetExt12vPower empty response ({attempt}/3)"
                    )
                    continue
                code = int(response.header.header.code)
                if code == 0:
                    self.get_logger().info(
                        f"XT30 power OFF ok (reason={reason})"
                    )
                    ok = True
                    break
                self.get_logger().warn(
                    f"SetExt12vPower code={code} ({attempt}/3)"
                )
                time.sleep(0.2)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"SetExt12vPower exception: {exc}")
        finally:
            with self._lock:
                self._inflight = False
                if ok:
                    self._xt30_cut = True
        return ok


def main(args=None) -> int:
    rclpy.init(args=args)
    node = ShutdownXt30Guard()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    stop = {"done": False}

    def _on_signal(signum, _frame):
        if stop["done"]:
            return
        stop["done"] = True
        name = signal.Signals(signum).name
        try:
            node.get_logger().warn(f"Caught {name}; cutting XT30 then exit")
            node.cut_xt30(reason=name)
        except Exception:  # noqa: BLE001
            pass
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

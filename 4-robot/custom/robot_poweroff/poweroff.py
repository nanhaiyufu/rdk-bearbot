#!/usr/bin/env python3
"""Request robot system poweroff via MigrateSystemState(Shutdown)."""

from __future__ import annotations

import argparse
import time

import rclpy
from rclpy.node import Node

from aimdk_msgs.msg import CommonRequest
from aimdk_msgs.srv import MigrateSystemState

SERVICE_NAME = "/aimdk_5Fmsgs/srv/MigrateSystemState"
STATE_SHUTDOWN = "Shutdown"
STATE_REBOOT = "Reboot"
SERVICE_WAIT_SEC = 2.0
SERVICE_CALL_TIMEOUT_SEC = 5.0
MAX_RETRIES = 3


def poweroff(
    *,
    wait_timeout_sec: float = 30.0,
    ros_args: list[str] | None = None,
) -> bool:
    """Ask the robot to shut down. Returns True if the request was accepted."""
    return migrate_system_state(
        STATE_SHUTDOWN,
        wait_timeout_sec=wait_timeout_sec,
        ros_args=ros_args,
    )


def reboot(
    *,
    wait_timeout_sec: float = 30.0,
    ros_args: list[str] | None = None,
) -> bool:
    """Ask the robot to reboot. Returns True if the request was accepted."""
    return migrate_system_state(
        STATE_REBOOT,
        wait_timeout_sec=wait_timeout_sec,
        ros_args=ros_args,
    )


def migrate_system_state(
    state: str,
    *,
    wait_timeout_sec: float = 30.0,
    ros_args: list[str] | None = None,
) -> bool:
    """Send MigrateSystemState with ``state`` (``Shutdown`` / ``Reboot``)."""
    if state not in (STATE_SHUTDOWN, STATE_REBOOT):
        raise ValueError(f"state must be {STATE_SHUTDOWN!r} or {STATE_REBOOT!r}")

    owned_context = not rclpy.ok()
    if owned_context:
        rclpy.init(args=ros_args)
    node = None
    try:
        node = MigrateSystemStateClient()
        if not node.wait_for_service(timeout_sec=wait_timeout_sec):
            node.get_logger().error(f"Service not available: {SERVICE_NAME}")
            return False
        return node.send_request(state)
    finally:
        if node is not None:
            node.destroy_node()
        if owned_context and rclpy.ok():
            rclpy.shutdown()


class MigrateSystemStateClient(Node):
    def __init__(self) -> None:
        super().__init__("custom_robot_poweroff_client")
        self._client = self.create_client(MigrateSystemState, SERVICE_NAME)
        self.get_logger().info(f"MigrateSystemState client ready for {SERVICE_NAME}")

    def wait_for_service(self, timeout_sec: float = 30.0) -> bool:
        deadline = time.monotonic() + max(0.0, timeout_sec)
        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            wait = min(SERVICE_WAIT_SEC, remaining)
            if self._client.wait_for_service(timeout_sec=wait):
                self.get_logger().info(f"Service available: {SERVICE_NAME}")
                return True
            self.get_logger().info(f"Waiting for service: {SERVICE_NAME}")
        return False

    def send_request(self, state: str) -> bool:
        request = MigrateSystemState.Request()
        request.header = CommonRequest()
        request.header.header.stamp = self.get_clock().now().to_msg()
        request.state = state

        self.get_logger().warn(
            f"Sending MigrateSystemState request: state={state} "
            "(ensure robot is in a safe pose first)"
        )

        for attempt in range(1, MAX_RETRIES + 1):
            future = self._client.call_async(request)
            rclpy.spin_until_future_complete(
                self, future, timeout_sec=SERVICE_CALL_TIMEOUT_SEC
            )

            if future.done():
                try:
                    response = future.result()
                except Exception as error:  # noqa: BLE001
                    self.get_logger().error(f"MigrateSystemState failed: {error}")
                    return False

                if response is None:
                    self.get_logger().error("MigrateSystemState returned no response")
                    return False

                code = response.header.header.code
                msg = response.header.message
                if code == 0:
                    self.get_logger().info(
                        f"MigrateSystemState accepted: state={state} "
                        f"code={code} message={msg!r}"
                    )
                    return True

                self.get_logger().error(
                    f"MigrateSystemState rejected: code={code} message={msg!r} "
                    f"({attempt}/{MAX_RETRIES})"
                )
            else:
                self.get_logger().warn(
                    f"MigrateSystemState timed out ({attempt}/{MAX_RETRIES})"
                )

            if attempt < MAX_RETRIES:
                time.sleep(1.0)

        self.get_logger().error(
            f"MigrateSystemState failed after {MAX_RETRIES} retries"
        )
        return False


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            "Request robot poweroff (or reboot) via MigrateSystemState. "
            "WARNING: put the robot in a safe pose first (prone / zero-torque)."
        )
    )
    parser.add_argument(
        "--confirm",
        action="store_true",
        help="Required. Actually send the poweroff/reboot request",
    )
    parser.add_argument(
        "--reboot",
        action="store_true",
        help="Reboot instead of Shutdown",
    )
    parser.add_argument(
        "--wait",
        type=float,
        default=30.0,
        help="Seconds to wait for MigrateSystemState service (default: 30)",
    )
    parsed, ros_args = parser.parse_known_args(args=argv)

    state = STATE_REBOOT if parsed.reboot else STATE_SHUTDOWN
    action = "reboot" if parsed.reboot else "poweroff"

    if not parsed.confirm:
        print(
            f"[robot_poweroff] DRY: would request robot {action} "
            f"(MigrateSystemState state={state!r}). "
            "Re-run with --confirm to execute. "
            "Ensure the robot is in a safe pose first.",
            flush=True,
        )
        return 2

    print(
        f"[robot_poweroff] LIVE: requesting robot {action} "
        f"(MigrateSystemState state={state!r})",
        flush=True,
    )
    ok = migrate_system_state(
        state,
        wait_timeout_sec=parsed.wait,
        ros_args=ros_args,
    )
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

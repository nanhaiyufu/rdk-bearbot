#!/usr/bin/env python3
"""Send text to the robot for TTS speech via PlayTts service."""

from __future__ import annotations

import argparse
import sys
import time
import uuid

import rclpy
from rclpy.node import Node

from aimdk_msgs.msg import CommonRequest, TtsPriorityLevel
from aimdk_msgs.srv import PlayTts

PLAY_TTS_SERVICE = "/aimdk_5Fmsgs/srv/PlayTts"
DEFAULT_DOMAIN = "custom_play_tts"
DEFAULT_PRIORITY = TtsPriorityLevel.INTERACTION_L6
SERVICE_WAIT_SEC = 2.0
SERVICE_CALL_TIMEOUT_SEC = 5.0
MAX_RETRIES = 3

# Named levels for CLI convenience
PRIORITY_NAMES = {
    "background": TtsPriorityLevel.BACKGROUND_L1,
    "service": TtsPriorityLevel.SERVICE_L2,
    "mission": TtsPriorityLevel.MISSION_L4,
    "interaction": TtsPriorityLevel.INTERACTION_L6,
    "warning": TtsPriorityLevel.WARNING_L8,
    "safety": TtsPriorityLevel.SAFETY_L10,
}


def speak(
    text: str,
    *,
    domain: str = DEFAULT_DOMAIN,
    priority: int = DEFAULT_PRIORITY,
    priority_weight: int = 0,
    is_interrupted: bool = True,
    trace_id: str | None = None,
    wait_timeout_sec: float = 30.0,
    ros_args: list[str] | None = None,
) -> bool:
    """Send ``text`` to the robot TTS service. Returns True if accepted."""
    if not text or not str(text).strip():
        raise ValueError("text must be a non-empty string")

    owned_context = not rclpy.ok()
    if owned_context:
        rclpy.init(args=ros_args)
    node = None
    try:
        node = PlayTtsClient()
        if not node.wait_for_service(timeout_sec=wait_timeout_sec):
            node.get_logger().error(f"Service not available: {PLAY_TTS_SERVICE}")
            return False
        return node.speak(
            text=str(text).strip(),
            domain=domain,
            priority=priority,
            priority_weight=priority_weight,
            is_interrupted=is_interrupted,
            trace_id=trace_id,
        )
    finally:
        if node is not None:
            node.destroy_node()
        if owned_context and rclpy.ok():
            rclpy.shutdown()


class PlayTtsClient(Node):
    def __init__(self) -> None:
        super().__init__("custom_play_tts_client")
        self._client = self.create_client(PlayTts, PLAY_TTS_SERVICE)
        self.get_logger().info(f"PlayTts client ready for {PLAY_TTS_SERVICE}")

    def wait_for_service(self, timeout_sec: float = 30.0) -> bool:
        deadline = time.monotonic() + max(0.0, timeout_sec)
        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            wait = min(SERVICE_WAIT_SEC, remaining)
            if self._client.wait_for_service(timeout_sec=wait):
                self.get_logger().info(f"Service available: {PLAY_TTS_SERVICE}")
                return True
            self.get_logger().info(f"Waiting for service: {PLAY_TTS_SERVICE}")
        return False

    def speak(
        self,
        text: str,
        *,
        domain: str = DEFAULT_DOMAIN,
        priority: int = DEFAULT_PRIORITY,
        priority_weight: int = 0,
        is_interrupted: bool = True,
        trace_id: str | None = None,
    ) -> bool:
        request = PlayTts.Request()
        request.header = CommonRequest()
        request.header.header.stamp = self.get_clock().now().to_msg()
        request.tts_req.text = text
        request.tts_req.domain = domain
        request.tts_req.trace_id = trace_id or f"custom_tts_{uuid.uuid4().hex[:12]}"
        request.tts_req.is_interrupted = is_interrupted
        request.tts_req.priority_weight = max(0, int(priority_weight))
        request.tts_req.priority_level.value = int(priority)

        self.get_logger().info(
            f"Sending PlayTts: domain={domain} priority={priority} "
            f"interrupted={is_interrupted} text={text!r}"
        )

        response = None
        for i in range(MAX_RETRIES):
            future = self._client.call_async(request)
            rclpy.spin_until_future_complete(
                self, future, timeout_sec=SERVICE_CALL_TIMEOUT_SEC
            )
            if future.done():
                response = future.result()
                break
            self.get_logger().info(f"retrying PlayTts... [{i + 1}/{MAX_RETRIES}]")
            time.sleep(0.2)

        if response is None:
            self.get_logger().error("PlayTts timed out / no response")
            return False

        ok = bool(response.tts_resp.is_success)
        self.get_logger().info(
            "PlayTts response: "
            f"code={response.header.header.code} "
            f"status={response.header.status.value} "
            f"is_success={ok} "
            f"error_message={response.tts_resp.error_message!r}"
        )
        if not ok:
            self.get_logger().error(
                f"PlayTts rejected: {response.tts_resp.error_message or response.header.message}"
            )
        return ok


def play_input_lines(
    node: PlayTtsClient,
    *,
    domain: str = DEFAULT_DOMAIN,
    priority: int = DEFAULT_PRIORITY,
    priority_weight: int = 0,
    is_interrupted: bool = True,
) -> None:
    """Stay open. Each line is spoken; every Enter also prints the current time."""
    print(
        "Type text and press Enter to speak it. "
        "Each Enter also prints the current time. "
        "Ctrl-D or Ctrl-C to quit.",
        flush=True,
    )
    while True:
        try:
            line = input("> ")
        except EOFError:
            print(flush=True)
            return
        except KeyboardInterrupt:
            print(flush=True)
            return
        print(time.strftime("%Y-%m-%d %H:%M:%S"), flush=True)
        text = line.strip()
        if not text:
            continue
        node.speak(
            text=text,
            domain=domain,
            priority=priority,
            priority_weight=priority_weight,
            is_interrupted=is_interrupted,
        )


def _parse_priority(value: str) -> int:
    key = value.strip().lower()
    if key in PRIORITY_NAMES:
        return PRIORITY_NAMES[key]
    try:
        num = int(value, 0)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            f"priority must be int or one of {sorted(PRIORITY_NAMES)}"
        ) from exc
    return num


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Send text to robot TTS (PlayTts service)"
    )
    parser.add_argument(
        "text",
        nargs="?",
        help="Text for the robot to speak",
    )
    parser.add_argument(
        "-t",
        "--text",
        dest="text_flag",
        help="Text for the robot to speak (alternative to positional)",
    )
    parser.add_argument(
        "--domain",
        default=DEFAULT_DOMAIN,
        help=f"Caller domain tag (default: {DEFAULT_DOMAIN})",
    )
    parser.add_argument(
        "--priority",
        type=_parse_priority,
        default=DEFAULT_PRIORITY,
        help="Priority value or name: background/service/mission/interaction/warning/safety",
    )
    parser.add_argument(
        "--priority-weight",
        type=int,
        default=0,
        help="Extra priority weight 0-99 (default: 0)",
    )
    parser.add_argument(
        "--no-interrupt",
        action="store_true",
        help="Do not interrupt same-priority speech; queue instead",
    )
    parser.add_argument(
        "--trace-id",
        default=None,
        help="Optional request trace id",
    )
    parser.add_argument(
        "--wait",
        type=float,
        default=30.0,
        help="Seconds to wait for PlayTts service (default: 30)",
    )
    parsed, ros_args = parser.parse_known_args(args=argv)

    text = parsed.text_flag or parsed.text
    is_interrupted = not parsed.no_interrupt

    owned_context = not rclpy.ok()
    if owned_context:
        rclpy.init(args=ros_args)
    node = None
    ok = True
    try:
        node = PlayTtsClient()
        if not node.wait_for_service(timeout_sec=parsed.wait):
            node.get_logger().error(f"Service not available: {PLAY_TTS_SERVICE}")
            return 1
        if text and str(text).strip():
            ok = node.speak(
                text=str(text).strip(),
                domain=parsed.domain,
                priority=parsed.priority,
                priority_weight=parsed.priority_weight,
                is_interrupted=is_interrupted,
                trace_id=parsed.trace_id,
            )
        play_input_lines(
            node,
            domain=parsed.domain,
            priority=parsed.priority,
            priority_weight=parsed.priority_weight,
            is_interrupted=is_interrupted,
        )
        return 0 if ok else 1
    finally:
        if node is not None:
            node.destroy_node()
        if owned_context and rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

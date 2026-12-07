#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""订阅告警事件，用 espeak-ng 本地 TTS 播报（可打断）。"""

from __future__ import annotations

import os
import signal
import subprocess
import tempfile
from typing import Dict, Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


DEFAULT_PHRASES: Dict[str, str] = {
    'lost': '跟丢了，请重新比 OK',
    'avoiding': '前方有障碍，正在绕行',
    'avoid_fail': '无法绕行，已停止',
    'too_far': '距离太远，请靠近后再比 OK',
    'cancel': '已取消跟随',
}


class VoiceAlertNode(Node):
    def __init__(self) -> None:
        super().__init__('voice_alert')
        self.declare_parameter('event_topic', '/voice_alert/event')
        self.declare_parameter('tts_engine', 'espeak-ng')
        self.declare_parameter('tts_voice', 'zh')
        self.declare_parameter('tts_interrupt', True)
        self.declare_parameter('enabled', True)

        self.engine = str(self.get_parameter('tts_engine').value)
        self.voice = str(self.get_parameter('tts_voice').value)
        self.interrupt = bool(self.get_parameter('tts_interrupt').value)
        self.enabled = bool(self.get_parameter('enabled').value)

        self._proc: Optional[subprocess.Popen] = None
        self._play_proc: Optional[subprocess.Popen] = None

        topic = self.get_parameter('event_topic').value
        self.create_subscription(String, topic, self.on_event, 10)
        self.get_logger().info(f'voice_alert ready on {topic}, engine={self.engine}, voice={self.voice}')

    def _stop_playback(self) -> None:
        for p in (self._play_proc, self._proc):
            if p is not None and p.poll() is None:
                try:
                    os.killpg(os.getpgid(p.pid), signal.SIGTERM)
                except Exception:
                    try:
                        p.terminate()
                    except Exception:
                        pass
        self._play_proc = None
        self._proc = None

    def on_event(self, msg: String) -> None:
        if not self.enabled:
            return
        key = msg.data.strip()
        text = DEFAULT_PHRASES.get(key, key)
        if not text:
            return
        self.get_logger().info(f'speak: [{key}] {text}')
        if self.interrupt:
            self._stop_playback()

        wav = tempfile.NamedTemporaryFile(suffix='.wav', delete=False)
        wav_path = wav.name
        wav.close()
        try:
            self._proc = subprocess.Popen(
                [self.engine, '-v', self.voice, '-w', wav_path, text],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                preexec_fn=os.setsid,
            )
            self._proc.wait(timeout=10)
            self._play_proc = subprocess.Popen(
                ['paplay', wav_path],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                preexec_fn=os.setsid,
            )
        except FileNotFoundError as e:
            self.get_logger().error(f'TTS/play missing: {e}')
        except Exception as e:
            self.get_logger().error(f'TTS failed: {e}')
        finally:
            try:
                os.unlink(wav_path)
            except OSError:
                pass


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VoiceAlertNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_playback()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

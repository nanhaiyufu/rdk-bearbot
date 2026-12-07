#!/usr/bin/env python3
"""Q1 -> 地瓜 路线A 首验工具（跑在 RDK X5 上，全程只读）。

只订阅 Q1 出厂广播的话题，不发布任何话题、不调用任何控制服务。

用法（经 start.sh 加载 ROS/SDK 环境）：
  ./start.sh                      # 等同 --check：链路 + 服务发现 + 话题清单
  ./start.sh --check
  ./start.sh --echo               # 一直听，Ctrl+C 退出
  ./start.sh --echo --seconds 60  # 听 60 秒；期间对 Q1 说话（先唤醒"你好启仔"）

退出码：
  0 成功（echo 模式：至少收到一条消息）
  2 BLOCKED（链路不通 / 服务发现失败）
  3 到时未收到任何消息（排查：开发者模式 / ROS_DOMAIN_ID / FastDDS 网卡白名单 / Q1 未唤醒）

验收判据：终端出现 FIRST_MESSAGE_OK 和 FINAL 文本行，即"Q1→地瓜"真机打通。
"""
import argparse
import os
from pathlib import Path
import sys
import time

ASR_TOPIC = '/aima/agent/asr_result'
TOUCH_TOPIC = '/aima/hal/touch/state'
CHECK_SERVICE = '/aimdk_5Fmsgs/srv/GetMcAction'


def parameters(argv=None):
    p = argparse.ArgumentParser(description='Q1 -> X5 read-only listener')
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true',
                      help='Read-only link/discovery check (default)')
    mode.add_argument('--echo', action='store_true',
                      help='Subscribe and print ASR / touch messages')
    p.add_argument('--seconds', type=float, default=0.0,
                   help='Echo duration; 0 = until Ctrl+C')
    p.add_argument('--topic', default=ASR_TOPIC, help='ASR topic override')
    a = p.parse_args(argv)
    if a.seconds < 0:
        p.error('--seconds must be >= 0')
    return a


def link_ready():
    try:
        return Path('/sys/class/net/eth0/carrier').read_text().strip() == '1'
    except OSError:
        return False


def ts():
    return time.strftime('%H:%M:%S')


def main(argv=None):
    args = parameters(argv)
    if not link_ready():
        print('BLOCKED: eth0 carrier is not 1. X5 -> Q1 Ethernet link is down; '
              'nothing received, nothing sent.', flush=True)
        return 2

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from aimdk_msgs.msg import AsrResult, TouchState
    from aimdk_msgs.srv import GetMcAction

    rclpy.init()
    node = Node('x5_q1_listen')
    received = [0]

    def first_message():
        received[0] += 1
        if received[0] == 1:
            print('FIRST_MESSAGE_OK', flush=True)

    def on_asr(msg):
        first_message()
        kind = 'FINAL' if msg.is_final else 'interim'
        print('%s | ASR %s | %s | conf=%.2f' % (
            ts(), kind, msg.text, msg.confidence), flush=True)

    def on_touch(msg):
        first_message()
        print('%s | TOUCH sensor=%d event=%d' % (
            ts(), msg.sensor_id, msg.event_type), flush=True)

    try:
        if args.check or not args.echo:
            client = node.create_client(GetMcAction, CHECK_SERVICE)
            if not client.wait_for_service(timeout_sec=8.0):
                print('BLOCKED: %s not discovered in 8s. Check: Q1 developer '
                      'mode enabled in APP, ROS_DOMAIN_ID=0, FastDDS interface '
                      'whitelist includes this X5 IP.' % CHECK_SERVICE, flush=True)
                return 2
            print('CHECK_OK: service discovered: %s' % CHECK_SERVICE, flush=True)
            names = node.get_topic_names_and_types()
            aima = [(n, t) for n, t in names if n.startswith('/aima/')]
            print('Q1 topics visible: %d' % len(aima), flush=True)
            for n, t in sorted(aima):
                print('  %s  [%s]' % (n, ','.join(t)), flush=True)
            if not aima:
                print('WARN: no /aima/ topics visible yet; DDS discovery may '
                      'need a few more seconds.', flush=True)
            return 0

        # echo 模式
        node.create_subscription(AsrResult, args.topic, on_asr,
                                 qos_profile_sensor_data)
        node.create_subscription(TouchState, TOUCH_TOPIC, on_touch, 10)
        print('LISTENING: %s + %s (read-only). Speak to Q1 after waking it.'
              % (args.topic, TOUCH_TOPIC), flush=True)
        deadline = time.monotonic() + args.seconds if args.seconds > 0 else None
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
            if deadline is not None and time.monotonic() >= deadline:
                break
        if received[0] == 0:
            print('NO_MESSAGE: timed out with 0 messages. Check: Q1 developer '
                  'mode / ROS_DOMAIN_ID=0 / FastDDS whitelist / Q1 awake and '
                  'spoken to.', flush=True)
            return 3
        print('DONE: %d messages received.' % received[0], flush=True)
        return 0
    except KeyboardInterrupt:
        print('INTERRUPTED: %d messages received.' % received[0], flush=True)
        return 0 if received[0] else 3
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
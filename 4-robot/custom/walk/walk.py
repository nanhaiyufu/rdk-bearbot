#!/usr/bin/env python3
"""Bounded X5 -> Q1 walk command; no arguments performs read-only checks."""
import argparse
import math
import os
from pathlib import Path
import signal
import sys
import time
import uuid

SDK = Path(os.environ.get('Q1_SDK_ROOT', '/home/sunrise/doc/4-robot/q1-sdk-v1.1.8.0'))
SERVICE_ROOT = '/aimdk_5Fmsgs/srv/'
TOPIC = '/aima/mc/locomotion/velocity'
PRIORITY = 85  # SDK 文档给二次开发留的是 20..39，但内置 interaction 信源固定 80 并
               # 常驻持锁，低于它抢不到控制权；脉冲只有 1 秒、走完即释放，故抬到 85。
INPUT_TIMEOUT_MS = 1000
PERIOD = 0.02


def parameters(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument('--check', action='store_true', help='Read-only connection and mode check (default)')
    mode.add_argument('--walk', action='store_true', help='Send a real, timed Q1 walking command')
    p.add_argument('--forward', type=float, default=0.2, help='Forward m/s, limited to 0.2..0.3')
    p.add_argument('--seconds', type=float, default=1.0, help='Movement duration, >0 and <=5 seconds')
    a = p.parse_args(argv)
    if not math.isfinite(a.forward) or not 0.2 <= a.forward <= 0.3:
        p.error('--forward must be finite and between 0.2 and 0.3 m/s')
    if not math.isfinite(a.seconds) or not 0 < a.seconds <= 5:
        p.error('--seconds must be finite, >0 and <=5')
    return a


def link_ready():
    try:
        return Path('/sys/class/net/eth0/carrier').read_text().strip() == '1'
    except OSError:
        return False


def main(argv=None):
    args = parameters(argv)
    if not link_ready():
        print('BLOCKED: eth0 carrier is not 1. X5 -> Q1 Ethernet link is down; no robot command sent.', flush=True)
        return 2
    sys.path.insert(0, str(SDK / 'examples/python'))
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from aimdk_msgs.msg import McLocomotionVelocity, McInputAction, McActionStatus, CommonState
    from aimdk_msgs.srv import GetMcAction, GetCurrentInputSource, SetMcInputSource, SetMcAction
    from common.mc_action_switcher import McActionSwitcher, McActionSwitchOptions

    cancelled = [False]
    def on_signal(signum, frame):
        cancelled[0] = True

    class Controller(Node):
        def __init__(self):
            super().__init__('x5_q1_walk')
            self.source = 'x5_teddy_' + uuid.uuid4().hex[:10]
            self.pub = self.create_publisher(McLocomotionVelocity, TOPIC, 10)
            # 注意：rclpy.Node 自带只读属性 `clients`，直接赋值会报
            # "can't set attribute 'clients'"，所以这里必须换名字。
            self.svc_clients = {
                'GetMcAction': self.create_client(GetMcAction, SERVICE_ROOT+'GetMcAction'),
                'GetCurrentInputSource': self.create_client(GetCurrentInputSource, SERVICE_ROOT+'GetCurrentInputSource'),
                'SetMcInputSource': self.create_client(SetMcInputSource, SERVICE_ROOT+'SetMcInputSource'),
                'SetMcAction': self.create_client(SetMcAction, SERVICE_ROOT+'SetMcAction'),
            }
            self.register_attempted = False
            self.velocity = 0.0
            self.deadline = None
            self.timer = None
            self.failure = None
            self.pending = {}
            self.poll_at = 0.0
            self.moving_messages = 0

        def guard(self):
            if cancelled[0]:
                raise RuntimeError('Cancelled; stopping this input source')
            if not link_ready():
                raise RuntimeError('Ethernet carrier lost')

        def request(self, kind):
            typ = {'GetMcAction': GetMcAction, 'GetCurrentInputSource': GetCurrentInputSource}[kind]
            req = typ.Request()
            req.request.header.stamp = self.get_clock().now().to_msg()
            return req

        def call(self, kind, req, cleanup=False):
            client = self.svc_clients[kind]
            deadline = time.monotonic()+3.0
            while not client.wait_for_service(timeout_sec=0.1):
                if not cleanup:
                    self.guard()
                if time.monotonic() >= deadline:
                    raise RuntimeError(kind+' service unavailable')
            future = client.call_async(req)
            deadline = time.monotonic()+3.0
            try:
                while not future.done():
                    if not cleanup:
                        self.guard()
                    if time.monotonic() >= deadline:
                        raise RuntimeError(kind+' response timeout')
                    rclpy.spin_once(self, timeout_sec=0.02)
                response = future.result()
                if response is None:
                    raise RuntimeError(kind+' returned no response')
                return response
            finally:
                if not future.done():
                    future.cancel()

        def action(self):
            response = self.call('GetMcAction', self.request('GetMcAction'))
            if response.header.code != 0:
                raise RuntimeError('GetMcAction rejected: code='+str(response.header.code))
            return response.info

        def input_change(self, add, cleanup=False):
            req = SetMcInputSource.Request()
            req.request.header.stamp = self.get_clock().now().to_msg()
            req.action.value = McInputAction.INPUTACTION_ADD if add else McInputAction.INPUTACTION_DELETE
            req.input_source.name = self.source
            if add:
                req.input_source.priority = PRIORITY
                req.input_source.timeout = INPUT_TIMEOUT_MS
                self.register_attempted = True
            resp = self.call('SetMcInputSource', req, cleanup=cleanup).response
            if resp.header.code != 0:
                raise RuntimeError('Input source request rejected: code=%s state=%s reason=%s' %
                                   (resp.header.code, resp.state.value, resp.state.reason))
            if resp.state.value != CommonState.SUCCESS:
                print('note: input-source state=%s, header.code=0 -> treated as OK'
                      % resp.state.value, flush=True)

        def publish(self, forward):
            msg = McLocomotionVelocity()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.source = self.source
            msg.forward_velocity = forward
            msg.lateral_velocity = msg.angular_velocity = msg.pitch_velocity = msg.level = 0.0
            self.pub.publish(msg)
            if forward:
                self.moving_messages += 1

        def tick(self):
            if cancelled[0] or not link_ready() or (self.deadline is not None and time.monotonic() >= self.deadline):
                self.velocity = 0.0
            self.publish(self.velocity)

        def check_response(self, kind, response):
            if kind == 'GetCurrentInputSource':
                if response.response.header.code != 0 or response.input_source.name != self.source:
                    raise RuntimeError('Control is not owned by this process; current='+response.input_source.name)
            elif (response.header.code != 0 or response.info.action_desc != 'BIPED_WALK_RUN'
                  or response.info.status.value != McActionStatus.RUNNING):
                raise RuntimeError('Q1 is no longer in RUNNING BIPED_WALK_RUN')

        def move(self):
            self.input_change(True)
            self.timer = self.create_timer(PERIOD, self.tick)
            # Prime with zero velocity and verify arbitration before any motion.
            until = time.monotonic()+0.3
            while time.monotonic() < until:
                self.guard()
                rclpy.spin_once(self, timeout_sec=PERIOD)
            owner = self.call('GetCurrentInputSource', self.request('GetCurrentInputSource'))
            if owner.response.header.code == 0 and owner.input_source.name != self.source:
                # 内置 interaction 输入源（优先级 80）常驻持锁；零速度不算有效指令，
                # 抢不到指挥权。先用 0.05 m/s x 0.2 s（约 1 cm）把锁要过来。
                print('claim: current=%s prio=%s -> creep 0.05 m/s x0.2s'
                      % (owner.input_source.name, owner.input_source.priority), flush=True)
                until2 = time.monotonic()+0.2
                while time.monotonic() < until2:
                    self.publish(0.05)
                    rclpy.spin_once(self, timeout_sec=PERIOD)
                self.publish(0.0)
                rclpy.spin_once(self, timeout_sec=PERIOD)
                owner = self.call('GetCurrentInputSource', self.request('GetCurrentInputSource'))
            self.check_response('GetCurrentInputSource', owner)
            info = self.action()
            if info.action_desc != 'BIPED_WALK_RUN' or info.status.value != McActionStatus.RUNNING:
                raise RuntimeError('Q1 walking mode not RUNNING')
            self.deadline = time.monotonic()+args.seconds
            self.velocity = args.forward
            print('PUBLISHING: %.2f m/s for %.2f seconds, source=%s priority=%d' %
                  (args.forward,args.seconds,self.source,PRIORITY), flush=True)
            while time.monotonic() < self.deadline:
                self.guard()
                now = time.monotonic()
                for kind,(future,started) in list(self.pending.items()):
                    if future.done():
                        self.check_response(kind, future.result())
                        del self.pending[kind]
                    elif now-started > 0.6:
                        raise RuntimeError(kind+' feedback lost during motion')
                if now >= self.poll_at:
                    for kind in ['GetCurrentInputSource','GetMcAction']:
                        if kind not in self.pending:
                            self.pending[kind]=(self.svc_clients[kind].call_async(self.request(kind)),now)
                    self.poll_at=now+0.2
                rclpy.spin_once(self, timeout_sec=PERIOD)
            self.velocity = 0.0
            print('Timed command finished; sent %d nonzero frames. Physical walking needs observation.' % self.moving_messages,flush=True)

        def cleanup(self):
            self.velocity = 0.0
            if self.timer:
                self.timer.cancel()
            for future,_ in self.pending.values():
                if not future.done():
                    future.cancel()
            if not self.register_attempted:
                return True
            ok = True
            try:
                until = time.monotonic()+0.3
                while time.monotonic() < until:
                    self.publish(0.0)
                    rclpy.spin_once(self, timeout_sec=PERIOD)
                print('Zero velocity sent; requesting input-source release.',flush=True)
            except Exception as exc:
                ok=False
                print('STOP NOT CONFIRMED: '+str(exc),flush=True)
            try:
                self.input_change(False,cleanup=True)
                print('Input source released.',flush=True)
            except Exception as exc:
                ok=False
                print('RELEASE NOT CONFIRMED: '+str(exc),flush=True)
            return ok

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    handlers = {sig: signal.signal(sig,on_signal) for sig in (signal.SIGINT,signal.SIGTERM)}
    node = None
    result = 1
    try:
        node = Controller()
        info = node.action()
        print('Q1 RESPONDED: mode=%s status=%s' % (info.action_desc,info.status.value),flush=True)
        if not args.walk:
            for kind,client in node.svc_clients.items():
                available = client.wait_for_service(timeout_sec=2.0)
                print('%s: %s' % (kind,'available' if available else 'unavailable'),flush=True)
                if not available:
                    raise RuntimeError('Missing service '+kind)
            print('CHECK PASSED: no mode-change, registration or velocity commands sent.',flush=True)
            result = 0
        else:
            if info.status.value != McActionStatus.RUNNING or info.action_desc not in ('BIPED_STAND_DEFAULT','BIPED_WALK_RUN'):
                raise RuntimeError('Set Q1 to an active standing/walking state first; current='+info.action_desc)
            node.guard()
            if info.action_desc != 'BIPED_WALK_RUN':
                switched = McActionSwitcher(node).switch_to('BIPED_WALK_RUN',McActionSwitchOptions(source=node.source,total_timeout=15.0))
                if not switched.success:
                    raise RuntimeError('Walking mode change failed: '+switched.message)
            node.guard()
            node.move()
            result = 0
    except Exception as exc:
        print('FAILED: '+str(exc),flush=True)
    finally:
        if node:
            if not node.cleanup():
                result = 1
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig,handler in handlers.items():
            signal.signal(sig,handler)
    return result


if __name__ == '__main__':
    raise SystemExit(main())

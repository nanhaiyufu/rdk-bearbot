#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""人体跟随策略节点：手势状态机 + 米制距离 + 左右绕障 + /cmd_vel。"""

from __future__ import annotations

import time
import math
from collections import deque
from enum import Enum
from typing import Dict, Optional, Tuple

import numpy as np
import rclpy
from ai_msgs.msg import PerceptionTargets
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from follow_msgs.msg import FollowStatus


class State(str, Enum):
    IDLE = 'IDLE'
    FOLLOWING = 'FOLLOWING'
    AVOIDING = 'AVOIDING'
    STOPPED_ALERT = 'STOPPED_ALERT'


GESTURE_OK = 11
GESTURE_PALM = 5


class FollowManagerNode(Node):
    def __init__(self) -> None:
        super().__init__('follow_manager')

        self.declare_parameter('desired_distance', 1.5)
        self.declare_parameter('distance_band_near', 1.0)
        self.declare_parameter('distance_band_far_walk', 2.0)
        self.declare_parameter('distance_band_run_max', 3.0)
        self.declare_parameter('lock_max_distance', 3.0)
        self.declare_parameter('v_max_linear', 1.8)
        self.declare_parameter('v_max_angular', 1.0)
        self.declare_parameter('v_max_reverse', 0.3)
        self.declare_parameter('approach_backup_max', 1.0)
        self.declare_parameter('lost_timeout_sec', 1.5)
        self.declare_parameter('obstacle_stop_distance', 0.8)
        self.declare_parameter('avoid_fail_timeout_sec', 3.0)
        self.declare_parameter('over_shoulder_ratio', 0.45)
        self.declare_parameter('palm_priority', True)
        self.declare_parameter('img_width', 960)
        self.declare_parameter('img_height', 544)
        self.declare_parameter('yaw_deadzone_px', 40.0)
        self.declare_parameter('control_rate_hz', 15.0)
        self.declare_parameter('run_speed_threshold', 0.6)
        self.declare_parameter('approach_depth_drop_mps', 1.2)
        self.declare_parameter('body_topic', '/hobot_mono2d_body_detection')
        self.declare_parameter('gesture_topic', '/hobot_hand_gesture_detection')
        self.declare_parameter('depth_topic', '/StereoNetNode/stereonet_depth')
        self.declare_parameter('camera_info_topic', '/StereoNetNode/stereonet_depth/camera_info')
        self.declare_parameter('max_depth_age_sec', 0.3)
        self.declare_parameter('max_sync_delta_sec', 0.12)
        self.declare_parameter('min_depth_valid_ratio', 0.25)
        self.declare_parameter('distance_hysteresis', 0.15)
        # 测距标定：两点标定得出的比例系数，1.0 表示不修正
        self.declare_parameter('depth_scale', 1.0)
        # 距离趋势判定
        self.declare_parameter('trend_threshold_mps', 0.25)
        self.declare_parameter('trend_window_sec', 0.6)
        self.declare_parameter('trend_ema_alpha', 0.3)
        # 新目标出现事件
        self.declare_parameter('new_target_frames', 5)
        self.declare_parameter('new_target_min_height_ratio', 0.08)
        self.declare_parameter('new_target_cooldown_sec', 5.0)
        self.declare_parameter('event_topic', '/follow_manager/event')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('status_topic', '/follow_manager/status')
        self.declare_parameter('voice_topic', '/voice_alert/event')

        self.desired_distance = float(self.get_parameter('desired_distance').value)
        self.band_near = float(self.get_parameter('distance_band_near').value)
        self.band_far_walk = float(self.get_parameter('distance_band_far_walk').value)
        self.band_run_max = float(self.get_parameter('distance_band_run_max').value)
        self.lock_max_distance = float(self.get_parameter('lock_max_distance').value)
        self.v_max_linear = float(self.get_parameter('v_max_linear').value)
        self.v_max_angular = float(self.get_parameter('v_max_angular').value)
        self.v_max_reverse = float(self.get_parameter('v_max_reverse').value)
        self.approach_backup_max = float(self.get_parameter('approach_backup_max').value)
        self.lost_timeout_sec = float(self.get_parameter('lost_timeout_sec').value)
        self.obstacle_stop_distance = float(self.get_parameter('obstacle_stop_distance').value)
        self.avoid_fail_timeout_sec = float(self.get_parameter('avoid_fail_timeout_sec').value)
        self.over_shoulder_ratio = float(self.get_parameter('over_shoulder_ratio').value)
        self.palm_priority = bool(self.get_parameter('palm_priority').value)
        self.img_width = int(self.get_parameter('img_width').value)
        self.img_height = int(self.get_parameter('img_height').value)
        self.yaw_deadzone_px = float(self.get_parameter('yaw_deadzone_px').value)
        self.run_speed_threshold = float(self.get_parameter('run_speed_threshold').value)
        self.approach_depth_drop_mps = float(self.get_parameter('approach_depth_drop_mps').value)

        self.max_depth_age_sec = float(self.get_parameter('max_depth_age_sec').value)
        self.max_sync_delta_sec = float(self.get_parameter('max_sync_delta_sec').value)
        self.min_depth_valid_ratio = float(self.get_parameter('min_depth_valid_ratio').value)
        self.distance_hysteresis = float(self.get_parameter('distance_hysteresis').value)
        self.depth_scale = float(self.get_parameter('depth_scale').value)
        self.trend_threshold = float(self.get_parameter('trend_threshold_mps').value)
        self.trend_window = float(self.get_parameter('trend_window_sec').value)
        self.trend_alpha = float(self.get_parameter('trend_ema_alpha').value)
        self.new_target_frames = int(self.get_parameter('new_target_frames').value)
        self.new_target_min_h = float(self.get_parameter('new_target_min_height_ratio').value)
        self.new_target_cooldown = float(self.get_parameter('new_target_cooldown_sec').value)
        self.range_state = 'UNKNOWN'
        self.bearing_deg = float('nan')
        self.valid_ratio = 0.0
        # 距离趋势与可信度
        self.dist_rate = 0.0
        self.dist_rate_ts = 0.0
        self.dist_trend = 'STATIC'
        self.dist_confidence = 0
        self.dist_hist: deque = deque(maxlen=60)
        # 新目标出现检测
        self.id_streak: Dict[int, int] = {}
        self.id_last_seen: Dict[int, float] = {}
        self.announced_ids: Dict[int, float] = {}
        self.depth_received_at = 0.0
        self.depth_stamp = 0.0
        self.body_stamp = 0.0
        self.camera_fx = 0.0
        self.camera_cx = 0.0
        self.camera_width = 0
        self.state = State.IDLE
        self.locked_id: Optional[int] = None
        self.last_seen_locked = 0.0
        self.last_distance: Optional[float] = None
        self.prev_distance: Optional[float] = None
        self.prev_distance_ts = 0.0
        self.target_speed_est = 0.0
        self.backup_accum_m = 0.0
        self.avoid_enter_ts = 0.0
        self.avoid_side = 1  # +1 left turn, -1 right turn
        self.last_alert = ''
        self.last_cmd = Twist()

        self.bodies: Dict[int, dict] = {}
        self.gestures: Dict[int, int] = {}
        self.depth_img: Optional[np.ndarray] = None  # meters
        self.depth_wh: Tuple[int, int] = (0, 0)

        body_topic = self.get_parameter('body_topic').value
        gesture_topic = self.get_parameter('gesture_topic').value
        depth_topic = self.get_parameter('depth_topic').value

        self.create_subscription(PerceptionTargets, body_topic, self.on_body, 10)
        self.create_subscription(PerceptionTargets, gesture_topic, self.on_gesture, 10)
        self.create_subscription(Image, depth_topic, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self.on_camera_info, qos_profile_sensor_data)

        self.cmd_pub = self.create_publisher(Twist, self.get_parameter('cmd_vel_topic').value, 10)
        self.status_pub = self.create_publisher(
            FollowStatus, self.get_parameter('status_topic').value, 10)
        self.voice_pub = self.create_publisher(String, self.get_parameter('voice_topic').value, 10)
        self.event_pub = self.create_publisher(String, self.get_parameter('event_topic').value, 10)

        rate = float(self.get_parameter('control_rate_hz').value)
        self.create_timer(1.0 / max(rate, 1.0), self.on_timer)

        self.get_logger().info(
            f'follow_manager ready: body={body_topic}, gesture={gesture_topic}, depth={depth_topic}')

    # ------------------------------------------------------------------ callbacks
    def on_body(self, msg: PerceptionTargets) -> None:
        now = time.monotonic()
        self.body_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        bodies: Dict[int, dict] = {}
        for t in msg.targets:
            if t.type not in ('person', 'body', 'human'):
                # mono2d 常用 type=person；兼容其它
                if not any(r.type in ('body', 'person') for r in t.rois):
                    continue
            body_roi = None
            hand_rois = []
            face_rois = []
            for r in t.rois:
                if r.type in ('body', 'person', ''):
                    if body_roi is None or r.type == 'body':
                        body_roi = r.rect
                elif r.type == 'hand':
                    hand_rois.append(r.rect)
                elif r.type in ('face', 'head'):
                    face_rois.append(r.rect)
            if body_roi is None and t.rois:
                body_roi = t.rois[0].rect
            if body_roi is None:
                continue
            tid = int(t.track_id)
            bodies[tid] = {
                'body': body_roi,
                'hands': hand_rois,
                'faces': face_rois,
                'ts': now,
            }
            if self.locked_id is not None and tid == self.locked_id:
                self.last_seen_locked = now
        self.bodies = bodies
        if self.locked_id is not None and self.locked_id in bodies:
            self.last_seen_locked = now

        # 新目标出现检测：统计每个 id 的连续帧数
        for tid in bodies:
            self.id_streak[tid] = self.id_streak.get(tid, 0) + 1
            self.id_last_seen[tid] = now
        # 清掉超过 1 s 没出现的 id
        for tid in list(self.id_streak.keys()):
            if now - self.id_last_seen.get(tid, now) > 1.0:
                self.id_streak.pop(tid, None)
                self.id_last_seen.pop(tid, None)
                self.announced_ids.pop(tid, None)

    def on_gesture(self, msg: PerceptionTargets) -> None:
        gestures: Dict[int, int] = {}
        for t in msg.targets:
            gval = None
            for a in t.attributes:
                if a.type == 'gesture':
                    gval = int(a.value)
                    break
            if gval is None:
                continue
            gestures[int(t.track_id)] = gval
        self.gestures = gestures

    def on_depth(self, msg: Image) -> None:
        h, w = msg.height, msg.width
        if msg.encoding in ('32FC1', '32FC'):
            arr = np.frombuffer(msg.data, dtype=np.float32).reshape(h, w)
            depth_m = arr
        elif msg.encoding in ('16UC1', 'mono16'):
            arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(h, w).astype(np.float32)
            # Stereonet 常见为毫米
            depth_m = arr / 1000.0
        else:
            self.get_logger().warn(f'unsupported depth encoding: {msg.encoding}', throttle_duration_sec=5.0)
            return
        # 滤掉无效
        depth_m = np.where((depth_m > 0.05) & (depth_m < 20.0), depth_m, np.nan)
        self.depth_img = depth_m
        self.depth_wh = (w, h)
        self.depth_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.depth_received_at = time.monotonic()

    def on_camera_info(self, msg: CameraInfo) -> None:
        self.camera_width = msg.width
        self.camera_fx = float(msg.p[0] or msg.k[0])
        self.camera_cx = float(msg.p[2] or msg.k[2])

    def depth_is_fresh(self) -> bool:
        if self.depth_img is None or time.monotonic() - self.depth_received_at > self.max_depth_age_sec:
            return False
        if self.body_stamp and self.depth_stamp:
            return abs(self.body_stamp - self.depth_stamp) <= self.max_sync_delta_sec
        return False

    # ------------------------------------------------------------------ helpers
    def _sample_depth_pure(self, rect) -> Tuple[Optional[float], float]:
        """只读采样，不修改 valid_ratio / bearing_deg。返回 (距离, 有效占比)。"""
        if not self.depth_is_fresh():
            return None, 0.0
        dw, dh = self.depth_wh
        if dw <= 0 or dh <= 0 or self.img_width <= 0 or self.img_height <= 0:
            return None, 0.0
        sx = dw / float(self.img_width)
        sy = dh / float(self.img_height)
        cx = rect.x_offset + rect.width * 0.5
        cy = rect.y_offset + rect.height * 0.65
        x = int(np.clip(cx * sx, 0, dw - 1))
        y = int(np.clip(cy * sy, 0, dh - 1))
        half_w = max(int(rect.width * sx * 0.15), 2)
        half_h = max(int(rect.height * sy * 0.15), 2)
        x0, x1 = max(0, x - half_w), min(dw, x + half_w)
        y0, y1 = max(0, y - half_h), min(dh, y + half_h)
        patch = self.depth_img[y0:y1, x0:x1]
        if patch.size == 0:
            return None, 0.0
        ratio = float(np.isfinite(patch).sum() / patch.size)
        if ratio < self.min_depth_valid_ratio:
            return None, ratio
        val = np.nanmedian(patch)
        if not np.isfinite(val):
            return None, ratio
        return float(val), ratio

    def update_distance_trend(self, dist: Optional[float], now: float) -> None:
        """用滑动窗口线性回归估计距离变化率，再判靠近/远离。

        为什么不用相邻两帧差值：静止时深度噪声 2 cm 在 1/15 s 上就是 0.3 m/s，
        远超判定阈值，会把"站着不动"误判成"正在靠近"。
        改成 0.6 s 窗口最小二乘，噪声被平均，真实运动响应仍在 0.5 s 量级。

        必须在更新 last_distance 之前调用。
        """
        if dist is not None and dist > 0:
            self.dist_hist.append((now, float(dist)))
        if len(self.dist_hist) < 5:
            return

        # 只保留窗口内的样本
        win = [(t, d) for t, d in self.dist_hist if now - t <= self.trend_window]
        if len(win) < 5:
            return

        n = float(len(win))
        t_mean = sum(w[0] for w in win) / n
        d_mean = sum(w[1] for w in win) / n
        num = sum((w[0] - t_mean) * (w[1] - d_mean) for w in win)
        den = sum((w[0] - t_mean) ** 2 for w in win)
        if den <= 1e-9:
            return
        slope = num / den
        a = min(max(self.trend_alpha, 0.05), 1.0)
        self.dist_rate = (1.0 - a) * self.dist_rate + a * slope

        if self.dist_rate < -self.trend_threshold:
            self.dist_trend = 'APPROACHING'
        elif self.dist_rate > self.trend_threshold:
            self.dist_trend = 'RECEDING'
        else:
            self.dist_trend = 'STATIC'

    def classify_confidence(self, dist: Optional[float], valid_ratio: float) -> int:
        """距离可信度分级，见 FollowStatus.msg 定义。"""
        if dist is None or dist <= 0:
            return 0
        if valid_ratio < self.min_depth_valid_ratio:
            return 0
        d = dist * self.depth_scale
        if d > 2.5:
            return 1
        if d > 1.5:
            return 2
        if d > 1.0:
            return 3
        return 4

    def check_new_targets(self, now: float) -> None:
        """连续 N 帧稳定出现、且框高占比够的目标，发一次 TARGET_APPEARED。

        连帧数门槛用于滤掉 mono2d 的偶发误检（实测会议室场景会多出 5~10 个框）。
        """
        for tid, streak in list(self.id_streak.items()):
            if streak < self.new_target_frames:
                continue
            last = self.announced_ids.get(tid)
            if last is not None and (now - last) < self.new_target_cooldown:
                continue
            item = self.bodies.get(tid)
            if item is None:
                continue
            b = item['body']
            if self.img_height > 0 and (float(b.height) / self.img_height) < self.new_target_min_h:
                continue
            self.announced_ids[tid] = now
            dist, ratio = self._sample_depth_pure(b)
            u = (b.x_offset + b.width * 0.5) / max(self.img_width, 1)
            payload = f'TARGET_APPEARED:{tid}:{(dist if dist is not None else -1):.2f}:{u:.3f}:{ratio:.2f}'
            msg = String()
            msg.data = payload
            self.event_pub.publish(msg)
            self.get_logger().info(f'new target event: {payload}')

    def sample_depth_at_body(self, rect) -> Optional[float]:
        self.valid_ratio = 0.0
        self.bearing_deg = float('nan')
        if not self.depth_is_fresh():
            return None
        dw, dh = self.depth_wh
        if dw <= 0 or dh <= 0 or self.img_width <= 0 or self.img_height <= 0:
            return None
        sx = dw / float(self.img_width)
        sy = dh / float(self.img_height)
        # 躯干中下部
        cx = rect.x_offset + rect.width * 0.5
        cy = rect.y_offset + rect.height * 0.65
        x = int(np.clip(cx * sx, 0, dw - 1))
        y = int(np.clip(cy * sy, 0, dh - 1))
        half_w = max(int(rect.width * sx * 0.15), 2)
        half_h = max(int(rect.height * sy * 0.15), 2)
        x0, x1 = max(0, x - half_w), min(dw, x + half_w)
        y0, y1 = max(0, y - half_h), min(dh, y + half_h)
        patch = self.depth_img[y0:y1, x0:x1]
        if patch.size == 0:
            return None
        self.valid_ratio = float(np.isfinite(patch).sum() / patch.size)
        if self.valid_ratio < self.min_depth_valid_ratio:
            return None
        val = np.nanmedian(patch)
        if not np.isfinite(val):
            return None
        if self.camera_fx > 0 and self.camera_width > 0:
            u = cx * self.camera_width / self.img_width
            self.bearing_deg = math.degrees(math.atan2(u - self.camera_cx, self.camera_fx))
        return float(val)

    def front_obstacle(self) -> Tuple[bool, float, float]:
        """返回 (有障碍, 左侧最小距离, 右侧最小距离)。"""
        if not self.depth_is_fresh():
            return False, 99.0, 99.0
        dw, dh = self.depth_wh
        y0 = int(dh * 0.35)
        y1 = int(dh * 0.75)
        x0 = int(dw * 0.25)
        x1 = int(dw * 0.75)
        mid = dw // 2
        roi = self.depth_img[y0:y1, x0:x1]
        left = self.depth_img[y0:y1, x0:mid]
        right = self.depth_img[y0:y1, mid:x1]

        def amin(a: np.ndarray) -> float:
            if a.size == 0:
                return 99.0
            v = np.nanmin(a)
            return float(v) if np.isfinite(v) else 99.0

        dmin = amin(roi)
        return dmin < self.obstacle_stop_distance, amin(left), amin(right)

    def hand_over_shoulder(self, body_rect, hand_rects) -> bool:
        if not hand_rects:
            return False
        shoulder_y = body_rect.y_offset + body_rect.height * self.over_shoulder_ratio
        for h in hand_rects:
            hand_cy = h.y_offset + h.height * 0.5
            if hand_cy <= shoulder_y:
                return True
        return False

    def speak(self, event: str) -> None:
        if event == self.last_alert and self.state == State.STOPPED_ALERT:
            return
        self.last_alert = event
        msg = String()
        msg.data = event
        self.voice_pub.publish(msg)
        self.get_logger().info(f'voice event: {event}')

    def publish_zero(self) -> None:
        self.last_cmd = Twist()
        self.cmd_pub.publish(self.last_cmd)

    def publish_status(self, detail: str = '') -> None:
        st = FollowStatus()
        st.stamp = self.get_clock().now().to_msg()
        st.state = self.state.value
        st.locked_id = int(self.locked_id or 0)
        st.distance_m = (float(self.last_distance) * self.depth_scale
                         if self.last_distance is not None else -1.0)
        st.linear_x = float(self.last_cmd.linear.x)
        st.angular_z = float(self.last_cmd.angular.z)
        st.last_alert = self.last_alert
        st.bearing_deg = float(self.bearing_deg) if math.isfinite(self.bearing_deg) else -999.0
        st.range_valid = self.last_distance is not None
        st.depth_valid_ratio = self.valid_ratio
        st.range_state = self.range_state
        st.range_frame_id = 'camera_optical_frame'
        st.distance_rate_mps = float(self.dist_rate)
        st.distance_trend = self.dist_trend
        st.distance_confidence = int(self.dist_confidence)
        st.detail = detail
        self.status_pub.publish(st)

    # ------------------------------------------------------------------ control
    def try_lock_from_gestures(self) -> None:
        palm_ids = [tid for tid, g in self.gestures.items() if g == GESTURE_PALM]
        ok_ids = [tid for tid, g in self.gestures.items() if g == GESTURE_OK]

        if self.palm_priority and palm_ids:
            # Palm 在 IDLE 无动作；其它状态取消
            return

        for tid in ok_ids:
            body = self.bodies.get(tid)
            if body is None:
                continue
            if not self.hand_over_shoulder(body['body'], body['hands']):
                # 手部框可能在 gesture 目标上；尝试用同 id 的任意 hand
                continue
            dist = self.sample_depth_at_body(body['body'])
            if dist is None:
                continue
            if dist > self.lock_max_distance:
                self.speak('too_far')
                continue
            self.locked_id = tid
            self.last_seen_locked = time.monotonic()
            self.backup_accum_m = 0.0
            self.dist_rate = 0.0
            self.dist_rate_ts = time.monotonic()
            self.dist_trend = 'STATIC'
            self.state = State.FOLLOWING
            self.get_logger().info(f'locked target id={tid}, dist={dist}')
            return

    def handle_palm(self) -> bool:
        if not self.palm_priority:
            return False
        for tid, g in self.gestures.items():
            if g != GESTURE_PALM:
                continue
            body = self.bodies.get(tid)
            # 有人体则检查过肩；无人体框时仍接受 Palm（跟丢后）
            if body is not None and not self.hand_over_shoulder(body['body'], body['hands']):
                continue
            self.state = State.IDLE
            self.range_state = 'UNKNOWN'
            self.last_distance = None
            self.locked_id = None
            self.last_alert = ''
            self.dist_rate = 0.0
            self.dist_trend = 'STATIC'
            self.dist_confidence = 0
            self.publish_zero()
            self.speak('cancel')
            return True
        return False

    def compute_follow_cmd(self, body_rect, dist: Optional[float]) -> Twist:
        cmd = Twist()
        cx = body_rect.x_offset + body_rect.width * 0.5
        err_x = cx - self.img_width * 0.5
        if abs(err_x) > self.yaw_deadzone_px:
            cmd.angular.z = float(np.clip(
                -err_x / (self.img_width * 0.5) * self.v_max_angular,
                -self.v_max_angular, self.v_max_angular))

        if dist is None:
            cmd.angular.z = 0.0
            return cmd

        if dist < self.band_near:
            self.range_state = 'TOO_CLOSE'
            cmd.angular.z = 0.0
        elif dist > self.lock_max_distance or (
                self.range_state == 'TOO_FAR' and
                dist > self.lock_max_distance - self.distance_hysteresis):
            self.range_state = 'TOO_FAR'
            cmd.angular.z = 0.0
        elif dist < self.desired_distance + 0.25:
            self.range_state = 'HOLD'
        else:
            self.range_state = 'FOLLOW'
            cmd.linear.x = float(np.clip(
                0.5 * (dist - self.desired_distance), 0.0, self.v_max_linear))
        return cmd

    def on_timer(self) -> None:
        now = time.monotonic()

        # 新目标出现事件（独立于状态机，任何状态都检测）
        self.check_new_targets(now)

        if self.state in (State.FOLLOWING, State.AVOIDING, State.STOPPED_ALERT):
            if self.handle_palm():
                self.publish_status('palm cancel')
                return

        if self.state == State.IDLE:
            self.publish_zero()
            self.try_lock_from_gestures()
            self.publish_status()
            return

        if self.state == State.STOPPED_ALERT:
            self.publish_zero()
            # 允许再次 OK（含新人）
            self.try_lock_from_gestures()
            self.publish_status('waiting OK')
            return

        # FOLLOWING / AVOIDING
        if self.locked_id is None or (now - self.last_seen_locked) > self.lost_timeout_sec:
            self.state = State.STOPPED_ALERT
            self.range_state = 'TARGET_LOST'
            self.last_distance = None
            self.dist_rate = 0.0
            self.dist_trend = 'STATIC'
            self.dist_confidence = 0
            self.publish_zero()
            self.speak('lost')
            self.publish_status('target lost')
            return

        body = self.bodies.get(self.locked_id)
        if body is None:
            self.range_state = 'TARGET_UNCERTAIN'
            self.last_distance = None
            self.dist_rate = 0.0
            self.dist_trend = 'STATIC'
            self.dist_confidence = 0
            self.publish_zero()
            self.publish_status('locked body missing this frame')
            return

        dist = self.sample_depth_at_body(body['body'])
        # 趋势必须用上一帧的 last_distance，先算再覆盖
        self.update_distance_trend(dist, now)
        if dist is not None and dist < self.band_near:
            # 贴近保护：贴近时按原始精度即可，不被远距置信度影响
            self.dist_confidence = 4 if dist > 0.3 else 3
        else:
            self.dist_confidence = self.classify_confidence(dist, self.valid_ratio)
        self.last_distance = dist
        if dist is None:
            self.range_state = 'DEPTH_LOST'
            self.dist_trend = 'STATIC'
            self.state = State.FOLLOWING
            self.publish_zero()
            self.publish_status('depth unavailable or stale')
            return

        if dist < self.band_near:
            self.state = State.FOLLOWING
            self.range_state = 'TOO_CLOSE'
            self.publish_zero()
            self.publish_status('target too close')
            return

        has_obs, left_d, right_d = self.front_obstacle()

        if self.state == State.FOLLOWING:
            if has_obs:
                self.state = State.AVOIDING
                self.avoid_enter_ts = now
                self.avoid_side = 1 if left_d >= right_d else -1
                self.speak('avoiding')
            else:
                cmd = self.compute_follow_cmd(body['body'], dist)
                self.last_cmd = cmd
                self.cmd_pub.publish(cmd)
                self.publish_status()
                return

        if self.state == State.AVOIDING:
            if (now - self.avoid_enter_ts) >= self.avoid_fail_timeout_sec and has_obs:
                self.state = State.STOPPED_ALERT
                self.publish_zero()
                self.speak('avoid_fail')
                self.publish_status('avoid failed')
                return
            if not has_obs:
                self.state = State.FOLLOWING
                self.publish_status('avoid cleared')
                return
            # 左右反应式绕行
            cmd = Twist()
            cmd.angular.z = float(self.avoid_side) * min(0.8, self.v_max_angular)
            cmd.linear.x = min(0.25, self.v_max_linear * 0.2)
            # 若选定侧仍更堵，翻侧
            if self.avoid_side > 0 and left_d + 0.05 < right_d:
                self.avoid_side = -1
            elif self.avoid_side < 0 and right_d + 0.05 < left_d:
                self.avoid_side = 1
            self.last_cmd = cmd
            self.cmd_pub.publish(cmd)
            self.publish_status(f'avoid side={self.avoid_side}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FollowManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # systemd stop / SIGTERM 时 context 可能已失效，零速指令发不出去也不能抛
        try:
            node.publish_zero()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

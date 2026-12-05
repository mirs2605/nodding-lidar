#!/usr/bin/env python3
"""指定座標系の単発点群と首振り指令角を受け、比較試験用の照合点群を配信する。

角度通過選択または片道蓄積を行う。移動補償・TF配信・実角度測定は行わない。
時刻保持なしの片道蓄積は最後のスキャン開始時刻を使う。
preserve_point_time=trueでは先頭スキャン開始時刻と各点の相対時刻[s]を出力する。
この場合の入力XYZは各計測時の車体固定座標で表し、車体移動の補正は受信側に委ねる。
"""

from collections import deque
from copy import deepcopy
from bisect import bisect_left
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, PointCloud2, PointField
from sensor_msgs_py import point_cloud2

from cloud_selection_core import AnglePassSelector, SweepBoundary


def stamp_seconds(stamp):
    """ROSの時刻を秒[s]で返す。"""
    return stamp.sec + stamp.nanosec * 1e-9


class MatchingCloudPreparer(Node):
    """点群を角度で選択または蓄積し、/points_matchingへ出力する。

    /servo_stateは指令由来の角度・角速度であり実測値ではない。
    角度欠測・逆行時刻・過大な点群・長い入力途絶では入力または蓄積を破棄する。
    """

    def __init__(self):
        """比較モード・時刻上限・入力トピックを読み、購読と処理タイマを作る。"""
        super().__init__('prepare_matching_cloud')
        self.preserve_point_time = self.declare_parameter('preserve_point_time', False).value
        self.first_header = None
        self.input_frame = self.declare_parameter('input_frame', 'base_link').value
        if not self.input_frame:
            raise ValueError('input_frame must not be empty')
        self.mode = self.declare_parameter('mode', 'angle').value
        if self.mode not in ('angle', 'sweep'):
            raise ValueError('mode must be angle or sweep')
        target = self.declare_parameter('target_angle_deg', 0.0).value
        tolerance = self.declare_parameter('angle_tolerance_deg', 4.0).value
        direction = self.declare_parameter('angle_direction', 1).value
        self.selector = AnglePassSelector(math.radians(target), math.radians(tolerance), direction)
        self.boundary = SweepBoundary(0.05)
        self.duration = self.positive('scan_duration_s', 0.1)
        self.wait = self.positive('angle_wait_s', 0.5)
        self.gap = self.positive('max_cloud_gap_s', 0.4)
        self.max_window = self.positive('max_sweep_s', 2.5)
        self.min_span = math.radians(self.positive('min_sweep_span_deg', 20.0))
        self.max_points = self.declare_parameter('max_points', 200000).value
        self.max_input_points = self.declare_parameter('max_input_points', 20000).value
        if self.max_points <= 0 or self.max_input_points <= 0:
            raise ValueError('point limits must be positive')
        self.samples = deque(maxlen=200)
        self.pending = deque()
        self.points = []
        self.angles = []
        self.start = None
        self.last_cloud = None
        self.last_header = None
        self.last_output = None
        self.publisher = self.create_publisher(PointCloud2, 'points_matching', 2)
        self.create_subscription(JointState, '/servo_state', self.on_state, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/points', self.on_cloud, qos_profile_sensor_data)
        self.create_timer(0.01, self.process)
        self.get_logger().info(
            f'mode={self.mode}: stationary-body comparison, no motion compensation')

    def positive(self, name, default):
        """有限の正のパラメータを返す。不正値はValueErrorにする。"""
        value = self.declare_parameter(name, default).value
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be positive')
        return value

    def reset(self):
        """蓄積と区間判定を消去し、次の完全な片道を待つ。"""
        self.first_header = None
        self.points.clear()
        self.angles.clear()
        self.start = None
        self.last_header = None
        self.boundary = SweepBoundary(0.05)
        self.selector.armed = True

    def on_state(self, message):
        """時刻順の首振り角[rad]・角速度[rad/s]を保存する。"""
        if not message.name or message.name[0] != 'nodding_joint':
            return
        if not message.position or not message.velocity:
            return
        sample = (stamp_seconds(message.header.stamp), message.position[0], message.velocity[0])
        if sample[0] <= 0 or not all(math.isfinite(v) for v in sample):
            return
        if self.samples and sample[0] <= self.samples[-1][0]:
            self.samples.clear()
            self.pending.clear()
            self.last_cloud = None
            self.last_output = None
            self.reset()
        self.samples.append(sample)

    def on_cloud(self, message):
        """input_frameの点群を角度待ちキューへ入れる。上限20件で古い入力を落とす。"""
        if message.header.frame_id != self.input_frame or message.width * message.height == 0:
            return
        if message.width * message.height > self.max_input_points:
            self.get_logger().warning('Input exceeds max_input_points; accumulation reset')
            self.reset()
            return
        if len(self.pending) >= 20:
            self.pending.popleft()
            self.reset()
        self.pending.append((message, time.monotonic()))

    def interpolated(self, stamp):
        """前後の角度観測を線形補間する。外挿や0.25 s超の観測間隔は許可しない。"""
        if len(self.samples) < 2 or stamp < self.samples[0][0] or stamp > self.samples[-1][0]:
            return None
        index = bisect_left([s[0] for s in self.samples], stamp)
        if index == 0:
            return self.samples[0][1:]
        a, b = self.samples[index - 1], self.samples[index]
        if b[0] - a[0] > 0.25:
            return None
        fraction = (stamp - a[0]) / (b[0] - a[0])
        return tuple(a[i] + fraction * (b[i] - a[i]) for i in (1, 2))

    def emit(self, message):
        """時刻が昇順の照合点群を配信し、最新の配信時刻を記録する。"""
        stamp = stamp_seconds(message.header.stamp)
        if self.last_output is None or stamp > self.last_output:
            self.publisher.publish(message)
            self.last_output = stamp

    def process(self):
        """各スキャン中央時刻の角度で選択し、欠測時は蓄積を破棄する。

        preserve_point_timeでは入力time[s]を片道先頭からの相対時刻へ変換する。
        time欠落、負値、scan_duration_sの1.5倍超では区間を破棄する。
        """
        while self.pending:
            message, received = self.pending[0]
            stamp = stamp_seconds(message.header.stamp)
            sample = self.interpolated(stamp + self.duration * 0.5)
            if sample is None:
                if time.monotonic() - received < self.wait:
                    return
                self.pending.popleft()
                self.reset()
                self.get_logger().warning('Missing servo sample at scan midpoint; cloud dropped')
                continue
            self.pending.popleft()
            if self.last_cloud is not None and (stamp <= self.last_cloud or stamp - self.last_cloud > self.gap):
                self.reset()
                if stamp <= self.last_cloud:
                    self.last_output = None
            self.last_cloud = stamp
            angle, velocity = sample
            if self.mode == 'angle':
                if self.selector.select(angle, velocity):
                    self.emit(message)
                continue
            changed, complete = self.boundary.advance(velocity)
            if changed:
                if complete and self.points and self.angles and max(self.angles) - min(self.angles) >= self.min_span:
                    if self.preserve_point_time:
                        fields = [PointField(name=name, offset=i * 4,
                                             datatype=PointField.FLOAT32, count=1)
                                  for i, name in enumerate(('x', 'y', 'z', 'time'))]
                        self.emit(point_cloud2.create_cloud(self.first_header, fields, self.points))
                    else:
                        self.emit(point_cloud2.create_cloud_xyz32(self.last_header, self.points))
                self.first_header = None
                self.points.clear()
                self.angles.clear()
                self.start = None
            if self.start is None:
                self.start = stamp
            if stamp - self.start > self.max_window:
                self.reset()
                self.get_logger().warning('Sweep timeout; accumulation reset')
                continue
            if self.first_header is None:
                self.first_header = deepcopy(message.header)
            fields = ('x', 'y', 'z', 'time') if self.preserve_point_time else ('x', 'y', 'z')
            try:
                xyz = list(point_cloud2.read_points(
                    message, field_names=fields, skip_nans=True))
            except (AssertionError, ValueError, TypeError) as error:
                self.reset()
                self.get_logger().warning(f'Invalid XYZ cloud dropped: {error}')
                continue
            if len(self.points) + len(xyz) > self.max_points:
                self.reset()
                self.get_logger().warning('Sweep exceeds max_points; accumulation reset')
                continue
            offset = stamp - stamp_seconds(self.first_header.stamp)
            for row in xyz:
                values = tuple(float(v) for v in row)
                if not all(math.isfinite(v) for v in values):
                    continue
                if self.preserve_point_time:
                    if values[3] < 0 or values[3] > self.duration * 1.5:
                        self.reset()
                        self.get_logger().warning('Invalid relative point time; accumulation reset')
                        break
                    values = (*values[:3], values[3] + offset)
                self.points.append(values)
            else:
                self.angles.append(angle)
                self.last_header = message.header


def main(args=None):
    """ROSを初期化し、終了要求まで照合点群を生成する。"""
    rclpy.init(args=args)
    node = MatchingCloudPreparer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

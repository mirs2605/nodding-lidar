#!/usr/bin/env python3
"""首振りLiDARの状態、記録、ローカル画面をHTTPで提供する。"""
import bisect
import json
import math
from pathlib import Path
from functools import partial
import struct
import shutil
import threading
import time
import uuid
import copy

from calibration_core import validate_calibration, save_calibration, project_scan, wall_error_mm
from calibration_imu_core import static_window, six_face_candidate, validate_candidate
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

import rclpy
import rosbag2_py
from rosbag2_py._storage import QoS as BagQoS
from rclpy.node import Node
from rclpy.serialization import serialize_message
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import Imu, JointState, LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory

BAG_TOPICS = {
    '/scan': 'sensor_msgs/msg/LaserScan',
    '/points': 'sensor_msgs/msg/PointCloud2',
    '/servo_state': 'sensor_msgs/msg/JointState',
    '/imu/data_raw': 'sensor_msgs/msg/Imu',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
}

MAX_POINTS = 4000
MAX_FRAMES = 300
MAX_CAPTURE_SECONDS = 600
MAX_CAPTURE_BYTES = 2 * 1024 ** 3


def points_from_cloud(msg):
    """点群から有限のXYZ [m]を上限付きで返す。"""
    count = max(1, msg.width * msg.height)
    stride = max(1, math.ceil(count / MAX_POINTS))
    result = []
    for i, point in enumerate(point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)):
        if i % stride == 0:
            xyz = [float(point[j]) for j in range(3)]
            if all(math.isfinite(x) for x in xyz):
                result.append(xyz)
                if len(result) >= MAX_POINTS:
                    break
    return result


def stamp_seconds(stamp):
    """ROS時刻を秒の浮動小数点数で返す。"""
    return stamp.sec + stamp.nanosec * 1e-9


class Capture(Node):
    """ROSセンサを購読し、記録と画面向け状態を管理する。"""
    def __init__(self):
        super().__init__('nodding_hmi')
        self.declare_parameter('data_dir', str(Path.home() / 'ws' / 'nodding_lidar_sessions'))
        self.root = Path(self.get_parameter('data_dir').value).expanduser()
        self.root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.imu_condition = threading.Condition(self.lock)
        self.imu_samples = []
        self.imu_collecting = False
        self.imu_faces = {}
        self.gyro_samples = None
        self.calibration_file = self.root / 'calibration.json'
        defaults = {'servo': {'center_deg': 90.0, 'sign': 1.0},
                    'lidar': {'x_m': 0.0, 'y_m': 0.0, 'z_m': 0.142, 'height_m': 0.0325, 'roll_rad': 0.0, 'pitch_rad': 0.0, 'yaw_rad': 0.0, 'time_offset_s': 0.0},
                    'imu': {'gyro_bias': [0.0, 0.0, 0.0], 'accel_bias': [0.0, 0.0, 0.0]}}
        self.calibration_warning = None
        stored = json.loads(self.calibration_file.read_text()) if self.calibration_file.exists() else defaults
        if 'height_m' not in stored.get('lidar', {}):
            self.calibration_warning = '旧校正値は取付高さの意味を確認できないため使用していません'
            stored = defaults
        self.active = validate_calibration(stored)
        self.candidate = json.loads(json.dumps(self.active))
        self.static_tf = None
        self.static_transforms = {}
        self.parameter_clients = {name: self.create_client(GetParameters, '/' + name + '/get_parameters')
                                  for name in ('serial_angle_bridge', 'scan_to_cloud')}
        self.command_pub = self.create_publisher(String, '/servo_calibration/command', 10)
        self.seen = {}
        self.angle = None
        self.servo_still_since = None
        self.imu = None
        self.preview = {'points': [], 'frame': '', 'stamp': None, 'scan': [], 'front_range_m': None, 'direction': 0}
        self.writer = None
        self.bag_error = None
        self.session = None
        self.started = 0.0
        self.sweep = 'idle'
        self.direction = 0
        self.turns = 0
        self.last_angle = None
        self.last_frame = 0.0
        self.error = None
        self.last_session = None
        self.cloud_count = 0
        self.frame_count = 0
        self.point_count = 0
        self.finished_elapsed = 0.0
        self.saved_phase = 'idle'
        self.stopping = False
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        for topic, message_type, callback, qos in (
            ('/scan', LaserScan, self.scan_cb, qos_profile_sensor_data),
            ('/points', PointCloud2, self.cloud_cb, qos_profile_sensor_data),
            ('/servo_state', JointState, self.servo_cb, 10),
            ('/imu/data_raw', Imu, self.imu_cb, qos_profile_sensor_data),
            ('/tf', TFMessage, lambda _: self.mark('tf'), 100),
            ('/tf_static', TFMessage, self.static_tf_cb, static_qos),
        ):
            self.create_subscription(message_type, topic, partial(self.receive, topic, callback), qos)
        self.create_timer(1.0, self.state)

    def receive(self, topic, callback, message):
        """常時購読したメッセージを処理し、記録中は受信時刻 [ns] と共に保存する。"""
        with self.lock:
            received_ns = time.time_ns()
            callback(message)
            if self.writer is not None and self.bag_error is None:
                try:
                    self.writer.write(topic, serialize_message(message), received_ns)
                except (OSError, RuntimeError, ValueError) as exc:
                    self.bag_error = 'rosbag2の書き込みに失敗しました: ' + str(exc)
                    threading.Thread(target=self.stop_background, daemon=True).start()

    def static_tf_cb(self, msg):
        """車体から首振り軸への静的変換を保持する。"""
        with self.lock:
            for tf in msg.transforms:
                self.static_transforms[tf.child_frame_id] = tf
                if tf.header.frame_id == 'base_link' and tf.child_frame_id == 'servo_link':
                    t, q = tf.transform.translation, tf.transform.rotation
                    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
                    if not math.isfinite(norm) or abs(norm - 1.0) > 0.01:
                        self.static_tf = None
                        continue
                    roll = math.atan2(2*(q.w*q.x + q.y*q.z), 1-2*(q.x*q.x + q.y*q.y))
                    pitch = math.asin(max(-1.0, min(1.0, 2*(q.w*q.y - q.z*q.x))))
                    yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
                    self.static_tf = dict(x_m=t.x, y_m=t.y, z_m=t.z, roll_rad=roll, pitch_rad=pitch, yaw_rad=yaw)

    def runtime_calibration(self, static_tf):
        """稼働中ノードの設定を取得する。取得できない場合は理由を返す。"""
        if static_tf is None:
            return None, None, 'base_link → servo_link の静的TFを取得できません'
        requests = {
            'serial_angle_bridge': ['center_angle_deg', 'angle_sign', 'arduino_center_deg'],
            'scan_to_cloud': ['lidar_height', 'servo_time_offset_s', 'default_scan_time',
                              'stamp_is_scan_end', 'reverse_time_order'],
        }
        values = {}
        try:
            for name, names in requests.items():
                values[name] = self.read_sensor_parameters(name, names)
        except ValueError as exc:
            return None, None, str(exc)
        servo, cloud = values['serial_angle_bridge'], values['scan_to_cloud']
        settings = {'servo': {'center_deg': servo['arduino_center_deg'] or servo['center_angle_deg'],
                              'sign': servo['angle_sign']},
                    'lidar': dict(static_tf, height_m=cloud['lidar_height'], time_offset_s=cloud['servo_time_offset_s']),
                    'imu': {'gyro_bias': [0.0]*3, 'accel_bias': [0.0]*3, 'accel_scale': [1.0]*3}}
        try:
            settings = validate_calibration(settings)
        except ValueError as exc:
            return None, values, '稼働中の校正値が不正です: ' + str(exc)
        return settings, values, None

    def read_sensor_parameters(self, name, names):
        """ROSノードの数値・真偽値を名前で取得する。取得できなければValueError。"""
        client = self.parameter_clients[name]
        if not client.wait_for_service(timeout_sec=0.5):
            raise ValueError(name + ' のパラメータサービスを取得できません')
        request = GetParameters.Request()
        request.names = names
        future = client.call_async(request)
        ready = threading.Event()
        future.add_done_callback(lambda _: ready.set())
        if not ready.wait(1.5):
            raise ValueError(name + ' のパラメータ応答がありません')
        try:
            params = future.result().values
            if len(params) != len(names) or any(v.type not in (1, 3) for v in params):
                raise ValueError('パラメータがないか、型が不正です')
            return {key: value.bool_value if value.type == 1 else value.double_value
                    for key, value in zip(names, params)}
        except Exception as exc:
            raise ValueError(name + ': ' + str(exc)) from exc

    def update_capture_calibration(self, name, static_tf):
        """撮影時の値を記録し、保存済み候補とは別に保持する。"""
        calibration, parameters, error = self.runtime_calibration(static_tf)
        path = self.root / name / 'metadata.json'
        with self.lock:
            try:
                metadata = json.loads(path.read_text())
                metadata.update({'calibration': calibration, 'runtime_parameters': parameters,
                                 'calibration_error': error, 'imu_source': '/imu/data_raw (未補正)'})
                path.write_text(json.dumps(metadata, ensure_ascii=False, allow_nan=False))
            except (OSError, ValueError) as exc:
                self.error = '撮影時校正値を保存できません: ' + str(exc)

    def mark(self, key):
        with self.lock:
            self.seen[key] = time.monotonic()

    def append(self, kind, value):
        if self.session:
            with (self.root / self.session / (kind + '.jsonl')).open('a') as out:
                out.write(json.dumps(value, allow_nan=False, separators=(',', ':')) + '\n')

    def scan_cb(self, msg):
        self.mark('scan')
        with self.lock:
            scan_xy = []
            front = None
            if msg.angle_increment:
                idx = round(-msg.angle_min / msg.angle_increment)
                if 0 <= idx < len(msg.ranges):
                    value = float(msg.ranges[idx])
                    if math.isfinite(value) and msg.range_min <= value <= msg.range_max:
                        front = value
            stride = max(1, math.ceil(len(msg.ranges) / MAX_POINTS))
            for i in range(0, len(msg.ranges), stride):
                value = float(msg.ranges[i])
                if math.isfinite(value) and msg.range_min <= value <= msg.range_max:
                    angle = msg.angle_min + i * msg.angle_increment
                    scan_xy.append([value * math.cos(angle), value * math.sin(angle)])
            self.preview.update({'scan': scan_xy, 'front_range_m': front})
            self.scan = {'stamp': stamp_seconds(msg.header.stamp), 'ranges': [float(x) if math.isfinite(x) else None for x in msg.ranges], 'angle_min': msg.angle_min, 'angle_increment': msg.angle_increment}
            if self.session:
                self.append('scans', {'stamp': stamp_seconds(msg.header.stamp),
                    'ranges': [float(x) if math.isfinite(x) else None for x in msg.ranges],
                    'angle_min': msg.angle_min, 'angle_increment': msg.angle_increment,
                    'time_increment': msg.time_increment, 'scan_time': msg.scan_time,
                    'range_min': msg.range_min, 'range_max': msg.range_max})

    def servo_cb(self, msg):
        if not msg.position or not math.isfinite(msg.position[0]):
            return
        with self.lock:
            previous = self.seen.get('servo')
            self.mark('servo')
            angle = float(msg.position[0])
            received = self.seen['servo']
            still = (msg.velocity and math.isfinite(msg.velocity[0])
                     and abs(msg.velocity[0]) <= 0.001)
            if not still:
                self.servo_still_since = None
            elif (angle != self.angle or self.servo_still_since is None
                  or previous is None or received - previous > 0.5):
                self.servo_still_since = received
            self.angle = angle
            velocity = float(msg.velocity[0]) if msg.velocity and math.isfinite(msg.velocity[0]) else 0.0
            self.preview['direction'] = 1 if velocity > 0.001 else -1 if velocity < -0.001 else 0
            if self.session:
                self.append('angles', [stamp_seconds(msg.header.stamp), angle, velocity])
            if self.sweep != 'idle':
                if self.last_angle is not None:
                    delta = angle - self.last_angle
                    direction = 1 if delta > 0.001 else -1 if delta < -0.001 else 0
                    if direction and self.direction and direction != self.direction:
                        self.turns += 1
                        if self.turns == 1:
                            try:
                                self.start_record()
                                self.sweep = 'recording'
                            except Exception as exc:
                                self.error = str(exc)
                                self.sweep = 'idle'
                        elif self.turns >= 3:
                            self.sweep = 'idle'
                            threading.Thread(target=self.stop_background, daemon=True).start()
                    if direction:
                        self.direction = direction
                self.last_angle = angle

    def imu_cb(self, msg):
        self.mark('imu')
        with self.lock:
            self.imu = {'stamp': stamp_seconds(msg.header.stamp), 'angular_velocity': [msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z],
                        'linear_acceleration': [msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z]}
            if not all(math.isfinite(v) for key in ('angular_velocity', 'linear_acceleration') for v in self.imu[key]):
                self.imu = None
                return
            if self.imu is not None:
                if self.session:
                    self.append('imu', self.imu)
                if self.imu_collecting and len(self.imu_samples) < 2000:
                    self.imu_samples.append((self.imu['stamp'], self.imu['linear_acceleration'][:], self.imu['angular_velocity'][:]))
                    self.imu_condition.notify_all()

    def cloud_cb(self, msg):
        points = points_from_cloud(msg)
        with self.lock:
            self.seen['points'] = time.monotonic()
            self.preview.update({'points': points, 'frame': msg.header.frame_id, 'stamp': stamp_seconds(msg.header.stamp)})
            now = time.monotonic()
            if self.session:
                path = self.root / self.session
                with (path / 'cloud.xyz').open('ab') as out:
                    for point in point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True):
                        xyz = tuple(float(point[j]) for j in range(3))
                        if all(math.isfinite(v) for v in xyz):
                            out.write(struct.pack('<fff', *xyz))
                            self.point_count += 1
                self.cloud_count += 1
                if now - self.last_frame >= 0.2:
                    self.append('frames', {'time': now - self.started, 'stamp': stamp_seconds(msg.header.stamp), 'points': points})
                    self.frame_count += 1
                    self.last_frame = now
                if now - self.started >= MAX_CAPTURE_SECONDS or (path / 'cloud.xyz').stat().st_size >= MAX_CAPTURE_BYTES:
                    self.error = '記録の時間または容量の上限に達しました'
                    self.sweep = 'idle'
                    threading.Thread(target=self.stop_background, daemon=True).start()

    def start_record(self):
        with self.lock:
            if self.writer or self.stopping:
                raise ValueError('記録中です')
            name = time.strftime('%Y%m%d-%H%M%S') + '-' + uuid.uuid4().hex[:6]
            path = self.root / name
            path.mkdir()
            writer = rosbag2_py.SequentialWriter()
            try:
                writer.open(rosbag2_py.StorageOptions(uri=str(path / 'bag'), storage_id='mcap'),
                            rosbag2_py.ConverterOptions('', ''))
                for topic, message_type in BAG_TOPICS.items():
                    profiles = [BagQoS(1).reliable().transient_local()] if topic == '/tf_static' else []
                    writer.create_topic(rosbag2_py.TopicMetadata(
                        id=0, name=topic, type=message_type, serialization_format='cdr',
                        offered_qos_profiles=profiles))
                if self.static_transforms:
                    transforms = TFMessage(transforms=list(self.static_transforms.values()))
                    writer.write('/tf_static', serialize_message(transforms), time.time_ns())
                (path / 'metadata.json').write_text(json.dumps({'id': name, 'created': time.time(), 'status': 'recording', 'calibration': None, 'calibration_error': '撮影時設定の確認中', 'saved_candidate': self.active}))
            except (OSError, RuntimeError, ValueError):
                try:
                    writer.close()
                finally:
                    shutil.rmtree(path, ignore_errors=True)
                raise
            self.writer = writer
            self.bag_error = None
            self.session = name
            self.error = None
            self.finished_elapsed = 0.0
            self.cloud_count = 0
            self.frame_count = 0
            self.point_count = 0
            self.saved_phase = 'idle'
            self.started = time.monotonic()
            self.last_frame = 0.0
            threading.Thread(target=self.update_capture_calibration, args=(name, copy.deepcopy(self.static_tf)), daemon=True).start()
            return name

    def stop_background(self):
        """自動停止時の失敗を状態に残す。"""
        try:
            self.stop_record()
        except (OSError, RuntimeError, ValueError) as exc:
            with self.lock:
                self.error = str(exc)

    def stop_record(self):
        with self.lock:
            writer = self.writer
            if writer is None:
                if self.sweep == 'waiting':
                    self.sweep = 'idle'
                    return None
                raise ValueError('記録していません')
            name = self.session
            self.writer = None
            self.session = None
            self.stopping = True
            self.finished_elapsed = time.monotonic() - self.started
            self.sweep = 'idle'
        try:
            self._finish_record(writer, name)
        except (OSError, RuntimeError, ValueError) as exc:
            with self.lock:
                self.error = str(exc)
                self.last_session = name
                self.saved_phase = 'error'
            raise
        finally:
            with self.lock:
                self.stopping = False
        return name

    def _finish_record(self, writer, name):
        error = self.bag_error
        try:
            writer.close()
        except (OSError, RuntimeError, ValueError) as exc:
            error = error or 'rosbag2の保存に失敗しました: ' + str(exc)
        if not error and not (self.root / name / 'bag' / 'metadata.yaml').is_file():
            error = 'rosbag2のメタデータが保存されませんでした'
        metadata_path = self.root / name / 'metadata.json'
        with self.lock:
            metadata = json.loads(metadata_path.read_text())
            metadata.update({'status': 'failed' if error else 'saved', 'error': error,
                             'cloud_count': self.cloud_count, 'point_count': self.point_count})
            metadata_path.write_text(json.dumps(metadata, ensure_ascii=False))
            self.last_session = name
            self.saved_phase = 'error' if error else 'saved' if self.point_count else 'empty'
            if error:
                self.error = error
        if error:
            raise RuntimeError(error)

    def state(self):
        with self.lock:
            now = time.monotonic()
            if self.writer and now - self.started >= MAX_CAPTURE_SECONDS:
                self.error = '記録時間の上限に達しました'
                threading.Thread(target=self.stop_background, daemon=True).start()
            topics = {k: {'age_s': now - self.seen[k] if k in self.seen else None,
                          'alive': k in self.seen and now - self.seen[k] < 2.0}
                      for k in ('scan', 'servo', 'imu', 'tf', 'points')}
            phase = ('saving' if self.stopping else ('recording' if self.cloud_count else 'waiting') if self.writer else
                     'waiting' if self.sweep == 'waiting' else 'error' if self.error else self.saved_phase)
            return {'capture_phase': phase, 'frame_count': self.frame_count, 'recording': self.writer is not None, 'stopping': self.stopping, 'last_session': self.last_session,
                    'elapsed_s': now - self.started if self.writer else self.finished_elapsed, 'cloud_count': self.cloud_count, 'point_count': self.point_count, 'error': getattr(self, 'error', None),
                    'topics': topics, 'session': self.session, 'sweep': self.sweep,
                    'servo_angle_rad': self.angle, 'imu': self.imu, 'scan': getattr(self, 'scan', None),
                    'calibration_warning': self.calibration_warning}

    def horizontal_center(self):
        """停止中の指令角から、水平に対応する未補正角度 [deg] を返す。

        新しい静止データと稼働中の設定が得られない場合はValueErrorを送出する。
        """
        runtime, _, error = self.runtime_calibration(self.static_tf)
        if error:
            raise ValueError(error)
        with self.lock:
            latest = self.seen.get('servo', -math.inf)
            if (self.servo_still_since is None or latest - self.servo_still_since < 0.5
                    or time.monotonic() - latest > 0.5):
                raise ValueError('サーボを保持し、角度表示が安定してから水平位置を登録してください')
            servo = runtime['servo']
            # ブリッジが配信した補正済み角度から、Unoの指令角 [deg] に戻す。
            center = servo['center_deg'] + math.degrees(self.angle) / servo['sign']
            return validate_calibration(dict(runtime, servo=dict(servo, center_deg=center)))['servo']['center_deg']

    def save_arduino_center(self):
        """Unoに水平位置を保存し、読出しを確認した中心角 [deg] を返す。"""
        center_deg = self.horizontal_center()
        center = round(center_deg)
        if not 70 < center < 110 or not math.isclose(center_deg, center, abs_tol=0.0001):
            raise ValueError('Arduino の水平位置には 71〜109° の整数を指定してください')
        message = String()
        message.data = f'ZERO {center}'
        self.command_pub.publish(message)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            values = self.read_sensor_parameters('serial_angle_bridge', ['arduino_center_deg'])
            if values['arduino_center_deg'] == center:
                return center
            time.sleep(0.05)
        raise ValueError('Arduino の保存値を確認できません。対応ファームウェアと保持状態を確認してください')

    def sweep_settings(self):
        """Arduinoの往復時間 [s] と角度範囲 [deg] を取得する。"""
        params = self.read_sensor_parameters('serial_angle_bridge', [
            'arduino_center_deg', 'arduino_sweep_amplitude_deg', 'arduino_sweep_period_s',
            'arduino_servo_held', 'arduino_requested_amplitude_deg', 'arduino_sweep_saved',
        ])
        with self.lock:
            fresh = time.monotonic() - self.seen.get('servo', -math.inf) <= 0.5
        if not fresh or not params['arduino_sweep_period_s']:
            raise ValueError('Arduino の設定を受信できません。通信と対応ファームウェアを確認してください')
        center = int(params['arduino_center_deg'] or 90)
        amplitude = int(params['arduino_sweep_amplitude_deg'])
        return {
            'center_deg': center,
            'amplitude_deg': amplitude,
            'min_deg': center - amplitude,
            'max_deg': center + amplitude,
            'max_amplitude_deg': min(center - 70, 110 - center),
            'period_s': params['arduino_sweep_period_s'],
            'held': params['arduino_servo_held'],
            'saved': params['arduino_sweep_saved'],
            'requested_amplitude_deg': int(params['arduino_requested_amplitude_deg']),
        }

    def save_sweep_settings(self, amplitude, period_s):
        """保持中にArduinoのEEPROMへ保存し、確認した設定を返す。"""
        if type(amplitude) is not int or not 1 <= amplitude <= 20:
            raise ValueError('片側の振り幅は1〜20°の整数を指定してください')
        if type(period_s) not in (float, int) or not 1.0 <= period_s <= 10.0:
            raise ValueError('往復時間は1.0〜10.0秒を指定してください')
        period_ds = round(period_s * 10)
        if not math.isclose(period_s * 10, period_ds, abs_tol=1e-6):
            raise ValueError('往復時間は0.1秒刻みで指定してください')
        settings = self.sweep_settings()
        if not settings['held']:
            raise ValueError('「保持」を押してから保存してください')
        if amplitude > settings['max_amplitude_deg']:
            raise ValueError(f"現在の水平位置で指定できる片側の振り幅は最大 {settings['max_amplitude_deg']}° です")
        message = String()
        message.data = f'SWEEP {amplitude} {period_ds}'
        self.command_pub.publish(message)
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            settings = self.sweep_settings()
            if (settings['saved'] and settings['requested_amplitude_deg'] == amplitude and
                    settings['amplitude_deg'] == amplitude and settings['period_s'] == period_ds / 10):
                return settings
            time.sleep(0.05)
        raise ValueError('Arduino の首振り設定の保存を確認できません')

    def calibrate_imu(self, action, face=None):
        """操作後の静止区間を取得し、候補または検証結果を返す。"""
        if action == 'reset':
            with self.lock:
                if self.imu_collecting:
                    raise ValueError('IMU計測中です')
                self.imu_faces.clear()
                return {'candidate': self.candidate, 'faces': [], 'result': {}}
        if action not in ('static', 'verify', 'face') or (action == 'face' and face not in ('x+', 'x-', 'y+', 'y-', 'z+', 'z-')):
            raise ValueError('IMU校正操作が不正です')
        with self.imu_condition:
            if self.imu_collecting:
                raise ValueError('IMU計測中です')
            if action == 'verify' and self.gyro_samples is None:
                raise ValueError('先に静止校正を行ってください')
            self.imu_samples = []
            self.imu_collecting = True
            deadline = time.monotonic() + 7.0
            try:
                while time.monotonic() < deadline:
                    samples = self.imu_samples
                    if len(samples) >= 50 and samples[-1][0] - samples[0][0] >= 2.5:
                        break
                    self.imu_condition.wait(deadline - time.monotonic())
                samples = list(self.imu_samples)
            finally:
                self.imu_collecting = False
            try:
                result = static_window(samples)
                if action == 'static':
                    self.gyro_samples = samples
                    self.candidate['imu']['gyro_bias'] = result['gyro_mean'][:]
                    output = {'gyro_before': result['gyro_mean'], 'accel_mean': result['accel_mean'], 'samples': result['samples']}
                elif action == 'verify':
                    verification = validate_candidate(self.gyro_samples, samples, self.candidate['imu']['gyro_bias'])
                    output = {'gyro_before': verification['before_rad_s'], 'gyro_after': verification['after_rad_s'],
                              'accel_mean': verification['accel_mean_m_s2'], 'samples': verification['samples']}
                else:
                    axis = 'xyz'.index(face[0])
                    mean = result['accel_mean']
                    if mean[axis] * (1 if face[1] == '+' else -1) < 9.80665 * 0.8 or any(abs(mean[j]) > 9.80665 * 0.3 for j in range(3) if j != axis):
                        raise ValueError('指定した面を上に向けてください')
                    faces = dict(self.imu_faces)
                    faces[face] = result
                    if len(faces) == 6:
                        self.candidate['imu'].update(six_face_candidate(faces))
                    self.imu_faces = faces
                    output = {'accel_mean': mean, 'samples': result['samples']}
            except (ValueError, KeyError) as exc:
                raise ValueError('静止区間を取得できませんでした。動きや通信を確認してやり直してください: ' + str(exc)) from exc
            return {'candidate': copy.deepcopy(self.candidate), 'faces': sorted(self.imu_faces), 'result': output}

    def project_session(self, name, candidate):
        """記録時の設定と候補を同じ生スキャンに適用する。"""
        path = self.session_path(name)
        if self.session == name or self.stopping:
            raise ValueError('保存完了後に比較してください')
        candidate = validate_calibration(candidate)
        metadata = json.loads((path / 'metadata.json').read_text())
        if not metadata.get('calibration'):
            raise ValueError('撮影時の校正値が不明なため再投影できません: ' + str(metadata.get('calibration_error', '不明')))
        params = metadata.get('runtime_parameters') or {}
        cloud = params.get('scan_to_cloud') or {}
        if cloud.get('reverse_time_order') or cloud.get('stamp_is_scan_end'):
            raise ValueError('このスキャンの時刻規約には再投影が対応していません')
        recorded = validate_calibration(metadata['calibration'])
        with (path / 'angles.jsonl').open() as stream:
            angles = [json.loads(line) for line in stream]
        if len(angles) < 2:
            raise ValueError('サーボ角の記録が不足しています')
        stamps = [row[0] for row in angles]
        if any(b <= a for a, b in zip(stamps, stamps[1:])):
            raise ValueError('サーボ角の時刻が連続していません')
        baseline, projected = [], []
        with (path / 'scans.jsonl').open() as stream:
            for line in stream:
                scan = json.loads(line)
                if scan['time_increment'] <= 0 and scan['scan_time'] <= 0:
                    raise ValueError('スキャンのビーム時刻が不明なため再投影できません')
                start = scan['stamp'] + min(recorded['lidar']['time_offset_s'], candidate['lidar']['time_offset_s'])
                end = scan['stamp'] + max(recorded['lidar']['time_offset_s'], candidate['lidar']['time_offset_s']) + max(scan['scan_time'], scan['time_increment'] * max(0, len(scan['ranges']) - 1))
                if start < stamps[0] or end > stamps[-1]:
                    continue
                left = max(0, bisect.bisect_left(stamps, start) - 1)
                right = min(len(angles), bisect.bisect_right(stamps, end) + 1)
                selected_angles = angles[left:right]
                baseline.extend(project_scan(scan, selected_angles, recorded, recorded))
                projected.extend(project_scan(scan, selected_angles, recorded, candidate))
                if len(baseline) > 200000 or len(projected) > 200000:
                    raise ValueError('比較する点数の上限を超えました')
        if not baseline or not projected:
            raise ValueError('比較できる点がありません')
        error_baseline = wall_error_mm(baseline)
        error_candidate = wall_error_mm(projected)
        def thin(points):
            return points[::max(1, math.ceil(len(points) / 20000))]
        return {'baseline': thin(baseline), 'candidate': thin(projected),
                'baseline_error_mm': error_baseline, 'candidate_error_mm': error_candidate}

    def review(self, name):
        path = self.session_path(name)
        frames = []
        source = path / 'frames.jsonl'
        if source.exists():
            with source.open() as stream:
                count = sum(1 for _ in stream)
            stride = max(1, math.ceil(count / MAX_FRAMES))
            with source.open() as stream:
                for index, line in enumerate(stream):
                    if index % stride == 0:
                        frames.append(json.loads(line))
        # 関連データは同じROS時刻で最も近い観測を選び、離れた値は代用しない。
        for filename, key in (('scans.jsonl', 'scan'), ('angles.jsonl', 'servo'), ('imu.jsonl', 'imu')):
            source = path / filename
            if not source.exists():
                continue
            with source.open() as stream:
                samples = [json.loads(line) for line in stream]
            samples.sort(key=lambda sample: sample[0] if isinstance(sample, list) else sample['stamp'])
            stamps = [sample[0] if isinstance(sample, list) else sample['stamp'] for sample in samples]
            for frame in frames:
                stamp = frame.get('stamp')
                if stamp is None or not stamps:
                    continue
                index = bisect.bisect_left(stamps, stamp)
                choices = [i for i in (index - 1, index) if 0 <= i < len(stamps)]
                nearest = min(choices, key=lambda i: abs(stamps[i] - stamp))
                if abs(stamps[nearest] - stamp) <= 0.5:
                    frame[key] = samples[nearest]
        for frame in frames:
            scan = frame.get('scan')
            frame['scan'] = ([[r * math.cos(scan['angle_min'] + i * scan['angle_increment']),
                               r * math.sin(scan['angle_min'] + i * scan['angle_increment'])]
                              for i, r in enumerate(scan['ranges']) if r is not None and scan['range_min'] <= r <= scan['range_max']]
                             if scan else [])
            servo = frame.pop('servo', None)
            frame['servo_angle_rad'] = servo[1] if servo else None
            frame['direction'] = (1 if servo[2] > 0.001 else -1 if servo[2] < -0.001 else 0) if servo else 0
            frame.setdefault('imu', None)
        metadata = json.loads((path / 'metadata.json').read_text())
        return {'id': name, 'path': str(path.resolve()), 'timeline': frames, 'metadata': metadata}

    def session_path(self, name):
        if not name or Path(name).name != name or name.startswith('.'):
            raise ValueError('セッションIDが不正です')
        path = self.root / name
        if path.is_symlink() or path.resolve().parent != self.root.resolve():
            raise ValueError('セッションIDが不正です')
        if not path.is_dir() or not (path / 'metadata.json').is_file():
            raise ValueError('セッションが見つかりません')
        return path


def handler_for(node, html):
    """ノードと画面ファイルを利用するHTTPハンドラを返す。"""
    class Handler(BaseHTTPRequestHandler):
        def reply(self, data, status=200, content_type='application/json'):
            body = data if isinstance(data, bytes) else json.dumps(data, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            try:
                host = self.headers.get('Host', '')
                if host not in ('127.0.0.1:' + str(self.server.server_port), 'localhost:' + str(self.server.server_port)):
                    self.reply({'error': 'ローカル画面から操作してください'}, 403)
                    return
                path = urlparse(self.path).path
                if path == '/':
                    self.reply(html.read_bytes(), content_type='text/html; charset=utf-8')
                elif path == '/api/state':
                    self.reply(node.state())
                elif path == '/api/preview':
                    with node.lock:
                        self.reply(node.preview)
                elif path == '/api/calibration':
                    self.reply({'active': node.active, 'candidate': node.candidate})
                elif path == '/api/sessions':
                    self.reply({'sessions': [json.loads(p.read_text()) for p in sorted(node.root.glob('*/metadata.json'), reverse=True)]})
                elif path.startswith('/api/sessions/'):
                    parts = path.split('/')
                    review = node.review(parts[3])
                    if len(parts) == 5 and parts[4] == 'cloud.pcd':
                        source = node.session_path(parts[3]) / 'cloud.xyz'
                        size = source.stat().st_size if source.exists() else 0
                        count = size // 12
                        header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n' % (count, count)).encode()
                        self.send_response(200)
                        self.send_header('Content-Type', 'application/octet-stream')
                        self.send_header('Content-Length', str(len(header) + count * 12))
                        self.send_header('Cache-Control', 'no-store')
                        self.end_headers()
                        self.wfile.write(header)
                        if size:
                            with source.open('rb') as stream:
                                remaining = count * 12
                                while remaining:
                                    chunk = stream.read(min(65536, remaining))
                                    if not chunk:
                                        break
                                    self.wfile.write(chunk)
                                    remaining -= len(chunk)
                    elif len(parts) == 4:
                        self.reply(review)
                    else:
                        self.reply({'error': '見つかりません'}, 404)
                else:
                    self.reply({'error': '見つかりません'}, 404)
            except (ValueError, OSError, IndexError) as exc:
                self.reply({'error': str(exc)}, 400)

        def do_POST(self):
            try:
                origin = self.headers.get('Origin')
                host = self.headers.get('Host', '')
                if host not in ('127.0.0.1:' + str(self.server.server_port), 'localhost:' + str(self.server.server_port)) or (origin and origin not in ('http://' + host,)):
                    self.reply({'error': 'ローカル画面から操作してください'}, 403)
                    return
                if self.headers.get('Content-Type', '').split(';')[0].strip() != 'application/json':
                    self.reply({'error': 'JSONが必要です'}, 415)
                    return
                path = urlparse(self.path).path
                length = int(self.headers.get('Content-Length', '0'))
                if length < 0 or length > 65536:
                    raise ValueError('要求が大きすぎます')
                body = json.loads(self.rfile.read(length)) if length else {}
                if path == '/api/calibration':
                    candidate = validate_calibration(body['candidate'])
                    action = body['action']
                    if action not in ('preview', 'apply'):
                        raise ValueError('操作が不正です')
                    with node.lock:
                        if action == 'apply':
                            candidate = save_calibration(node.calibration_file, candidate)
                            node.active = copy.deepcopy(candidate)
                            node.calibration_warning = None
                        node.candidate = copy.deepcopy(candidate)
                    self.reply({'active': node.active, 'candidate': node.candidate, 'restart_required': action == 'apply', 'applied_to_running_nodes': False})
                elif path == '/api/calibration/imu':
                    self.reply(node.calibrate_imu(body.get('action'), body.get('face')))
                elif path.startswith('/api/sessions/') and path.endswith('/project'):
                    parts = path.split('/')
                    if len(parts) != 5:
                        raise ValueError('セッションIDが不正です')
                    self.reply(node.project_session(parts[3], body['candidate']))
                elif path == '/api/calibration/servo/sweep':
                    action = body.get('action')
                    if action == 'read':
                        self.reply(node.sweep_settings())
                    elif action == 'save':
                        self.reply(node.save_sweep_settings(body.get('amplitude_deg'), body.get('period_s')))
                    else:
                        raise ValueError('首振り設定の操作が不正です')
                elif path == '/api/calibration/servo/zero':
                    self.reply({'center_deg': node.save_arduino_center()})
                elif path == '/api/calibration/servo':
                    command = body.get('command')
                    if command not in ('HOLD', 'JOG -1', 'JOG 1', 'RESUME'):
                        raise ValueError('サーボ指令が不正です')
                    message = String()
                    message.data = command
                    with node.lock:
                        node.servo_still_since = None
                        node.command_pub.publish(message)
                    self.reply({'ok': True})
                elif path == '/api/record/start':
                    self.reply({'session': node.start_record()})
                elif path == '/api/record/stop':
                    session = node.stop_record()
                    self.reply({'ok': True, 'session': session})
                elif path == '/api/sweep':
                    with node.lock:
                        if node.writer or node.stopping or node.sweep != 'idle':
                            raise ValueError('記録または首振り待機中です')
                        node.sweep = 'waiting'
                        node.turns = 0
                        node.direction = 0
                        node.last_angle = None
                    self.reply({'ok': True})
                else:
                    self.reply({'error': '見つかりません'}, 404)
            except (ValueError, OSError, RuntimeError, KeyError, TypeError) as exc:
                self.reply({'error': str(exc)}, 400)
    return Handler


def main():
    """ROS購読とHTTPサーバーを起動し、終了時に記録を閉じる。"""
    rclpy.init()
    node = Capture()
    node.declare_parameter('host', '127.0.0.1')
    node.declare_parameter('port', 8765)
    if node.get_parameter('host').value != '127.0.0.1':
        raise ValueError('HTTP待受は127.0.0.1のみ指定できます')
    html = Path(get_package_share_directory('nodding_lidar')) / 'hmi' / 'index.html'
    server = ThreadingHTTPServer((node.get_parameter('host').value, node.get_parameter('port').value), handler_for(node, html))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        if node.writer:
            try:
                node.stop_record()
            except (OSError, RuntimeError, ValueError) as exc:
                node.get_logger().error('記録の停止に失敗しました: ' + str(exc))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

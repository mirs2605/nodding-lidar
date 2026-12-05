#!/usr/bin/env python3
"""ROSの代わりに入力を与え、点群の保存とパス検証を確認する。"""
import importlib.util
import json
import math
from pathlib import Path
import struct
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest.mock import patch

for name in ('rclpy', 'rclpy.node', 'rclpy.qos', 'rclpy.serialization', 'rosbag2_py', 'rosbag2_py._storage', 'sensor_msgs', 'sensor_msgs.msg',
             'sensor_msgs_py', 'tf2_msgs', 'tf2_msgs.msg', 'std_msgs', 'std_msgs.msg',
             'ament_index_python', 'ament_index_python.packages', 'rcl_interfaces', 'rcl_interfaces.srv'):
    sys.modules[name] = types.ModuleType(name)
sys.modules['rclpy.node'].Node = object
sys.modules['rclpy.serialization'].serialize_message = lambda message: message
sys.modules['rosbag2_py._storage'].QoS = object
sys.modules['rclpy.qos'].qos_profile_sensor_data = object()
sys.modules['rclpy.qos'].QoSProfile = object
sys.modules['rclpy.qos'].DurabilityPolicy = object
sys.modules['rclpy.qos'].ReliabilityPolicy = object
sys.modules['rcl_interfaces.srv'].GetParameters = object
for module, names in [('sensor_msgs.msg', ('Imu', 'JointState', 'LaserScan', 'PointCloud2')),
                      ('tf2_msgs.msg', ('TFMessage',)), ('std_msgs.msg', ('String',))]:
    for name in names:
        setattr(sys.modules[module], name, object)
sys.modules['sensor_msgs_py'].point_cloud2 = types.SimpleNamespace(read_points=lambda msg, **kw: iter(msg.points))
sys.modules['ament_index_python.packages'].get_package_share_directory = lambda _: ''
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
spec = importlib.util.spec_from_file_location('hmi_server', Path(__file__).resolve().parents[1] / 'scripts/hmi_server.py')
hmi = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hmi)


class RecordingTest(unittest.TestCase):
    def test_horizontal_center_uses_running_calibration_and_fresh_still_samples(self):
        node = hmi.Capture.__new__(hmi.Capture)
        node.lock = threading.RLock()
        node.static_tf = None
        calibration = {
            'servo': {'center_deg': 92.0, 'sign': -1.0},
            'lidar': dict(x_m=0, y_m=0, z_m=0, roll_rad=0, pitch_rad=0,
                          yaw_rad=0, time_offset_s=0, height_m=0),
            'imu': {'gyro_bias': [0]*3, 'accel_bias': [0]*3},
        }
        node.runtime_calibration = lambda _: (calibration, {}, None)
        node.angle = math.radians(5.0)
        node.servo_still_since = 9.0
        node.seen = {'servo': 9.8}
        with patch.object(hmi.time, 'monotonic', return_value=10.0):
            self.assertAlmostEqual(node.horizontal_center(), 87.0)
            node.servo_still_since = 9.7
            with self.assertRaises(ValueError):
                node.horizontal_center()
        node.servo_still_since = 9.0
        with patch.object(hmi.time, 'monotonic', return_value=11.0):
            with self.assertRaises(ValueError):
                node.horizontal_center()

    def test_save_arduino_center_checks_hold_and_waits_for_readback(self):
        node = hmi.Capture.__new__(hmi.Capture)
        sent = []
        node.command_pub = types.SimpleNamespace(publish=lambda msg: sent.append(msg.data))
        node.horizontal_center = lambda: 87.0
        replies = iter((0.0, 87.0))
        node.read_sensor_parameters = lambda *_: {'arduino_center_deg': next(replies)}
        with patch.object(hmi, 'String', types.SimpleNamespace), patch.object(hmi.time, 'sleep'):
            node.horizontal_center = lambda: 70.0
            with self.assertRaises(ValueError):
                node.save_arduino_center()
            self.assertEqual(sent, [])
            node.horizontal_center = lambda: 87.0
            self.assertEqual(node.save_arduino_center(), 87)
        self.assertEqual(sent, ['ZERO 87'])

    def test_save_sweep_checks_range_and_waits_for_arduino(self):
        node = hmi.Capture.__new__(hmi.Capture)
        sent = []
        node.command_pub = types.SimpleNamespace(publish=lambda msg: sent.append(msg.data))
        initial = dict(held=True, saved=False, max_amplitude_deg=17, amplitude_deg=17,
                       requested_amplitude_deg=20, period_s=2.0)
        updated = dict(initial, saved=True, amplitude_deg=12, requested_amplitude_deg=12, period_s=3.0)
        node.sweep_settings = lambda: initial
        with self.assertRaises(ValueError):
            node.save_sweep_settings(18, 3.0)
        with self.assertRaises(ValueError):
            node.save_sweep_settings(12, 3.05)
        self.assertEqual(sent, [])
        replies = iter((initial, initial, updated))
        node.sweep_settings = lambda: next(replies)
        with patch.object(hmi, 'String', types.SimpleNamespace), patch.object(hmi.time, 'sleep'):
            self.assertEqual(node.save_sweep_settings(12, 3.0), updated)
        self.assertEqual(sent, ['SWEEP 12 30'])

    def test_full_cloud_and_preview(self):
        with tempfile.TemporaryDirectory() as tmp:
            node = hmi.Capture.__new__(hmi.Capture)
            node.root = Path(tmp)
            (node.root / 'session').mkdir()
            node.session = 'session'
            node.lock = threading.RLock()
            node.seen = {}
            node.preview = {}
            node.frame_count = 0
            node.started = time.monotonic()
            node.last_frame = 0
            node.cloud_count = node.point_count = 0
            msg = types.SimpleNamespace(width=5000, height=1, points=[(float(i), 1., 2.) for i in range(5000)],
                header=types.SimpleNamespace(frame_id='base_link', stamp=types.SimpleNamespace(sec=10, nanosec=0)))
            node.cloud_cb(msg)
            self.assertEqual(node.point_count, 5000)
            self.assertLess(len(node.preview['points']), node.point_count)
            data = (node.root / 'session/cloud.xyz').read_bytes()
            self.assertEqual(len(data), 5000 * 12)
            self.assertEqual(struct.unpack('<fff', data[-12:]), (4999., 1., 2.))

    def test_bag_records_first_messages_from_existing_subscriptions(self):
        node = hmi.Capture.__new__(hmi.Capture)
        node.lock = threading.RLock()
        node.writer = None
        node.bag_error = None
        handled = []
        recorded = []
        node.receive('/scan', handled.append, b'before')
        node.writer = types.SimpleNamespace(write=lambda topic, data, _: recorded.append((topic, data)))
        with patch.object(hmi.time, 'time_ns', return_value=42):
            node.receive('/scan', handled.append, b'first scan')
            node.receive('/points', handled.append, b'first cloud')
        node.writer = None
        node.receive('/scan', handled.append, b'after')
        self.assertEqual(handled, [b'before', b'first scan', b'first cloud', b'after'])
        self.assertEqual(recorded, [('/scan', b'first scan'), ('/points', b'first cloud')])

    def test_review_matches_ros_stamps_and_marks_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            node = hmi.Capture.__new__(hmi.Capture)
            node.root = Path(tmp)
            path = node.root / 'capture'
            path.mkdir()
            (path / 'metadata.json').write_text('{}')
            def write(name, values):
                (path / name).write_text(''.join(json.dumps(v) + '\n' for v in values))
            write('frames.jsonl', [{'stamp': 10.0, 'time': 1.0, 'points': []},
                                   {'stamp': 20.0, 'time': 2.0, 'points': []}])
            write('angles.jsonl', [[10.1, 0.3, -0.2]])
            write('imu.jsonl', [{'stamp': 10.1, 'angular_velocity': [0, 0, 0], 'linear_acceleration': [0, 0, 9.8]}])
            write('scans.jsonl', [{'stamp': 10.0, 'ranges': [1.0, None], 'angle_min': 0.0,
                                  'angle_increment': 1.0, 'range_min': 0.1, 'range_max': 10.0}])
            first, second = node.review('capture')['timeline']
            self.assertEqual(first['scan'], [[1.0, 0.0]])
            self.assertEqual(first['servo_angle_rad'], 0.3)
            self.assertEqual(first['direction'], -1)
            self.assertIsNotNone(first['imu'])
            self.assertEqual(second['scan'], [])
            self.assertIsNone(second['servo_angle_rad'])
            self.assertIsNone(second['imu'])

    def test_imu_collects_new_interval_and_verifies_another(self):
        node = hmi.Capture.__new__(hmi.Capture)
        node.lock = threading.RLock()
        node.imu_condition = threading.Condition(node.lock)
        node.imu_collecting = False
        node.imu_samples = []
        node.imu_faces = {}
        node.gyro_samples = None
        node.candidate = {'imu': {'gyro_bias': [0, 0, 0]}}
        def measure(action, start):
            result = []
            thread = threading.Thread(target=lambda: result.append(node.calibrate_imu(action)))
            thread.start()
            deadline = time.monotonic() + 1
            while not node.imu_collecting and time.monotonic() < deadline:
                time.sleep(0.001)
            with node.imu_condition:
                node.imu_samples = [(start + i * 0.05, [0, 0, 9.80665], [0.01, 0, 0]) for i in range(52)]
                node.imu_condition.notify_all()
            thread.join(2)
            self.assertFalse(thread.is_alive())
            return result[0]
        self.assertEqual(measure('static', 1)['candidate']['imu']['gyro_bias'][0], 0.01)
        self.assertAlmostEqual(measure('verify', 10)['result']['gyro_after'][0], 0.0)

    def test_stop_reports_empty_or_failure(self):
        class Writer:
            def __init__(self, path, mode):
                self.path = path
                self.mode = mode

            def close(self):
                if self.mode == 'failed':
                    raise RuntimeError('bag error')
                if self.mode == 'empty':
                    self.path.mkdir()
                    (self.path / 'metadata.yaml').touch()

        with tempfile.TemporaryDirectory() as tmp:
            node = hmi.Capture.__new__(hmi.Capture)
            node.root = Path(tmp)
            node.lock = threading.RLock()
            node.cloud_count = node.point_count = 0
            node.error = None
            node.stopping = False
            node.sweep = 'idle'
            node.started = time.monotonic()
            node.bag_error = None
            for name in ('empty', 'failed', 'missing'):
                path = node.root / name
                path.mkdir()
                (path / 'metadata.json').write_text('{}')
                node.session = name
                node.writer = Writer(path / 'bag', name)
                if name != 'empty':
                    with self.assertRaisesRegex(RuntimeError, 'bag error|メタデータ'):
                        node.stop_record()
                    self.assertEqual(node.saved_phase, 'error')
                else:
                    self.assertEqual(node.stop_record(), name)
                    self.assertEqual(node.saved_phase, 'empty')
                self.assertFalse(node.stopping)
                self.assertEqual(node.last_session, name)

    def test_runtime_values_are_separate_from_saved_candidate(self):
        class Request:
            pass
        hmi.GetParameters = types.SimpleNamespace(Request=Request)
        class Client:
            def __init__(self, values):
                self.values = values
            def wait_for_service(self, timeout_sec):
                return True
            def call_async(self, request):
                params = [types.SimpleNamespace(type=1, bool_value=v) if isinstance(v, bool)
                          else types.SimpleNamespace(type=3, double_value=v) for v in self.values]
                class Future:
                    def add_done_callback(self, callback):
                        callback(self)
                    def result(self):
                        return types.SimpleNamespace(values=params)
                return Future()
        with tempfile.TemporaryDirectory() as tmp:
            node = hmi.Capture.__new__(hmi.Capture)
            node.root = Path(tmp)
            node.lock = threading.RLock()
            node.active = {'servo': {'center_deg': 10}}
            node.parameter_clients = {'serial_angle_bridge': Client([92., -1., 87.]),
                'scan_to_cloud': Client([0.03, 0.02, 0.1, False, False])}
            path = node.root / 'record'
            path.mkdir()
            (path / 'metadata.json').write_text(json.dumps({'saved_candidate': node.active}))
            transform = dict(x_m=0., y_m=0., z_m=0.14, roll_rad=0., pitch_rad=0., yaw_rad=0.)
            node.update_capture_calibration('record', transform)
            metadata = json.loads((path / 'metadata.json').read_text())
            self.assertEqual(metadata['calibration']['servo']['center_deg'], 87.)
            self.assertEqual(metadata['saved_candidate']['servo']['center_deg'], 10)
            self.assertEqual(metadata['calibration']['lidar']['z_m'], 0.14)
            node.update_capture_calibration('record', None)
            metadata = json.loads((path / 'metadata.json').read_text())
            self.assertIsNone(metadata['calibration'])
            self.assertIn('静的TF', metadata['calibration_error'])
            node.session = None
            node.stopping = False
            with self.assertRaisesRegex(ValueError, '不明'):
                node.project_session('record', {'servo': {'center_deg': 90., 'sign': 1.}, 'lidar': {'x_m': 0., 'y_m': 0., 'z_m': .14, 'height_m': .03, 'roll_rad': 0., 'pitch_rad': 0., 'yaw_rad': 0., 'time_offset_s': 0.}, 'imu': {'gyro_bias': [0, 0, 0], 'accel_bias': [0, 0, 0]}})

    def test_session_rejects_traversal_and_symlink(self):
        with tempfile.TemporaryDirectory() as tmp, tempfile.TemporaryDirectory() as other:
            node = hmi.Capture.__new__(hmi.Capture)
            node.root = Path(tmp)
            (Path(other) / 'metadata.json').write_text('{}')
            (node.root / 'link').symlink_to(other)
            for name in ('../outside', 'link', '.hidden'):
                with self.assertRaises(ValueError):
                    node.session_path(name)


if __name__ == '__main__':
    unittest.main()

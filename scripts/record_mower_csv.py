#!/usr/bin/env python3
"""草刈り状態の受信ごとに、最新の走行速度と受信時刻をCSVへ保存する。"""

import csv
from datetime import datetime, timezone
from pathlib import Path
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


MOWER_FIELDS = (
    'device_time_ms', 'command', 'volume_adc', 'volume_pwm_limit',
    'applied_pwm', 'command_timed_out',
)
CONTROL_FIELDS = ('control_source', 'waiting_for_minimum')
FIELDS = (
    'received_utc', 'elapsed_s', 'mower_stamp_s', *MOWER_FIELDS,
    'odom_stamp_s', 'odom_age_s', 'linear_x_m_s', 'angular_z_rad_s', *CONTROL_FIELDS,
)


def stamp_seconds(stamp):
    """ROSメッセージ時刻を秒の文字列へ変換する。"""
    return f'{stamp.sec}.{stamp.nanosec:09d}'


class MowerCsvRecorder(Node):
    """PWM設定値と最新のオドメトリ速度を記録する。未受信の速度は空欄。"""

    def __init__(self):
        super().__init__('mower_csv_recorder')
        default = datetime.now(timezone.utc).strftime('mower_%Y%m%dT%H%M%S_%fZ.csv')
        self.declare_parameter('output', default)
        self.declare_parameter('mower_topic', '/md10c/state')
        self.declare_parameter('odom_topic', '/odom')
        path = Path(self.get_parameter('output').value).expanduser().resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        # 同名ファイルの既存記録を上書きしない。
        self.file = path.open('x', newline='', encoding='utf-8')
        self.writer = csv.DictWriter(self.file, fieldnames=FIELDS)
        self.writer.writeheader()
        self.file.flush()
        self.started = time.monotonic()
        self.odom = None
        self.odom_received = None
        self.create_subscription(
            Odometry, self.get_parameter('odom_topic').value, self.on_odom,
            qos_profile_sensor_data)
        self.create_subscription(
            DiagnosticArray, self.get_parameter('mower_topic').value, self.on_mower,
            qos_profile_sensor_data)
        self.get_logger().info(f'Recording CSV: {path}')

    def on_odom(self, msg):
        """最新速度とPCでの受信時点を保持する。"""
        self.odom = msg
        self.odom_received = time.monotonic()

    def on_mower(self, msg):
        """草刈り状態1件を保存する。速度との厳密な時刻同期は行わない。"""
        for status in msg.status:
            if status.name != 'md10c/output':
                continue
            values = {item.key: item.value for item in status.values}
            row = {key: values.get(key, '') for key in (*MOWER_FIELDS, *CONTROL_FIELDS)}
            received = time.monotonic()
            row.update(
                received_utc=datetime.now(timezone.utc).isoformat(),
                elapsed_s=f'{received - self.started:.6f}',
                mower_stamp_s=stamp_seconds(msg.header.stamp),
            )
            if self.odom is not None:
                row.update(
                    odom_stamp_s=stamp_seconds(self.odom.header.stamp),
                    odom_age_s=f'{received - self.odom_received:.6f}',
                    linear_x_m_s=self.odom.twist.twist.linear.x,
                    angular_z_rad_s=self.odom.twist.twist.angular.z,
                )
            self.writer.writerow(row)
            self.file.flush()

    def destroy_node(self):
        """保存ファイルを閉じてノードを破棄する。"""
        self.file.close()
        return super().destroy_node()


def main(args=None):
    """記録を開始し、Ctrl+Cでファイルを閉じる。"""
    rclpy.init(args=args)
    node = None
    try:
        node = MowerCsvRecorder()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

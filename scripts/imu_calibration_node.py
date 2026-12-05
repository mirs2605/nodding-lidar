#!/usr/bin/env python3
"""生IMUから校正済みの加速度と角速度を別トピックへ配信する。"""
import copy
import json
import os

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from calibration_core import validate_calibration
from calibration_imu_core import correct_measurement


class ImuCalibrationNode(Node):
    """生IMUを変更せず、起動時の校正値で補正済みIMUを発行する。"""

    def __init__(self):
        """calibration_fileを読み、入力と出力の購読・発行を初期化する。"""
        super().__init__('imu_calibration')
        path = self.declare_parameter('calibration_file', '').value
        if not path:
            raise ValueError('calibration_file is required')
        with open(os.path.expanduser(path), encoding='utf-8') as source:
            self.calibration = validate_calibration(json.load(source))['imu']
        self.publisher = self.create_publisher(Imu, '/imu/data_calibrated', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            Imu, '/imu/data_raw', self.on_imu, qos_profile_sensor_data)
        self.get_logger().info('Publishing calibrated IMU on /imu/data_calibrated')

    def on_imu(self, message):
        """時刻と座標系を維持して補正する。無効標本は発行しない。"""
        accel = message.linear_acceleration
        gyro = message.angular_velocity
        try:
            a, g, covariance = correct_measurement(
                [accel.x, accel.y, accel.z], [gyro.x, gyro.y, gyro.z],
                message.linear_acceleration_covariance, self.calibration['gyro_bias'],
                self.calibration['accel_bias'], self.calibration['accel_scale'])
        except (ValueError, TypeError, OverflowError) as exc:
            self.get_logger().warning('Dropping invalid IMU sample: ' + str(exc))
            return
        result = copy.deepcopy(message)
        result.linear_acceleration.x, result.linear_acceleration.y, result.linear_acceleration.z = a
        result.angular_velocity.x, result.angular_velocity.y, result.angular_velocity.z = g
        result.linear_acceleration_covariance = covariance
        self.publisher.publish(result)


def main():
    """ROS 2ノードを起動し、終了時に資源を解放する。"""
    rclpy.init()
    node = None
    try:
        node = ImuCalibrationNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

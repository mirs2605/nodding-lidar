"""首振り片道分をIMU座標で蓄積し、生IMUとともにCPU版GLIMへ渡す。

片道は首振りの折り返し間を指し、180度の回転を要求しない。
既定では車体移動を補正せず、最後のスキャン開始時刻を点群の時刻とする。
deskew=trueでは先頭スキャン開始時刻と各点の相対時刻[s]を渡して移動補正する。
角度・点群の欠測時は蓄積を破棄する。移動中の精度は実機評価が必要。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """実機センサ、片道蓄積、生IMUを統合するGLIMの起動定義を返す。"""
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'launch', 'slam', 'glim',
            'slam_imu_glim_launch.py'])),
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in (
                'lidar_port', 'lidar_baudrate', 'servo_angle_port', 'esp_port',
                'enable_rviz', 'enable_glim_viewer', 'dump_path', 'glim_config_path',
                'rviz_config', 'servo_time_offset_s', 'reverse_time_order')},
            'points_topic': '/points_matching',
            'deskew': LaunchConfiguration('deskew'),
        }.items(),
    )
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '90'),
        *[DeclareLaunchArgument(name, default_value=value) for name, value in {
            'lidar_port': '/dev/ttyUSB0', 'lidar_baudrate': '256000',
            'esp_port': '/dev/ttyUSB1', 'servo_angle_port': '/dev/ttyACM0',
            'enable_rviz': 'true', 'enable_glim_viewer': 'false',
            'dump_path': '~/mirs_maps/glim_imu_sweep_dump',
            'scan_duration_s': '0.1', 'deskew': 'false',
            'servo_time_offset_s': '0.0', 'reverse_time_order': 'false',
        }.items()],
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'rviz', 'glim.rviz'])),
        DeclareLaunchArgument('glim_config_path', default_value=PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'config', 'glim'])),
        Node(
            package='nodding_lidar', executable='prepare_matching_cloud.py',
            name='prepare_matching_cloud', output='screen', parameters=[{
                'preserve_point_time': ParameterValue(
                    LaunchConfiguration('deskew'), value_type=bool),
                'mode': 'sweep', 'input_frame': 'imu_link', 'use_sim_time': False,
                'scan_duration_s': ParameterValue(
                    LaunchConfiguration('scan_duration_s'), value_type=float),
            }],
        ),
        GroupAction(actions=[slam], scoped=True),
    ])

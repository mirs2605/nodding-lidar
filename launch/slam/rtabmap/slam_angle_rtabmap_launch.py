"""指定首振り角度を同じ方向へ通過するスキャンでRTAB-Mapを比較する。車体移動の補正とIMUの利用は行わない。"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """実機センサ、比較用点群処理、フレーム間ICPとRTAB-Mapを起動する。"""
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'launch', 'slam', 'rtabmap', 'slam_rtabmap_launch.py'])),
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in (
                'lidar_port', 'lidar_baudrate', 'servo_angle_port', 'use_sim_time',
                'enable_rviz', 'enable_rtabmap_viz', 'database_path')},
            'matching_cloud_topic': '/points_matching',
            'icp_strategy': '1',
            'rviz_config': PathJoinSubstitution([
                FindPackageShare('nodding_lidar'), 'rviz', 'rtabmap_matching.rviz']),
        }.items(),
    )
    return LaunchDescription([
        SetEnvironmentVariable("ROS_DOMAIN_ID", "90"),
        *[DeclareLaunchArgument(name, default_value=value) for name, value in {
            'lidar_port': '/dev/ttyUSB0', 'lidar_baudrate': '256000',
            'servo_angle_port': '/dev/ttyACM0', 'use_sim_time': 'false',
            'enable_rviz': 'true', 'enable_rtabmap_viz': 'true',
            'target_angle_deg': '0.0', 'angle_tolerance_deg': '4.0',
            'angle_direction': '1', 'scan_duration_s': '0.1',
        }.items()],
        DeclareLaunchArgument('database_path', default_value=PathJoinSubstitution([
            EnvironmentVariable('HOME'), '.ros', 'nodding_angle.db'])),
        Node(
            package='nodding_lidar', executable='prepare_matching_cloud.py',
            name='prepare_matching_cloud', output='screen', parameters=[{
                'mode': 'angle',
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                'target_angle_deg': ParameterValue(LaunchConfiguration('target_angle_deg'), value_type=float),
                'angle_tolerance_deg': ParameterValue(LaunchConfiguration('angle_tolerance_deg'), value_type=float),
                'angle_direction': ParameterValue(LaunchConfiguration('angle_direction'), value_type=int),
                'scan_duration_s': ParameterValue(LaunchConfiguration('scan_duration_s'), value_type=float),
            }],
        ),
        GroupAction(actions=[slam], scoped=True),
    ])

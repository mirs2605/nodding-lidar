"""既存のROSセンサに接続するローカル計測画面を起動する。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """保存先とHTTPの待受先を指定できる起動定義を返す。"""
    return LaunchDescription([
        DeclareLaunchArgument(
            'data_dir', default_value='~/ws/nodding_lidar_sessions',
            description='rosbag、点群、校正ファイルの保存先'),
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='8765'),
        Node(package='nodding_lidar', executable='hmi_server.py', name='nodding_hmi',
             output='screen', parameters=[{'data_dir': LaunchConfiguration('data_dir'),
                                           'host': LaunchConfiguration('host'),
                                           'port': LaunchConfiguration('port')}]),
    ])

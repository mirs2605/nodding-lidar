"""実機の首振りLiDARから片道ごとの点群を作り、RVizに表示する。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """センサ、片道点群の蓄積、base_link座標系での表示を起動する。

    連続した首振り角度とスキャンが必要。欠測のある区間は配信されない。
    """
    share = FindPackageShare('nodding_lidar')
    sensor_defaults = {
        'lidar_port': '/dev/ttyUSB0',
        'lidar_baudrate': '256000',
        'servo_serial_port': '/dev/ttyACM0',
        'calibration_file': '',
    }
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '90'),
        *[DeclareLaunchArgument(name, default_value=value)
          for name, value in sensor_defaults.items()],
        DeclareLaunchArgument(
            'scan_duration_s', default_value='0.1',
            description='首振り方向の判定に使う2Dスキャンの所要時間 [s]'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                share, 'launch', 'sensors', 'lidar_launch.py'])),
            launch_arguments={
                **{name: LaunchConfiguration(name) for name in sensor_defaults},
                'enable_rviz': 'false',
            }.items(),
        ),
        Node(
            package='nodding_lidar',
            executable='prepare_matching_cloud.py',
            name='prepare_matching_cloud',
            output='screen',
            parameters=[{
                'mode': 'sweep',
                'max_sweep_s': 5.5,
                'min_sweep_span_deg': 1.0,
                'scan_duration_s': ParameterValue(
                    LaunchConfiguration('scan_duration_s'), value_type=float),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='nodding_sweep_rviz',
            arguments=['-d', PathJoinSubstitution([share, 'rviz', 'pointcloud.rviz'])],
            remappings=[('/points', '/points_matching')],
            output='screen',
        ),
    ])

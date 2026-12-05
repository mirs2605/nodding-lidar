"""LiDARドライバ、サーボ制御、点群生成、RVizのノードを起動する。"""
import importlib.util
import json
import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetLaunchConfiguration,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def load_calibration(context):
    """明示された校正ファイルを検証し、センサ起動設定へ反映する。"""
    path = LaunchConfiguration('calibration_file').perform(context)
    if not path:
        return []
    with open(os.path.expanduser(path), encoding='utf-8') as source:
        value = json.load(source)
    # 旧形式のz_mは軸高さか測距原点高さか判別できない。
    if 'height_m' not in value.get('lidar', {}):
        raise ValueError('calibration requires explicit lidar.height_m and verified lidar.z_m')
    module_path = os.path.join(get_package_prefix('nodding_lidar'), 'lib', 'nodding_lidar', 'calibration_core.py')
    spec = importlib.util.spec_from_file_location('calibration_core', module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    settings = module.runtime_settings(value)
    transform = settings['base_to_servo']
    updates = {
        'calibration_center_deg': settings['serial_angle_bridge']['center_angle_deg'],
        'calibration_angle_sign': settings['serial_angle_bridge']['angle_sign'],
        'calibration_lidar_height': settings['scan_to_cloud']['lidar_height'],
        'servo_time_offset_s': settings['scan_to_cloud']['servo_time_offset_s'],
    }
    updates.update({'base_to_servo_' + name: transform[key] for name, key in (
        ('x', 'x_m'), ('y', 'y_m'), ('z', 'z_m'), ('roll', 'roll_rad'),
        ('pitch', 'pitch_rad'), ('yaw', 'yaw_rad'))})
    return [SetLaunchConfiguration(key, str(value)) for key, value in updates.items()]


def generate_launch_description():
    params = PathJoinSubstitution(
        [FindPackageShare('nodding_lidar'), 'config', 'nodding_lidar.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('calibration_file', default_value='', description='明示した校正JSONをセンサ起動時に適用'),
        DeclareLaunchArgument('calibration_center_deg', default_value='90.0'),
        DeclareLaunchArgument('calibration_angle_sign', default_value='1.0'),
        DeclareLaunchArgument('calibration_lidar_height', default_value='0.0325'),
        DeclareLaunchArgument('servo_time_offset_s', default_value='0.0'),
        DeclareLaunchArgument('reverse_time_order', default_value='false'),
        DeclareLaunchArgument('publish_point_time', default_value='false'),
        SetEnvironmentVariable("ROS_DOMAIN_ID", "90"),
        DeclareLaunchArgument(
            'enable_nodding_lidar', default_value='true',
            description='首振り2D LiDARと点群生成ノードを起動する'),
        DeclareLaunchArgument(
            'use_pca9685', default_value='false',
            description='true にするとシリアル入力の代わりにPCA9685サーボ指令ノードを使う'),
        DeclareLaunchArgument('servo_serial_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_baudrate', default_value='256000'),
        DeclareLaunchArgument('lidar_frame', default_value='laser'),
        DeclareLaunchArgument(
            'output_frame', default_value='base_link',
            description='点群を表す座標系。計測時刻のTFが必要'),
        DeclareLaunchArgument(
            'fixed_frame', default_value='base_link',
            description='スキャン中の移動補正用フレーム（odomがない単体起動ではbase_link）'),
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'publish_base_to_servo', default_value='true',
            description='base_link -> servo_link の静的TFを配信する'),
        DeclareLaunchArgument('base_to_servo_x', default_value='0.0'),
        DeclareLaunchArgument('base_to_servo_y', default_value='0.0'),
        DeclareLaunchArgument(
            'base_to_servo_z', default_value='0.142',
            description='既存LiDAR高さ0.1745mとセンサオフセット0.0325mからの暫定値'),
        DeclareLaunchArgument('base_to_servo_roll', default_value='0.0'),
        DeclareLaunchArgument('base_to_servo_pitch', default_value='0.0'),
        DeclareLaunchArgument('base_to_servo_yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'use_hardware', default_value='true',
            description='false にすると、サーボを動かさず、角度とTFだけ出す'),
        DeclareLaunchArgument(
            'enable_rviz', default_value='true',
            description='RViz2で /points を表示する'),

        OpaqueFunction(function=load_calibration),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('sllidar_ros2'), 'launch', 'sllidar_s1_launch.py'])),
            launch_arguments={
                'serial_port': LaunchConfiguration('lidar_port'),
                'serial_baudrate': LaunchConfiguration('lidar_baudrate'),
                'frame_id': LaunchConfiguration('lidar_frame'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('enable_lidar')),
        ),

        Node(
            package='nodding_lidar',
            executable='serial_angle_bridge',
            name='serial_angle_bridge',
            output='screen',
            parameters=[params, {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'serial_port': LaunchConfiguration('servo_serial_port'),
                'center_angle_deg': ParameterValue(LaunchConfiguration('calibration_center_deg'), value_type=float),
                'angle_sign': ParameterValue(LaunchConfiguration('calibration_angle_sign'), value_type=float),
            }],
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('enable_nodding_lidar'),
                "' == 'true' and '", LaunchConfiguration('use_pca9685'), "' == 'false'",
            ])),
        ),

        Node(
            package='nodding_lidar',
            executable='servo_tf_node',
            name='servo_tf_node',
            output='screen',
            parameters=[params, {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'child_frame': LaunchConfiguration('lidar_frame'),
                'lidar_height': ParameterValue(LaunchConfiguration('calibration_lidar_height'), value_type=float),
            }],
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('enable_nodding_lidar'),
                "' == 'true' and '", LaunchConfiguration('use_pca9685'), "' == 'false'",
            ])),
        ),

        Node(
            package='nodding_lidar',
            executable='servo_node',
            name='servo_node',
            output='screen',
            parameters=[
                params,
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
                {'use_hardware': ParameterValue(
                    LaunchConfiguration('use_hardware'), value_type=bool)},
                {'child_frame': LaunchConfiguration('lidar_frame')},
            ],
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('enable_nodding_lidar'),
                "' == 'true' and '", LaunchConfiguration('use_pca9685'), "' == 'true'",
            ])),
        ),

        Node(
            package='nodding_lidar',
            executable='scan_to_cloud',
            name='scan_to_cloud',
            output='screen',
            parameters=[params, {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'lidar_height': ParameterValue(LaunchConfiguration('calibration_lidar_height'), value_type=float),
                'servo_time_offset_s': ParameterValue(
                    LaunchConfiguration('servo_time_offset_s'), value_type=float),
                'reverse_time_order': ParameterValue(
                    LaunchConfiguration('reverse_time_order'), value_type=bool),
                'publish_point_time': ParameterValue(LaunchConfiguration('publish_point_time'), value_type=bool),
                'fixed_frame': LaunchConfiguration('fixed_frame'),
                'output_frame': LaunchConfiguration('output_frame'),
            }],
            condition=IfCondition(LaunchConfiguration('enable_nodding_lidar')),
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='nodding_pointcloud_rviz',
            arguments=['-d', PathJoinSubstitution([
                FindPackageShare('nodding_lidar'), 'rviz', 'pointcloud.rviz'])],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_rviz')),
        ),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='base_to_servo_static_tf',
            arguments=[
                '--x', LaunchConfiguration('base_to_servo_x'),
                '--y', LaunchConfiguration('base_to_servo_y'),
                '--z', LaunchConfiguration('base_to_servo_z'),
                '--roll', LaunchConfiguration('base_to_servo_roll'),
                '--pitch', LaunchConfiguration('base_to_servo_pitch'),
                '--yaw', LaunchConfiguration('base_to_servo_yaw'),
                '--frame-id', 'base_link', '--child-frame-id', 'servo_link',
            ],
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('enable_nodding_lidar'),
                "' == 'true' and '", LaunchConfiguration('publish_base_to_servo'),
                "' == 'true'",
            ])),
        ),
    ])

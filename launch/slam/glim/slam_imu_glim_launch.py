"""首振り点群と生IMUをGLIMへ渡し、車輪オドメトリなしで3D地図を作る。

点群はIMU座標imu_linkへ変換し、GLIMのセンサ間変換を単位変換とする。
deskew=trueでは各点の計測時刻[s]を出力してGLIMの移動補正を有効にする。
既定値falseでは同時刻扱い。点群・IMU欠測時の推定継続は保証しない。
RVizは既定で起動し、map座標のGLIM推定点群・地図・位置姿勢を表示する。
"""

import atexit
import json
import os
import shutil
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _glim_node(context):
    """apt版の既定設定へ指定JSONを重ね、GLIMノードの起動アクションを返す。"""
    source = os.path.expanduser(LaunchConfiguration('glim_config_path').perform(context))
    defaults = os.path.join(get_package_share_directory('glim'), 'config')
    # 配布パッケージの設定を変更せず、プロセス終了時に消す専用ディレクトリを使う。
    runtime = tempfile.mkdtemp(prefix='mirs_glim_')
    atexit.register(shutil.rmtree, runtime, ignore_errors=True)
    shutil.copytree(defaults, runtime, dirs_exist_ok=True)
    shutil.copytree(source, runtime, dirs_exist_ok=True)
    deskew = LaunchConfiguration('deskew').perform(context).lower() == 'true'
    sensor_file = os.path.join(runtime, 'config_sensors.json')
    with open(sensor_file, encoding='utf-8') as stream:
        sensor_config = json.load(stream)
    # 時刻付き入力を使うときだけGLIMの車体移動補正を有効にする。
    # falseでもサーボ角による首振り補正は点群生成側で行われる。
    sensor_config['sensors']['global_shutter_lidar'] = not deskew
    if deskew:
        sensor_config['sensors'].update({
            'autoconf_perpoint_times': False,
            'autoconf_prefer_frame_time': True, 'perpoint_relative_time': True,
            'perpoint_time_scale': 1.0,
        })
    with open(sensor_file, 'w', encoding='utf-8') as stream:
        json.dump(sensor_config, stream, indent=2)
    ros_file = os.path.join(runtime, 'config_ros.json')
    with open(ros_file, encoding='utf-8') as stream:
        ros_config = json.load(stream)
    if LaunchConfiguration('enable_rviz').perform(context).lower() == 'true':
        modules = ros_config['glim_ros'].setdefault('extension_modules', [])
        if 'librviz_viewer.so' not in modules:
            modules.append('librviz_viewer.so')
    ros_config['glim_ros']['points_topic'] = LaunchConfiguration('points_topic').perform(context)
    if LaunchConfiguration('enable_glim_viewer').perform(context).lower() == 'true':
        ros_config['glim_ros']['extension_modules'].append('libstandard_viewer.so')
    with open(ros_file, 'w', encoding='utf-8') as stream:
        json.dump(ros_config, stream, indent=2)
    output = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('dump_path').perform(context)))
    os.makedirs(output, exist_ok=True)
    return [Node(
        package='glim_ros', executable='glim_rosnode', name='glim',
        parameters=[{'use_sim_time': False, 'config_path': runtime, 'dump_path': output}],
        # 公式PPAのGTSAM 4.3をGLIM内で優先し、ROS配布の4.2とのABI混在を防ぐ。
        additional_env={'LD_LIBRARY_PATH': '/usr/local/lib:' + os.environ.get('LD_LIBRARY_PATH', '')},
        output='screen')]


def generate_launch_description():
    """機器のポート・設定・保存先を受け取り、実時間でセンサとGLIMを起動する。"""
    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'launch', 'sensors', 'lidar_imu_launch.py'])),
        launch_arguments={
            **{name: LaunchConfiguration(name) for name in (
                'esp_port', 'lidar_port', 'lidar_baudrate', 'servo_angle_port',
                'servo_time_offset_s', 'reverse_time_order')},
            'output_frame': 'imu_link',
            'publish_point_time': LaunchConfiguration('deskew'),
            'enable_rviz': 'false',
        }.items(),
    )
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '90'),
        *[DeclareLaunchArgument(name, default_value=value) for name, value in {
            'esp_port': '/dev/ttyUSB1', 'lidar_port': '/dev/ttyUSB0',
            'lidar_baudrate': '256000', 'servo_angle_port': '/dev/ttyACM0',
            'servo_time_offset_s': '0.0', 'reverse_time_order': 'false',
        }.items()],
        DeclareLaunchArgument('deskew', default_value='false'),
        DeclareLaunchArgument('points_topic', default_value='/points'),
        DeclareLaunchArgument('enable_rviz', default_value='true'),
        DeclareLaunchArgument('enable_glim_viewer', default_value='false'),
        DeclareLaunchArgument(
            'dump_path', default_value=os.path.expanduser('~/mirs_maps/glim_imu_dump')),
        DeclareLaunchArgument('glim_config_path', default_value=PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'config', 'glim'])),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'rviz', 'glim.rviz'])),
        GroupAction(actions=[sensors], scoped=True),
        OpaqueFunction(function=_glim_node),
        Node(
            package='rviz2', executable='rviz2', name='glim_rviz',
            arguments=['-d', LaunchConfiguration('rviz_config')],
            parameters=[{'use_sim_time': False}], output='screen',
            condition=IfCondition(LaunchConfiguration('enable_rviz')),
        ),
    ])

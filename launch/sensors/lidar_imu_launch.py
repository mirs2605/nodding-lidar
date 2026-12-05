"""首振りLiDARと、MIRSのESP32経由のIMU受信を起動する。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def start_imu_calibration(context):
    """校正ファイルが指定された場合だけ補正済みIMU配信を起動する。"""
    path = LaunchConfiguration('calibration_file').perform(context)
    if not path:
        return []
    return [Node(package='nodding_lidar', executable='imu_calibration_node.py',
                 name='imu_calibration', output='screen',
                 parameters=[{'calibration_file': path}])]


def generate_launch_description():
    """LiDAR・点群生成、micro-ROS Agent、センサ取付TFの起動定義を返す。

    ESP32にはMIRSのIMU配信ファームウェアが必要。受信途絶時の再接続は
    micro-ROSに委ねる。車輪オドメトリによる点群の移動補正は行わない。
    """
    mirs = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('mirs'), 'launch', 'mirs_launch.py'])),
        launch_arguments={
            'esp_port': LaunchConfiguration('esp_port'),
            'use_sim_time': 'false',
            'enable_micro_ros': 'true',
            'enable_parameter_publisher': 'false',
            'enable_lidar': 'false',
            'enable_scan_safety': 'false',
            'enable_ekf_local': 'false',
            'enable_nav2': 'false',
            'enable_slam_toolbox': 'false',
            'enable_rviz': 'false',
            'enable_foxglove_bridge': 'false',
            'enable_static_base_link_to_laser_tf': 'false',
            'enable_static_base_footprint_to_base_link_tf': 'false',
            'enable_static_base_link_to_imu_link_tf': 'true',
        }.items(),
    )
    lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'launch', 'sensors', 'lidar_launch.py'])),
        launch_arguments={
            'enable_nodding_lidar': 'true',
            'calibration_file': LaunchConfiguration('calibration_file'),
            'enable_lidar': 'true',
            'use_sim_time': 'false',
            'fixed_frame': 'base_link',
            'servo_time_offset_s': LaunchConfiguration('servo_time_offset_s'),
            'reverse_time_order': LaunchConfiguration('reverse_time_order'),
            'publish_point_time': LaunchConfiguration('publish_point_time'),
            'output_frame': LaunchConfiguration('output_frame'),
            'publish_base_to_servo': 'true',
            'servo_serial_port': LaunchConfiguration('servo_angle_port'),
            'lidar_port': LaunchConfiguration('lidar_port'),
            'lidar_baudrate': LaunchConfiguration('lidar_baudrate'),
            'enable_rviz': LaunchConfiguration('enable_rviz'),
        }.items(),
    )
    return LaunchDescription([
        DeclareLaunchArgument('calibration_file', default_value=''),
        DeclareLaunchArgument('servo_time_offset_s', default_value='0.0'),
        DeclareLaunchArgument('reverse_time_order', default_value='false'),
        DeclareLaunchArgument('publish_point_time', default_value='false'),
        DeclareLaunchArgument('esp_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('lidar_baudrate', default_value='256000'),
        DeclareLaunchArgument('servo_angle_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('enable_rviz', default_value='false'),
        DeclareLaunchArgument('output_frame', default_value='base_link'),
        # 子launchの同名引数が互いの設定を上書きしないようにする。
        GroupAction(actions=[mirs], scoped=True),
        OpaqueFunction(function=start_imu_calibration),
        GroupAction(actions=[lidar], scoped=True),
    ])

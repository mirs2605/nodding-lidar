"""首振り点群と姿勢付きIMUでICP位置推定とRTAB-Mapの地図生成を起動する。"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """ESP32の生IMUを姿勢へ変換し、点群とともに位置推定へ渡す起動定義を返す。"""
    database_path = LaunchConfiguration('database_path')
    use_sim_time = False
    nodding = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'launch', 'sensors', 'lidar_imu_launch.py'])),
        launch_arguments={
            'esp_port': LaunchConfiguration('esp_port'),
            'servo_angle_port': LaunchConfiguration('servo_angle_port'),
            'lidar_port': LaunchConfiguration('lidar_port'),
            'lidar_baudrate': LaunchConfiguration('lidar_baudrate'),
            'enable_rviz': 'false',
        }.items(),
    )
    odometry = Node(
        package='rtabmap_odom', executable='icp_odometry', name='icp_odometry',
        output='screen', parameters=[{
            'use_sim_time': use_sim_time,
            'frame_id': 'base_link',
            'odom_frame_id': 'odom',
            'publish_tf': True,
            'wait_imu_to_init': True,
            'qos_imu': 2,
            'deskewing': False,
            # 単発スキャンも入力できるよう、面の法線を要求しない。
            'Icp/PointToPlane': 'false',
            'Icp/VoxelSize': '0.05',
            'OdomF2M/ScanMaxSize': '15000',
            'Odom/Strategy': ParameterValue(LaunchConfiguration('icp_strategy'), value_type=str),
        }],
        remappings=[('scan_cloud', LaunchConfiguration('matching_cloud_topic')), ('odom', '/odometry/lidar'),
                    ('imu', '/imu/data')],
    )
    rtabmap = Node(
        package='rtabmap_slam', executable='rtabmap', name='rtabmap',
        output='screen', parameters=[
            PathJoinSubstitution([
                FindPackageShare('nodding_lidar'), 'config', 'rtabmap.yaml']),
            {'use_sim_time': use_sim_time, 'database_path': database_path,
             'Icp/PointToPlane': 'false',
             # 本体が静止していても、異なる首振り角度のスキャンを地図へ追加する。
             'RGBD/LinearUpdate': '0.0',
             'RGBD/AngularUpdate': '0.0',
             # 単発スキャンを入力するため、S1の公称入力頻度10 Hzまで処理する。
             'Rtabmap/DetectionRate': '10.0'},
        ], remappings=[('scan_cloud', LaunchConfiguration('matching_cloud_topic')), ('odom', '/odometry/lidar')],
    )
    rtabmap_viz = Node(
        package='rtabmap_viz', executable='rtabmap_viz', name='rtabmap_viz',
        output='screen', parameters=[{
            'use_sim_time': use_sim_time,
            'frame_id': 'base_link',
            'subscribe_scan_cloud': True,
            'subscribe_rgb': False,
            'subscribe_depth': False,
            'subscribe_rgbd': False,
            'subscribe_odom_info': True,
            'odometry_node_name': 'icp_odometry',
            'approx_sync': True,
            'wait_for_transform': 0.2,
        }],
        remappings=[('scan_cloud', LaunchConfiguration('matching_cloud_topic')), ('odom', '/odometry/lidar')],
        condition=IfCondition(LaunchConfiguration('enable_rtabmap_viz')),
    )
    rviz = Node(
        package='rviz2', executable='rviz2', name='rtabmap_3d_rviz',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': use_sim_time}], output='screen',
        condition=IfCondition(LaunchConfiguration('enable_rviz')),
    )
    return LaunchDescription([
        SetEnvironmentVariable("ROS_DOMAIN_ID", "90"),
        DeclareLaunchArgument('matching_cloud_topic', default_value='/points'),
        DeclareLaunchArgument(
            'icp_strategy', default_value='0',
            description='ICP参照方式: 0=局所点群地図、1=直前の参照フレーム'),
        DeclareLaunchArgument('rviz_config', default_value=PathJoinSubstitution([
            FindPackageShare('nodding_lidar'), 'rviz', 'rtabmap_3d.rviz'])),
        DeclareLaunchArgument('esp_port', default_value='/dev/ttyUSB1'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('servo_angle_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_baudrate', default_value='256000'),
        DeclareLaunchArgument('enable_rviz', default_value='true'),
        DeclareLaunchArgument('enable_rtabmap_viz', default_value='true'),
        DeclareLaunchArgument(
            'database_path',
            default_value=PathJoinSubstitution([
                EnvironmentVariable('HOME'), '.ros', 'nodding_imu_rtabmap.db']),
            description='RTAB-Map 3D mapping database'),
        # Keep the child RViz override from disabling the SLAM viewer.
        GroupAction(actions=[nodding], scoped=True),
        # 姿勢TFはICPが配信するため、フィルタはIMUメッセージだけを出す。
        Node(
            package='imu_filter_madgwick', executable='imu_filter_madgwick_node',
            name='imu_filter', output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'use_mag': False,
                         'publish_tf': False, 'world_frame': 'enu',
                         'remove_gravity_vector': False}],
            remappings=[('imu/data_raw', '/imu/data_raw'),
                        ('imu/data', '/imu/data')],
        ),
        odometry,
        rtabmap,
        rtabmap_viz,
        rviz,
    ])

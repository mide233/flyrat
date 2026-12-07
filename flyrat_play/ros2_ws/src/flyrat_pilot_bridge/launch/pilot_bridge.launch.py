# SPDX-License-Identifier: MIT
#
# Bridge the odometry, loop-closed map, 2.5D elevation grid, and telemetry
# stream from the on-vehicle flyrat_pilot into ROS 2 / Foxglove.
# Start flyrat_pilot and `adb forward tcp:5001 tcp:5001` first.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')
    camera_config_path = LaunchConfiguration('camera_config_path')
    map_frame = LaunchConfiguration('map_frame')
    world_frame = LaunchConfiguration('world_frame')
    body_frame = LaunchConfiguration('body_frame')
    publish_tf = LaunchConfiguration('publish_tf')
    stamp_source = LaunchConfiguration('stamp_source')
    time_offset = LaunchConfiguration('time_offset')
    imu_frame_id = LaunchConfiguration('imu_frame_id')
    acc_lsb_per_g = LaunchConfiguration('acc_lsb_per_g')
    gyro_lsb_per_dps = LaunchConfiguration('gyro_lsb_per_dps')

    params_file = PathJoinSubstitution(
        [FindPackageShare('flyrat_pilot_bridge'), 'config', 'pilot_bridge.yaml'])
    default_camera_config = PathJoinSubstitution(
        [FindPackageShare('flyrat_pilot_bridge'), 'config', 'ov9281_640x400.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='5001'),
        DeclareLaunchArgument(
            'camera_config_path', default_value=default_camera_config,
            description='Downward mono+IMU+ToF calibration YAML used for static TF.'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('world_frame', default_value='odom'),
        DeclareLaunchArgument('body_frame', default_value='imu_link'),
        DeclareLaunchArgument('publish_tf', default_value='true'),
        DeclareLaunchArgument(
            'stamp_source', default_value='device',
            description="Use 'device' pose timestamps or the host receive time."),
        DeclareLaunchArgument(
            'time_offset', default_value='0.0',
            description='Seconds added to device timestamps (for clock skew).'),
        DeclareLaunchArgument(
            'imu_frame_id', default_value='imu_link',
            description='Frame used by the forwarded IMU messages.'),
        DeclareLaunchArgument(
            'acc_lsb_per_g', default_value='2048.0',
            description='MSP accelerometer counts per g (ICM42605 16g).'),
        DeclareLaunchArgument(
            'gyro_lsb_per_dps', default_value='16.4',
            description='MSP gyroscope counts per degree/s (ICM42605 2000dps).'),
        Node(
            package='flyrat_pilot_bridge',
            executable='pilot_bridge_node',
            name='pilot_bridge_node',
            output='screen',
            parameters=[
                params_file,
                {
                    'host': host,
                    'port': port,
                    'camera_config_path': camera_config_path,
                    'map_frame': map_frame,
                    'world_frame': world_frame,
                    'body_frame': body_frame,
                    'publish_tf': publish_tf,
                    'stamp_source': stamp_source,
                    'time_offset': time_offset,
                    'imu_frame_id': imu_frame_id,
                    'acc_lsb_per_g': acc_lsb_per_g,
                    'gyro_lsb_per_dps': gyro_lsb_per_dps,
                },
            ],
        ),
    ])

# SPDX-License-Identifier: MIT
#
# Start the host-side OpenVINS mono-inertial + downward ToF odometry node on
# forwarded real-vehicle topics. Start flyrat_sensors first.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_config_path = LaunchConfiguration('camera_config_path')
    image_topic = LaunchConfiguration('image_topic')
    imu_topic = LaunchConfiguration('imu_topic')
    world_frame = LaunchConfiguration('world_frame')
    body_frame = LaunchConfiguration('body_frame')
    camera_frame = LaunchConfiguration('camera_frame')
    tof_frame = LaunchConfiguration('tof_frame')
    trajectory_path = LaunchConfiguration('trajectory_path')
    tof_topic = LaunchConfiguration('tof_topic')
    enable_tof_vertical = LaunchConfiguration('enable_tof_vertical')
    tof_lever_z = LaunchConfiguration('tof_lever_z')
    tof_delay_ms = LaunchConfiguration('tof_delay_ms')

    params_file = PathJoinSubstitution(
        [FindPackageShare('flyrat_odometry'), 'config', 'odometry.yaml'])
    default_camera_config = PathJoinSubstitution(
        [FindPackageShare('flyrat_odometry'), 'config', 'ov9281_640x400.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_config_path', default_value=default_camera_config,
            description='Downward mono+IMU+ToF calibration YAML.'),
        DeclareLaunchArgument(
            'image_topic', default_value='/flyrat/sensors/mono/image_raw'),
        DeclareLaunchArgument('imu_topic', default_value='/flyrat/sensors/imu'),
        DeclareLaunchArgument('world_frame', default_value='odom'),
        DeclareLaunchArgument('body_frame', default_value='imu_link'),
        DeclareLaunchArgument('camera_frame', default_value='camera_optical_frame'),
        DeclareLaunchArgument('tof_frame', default_value='tof_optical_frame'),
        DeclareLaunchArgument(
            'trajectory_path', default_value='',
            description='Optional TUM trajectory file written on shutdown.'),
        DeclareLaunchArgument(
            'tof_topic', default_value='/flyrat/sensors/tof_0',
            description='Downward ToF topic used for EKF and vertical fusion.'),
        DeclareLaunchArgument(
            'enable_tof_vertical', default_value='true',
            description='Fuse downward ToF height into OpenVINS and vertical filter.'),
        DeclareLaunchArgument(
            'tof_lever_z', default_value='-0.02',
            description='Downward ToF z offset from the IMU in metres.'),
        DeclareLaunchArgument(
            'tof_delay_ms', default_value='0.0',
            description='ToF timestamp delay in milliseconds.'),
        Node(
            package='flyrat_odometry',
            executable='odometry_node',
            name='odometry_node',
            output='screen',
            parameters=[
                params_file,
                {
                    'camera_config_path': camera_config_path,
                    'image_topic': image_topic,
                    'imu_topic': imu_topic,
                    'world_frame': world_frame,
                    'body_frame': body_frame,
                    'camera_frame': camera_frame,
                    'tof_frame': tof_frame,
                    'trajectory_path': trajectory_path,
                    'tof_topic': tof_topic,
                    'enable_tof_vertical': enable_tof_vertical,
                    'tof_lever_z': tof_lever_z,
                    'tof_delay_ms': tof_delay_ms,
                },
            ],
        ),
    ])

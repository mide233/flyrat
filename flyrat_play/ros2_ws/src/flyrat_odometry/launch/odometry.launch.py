# SPDX-License-Identifier: MIT
#
# Start the odometry node on the forwarded real-vehicle topics. Start
# flyrat_sensors first. The default backend is SchurVINS, which tracks the
# stereo pair together with IMU measurements.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_config_path = LaunchConfiguration('camera_config_path')
    left_topic = LaunchConfiguration('left_topic')
    right_topic = LaunchConfiguration('right_topic')
    imu_topic = LaunchConfiguration('imu_topic')
    mode = LaunchConfiguration('mode')
    world_frame = LaunchConfiguration('world_frame')
    body_frame = LaunchConfiguration('body_frame')
    camera_frame = LaunchConfiguration('camera_frame')
    right_camera_frame = LaunchConfiguration('right_camera_frame')
    trajectory_path = LaunchConfiguration('trajectory_path')
    tof_topic = LaunchConfiguration('tof_topic')
    enable_tof_vertical = LaunchConfiguration('enable_tof_vertical')
    tof_lever_z = LaunchConfiguration('tof_lever_z')
    tof_delay_ms = LaunchConfiguration('tof_delay_ms')
    vertical_kz = LaunchConfiguration('vertical_kz')
    vertical_kv = LaunchConfiguration('vertical_kv')
    acc_walk_scale = LaunchConfiguration('acc_walk_scale')
    acc_noise_scale = LaunchConfiguration('acc_noise_scale')
    quality_max_fts_drop = LaunchConfiguration('quality_max_fts_drop')
    zupt_sigma = LaunchConfiguration('zupt_sigma')

    params_file = PathJoinSubstitution(
        [FindPackageShare('flyrat_odometry'), 'config', 'odometry.yaml'])
    default_camera_config = PathJoinSubstitution(
        [FindPackageShare('flyrat_odometry'), 'config', 'uvc_640x480.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_config_path', default_value=default_camera_config,
            description='Camera/IMU calibration YAML.'),
        DeclareLaunchArgument(
            'left_topic',
            default_value='/flyrat/sensors/stereo/left/image_raw'),
        DeclareLaunchArgument(
            'right_topic',
            default_value='/flyrat/sensors/stereo/right/image_raw'),
        DeclareLaunchArgument('imu_topic', default_value='/flyrat/sensors/imu'),
        DeclareLaunchArgument(
            'mode', default_value='imu_stereo',
            description="Odometry mode: 'imu_stereo' (SchurVINS); 'stereo' is unavailable in this build."),
        DeclareLaunchArgument('world_frame', default_value='odometry_map'),
        DeclareLaunchArgument(
            'body_frame', default_value='imu_link',
            description='Vehicle/IMU frame; receives the odometry pose and TF.'),
        DeclareLaunchArgument(
            'camera_frame', default_value='camera_left_optical_frame'),
        DeclareLaunchArgument(
            'right_camera_frame', default_value='camera_right_optical_frame'),
        DeclareLaunchArgument(
            'trajectory_path', default_value='',
            description='Optional TUM trajectory file written on shutdown.'),
        DeclareLaunchArgument(
            'tof_topic', default_value='/flyrat/sensors/tof_0',
            description='Down-facing ToF topic used for vertical correction.'),
        DeclareLaunchArgument(
            'enable_tof_vertical', default_value='true',
            description='Correct VIO vertical velocity with the down-facing ToF.'),
        DeclareLaunchArgument(
            'tof_lever_z', default_value='0.0',
            description='Down-facing ToF z offset from the IMU in metres.'),
        DeclareLaunchArgument(
            'tof_delay_ms', default_value='0.0',
            description='ToF timestamp delay in milliseconds.'),
        DeclareLaunchArgument('vertical_kz', default_value='0.25'),
        DeclareLaunchArgument('vertical_kv', default_value='0.8'),
        DeclareLaunchArgument(
            'acc_walk_scale', default_value='100.0',
            description='Multiplier on the accelerometer bias random walk; '
                        'tracks the throttle-dependent magnitude offset.'),
        DeclareLaunchArgument(
            'acc_noise_scale', default_value='10.0',
            description='Multiplier on the accelerometer noise density; '
                        'accounts for prop-wash vibration.'),
        DeclareLaunchArgument(
            'quality_max_fts_drop', default_value='100',
            description='Tracked features a frame may lose before SVO drops '
                        'its pose as lost.'),
        DeclareLaunchArgument(
            'zupt_sigma', default_value='0.0',
            description='Zero-velocity update sigma in m/s; 0 disables it.'),
        Node(
            package='flyrat_odometry',
            executable='odometry_node',
            name='odometry_node',
            output='screen',
            parameters=[
                params_file,
                {
                    'camera_config_path': camera_config_path,
                    'left_topic': left_topic,
                    'right_topic': right_topic,
                    'imu_topic': imu_topic,
                    'mode': mode,
                    'world_frame': world_frame,
                    'body_frame': body_frame,
                    'camera_frame': camera_frame,
                    'right_camera_frame': right_camera_frame,
                    'trajectory_path': trajectory_path,
                    'tof_topic': tof_topic,
                    'enable_tof_vertical': enable_tof_vertical,
                    'tof_lever_z': tof_lever_z,
                    'tof_delay_ms': tof_delay_ms,
                    'vertical_kz': vertical_kz,
                    'vertical_kv': vertical_kv,
                    'acc_walk_scale': acc_walk_scale,
                    'acc_noise_scale': acc_noise_scale,
                    'quality_max_fts_drop': quality_max_fts_drop,
                    'zupt_sigma': zupt_sigma,
                },
            ],
        ),
    ])

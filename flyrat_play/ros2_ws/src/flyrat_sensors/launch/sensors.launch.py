# SPDX-License-Identifier: MIT
#
# Start the real-vehicle sensor receiver (downward mono OV9281 + single downward
# VL53L5CX ToF + BETAFPV G4 MSP IMU). Run adb_forward.sh first so 127.0.0.1:5000
# reaches the RK3566.
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    host = LaunchConfiguration('host')
    port = LaunchConfiguration('port')
    mono_compressed_topic = LaunchConfiguration('mono_compressed_topic')
    mono_frame_id = LaunchConfiguration('mono_frame_id')
    acc_lsb_per_g = LaunchConfiguration('acc_lsb_per_g')
    gyro_lsb_per_dps = LaunchConfiguration('gyro_lsb_per_dps')
    imu_accel_axis = LaunchConfiguration('imu_accel_axis')
    imu_gyro_axis = LaunchConfiguration('imu_gyro_axis')
    imu_corrections = LaunchConfiguration('imu_corrections')

    intrinsics_file = PathJoinSubstitution(
        [FindPackageShare('flyrat_sensors'), 'config', 'imu_intrinsics.yaml'])

    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='5000'),
        DeclareLaunchArgument(
            'mono_compressed_topic',
            default_value='/flyrat/sensors/mono/compressed',
            description='Downward mono JPEG topic used for recording.'),
        DeclareLaunchArgument(
            'mono_frame_id', default_value='camera_optical_frame',
            description='Optical frame id of the downward mono camera.'),
        DeclareLaunchArgument(
            'acc_lsb_per_g', default_value='2048.0',
            description='Betaflight MSP_RAW_IMU accelerometer scale (ICM42605 16g).'),
        DeclareLaunchArgument(
            'gyro_lsb_per_dps', default_value='16.4',
            description='Betaflight MSP_RAW_IMU gyroscope scale (ICM42605 2000dps).'),
        DeclareLaunchArgument(
            'imu_accel_axis', default_value='none',
            description="Accelerometer axes: 'none' (already FLU) or 'frd_to_flu'."),
        DeclareLaunchArgument(
            'imu_gyro_axis', default_value='none',
            description="Gyroscope axes: 'none' (already FLU), "
                        "'bf_to_flu' (clockwise yaw, flip z) or "
                        "'frd_to_flu' (flip y and z)."),
        DeclareLaunchArgument(
            'imu_corrections', default_value='true',
            description='Apply IMU intrinsics and stamp offset. Set false for '
                        'raw preview or calibration data collection.'),
        Node(
            package='flyrat_sensors',
            executable='sensor_receiver_node',
            name='sensor_receiver',
            output='screen',
            parameters=[intrinsics_file, {
                'host': host,
                'port': ParameterValue(port, value_type=int),
                'mono_compressed_topic': mono_compressed_topic,
                'mono_frame_id': mono_frame_id,
                'tof_count': 1,
                'acc_lsb_per_g': ParameterValue(acc_lsb_per_g, value_type=float),
                'gyro_lsb_per_dps': ParameterValue(
                    gyro_lsb_per_dps, value_type=float),
                'imu_accel_axis': imu_accel_axis,
                'imu_gyro_axis': imu_gyro_axis,
                'imu_corrections': ParameterValue(
                    imu_corrections, value_type=bool),
            }],
        ),
    ])

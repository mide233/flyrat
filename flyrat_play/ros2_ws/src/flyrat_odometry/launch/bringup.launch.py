# SPDX-License-Identifier: MIT
#
# One-command bring-up for the host-side sensor + odometry pipeline:
#   adb forward -> device forwarder -> sensor_receiver_node -> odometry_node
# (For normal onboard SLAM + mapping + loop closure, run `.script/bringup.sh pilot`.)
import os
import re
import shlex
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def _flag(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in (
        '1', 'true', 'yes', 'on')


def _text(context, name):
    return LaunchConfiguration(name).perform(context).strip()


def _repo_file(relative_path):
    here = Path(os.path.realpath(__file__)).parent
    for parent in (here, *here.parents):
        candidate = parent / relative_path
        if candidate.is_file():
            return str(candidate)
    return None


def _resolve_camera_config(context):
    explicit = _text(context, 'camera_config_path')
    if explicit:
        return explicit

    source = _repo_file('libflyrat/configs/camera/ov9281_640x400.yaml')
    if source:
        return source

    return os.path.join(
        get_package_share_directory('flyrat_odometry'),
        'config',
        'ov9281_640x400.yaml')


def _on_device_exit(event, context):
    if context.is_shutdown:
        return []
    return [Shutdown(reason=(
        'device forwarder exited; check device_binary, adb and the forwarder log'))]


def _launch_setup(context, *args, **kwargs):
    serial = _text(context, 'adb_serial')
    adb = ['adb'] + (['-s', serial] if serial else [])

    start_adb_forward = _flag(context, 'start_adb_forward')
    start_device = _flag(context, 'start_device')
    start_sensors = _flag(context, 'start_sensors')
    start_odometry = _flag(context, 'start_odometry')
    start_foxglove = _flag(context, 'start_foxglove')

    local_port = _text(context, 'local_port')
    device_port = _text(context, 'device_port')
    device_host = _text(context, 'device_host')

    actions = [
        LogInfo(msg=(
            f'[bringup] adb serial: {serial or "(only connected device)"}, '
            f'forward tcp:{local_port} -> device tcp:{device_port}')),
    ]

    if start_adb_forward:
        actions.append(ExecuteProcess(
            cmd=adb + ['forward', f'tcp:{local_port}', f'tcp:{device_port}'],
            name='adb_forward',
            output='screen',
        ))

    if start_device:
        device_binary = _text(context, 'device_binary')
        camera_fps = _text(context, 'camera_fps')
        forwarder_pattern = '^' + re.escape(device_binary)
        wait_old = (
            'i=0; '
            f'while pgrep -f {shlex.quote(forwarder_pattern)} >/dev/null 2>&1 '
            '&& [ $i -lt 30 ]; do sleep 0.2; i=$((i+1)); done; ')
        remote_command = (
            f'pkill -f {shlex.quote(forwarder_pattern)} 2>/dev/null; '
            f'{wait_old}'
            f'exec {shlex.quote(device_binary)} '
            f'--listen {shlex.quote(device_host)}:{device_port} '
            f'--camera-fps {shlex.quote(camera_fps)}')
        device_process = ExecuteProcess(
            cmd=adb + ['shell', remote_command],
            name='device_forwarder',
            output='screen',
            emulate_tty=True,
        )
        actions.append(device_process)
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=device_process,
            on_exit=_on_device_exit,
        )))

    if start_sensors:
        sensors_launch = os.path.join(
            get_package_share_directory('flyrat_sensors'),
            'launch', 'sensors.launch.py')
        actions.append(TimerAction(
            period=1.0,
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(sensors_launch),
                launch_arguments={
                    'host': '127.0.0.1',
                    'port': local_port,
                    'acc_lsb_per_g': LaunchConfiguration('acc_lsb_per_g'),
                    'gyro_lsb_per_dps': LaunchConfiguration('gyro_lsb_per_dps'),
                    'imu_accel_axis': LaunchConfiguration('imu_accel_axis'),
                    'imu_gyro_axis': LaunchConfiguration('imu_gyro_axis'),
                }.items(),
            )],
        ))

    if start_odometry:
        calibration = _resolve_camera_config(context)
        actions.append(LogInfo(msg=f'[bringup] odometry calibration: {calibration}'))
        odometry_launch = os.path.join(
            get_package_share_directory('flyrat_odometry'),
            'launch', 'odometry.launch.py')
        actions.append(TimerAction(
            period=1.0,
            actions=[IncludeLaunchDescription(
                PythonLaunchDescriptionSource(odometry_launch),
                launch_arguments={
                    'camera_config_path': calibration,
                    'trajectory_path': LaunchConfiguration('trajectory_path'),
                    'tof_topic': LaunchConfiguration('tof_topic'),
                    'enable_tof_vertical': LaunchConfiguration('enable_tof_vertical'),
                    'tof_lever_z': LaunchConfiguration('tof_lever_z'),
                    'tof_delay_ms': LaunchConfiguration('tof_delay_ms'),
                }.items(),
            )],
        ))

    if start_foxglove:
        actions.append(TimerAction(
            period=2.0,
            actions=[IncludeLaunchDescription(
                AnyLaunchDescriptionSource(PathJoinSubstitution([
                    FindPackageShare('foxglove_bridge'),
                    'launch', 'foxglove_bridge_launch.xml',
                ])),
                launch_arguments={
                    'port': LaunchConfiguration('foxglove_port'),
                    'address': '0.0.0.0',
                }.items(),
            )],
        ))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_config_path', default_value='',
            description='Downward mono+IMU+ToF calibration YAML.'),
        DeclareLaunchArgument(
            'adb_serial', default_value=os.environ.get('ADB_SERIAL', '')),
        DeclareLaunchArgument('local_port', default_value='5000'),
        DeclareLaunchArgument('device_port', default_value='5000'),
        DeclareLaunchArgument('device_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('device_binary', default_value='/tmp/flyrat_sensor_forwarder'),
        DeclareLaunchArgument('camera_fps', default_value='30'),
        DeclareLaunchArgument('start_adb_forward', default_value='true'),
        DeclareLaunchArgument('start_device', default_value='true'),
        DeclareLaunchArgument('start_sensors', default_value='true'),
        DeclareLaunchArgument('start_odometry', default_value='true'),
        DeclareLaunchArgument('start_foxglove', default_value='false'),
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        DeclareLaunchArgument('acc_lsb_per_g', default_value='2048.0'),
        DeclareLaunchArgument('gyro_lsb_per_dps', default_value='16.4'),
        DeclareLaunchArgument('imu_accel_axis', default_value='none'),
        DeclareLaunchArgument('imu_gyro_axis', default_value='none'),
        DeclareLaunchArgument('trajectory_path', default_value=''),
        DeclareLaunchArgument('tof_topic', default_value='/flyrat/sensors/tof_0'),
        DeclareLaunchArgument('enable_tof_vertical', default_value='true'),
        DeclareLaunchArgument('tof_lever_z', default_value='-0.02'),
        DeclareLaunchArgument('tof_delay_ms', default_value='0.0'),
        OpaqueFunction(function=_launch_setup),
    ])

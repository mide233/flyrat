# 实机传感器转发到 ROS 2

本文说明如何把泰山派上的 IMU、4 颗 VL53L5CX ToF 和双目相机，通过 adb 转发到
开发机，并在 ROS 2 中发布为标准/自定义话题，用于算法调试。项目整体状态见
[`status/project_status.md`](../status/project_status.md)，编译与运行命令见
[`build_and_run.md`](../build_and_run.md)。

## 1. 数据路径

```text
泰山派 flyrat_sensor_forwarder
  ├─ MspInteract    /dev/ttyS3       IMU，原始计数
  ├─ TofArray       i2c2             4 × VL53L5CX
  └─ StereoJpegSource /dev/video10   原生 MJPEG，左右拼接
              │
              ▼
       TCP 127.0.0.1:5000
              ▲
              │ adb forward tcp:5000 tcp:5000
              │
开发机 flyrat_sensors/sensor_receiver_node
  ├─ sensor_msgs/Imu
  ├─ flyrat_sensors_interfaces/TofFrame ×4
  └─ sensor_msgs/Image 左右目
```

设备端不解码双目 MJPEG。当前 adb 链路实测约 30 MB/s：

| 数据 | 带宽 |
|---|---:|
| 原生 MJPEG 1280x480@60 | 约 3.2 MB/s |
| 原始 GRAY8 640x480/眼@60 | 约 36.9 MB/s |
| 原始 NV12 640x480/眼@60 | 约 55 MB/s |

因此默认只用原生 MJPEG 过 adb，开发机再用 OpenCV 解码、拆左右。

## 2. 设备端

交叉编译和推送命令见
[`build_and_run.md`](../build_and_run.md) 的“flyrat_pilot 与传感器转发”。

运行时只监听回环地址：

```sh
./flyrat_sensor_forwarder --listen 127.0.0.1:5000
```

常用参数：

```text
--msp-device /dev/ttyS3   飞控 MSP 串口
--msp-baud 921600
--camera-device /dev/video10
--camera-width 1280       整幅左右拼接宽度
--camera-height 480
--camera-fps 60
--no-imu / --no-tof / --no-stereo
```

`--camera-fps` 是**交付/转发帧率**；设备始终按 V4L2 支持的最高采集率请求
（1280x480 MJPEG 为 60 fps），多余帧在拷贝 JPEG 前丢弃。这样自动曝光时间上限
被限制在 1/60 s，暗处拖影比按目标帧率采集更短；代价是 USB 带宽略增，但被丢
弃的帧不进入编码和 TCP 发送队列。

VL53L5CX 的输出裁剪宏（`VL53L5CX_DISABLE_*`）统一写在
`libflyrat/third_party/vl53l5cx/platform/platform.h`。这些宏会改变
`VL53L5CX_ResultsData` 的内存布局，C 和 C++ 必须使用同一套；不要再按翻译单元
单独传 `-D`，否则会出现距离和 `target_status` 全为 0。

ToF 的 4 个 I2C 地址已经硬编码为 `0x60/0x62/0x64/0x66`，不再支持单独配置。
每次启动会逐颗释放 LPn，自动探测传感器上次残留的地址，初始化后再统一改回这四个
固定地址；即使没有断电、传感器停在旧地址，也能自动恢复。四颗 ToF 初始化大约需要
7.2 秒，主要耗时在 ULD 固件下载和参数配置。

## 3. 开发机

```sh
adb -s 4c24d56142f3d0e3 forward tcp:5000 tcp:5000
```

或使用安装到 ROS 包里的脚本：

```sh
ros2 run flyrat_sensors adb_forward.sh 2>/dev/null || \
  $(ros2 pkg prefix flyrat_sensors)/share/flyrat_sensors/scripts/adb_forward.sh
```

启动接收节点：

```sh
cd flyrat_play/ros2_ws
bash -lc 'source /opt/ros/jazzy/setup.bash && \
  source install/setup.bash && \
  ros2 launch flyrat_sensors sensors.launch.py'
```

如果还要启动里程计节点，不需要手动执行上面的 `adb forward`、设备 forwarder 和
接收节点；用一键启动即可：

```sh
.script/bringup.sh sensors
```

它会把 adb forward、设备端 forwarder、`sensor_receiver_node` 和
`odometry_node` 一起拉起，详见
[`../build_and_run.md`](../build_and_run.md) 的“一键 bringup”。

`sensors.launch.py` 暴露的参数：

```text
host=127.0.0.1
port=5000
stereo_color=false
acc_lsb_per_g=2048.0
gyro_lsb_per_dps=16.4
imu_accel_axis=none
imu_gyro_axis=none
stereo_compressed_topic=/flyrat/sensors/stereo/compressed
stereo_frame_id=camera_stereo
```

节点还支持 `reconnect_ms`、`tof_count`、`imu_frame_id`、`tof_frame_id`、
`left_frame_id`、`right_frame_id`，直接运行节点时可用 `--ros-args -p 名字:=值`
传入。

`MSP_RAW_IMU` 的尺度跟飞控板有关。当前实机的
`flyrat_sensors/config/imu_intrinsics.yaml` 同时设置了：

```text
imu_intrinsics_enable: true
imu_time_offset: 0.005105770284791938
imu_acc_M / imu_gyr_M / imu_gyr_A / imu_gyr_C_gyro_i
```

`sensor_receiver_node` 先用 `acc_lsb_per_g` / `gyro_lsb_per_dps` 把原始计数
转成 SI 单位、按 `imu_*_axis` 对齐 FLU，再应用 Kalibr 的尺度/轴失准矩阵：

```text
a_body = inv(M_acc) * a_raw
a_gyro = C_gyro_i * a_body
w_body = C_gyro_i^T * inv(M_gyr) * (w_raw - A * a_gyro)
```

零偏仍由里程计后端在线估计（待实现）。`imu_time_offset` 会从 IMU 时间戳中减去，
用来补偿 Kalibr 估计的相机-IMU 时间偏移。`imu_corrections` 是总开关，默认
`true`；设为 `false` 时保留 lsb→SI 和轴映射，但跳过 `M/A/C` 与时间偏移，
适合原始预览或标定采集。单独关闭 `imu_intrinsics_enable` 只会跳过矩阵，
`imu_time_offset` 仍会生效。
`T_i_b` 为单位阵。标定文件和数值来自 `kalibr_ws/calib-imu.yaml`。

`imu_accel_axis` 和 `imu_gyro_axis` 分别控制加速度计和陀螺仪的轴向：

- 加速度计：Betaflight 输出 NWU（x 前、y 左、z 上），已经和 ROS FLU
  一致，默认 `imu_accel_axis=none`。只有原始数据确实是 FRD 时才需要
  `frd_to_flu`（把 y、z 取反）。
- 陀螺仪：当前实机原始数据已经是 FLU。实测机头向左偏航时
  `angular_velocity.z ≈ +0.43 rad/s`，向右偏航为负，因此默认
  `imu_gyro_axis=none`，不做翻转。
- 如果某些飞控的偏航是顺时针为正（左偏航为负），把 `imu_gyro_axis` 设为
  `bf_to_flu`，只翻转 z；如果原始数据的 y 也相反（真正的 FRD 陀螺仪），
  设为 `frd_to_flu`，同时翻转 y、z。
- 当前实机静止时 `linear_acceleration.z ≈ +9.8 m/s²`。可以用下面的动作
  快速检查陀螺仪：机体水平绕竖直轴向左（俯视逆时针）转，
  `angular_velocity.z` 应为正；抬头时 `angular_velocity.y` 应为负；
  右侧下沉（向右滚转）时 `angular_velocity.x` 应为正。
  更完整的坐标链和调试步骤见
  [`../odometry/coordinates.md`](../odometry/coordinates.md)。

这两个参数只做轴向映射，不包含安装角旋转；飞控板或 IMU 相对机体的安装角在
`IMU.T_b_c1` 中处理，尺度/轴失准在 `imu_intrinsics.yaml` 中处理。

## 4. 话题

```text
/flyrat/sensors/imu
/flyrat/sensors/tof_0
/flyrat/sensors/tof_1
/flyrat/sensors/tof_2
/flyrat/sensors/tof_3
/flyrat/sensors/stereo/left/image_raw
/flyrat/sensors/stereo/right/image_raw
/flyrat/sensors/stereo/compressed
```

- IMU：`sensor_msgs/msg/Imu`，线加速度为 m/s²、角速度为 rad/s，orientation 暂无，
  协方差首项为 `-1`。`imu_frame_id` 默认 `imu_link`。
- ToF：每颗一个 `flyrat_sensors_interfaces/msg/TofFrame`，`zones[64]`，
  `valid = target_status in {5, 9}`。
- 双目：默认 `mono8`，`stereo_color:=true` 时 `bgr8`；宽高为单眼尺寸。
- 压缩双目：`sensor_msgs/msg/CompressedImage`，`format=jpeg`，内容是设备端
  原始左右拼接 MJPEG（1280x480）；左右目共用同一个 header stamp，适合直接
  录制。QoS 为 best-effort、depth 5。

录制时默认只录 `/flyrat/sensors/imu` 与 `/flyrat/sensors/stereo/compressed`，
bag 中不保存两路独立 raw 图像，因此不会出现左右数量不一致。回放时用
`stereo_splitter_node` 把压缩话题重新拆成上面两个 raw 话题：

```sh
ros2 run flyrat_sensors stereo_splitter_node --ros-args -p max_rate:=20.0
```

它用输入消息的 header stamp 同时发布左右图，输出 QoS 为 reliable（深度由
`qos_depth` 控制），离线录制时两路更容易成对落盘。该节点只用于 bag 回放/
离线处理，不要与实时 `sensor_receiver_node` 同时运行，否则会重复发布同名话题。

## 5. 验收

```sh
ros2 topic hz /flyrat/sensors/imu
ros2 topic hz /flyrat/sensors/tof_0
ros2 topic hz /flyrat/sensors/stereo/left/image_raw
ros2 topic hz /flyrat/sensors/stereo/compressed
ros2 topic echo --once /flyrat/sensors/tof_0
```

预期：

- IMU 约 200 Hz；静止时 `linear_acceleration.z` 约 `+9.8 m/s²`；
- 每颗 ToF 实测约 57–58 Hz（请求 60 Hz，受传感器实际帧周期限制）；
- 左右图像各约 60 Hz，`1280x480` 模式下单眼 `640x480`。

拔掉 adb 后 receiver 会每秒重连；重新执行 `adb forward` 后恢复。

## 6. 重新标定时的原始录制

转发链路发布的话题**不是**重新标定可用的原始数据：`/flyrat/sensors/imu`
已经应用 lsb→SI、轴映射、IMU 内参 `M/A/C` 和 `imu_time_offset`；双目话题
虽然没有去畸变，但也无法还原 IMU 的原始计数。

重新标定双目或 IMU 时使用独立的 `flyrat_raw_recorder`。它直接打开 MSP 串口
和 `/dev/video10`，只保存 `MSP_RAW_IMU` 的 `int16` 计数、monotonic 时间戳和
原生 MJPEG；相机始终按 60 fps 请求采集，再按交付帧率丢帧。录制、边录边预览、
导出和 Kalibr 流程以
[`../calibration/raw_recording.md`](../calibration/raw_recording.md) 为准。

## 7. 机载 sensor bag 与速度观测数据

`flyrat_pilot --record DIR` 写 `<DIR>/sensor_bag.bin`，用于 P0 速度观测的数据采集
与离线回放。`FLYRATB2` 记录四类数据：

| type | 内容 | 频率/说明 |
|---:|---|---|
| 1 | 相机 MJPEG | 交付帧率，默认 25 Hz |
| 2 | 标定后 IMU（accel/gyro，body FLU） | 200 Hz |
| 3 | ToF 单颗帧（4×4 或 8×8 区） | 每颗约 57–58 Hz |
| 4 | reserved | 旧文件的原始气压，只读兼容，不再写入 |
| 5 | VIO 位姿（`T_world_body`，四元数 xyzw） | 仅有效位姿 |

记录头仍是 24 字节，`stamp_s` 为 Unix 秒；ToF 的 steady_clock 时间戳在 pilot 内
用同一 `ClockMapper` 转换，因此 IMU/相机/ToF 可在同一时间轴上对齐。旧
`FLYRATB1` bag 只含 type 1/2，读取端自动兼容；回放消费相机、IMU 和下视 ToF
（type 3），type 4/5 被跳过。

采集示例：

```sh
# pilot 独占 i2c-2，先停掉 sensor_forwarder
./flyrat_pilot --tof --record /data/tof_bag --max-frames 3000 ...
```

`--tof` 会让 pilot 初始化四颗 VL53L5CX（索引 0=下、1=前、2=右、3=左），
初始化约 7.2 s。`--msp-raw-rc-hz` 控制 243 轮询率；本项目不再使用气压计。
外参（ToF 安装位置和朝向）目前不在 bag 内，需要用卷尺/标定板另行测量。

### 速度输出

pilot 读取 SchurVINS 内部的 `ImuState.vel`，用下视 ToF 高度修正垂直分量后，
把世界系速度放进 `PosePayload.velocity`。主机 `flyrat_pilot_bridge` 发布：

| 话题 | 类型 | 坐标系 |
|---|---|---|
| `/flyrat/velocity` | `geometry_msgs/Vector3Stamped` | VIO world（重力对齐、z 向上、yaw 任意） |
| `/flyrat/velocity_body` | `geometry_msgs/Vector3Stamped` | 机体系 FLU |
| `/flyrat/odometry/odometry` | `nav_msgs/Odometry` | `twist` 为机体系 FLU |

`/flyrat/velocity` 不是严格 ENU；在 VIO world 的 yaw 对齐之前不要直接送控制环。
设计、失效策略和验收标准见 [`estimation/velocity.md`](../estimation/velocity.md)。

## 8. 已知限制

- ToF 地址是易失的，掉电后会回到 `0x52`；当前的启动探测会自动恢复并改回固定地址。
  LPn 拉低只关闭 I2C，不复位地址。
- 四颗 ToF 初始化约 7.2 秒，forwarder 在这段时间内还不能提供 ToF 数据；
  IMU 和双目也会等 `start()` 完成，因此从启动到监听约 7 秒。
- 双目是原生 MJPEG，有损；需要原始像素时应改为低帧率 GRAY8/NV12 模式。
- 设备时间戳和主机时间戳通过 `TIME` 帧做偏移估计，不是硬实时同步。
- MJPEG 解码在开发机完成，设备端 CPU 只负责采集和发送。
- 双目和 ToF 没有硬件同步，跨传感器时间戳只能按到达时间/设备时间近似对齐。

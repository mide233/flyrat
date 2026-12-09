# 实机传感器转发、线协议与机载 Sensor Bag

最后更新：2026-12-09

本文说明新版硬件（**BETAFPV CUBE G4 + 单颗下视 OV9281 + 单颗下视 VL53L5CX + RK3566**）上的传感器采集、TCP 线协议、`flyrat_sensor_forwarder` 转发链路以及机载 `FLYRATB2` bag 格式。编译与启动命令见 [`../build_and_run.md`](../build_and_run.md)。

## 1. 硬件接口与数据路径

### 1.1 实机硬件映射

| 传感器 | RK3566 接口 | 驱动 / 参数 | 实测指标 |
|---|---|---|---|
| BETAFPV CUBE G4 IMU（ICM42605） | `/dev/ttyS3` @ 921600（飞控 `UART4`） | `flyrat::MspInteract`，`MSP_RAW_IMU` | **200.2 Hz**，延迟 1.00 ms，0 超时 |
| 下视单目相机（OV9281 黑白全局快门） | `/dev/video10`（`by-id`: `usb-Generic_USB_Camera_200901010001-video-index0`） | `hardware::MonoJpegSource`，MJPEG 640×400 | 原生 **210 fps** 采集，按目标 fps（25/30）交付；MPP 硬解 **5.79 ms** |
| 下视单颗 ToF（VL53L5CX） | `/dev/i2c-2` @ 800 kHz，LPn GPIO `108` | `hardware::TofArray`（`sensor_count=1`，地址 `0x60`） | 初始化 **1.81 s**，4×4 @ **54.5 Hz** 零错误（亦支持 8×8 @ 15 Hz） |

> **VL53L5CX 关键注意**：输出裁剪宏（`VL53L5CX_DISABLE_*`）统一定义在 `libflyrat/third_party/vl53l5cx/platform/platform.h`，不可按翻译单元单独 `-D`，否则会导致 `VL53L5CX_ResultsData` 结构体布局错位。上电默认地址 `0x29`（8-bit `0x52`），驱动启动时拉低/释放 LPn 并自动探测残留地址，统一映射为 `0x60`。

### 1.2 两条工作链路

1. **机载 SLAM 主链路（默认推荐，TCP 5001）**：
   `flyrat_pilot` 在 RK3566 本地 MPP 解码单目图像、融合 200 Hz IMU 与下视 ToF，运行 OpenVINS + 异步 `LoopMapper`，仅把位姿、IMU、ToF 与地图快照经 TCP 5001 发给主机 `flyrat_pilot_bridge`（不回传图像，带宽极低）。
2. **原始传感器转发链路（调试与主机端回放，TCP 5000）**：
   ```text
   RK3566 flyrat_sensor_forwarder
     ├─ MspInteract    /dev/ttyS3   -> kImu (200 Hz, 18 B)
     ├─ TofArray(1)    /dev/i2c-2   -> kTof (55 Hz, 260 B)
     └─ MonoJpegSource /dev/video10 -> kMonoJpeg (640x400 原生 MJPEG)
                 │ TCP 127.0.0.1:5000 (adb forward)
                 ▼
   主机 flyrat_sensors/sensor_receiver_node
     ├─ /flyrat/sensors/imu               (sensor_msgs/Imu)
     ├─ /flyrat/sensors/tof_0             (flyrat_sensors_interfaces/TofFrame)
     ├─ /flyrat/sensors/mono/image_raw    (sensor_msgs/Image, mono8)
     └─ /flyrat/sensors/mono/compressed   (sensor_msgs/CompressedImage, jpeg)
   ```

## 2. 共享线协议（`libflyrat/include/flyrat/sensors/protocol.hpp`）

端口 5000（转发器）与端口 5001（`flyrat_pilot` 遥测与地图流）共用同一小端二进制帧格式（32 字节帧头 + 变长载荷）：

| `MessageType` | ID | 发送方 | 内容 |
|---|---:|---|---|
| `kImu` | 1 | forwarder / pilot | `MSP_RAW_IMU` 原始 `int16[9]`（acc/gyro/mag） |
| `kTof` | 2 | forwarder / pilot | 下视 ToF 帧（`sensor_id=0`、resolution、温度、64 区距离/状态） |
| `kTime` | 3 | forwarder | 设备时间同步帧（供接收端平滑估计设备↔主机时钟偏移） |
| `kMonoJpeg` | 4 | forwarder | 单目宽高 + 原生 MJPEG 字节流 |
| `kStats` | 5 | forwarder | 统计帧 |
| `kPose` | 6 | pilot | `T_odom_body` 位姿、世界系速度、`state`、有效位 |
| `kMapTransform` | 7 | pilot | 回环修正变换 `T_map_odom`、关键帧数与回环数 |
| `kMapPoints` | 8 | pilot | 回环一致的稀疏 3D 点云（`x,y,z,source`，`source=1` 为 ToF，`0` 为视觉） |
| `kElevationGrid` | 9 | pilot | 2.5D 高程网格（分辨率 + 稀疏格 `gx, gy, z_mean, z_max, count`） |
| `kLoopGraph` | 10 | pilot | 回环优化后的关键帧位置列表与闭环约束边列表 |

## 3. `flyrat_sensor_forwarder` 与 `sensor_receiver_node`

设备端运行参数（通过 `.script/bringup.sh sensors` 自动拉起）：

```text
--listen 127.0.0.1:5000
--msp-device /dev/ttyS3 --msp-baud 921600
--camera-device /dev/video10 --camera-width 640 --camera-height 400 --camera-fps 30
--tof-i2c /dev/i2c-2 --tof-hz 60
--no-imu / --no-tof / --no-camera
```

`MonoJpegSource` 始终向 V4L2 请求传感器最高帧率（OV9281 640×400 为 **210 fps**），按 `--camera-fps` 丢帧交付，从而把自动曝光上限压缩在极短时间、减少运动模糊；被丢弃的帧在拷贝 JPEG 前直接释放，不占用 CPU 和带宽。

主机端 `sensor_receiver_node` 关键参数（[`sensors.launch.py`](../../../flyrat_play/ros2_ws/src/flyrat_sensors/launch/sensors.launch.py)）：
- `acc_lsb_per_g=2048.0`、`gyro_lsb_per_dps=16.4`（ICM42605 16g / 2000 dps）；
- `imu_accel_axis=none`、`imu_gyro_axis=none`（实测 BETAFPV CUBE G4 原始输出即为 ROS FLU）；
- `tof_count=1`，仅发布 `/flyrat/sensors/tof_0`；
- `imu_corrections=true` 时加载 [`imu_intrinsics.yaml`](../../../flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml)（当前为 BETAFPV G4 的中性占位配置，`imu_intrinsics_enable: false`；相机-IMU 外参/内参已在 `ov9281_640x400.yaml` 完成 Kalibr 标定，若后续做六面加计内参标定再启用此处）。

> 重新标定请勿录制 `/flyrat/sensors/imu`，统一使用独立的 `flyrat_raw_recorder`，详见 [`../calibration/raw_recording.md`](../calibration/raw_recording.md)。

## 4. 机载 Sensor Bag（`FLYRATB2`）

`flyrat_pilot --record DIR` 写出 `<DIR>/sensor_bag.bin`，便于在主机或 RK3566 上用 `--replay DIR` 离线复现里程计与建图算法：

| `type` | 内容 | 说明 |
|---:|---|---|
| 1 | 单目原生 MJPEG | 640×400，交付帧率（默认 25 Hz） |
| 2 | 转换后的 IMU（body FLU，m/s² 与 rad/s） | 200 Hz，与送入 OpenVINS 的完全同源 |
| 3 | 下视 ToF 帧（`sensor_id=0`） | 4×4 @ ~55 Hz 或 8×8 @ 15 Hz |
| 4 | reserved | 旧版气压计占位，只读忽略 |
| 5 | 机载 VIO 位姿（`T_odom_body`） | 仅有效位姿，回放时跳过以重新计算 |

所有传感器的 `steady_clock` 时间戳由同一个 `ClockMapper` 映射到 Unix 秒，保证跨传感器相对时序一致。

## 5. 已知限制

- `/dev/i2c-2` 不能同时被 `flyrat_pilot --tof` 与 `flyrat_sensor_forwarder` 打开；切换前务必先停止另一进程。
- 相机与 ToF、IMU 之间无硬件触发同步，OpenVINS 通过在线时间偏移估计（`calib_cam_timeoffset=true`）补偿相机-IMU 固定延迟。
- VL53L5CX 近距有效下限约 3 cm，机体平放桌面时（8–9 mm）属于无效区，抬离桌面后即恢复有效。

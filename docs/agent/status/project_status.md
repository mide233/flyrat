# 项目状态

最后更新：2026-12-07

## 1. 阶段目标与当前硬件平台

`flyrat` 是面向 Betaflight 飞控的灵巧室内探索四旋翼自驾栈。当前阶段目标是在新版轻量化硬件上实现**机载单目惯性里程计、真实尺度融合、回环闭合与 2.5D 高程建图**，主机仅承担可视化与录包。

已完成硬件迭代与软件架构重构（分支 `refactor/g4-mono-slam`）：

| 组件 | 规格与实测状态 | 详见 |
|---|---|---|
| 飞控 | **BETAFPV CUBE G4**（`BETAFPVG473_V3`，STM32G474 168 MHz，ICM42605 IMU，DPS310）；已刷定制 Betaflight 2025.12.6（含 MSP override 新鲜度 + `MSP 243` 补丁）；`UART4` ↔ `/dev/ttyS3` @ **921600 baud**，IMU 稳定 **200.2 Hz**（0 校验错 / 0 超时） | [`hardware/betafpv_g4_firmware.md`](../hardware/betafpv_g4_firmware.md) |
| 下视相机 | **OV9281** 黑白全局快门 USB 相机（`0bda:3035`，`/dev/video10`）；原生 MJPEG 640×400@**210 fps** 采集、25/30 fps 交付；Rockchip MPP 硬件解码实测 **5.79 ms/帧**、0 误差 | [`hardware/sensor_forwarding.md`](../hardware/sensor_forwarding.md) |
| 下视 ToF | 单颗 **VL53L5CX**（`/dev/i2c-2` @ 800 kHz，LPn GPIO 108，地址 `0x60`）；启动仅 **1.81 s**，4×4 @ 54.5 Hz 零错误，亦支持 8×8 @ 15 Hz | [`hardware/sensor_forwarding.md`](../hardware/sensor_forwarding.md) |
| 伴飞计算机 | **TaiShanPi RK3566**（4×Cortex-A55，1.9 GiB RAM，Buildroot Linux 6.1.141）；所有里程计、回环与建图均在机载运行 | [`odometry/performance.md`](../odometry/performance.md) |

## 2. 已完成模块与验收结果

### 2.1 核心库 `libflyrat`（13/13 单元测试通过）

- **硬件与通信层**：移除旧双目 `StereoJpegSource`、4-ToF 假设、旧 `SchurVINS` 与 `VerticalCorrector`；新增单目 `MonoJpegSource`、单颗下视 ToF 3D 反投影 `project_tof_points()`，并扩展线协议 `kMonoJpeg` 与 `kMapTransform / kMapPoints / kElevationGrid / kLoopGraph`。
- **里程计后端（`flyrat::odometry`）**：集成去 ROS 精简版 **OpenVINS**（`Mode::kImuMono`），新增**1-DoF 卡方门控下视 ToF 高度 EKF 更新**（`StateHelper::EKFUpdate`），在锁定单目真实尺度的同时自动拒绝飞越桌椅台阶时的高度跳变；保留 `VerticalKalmanFilter` 输出高频垂直速度。详见 [`odometry/overview.md`](../odometry/overview.md)。
- **异步回环与 2.5D 建图（`flyrat::mapping::LoopMapper`）**：集成去 ROS **DBoW2 BRIEF**（支持 `brief_k10L6.bin` + `brief_pattern.yml`，缺词典时自动回退 ORB）+ 下视 ToF 平面尺度 3D-2D PnP RANSAC + **Ceres 4-DoF PGO** + 关键帧锚定 2.5D 高程网格。
  - `test_loop_mapper` 实测（DBoW2 BRIEF 词典）：将 0.43 m + 8° 闭环漂移收敛至 **5 mm**（PGO **0.35 ms**），精确重建 0.000 m 地面与 0.400 m 桌面高度。

### 2.2 机载程序与 ROS 2 桥接

- **`flyrat_pilot`**：串联单目 MPP/CPU 解码、200 Hz MSP IMU、单颗下视 ToF、OpenVINS+ToF、1-D 垂直卡尔曼滤波、异步 `LoopMapper`、速度保持控制与 TCP 5001 遥测流；ARM64 静态交叉编译产物（21 MB）仅依赖 `libc/libm/ld-linux`，已部署至 RK3566 `/userdata/flyrat`（自启默认关闭）。
- **RK3566 实机全链路指标**（640×400@25 fps，MPP 解码，下视 ToF 4×4@60 Hz，200 Hz IMU，含完整 DBoW2 词典）：
  - DBoW2 词典加载 **1.18 s**，ToF 初始化 **1.81 s**；
  - 稳态 **25.04 fps**（0 丢帧 / 0 跳帧 / 0 MPP 回退），`track_ms = 12.5 ms avg / 13.7 ms max`；
  - 进程 CPU **105% / 400%**（总 SoC ~26%），内存 **353 MB / 1.9 GiB**。
- **ROS 2 桥接（4 包全部编译通过）**：`flyrat_pilot_bridge` 已实机验证与 RK3566 TCP 5001 连通，发布 REP-105 TF（`map -> odom -> imu_link -> camera_optical_frame / tof_optical_frame`）及 `/flyrat/odometry/*`、`/flyrat/map/{path,cloud,elevation,loop_edges}`、`/flyrat/sensors/{imu,tof_0}`。

## 3. 已知限制与待办

1. **Kalibr 联合标定待完成**：当前无人机平放桌面，[`libflyrat/configs/camera/ov9281_640x400.yaml`](../../../libflyrat/configs/camera/ov9281_640x400.yaml) 为名义几何参数（`calibrated: false`），[`imu_intrinsics.yaml`](../../../flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml) 为中性配置。抬离桌面后需按 [`calibration/raw_recording.md`](../calibration/raw_recording.md) 完成一次单目+IMU 联合标定并回填。
2. **室内手持/实飞闭环验收**：待完成标定后，在有纹理地面上方 0.6–1.5 m 手持绕圈并在 Foxglove 中验收实时尺度精度、DBoW2 回环触发、2.5D 高程地图与障碍台阶重建效果。
3. **新平台飞控闭环试飞**：`VelocityController` 在旧机架已完成台架 dry-run 与未解锁 HIL，换装 BETAFPV G4 后需在实飞前复核悬停油门（`hover_throttle`）与控制方向。

# 项目状态

最后更新：2026-12-07

## 1. 当前硬件与架构（G4 单目 + 单下视 ToF 重构完成）

本项目已完成面向新版硬件的全面清理与架构重构（分支 `refactor/g4-mono-slam`）：

- **飞控**：由 RadioLinkF722 更换为 **BETAFPV CUBE G4**（`BETAFPVG473_V3`，STM32G474 168 MHz，ICM42605 IMU，DPS310 气压计）。
  - 基于 Betaflight `2025.12-maintenance`（2025.12.6 / API 1.47）构建并刷写定制固件，包含两个版本化补丁：
    - `firmware/patches/0001-rx-msp-override-freshness.patch`（MSP override 新鲜度检查）
    - `firmware/patches/0002-msp-raw-rc-original-243.patch`（MSP 243 覆写前原始 RC 回读）
  - 可复现构建脚本：`firmware/build_betafpv_g473.sh`；配置备份：`firmware/configs/betafpv_g473_{stock_backup,flyrat}.txt`。
  - 实机串口链路：`UART4` ↔ RK3566 `/dev/ttyS3` @ **921600 baud**（`serial_update_rate_hz = 500`），实测 `MSP_RAW_IMU` 稳定 **200.2 Hz**（0 校验错 / 0 超时），`BOXMSPOVERRIDE` (50) 与 `MSP 243` 均已验证。
- **传感器**：精简为 **1 颗下视 OV9281 全局快门黑白 USB 相机**（`0bda:3035`，`/dev/video10`，MJPEG 640×400@210 fps / 1280×800@120 fps）+ **1 颗下视 VL53L5CX ToF**（`/dev/i2c-2` @ 800 kHz，LPn GPIO 108，地址 `0x60`，实测 4×4 @ 54.5 Hz 零错误，亦支持 8×8 @ 15 Hz）。
- **机载算力**：TaiShanPi **RK3566**（4×Cortex-A55，1.9 GiB RAM，Buildroot Linux 6.1.141），所有里程计、回环与建图均在机载运行，主机仅通过 ROS 2 桥接做可视化与录包。

## 2. 已完成模块

### 2.1 核心库（`libflyrat`，13/13 单元测试通过）

- **硬件与协议层**：
  - 删除旧双目 `StereoJpegSource`、4-ToF 假设、旧 `SchurVINS` 与 `VerticalCorrector`。
  - 新增 `hardware::MonoJpegSource`（默认 640×400 单目 MJPEG，自动以最高传感器帧率采集并按目标 FPS 交付）。
  - `hardware::TofArray` 默认 `sensor_count = 1`，新增 `project_tof_points()` 将 4×4 或 8×8 ToF 距离阵反投影为 3D 点云。
  - 线协议 `sensors/protocol.hpp` 更新为 `kMonoJpeg = 4`，并新增 `kMapTransform = 7`、`kMapPoints = 8`、`kElevationGrid = 9`、`kLoopGraph = 10`。
- **里程计后端（`flyrat::odometry`）**：
  - 集成 ROS 无关精简版 **OpenVINS**（`ov_core`, `ov_init`, `ov_msckf`），模式为 `Mode::kImuMono`。
  - 在 `openvins_backend.cpp` 中加入**紧耦合 1-DoF 卡方门控下视 ToF 高度 EKF 更新**（`StateHelper::EKFUpdate`），有效锁定单目尺度并自动剔除飞越桌椅台阶时的高度跳变。
  - `test_odometry_api` 与 `test_openvins_integration` 全部通过。
- **异步回环与 2.5D 建图（`flyrat::mapping::LoopMapper`）**：
  - 内置 ROS 无关 VINS-Fusion DBoW2 BRIEF 词典加载器（支持 `brief_k10L6.bin` + `brief_pattern.yml`，缺失词典时自动回退紧凑 ORB 匹配）。
  - 结合下视 ToF 平面深度 + IMU 重力先验执行带尺度 3D-2D PnP RANSAC 几何校验，避免平面退化与室内地板重复纹理误匹配。
  - 基于 Ceres 4-DoF PGO（`x, y, z, yaw`，Huber 鲁棒核）闭环优化，并在闭环后 1 ms 内重建关键帧锚定的 **2.5D 高程网格** 与稀疏 3D 点云。
  - `test_loop_mapper` 在 ORB 回退模式与 DBoW2 BRIEF 实词典模式下均将 0.43 m + 8° 漂移闭合至 **5–6 mm**（PGO 0.35 ms，词典加载 197 ms），并精确重建 0.00 m 地面与 0.40 m 桌面高度。

### 2.2 机载程序与 ROS 2 桥接

- `flyrat_pilot`：完整串联单目 MPP/CPU 解码、200 Hz MSP IMU、单颗下视 ToF、OpenVINS+ToF、1-D `VerticalKalmanFilter`、异步 `LoopMapper` 与 TCP 5001 遥测流；支持 `--trajectory` 与 `--map-trajectory` 分别导出 `odom` 与 `map` 轨迹。
- `flyrat_sensor_forwarder` / `flyrat_raw_recorder` / `decode_bench` / `raw_export.py`：全部适配单目 OV9281 + 单下视 ToF。
- ROS 2 工作空间（`flyrat_sensors_interfaces`、`flyrat_sensors`、`flyrat_odometry`、`flyrat_pilot_bridge`）：全部适配并编译通过。`flyrat_pilot_bridge` 发布标准 `map -> odom -> imu_link` TF 与 `/flyrat/map/{path,cloud,elevation,loop_edges}` 供 Foxglove 直接展示。
- 脚本（`.script/build_pilot_arm.sh`、`.script/bringup.sh`、`.script/deploy_pilot_autostart.sh`）已全部更新为新硬件与静态链接配置。

## 3. 待办事项（需要物理搬动机体）

- **Kalibr 联合标定**：当前无人机平放在桌面（下视相机贴近桌面），`libflyrat/configs/camera/ov9281_640x400.yaml` 标记为 `calibrated: false`。需抬起机体录制原始数据并完成 Kalibr 标定后回填精确内参、外参与 IMU 噪声/时间偏移。
- **手持/实飞闭环验证**：在有纹理的室内地面上空手持或实飞绕圈，在 Foxglove 中验证真实场景下的 OpenVINS 尺度精度、DBoW2 回环触发与 2.5D 高程地图效果。

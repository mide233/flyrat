# 下视 ToF + VIO 垂直状态与速度估计

最后更新：2026-12-07

本文说明新版单目平台中**三维速度观测**与**垂直高度/爬升率估计**的双层融合架构。

> **历史变更**：旧版 `VerticalCorrector` 互补滤波器在 2026-11-21 飞行发散复盘（见 [`../reports/vio_divergence_20261121.md`](../reports/vio_divergence_20261121.md)）中暴露了重锚静默跟随缺陷，现已彻底删除，由**两层独立机制**取代：
> 1. **OpenVINS 内部紧耦合 1-DoF 卡方门控 ToF 高度 EKF 更新**（锁定单目真实尺度与长期高度）；
> 2. **外部 1-D 垂直卡尔曼滤波 `VerticalKalmanFilter`**（直接由下视 ToF 测距估计高频、无漂移的 `z / vz`，供飞控油门速度环使用）。

## 1. 数据流

```text
下视 VL53L5CX (55 Hz)
  │  extract_downward_height()（倾斜投影 + 杆臂补偿 + 有效区中位数）
  ├──► TofDepthHint ──► OpenVINS StateHelper::EKFUpdate()（chi2 <= 6.635 门控）
  │                         └─► T_odom_body、world_velocity (vx, vy, vz)
  │
  └──► VerticalKalmanFilter（1-D 常加速度模型，仅消耗 ToF 测距）
                            └─► fused_z、fused_vz、vertical_valid
                                  │
                                  ▼
             水平 (vx, vy) 来自 OpenVINS + 垂直 (z, vz) 来自 VerticalKalmanFilter
                                  │
                                  ▼
             50 Hz 速度保持控制器 / TCP 5001 PosePayload / ROS 2 速度话题
```

明确不使用气压计（不轮询 `MSP_ALTITUDE` / `MSP_RAW_BARO`），避免室内空调气流和近地地面效应引起高度漂移。

## 2. 下视 ToF 高度提取（`libflyrat/include/flyrat/estimation/tof_height.hpp`）

`extract_downward_height()` 将原始 4×4 或 8×8 区域距离换算为机体原点到地面的垂直高度：
1. 过滤无效状态区（仅保留 `target_status` 为 `5` 或 `9`）及超量程区（默认 `0.03–3.5 m`）；
2. 至少需要 `min_valid_zones`（默认 `4`）个有效区，取中位数抑制单区野值或边缘台阶；
3. 结合当前姿态四元数（倾斜角超过 `max_tilt_deg = 30°` 时标记无效）将斜距投影到竖直方向，并加上传感器安装杆臂 `lever_arm_z`（来自 `ov9281_640x400.yaml` 的 `tof.T_body_tof` z 分量或 `--tof-lever-z`）。

## 3. 两层垂直融合的职责划分

### 3.1 OpenVINS 紧耦合 ToF EKF 更新（`openvins_backend.cpp`）

- 目的：消除单目 VIO 固有的**尺度漂移**与长期高度漂移，使 `odom` 位姿与后续 `LoopMapper` 的 3D 路标保持真实公制尺度。
- 首次有效 ToF 建立地面参考偏移 `tof_ground_ref_z`，随后每次更新对 `state->_imu->p().z` 构造线性量测 `H = [0, 0, 1]` 并做 **1-DoF 卡方检验**（默认 `tof_chi2_threshold = 6.635`，99% 置信度）：
  - 平坦地面上稳定通过并更新状态及其与速度/零偏的互协方差；
  - 飞越桌子、箱子等台阶障碍时残差骤增，卡方门控自动拒绝，防止污染 VIO 状态（障碍高度仍通过 `project_tof_points()` 忠实写入 2.5D 高程地图）。
- 可通过 `--no-tof-ekf` 关闭或 `--tof-ekf-sigma M`（默认 `0.04 m`）调整噪声权重。

### 3.2 外部 1-D `VerticalKalmanFilter`（`libflyrat/include/flyrat/estimation/vertical_kalman.hpp`）

- 目的：为 50 Hz 飞控油门闭环提供平滑、抗 VIO 发散的实时高度 `z` 与爬升率 `vz`。
- 状态向量 `[z, vz]^T`，过程噪声由 `--vertical-accel-noise`（默认 `1.5`）控制，量测噪声由 `--vertical-tof-sigma`（默认 `0.02 m`）控制；
- 仅在收到新时间戳的 ToF 帧时执行量测更新，不消费 VIO 垂直速度，因此即便 IMU 受电机振动影响出现加速度幅值偏差，垂速估计仍紧跟真实 ToF 高度变化；
- ToF 失效（例如贴地 < 3 cm 或飞越深坑/强反光面）时 `vertical_valid = false` / `degraded = true`，飞控速度环按安全策略降级处理。

## 4. 输出话题与离线观测

- 主机桥接 `flyrat_pilot_bridge` 发布：
  - `/flyrat/velocity`：`odom` 系三维速度（重力对齐，yaw 任意，不可直接当作 ENU）；
  - `/flyrat/velocity_body`：`imu_link`（FLU）三维速度；
  - `/flyrat/odometry/odometry`：`twist.linear` 为 `imu_link` 机体系速度。
- 机载加 `--velocity-log PATH` 可写出逐帧 CSV（`time, vio_z, vio_vz, tof_h, fused_z, fused_vz, error, tof_age, vertical_valid, degraded, vx_world, vy_world`）供离线绘图分析。

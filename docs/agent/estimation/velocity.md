# 下视 ToF + VIO 垂直状态与速度估计

最后更新：2026-12-26

本文说明单目平台中**三维速度观测**与**垂直高度/爬升率估计**的融合架构。

> **架构演进**：
> 1. 旧版 `VerticalCorrector` 互补滤波器在 2026-11-21 飞行发散复盘（见 [`../reports/vio_divergence_20261121.md`](../reports/vio_divergence_20261121.md)）后已移除；
> 2. 2026-12-09 重构确立 **6-DoF OpenVINS 主导里程计/建图尺度 + 门控 ToF EKF 更新**；
> 3. 2026-12-25/26 Cubie A7Z 一飞（`r0004`）发现原始 `vio_vz` 负偏与 EKF 锯齿抖动导致高度振荡，因此落地 **混合垂直架构**：里程计/建图与水平控制仍使用 OpenVINS（`tof_sigma_m = 0.05 m, chi2 <= 6.635` + `tof_saw_step_jump` 防平地误重锚），而 **垂直控制环在 `VerticalKalmanFilter` 健康时消费滤波 `vertical_kalman_z / vz`**，异常时无扰切回 OpenVINS `z / vz`。二飞（`r0005`）验证悬停 `z_odom` 标准差收窄至 `±0.9–±1.5 cm`。

## 1. 数据流

```text
下视 VL53L5CX (55 Hz, sensor 0 / 0x60)
  │  extract_downward_height()（逐区 3D 射线倾角投影 + 平面度 IQR 门控 + 杆臂补偿）
  ├──► TofDepthHint (<= 10 Hz, |gyro| <= 1.5 rad/s)
  │        └─► OpenVINS StateHelper::EKFUpdate()（sigma=0.05 m, chi2<=6.635, tof_saw_step_jump 守卫）
  │                └─► T_odom_body (里程计/建图主输出) + 200 Hz IMU 预测（水平控制环）
  │
  └──► VerticalKalmanFilter (1-D [z, vz]^T)
           └─► 健康时（vertical_valid && !degraded && max_gyro <= 1.5）→ 垂直控制环（无扰 hold_z 交接）
               异常或大机动时自动无扰切回 OpenVINS z / vz
```

明确不使用气压计（不轮询 `MSP_ALTITUDE` / `MSP_RAW_BARO`），避免室内空调气流和近地地面效应引起高度漂移。

## 2. 下视 ToF 高度提取（`libflyrat/include/flyrat/estimation/tof_height.hpp`）

`extract_downward_height()` 将原始 4×4 或 8×8 区域距离换算为机体原点到地面的垂直高度：
1. 过滤无效状态区（仅保留 `target_status` 为 `5` 或 `9`）及超量程区（默认 `0.03–3.5 m`）；
2. 倾斜保护：机体相对水平倾角超过 `max_tilt_deg = 25°` 时直接判无效（大机动与翻滚时自动切回纯 6-DoF IMU + 视觉）；
3. 逐区 3D 射线投影：结合 `R_body_tof`、`fov_deg = 45°` 与当前姿态四元数，将每个有效区反投影至世界系竖直高度，要求至少 `min_valid_zones = 6` 个有效区并取中位数；
4. 平面度门控：检查有效区世界系高度的四分位距（`p75 - p25`），若超过 `max_spread_m = 0.12 m`（如半个视场扫到桌边、箱子或手掌）则标记非平面并拒绝进入高度 EKF；
5. 补偿安装杆臂 `lever_arm_z`（来自 `ov9281_640x400.yaml` 的 `tof.T_body_tof` z 分量或 `--tof-lever-z`）。

## 3. OpenVINS 紧耦合 ToF EKF 更新（`openvins_backend.cpp`）

- 目的：消除单目 VIO 固有的**尺度漂移**与长期高度漂移，使 `odom` 位姿与后续 `LoopMapper` 的 3D 路标保持真实公制尺度，同时绝不干扰正常 6-DoF 动力学。
- 门控条件：
  - 更新频率限流至 `~10 Hz`，且仅当机身角速度 `|gyro| <= 1.5 rad/s` 时喂入；
  - 首次有效平坦地面建立参考偏移 `tof_ground_ref_z`；
  - 步进一致性门控：相邻两次 ToF 变化量与 VIO 高度变化量之差 `|Δh_tof - Δz_vio| <= 0.08 m`；
  - 1-DoF 卡方门控：**`chi2 <= 6.635`（99% 置信度）**，观测标准差默认 **`tof_sigma_m = 0.05 m`**（`--tof-ekf-sigma` 可调，可用 `--no-tof-ekf` 关闭）；
  - **`tof_saw_step_jump` 防平地误重锚守卫**：旧逻辑在平地连续 15 帧残差大时也会静默重锚 `tof_ground_ref_z`（导致 `r0004` 起飞尺度压缩后悬停偏高 `+0.489 m`）。现仅在真实检测到 `step_diff > tof_max_step_diff_m` 台阶跳变后才允许 15 帧静默重锚；平地慢漂改为膨胀标准差（Huber 式）稳步拉回。`r0005` 实飞验证首段起飞 `d_vio/d_tof = 1.007`（一飞 `0.607`），131 s 拟合 `vio_z = 1.0044·tof_h - 0.112 m`。
- 障碍物高度仍通过 `project_tof_points()`（`|gyro| <= 2.5 rad/s`）忠实写入 2.5D 高程地图。

## 3.1 控制侧 200 Hz IMU 前向预测

VIO 输出（25 Hz，延迟约 40–70 ms）在送入速度控制器前，由 [`imu_predictor`](../../../libflyrat/src/estimation/imu_predictor.cpp) 以 VIO 状态与在线 IMU 零偏为锚点，用其后的 200 Hz IMU 外推到当前时刻，并导出平均世界加速度作为水平 D 项。`odometry::Result` 为此新增 `bias_accel / bias_gyro / bias_valid`。算法、参数与评估见 [`control/velocity_hold.md`](../control/velocity_hold.md) §3.4。该预测只用于控制，不改变发布给建图/Foxglove 的里程计输出。

## 4. `VerticalKalmanFilter` 角色与已知边界

`flyrat::estimation::VerticalKalmanFilter`（1-D 常加速度模型，状态 `[z, vz]^T`）在 `pipeline_loop.cpp` 中实时运行：
- **健康时馈入垂直控制环**：条件为 `vertical_valid && !degraded && max_gyro <= 1.5 rad/s`，切源时控制器对齐 `hold_z` 实现无扰交接；`r0005` 实飞中 `corr(fused_vz, d(tof)/dt) = 0.872`（同期原始 `vio_vz` 仅 `0.323`），油门标准差降至 `0.008–0.012`。
- **里程计与建图不变**：发布给 TCP 5001 / ROS 2 / `LoopMapper` 的 `z / vz` 仍为 OpenVINS 6-DoF 输出，并同步记录至 `--velocity-log PATH`（含 `vio_z, vio_vz, tof_h, fused_z, fused_vz`）。
- **已知待修边界**：飞越障碍物并停留超过 `reanchor_after_s = 1.0 s` 触发重锚时，会产生短暂 `fvz` 尖峰（`r0005` `t=165.8–167.2 s` 观测到 `-0.98 / +1.92 m/s`，同期 `vio_vz = -0.04 m/s`）。

## 5. 输出话题与离线观测

- 主机桥接 `flyrat_pilot_bridge` 发布：
  - `/flyrat/velocity`：`odom` 系三维速度（重力对齐，yaw 任意，不可直接当作 ENU）；
  - `/flyrat/velocity_body`：`imu_link`（FLU）三维速度；
  - `/flyrat/odometry/odometry`：`twist.linear` 为 `imu_link` 机体系速度。
- 机载加 `--velocity-log PATH` 可写出逐帧 CSV 供离线绘图分析。

# 里程计、建图与回环模块

当前硬件迭代为 **BETAFPV CUBE G4（STM32G474 / ICM42605）+ 下视 OV9281 单目全局快门相机 + 下视单颗 VL53L5CX ToF + RK3566**。
为在 4×Cortex-A55 算力约束下稳定实现单目惯性里程计、真实尺度约束、回环闭合与 2.5D 高程建图，旧的 `SchurVINS` 双目方案已全面替换为 **OpenVINS + 紧耦合下视 ToF EKF 更新 + 异步 DBoW2 BRIEF 回环与 4-DoF Ceres PGO + 2.5D 高程网格**。

> **许可证**：内置的 OpenVINS（`libflyrat/third_party/openvins/`）为 **GPL-3.0**，VINS-Fusion DBoW2 BRIEF 子集（`libflyrat/third_party/dbow2_brief/`）为 **GPL-3.0**；`libflyrat` 自身代码为 MIT。

## 1. 模块组成

| 位置 | 作用 |
|---|---|
| `libflyrat/include/flyrat/odometry/odometry.hpp` | ROS 无关的单目惯性 + ToF 里程计接口 |
| `libflyrat/src/odometry/openvins_backend.{hpp,cpp}` | OpenVINS 适配 + 卡方门控下视 ToF 高度 EKF 更新 |
| `libflyrat/third_party/openvins/` | 去 ROS 精简版 OpenVINS (`ov_core`, `ov_init`, `ov_msckf`) |
| `libflyrat/include/flyrat/mapping/loop_mapper.hpp` | 异步回环检测、4-DoF Ceres PGO 与 2.5D 高程建图接口 |
| `libflyrat/src/mapping/loop_mapper.cpp` | DBoW2 BRIEF（含 ORB 自动回退）+ 下视 ToF 平面 PnP RANSAC + 4-DoF PGO + 高程网格 |
| `libflyrat/third_party/dbow2_brief/` | 去 ROS 精简版 DBoW2 / DVision BRIEF 词典与描述子 |
| `libflyrat/configs/camera/ov9281_640x400.yaml` | 下视单目相机内参、IMU 外参/噪声、ToF 外参/视场角 |
| `libflyrat/configs/vocab/brief_pattern.yml` | VINS-Fusion 256-bit BRIEF 采样模板 |
| `libflyrat/tests/test_openvins_integration.cpp` | OpenVINS 单目+IMU+ToF 端到端集成测试 |
| `libflyrat/tests/test_loop_mapper.cpp` | ORB 与 DBoW2 BRIEF 回环闭合 + 4-DoF PGO + 2.5D 高程表单元测试 |
| `flyrat_pilot/` | RK3566 机载 SLAM、建图、控制与 TCP 遥测服务 |
| `flyrat_play/ros2_ws/src/flyrat_pilot_bridge/` | 主机侧 ROS 2 / Foxglove 桥接（TF + Odometry + Map Path/Cloud/Elevation/Loop Edges） |

## 2. 坐标与双帧设计（REP-105）

- **`odom` 帧（平滑、无跳变）**：由 OpenVINS 输出重力对齐的 `T_odom_body`（机体 FLU：x 前、y 左、z 上），并由下视 ToF 通过 1-DoF 卡方门控 EKF（`StateHelper::EKFUpdate`）紧耦合消除单目尺度漂移与高度漂移，同时由 1-D `VerticalKalmanFilter` 输出高频垂直高度与爬升率供飞控速度环使用。
- **`map` 帧（全局一致、回环修正）**：异步 `LoopMapper` 在后台线程接收 1–3 Hz 关键帧，检测到回环后使用下视 ToF 平面深度 + IMU 重力先验运行带尺度的 3D-2D PnP RANSAC 几何校验，再通过 Ceres 4-DoF Pose Graph Optimization（`x, y, z, yaw`，Huber 鲁棒核）更新 `T_map_odom` 并重建所有关键帧锚定的 2.5D 高程网格（耗时 < 1 ms）。
- 飞控闭环始终消费 `odom` 帧，绝不因回环跳变产生阶跃扰动；规划与 Foxglove 可视化消费 `map` 帧。

## 3. 标定状态与 Kalibr 流程

`libflyrat/configs/camera/ov9281_640x400.yaml` 当前标记为 `calibrated: false`（名义内参 `fx=fy=320, cx=320, cy=200` 与名义下视外参），`flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml` 已重置为 BETAFPV CUBE G4（ICM42605，2048 LSB/g、16.4 LSB/dps）的中性配置。

实飞前请将无人机抬离桌面完成一次标定：
1. 在桌面录制 2–3 小时静止 IMU 数据（可选 Allan 方差），或先使用默认 ICM42605 噪声参数。
2. 运行 `./.script/bringup.sh raw` 面向 AprilGrid 标定板做 6 自由度充分激励录制 60–90 s 原始数据（`raw_sensors.bin`），用 `flyrat_pilot/tools/raw_export.py` 导出 `cam0/` 与 `imu.csv`。
3. 使用 Kalibr（`kalibr_calibrate_cameras` + `kalibr_calibrate_imu_camera`）求得精确 `fx, fy, cx, cy, k1, k2, p1, p2`、`imu.T_body_camera` 及时间偏移，回填至 `ov9281_640x400.yaml` 并改为 `calibrated: true`。
4. 启动 `flyrat_pilot --check-config` 验证参数加载无警告。

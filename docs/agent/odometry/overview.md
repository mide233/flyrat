# 里程计、回环闭合与 2.5D 建图模块

最后更新：2026-12-07

面向新版硬件（**BETAFPV CUBE G4 + 下视 OV9281 单目 + 下视单颗 VL53L5CX ToF + RK3566**），本项目以 **OpenVINS（单目惯性 + 紧耦合下视 ToF 高度 EKF 更新）+ 异步 `LoopMapper`（DBoW2 BRIEF 回环 + 4-DoF Ceres PGO + 2.5D 高程建图）** 全面替代旧的双目 `SchurVINS` 方案，在 4×Cortex-A55 算力约束下兼顾低延迟控制与全局一致建图。

> **许可证说明**：内置的 OpenVINS（`libflyrat/third_party/openvins/`）与 VINS-Fusion DBoW2 BRIEF 子集（`libflyrat/third_party/dbow2_brief/`）为 **GPL-3.0**；`libflyrat` 自身源码为 MIT。

## 1. 模块组成

| 位置 | 作用 |
|---|---|
| `libflyrat/include/flyrat/odometry/odometry.hpp` | ROS 无关的单目惯性 + ToF 里程计接口（`Mode::kImuMono`、`TofDepthHint`、`Result`） |
| `libflyrat/src/odometry/openvins_backend.{hpp,cpp}` | OpenVINS 适配、IMU 去重与初始化保护、1-DoF 卡方门控下视 ToF EKF 更新 |
| `libflyrat/third_party/openvins/` | 去 ROS 精简版 OpenVINS（`ov_core` / `ov_init` / `ov_msckf`） |
| `libflyrat/include/flyrat/mapping/loop_mapper.hpp` | 异步回环闭合、4-DoF Ceres PGO 与 2.5D 高程网格接口 |
| `libflyrat/src/mapping/loop_mapper.cpp` | DBoW2 BRIEF（自动 ORB 回退）+ 下视 ToF 平面尺度 3D-2D PnP RANSAC + 4-DoF PGO + 高程网格 |
| `libflyrat/third_party/dbow2_brief/` | 去 ROS 精简版 DBoW2 / DVision BRIEF 词典与描述子 |
| `libflyrat/configs/camera/ov9281_640x400.yaml` | 下视单目内参、IMU 外参/噪声、ToF 外参/视场角（当前为名义占位，`calibrated: false`） |
| `libflyrat/configs/vocab/brief_pattern.yml` | 256-bit BRIEF 采样模板（二进制词典 `brief_k10L6.bin` 位于板端 `/userdata/flyrat/vocab/`） |
| `libflyrat/tests/test_openvins_integration.cpp` | OpenVINS 单目+IMU+ToF 端到端集成测试 |
| `libflyrat/tests/test_loop_mapper.cpp` | ORB 与 DBoW2 BRIEF 闭环、4-DoF PGO 与 2.5D 高程表单元测试 |
| `flyrat_pilot/` | RK3566 机载 SLAM、建图、控制与 TCP 5001 遥测服务 |
| `flyrat_play/ros2_ws/src/flyrat_pilot_bridge/` | 主机侧 ROS 2 / Foxglove 桥接节点 |
| `flyrat_play/ros2_ws/src/flyrat_odometry/` | 主机侧离线/转发调试用 OpenVINS 节点 |

## 2. REP-105 双帧架构

系统严格分离实时局部里程计与全局闭环地图，避免回环跳变冲击飞控：

```text
200 Hz IMU ──┐
25 Hz 单目 ──┼─► OpenVINS + 紧耦合 ToF EKF ─► T_odom_body (平滑、25 Hz) ──► 50 Hz 飞控速度环
55 Hz ToF ───┘         │ (1-3 Hz 关键帧 + ToF 3D 点 + 视觉路标)
                       ▼
              异步 LoopMapper（后台线程）
              ├─ DBoW2 BRIEF 位置识别（缺词典自动回退 ORB）
              ├─ 下视 ToF 平面深度 + IMU 重力先验 -> 3D-2D PnP RANSAC 校验
              ├─ Ceres 4-DoF PGO (x, y, z, yaw, Huber 核) -> 更新 T_map_odom
              └─ 关键帧锚定 2.5D 高程网格（闭环后 < 1 ms 全局重建）
```

- **`odom` 帧**：由 OpenVINS 直接输出重力对齐的 `T_odom_body`（机体 FLU），并由下视 ToF 做卡方门控（`chi2 <= 6.635`，99% 置信度）1-DoF EKF 更新，消除单目尺度漂移同时拒绝桌椅/障碍物台阶跳变。
- **`map` 帧**：`T_map_body = T_map_odom * T_odom_body`，全局一致，供规划与 Foxglove 可视化消费。

坐标约定与外参校验详见 [`coordinates.md`](coordinates.md)。

## 3. C++ 核心接口

### 3.1 里程计 `flyrat::odometry::Odometry`

```cpp
flyrat::odometry::Options opts;
opts.mode = flyrat::odometry::Mode::kImuMono;
opts.camera_config_path = "libflyrat/configs/camera/ov9281_640x400.yaml";
flyrat::odometry::Odometry odom(opts);

flyrat::odometry::TofDepthHint tof_hint { height_m, 0.04, tof_stamp_s, true };
auto res = odom.track(image_view, frame_stamp_s, imu_samples, &tof_hint);
// res.pose        : T_odom_body（已是 FLU 机体位姿，无需外部再乘 T_camera_body）
// res.velocity    : world / body 三维速度
// res.map_points  : 活跃 SLAM + 三角化 MSCKF 路标（odom 系）
// res.is_keyframe : 是否建议送入 LoopMapper
// res.tof_update_accepted : 本帧 ToF EKF 更新是否通过卡方门控
```

关键实现细节（`openvins_backend.cpp`）：
- OpenVINS 初始化前暂存晚于图像时间戳的 lookahead IMU，防止 `StaticInitializer` 时钟超前图像帧；
- 显式将 IMU 内参（`vec_dw/da/tg`、`q_ACCtoIMU/q_GYROtoIMU`）初始化为单位阵；
- `T_ItoC` 按 `R_body_cam^T` 与 `-R_body_cam^T * p_cam_in_body` 换算为 OpenVINS 约定的 JPL 四元数；
- 支持关闭 `FLYRAT_WITH_OPENVINS=OFF` 编译桩版本用于纯传感器链路测试。

### 3.2 异步回环与建图 `flyrat::mapping::LoopMapper`

- 非阻塞 `addKeyframe(KeyframeInput)` 推入后台队列（积压时丢弃最旧待处理关键帧，绝不阻塞 25 Hz 前端）；
- `mapToOdom()` 返回当前最新 `T_map_odom`，`snapshot()` 线程安全导出 `MapTransform`、`LoopGraph`、`ElevationGrid` 与降采样 `MapPoints`；
- `saveTrajectory(path)` 导出回环优化后的 TUM 轨迹（`map` 系）。

## 4. ROS 2 与 Foxglove 话题（`flyrat_pilot_bridge`）

| 话题 | 类型 | 坐标系 | 说明 |
|---|---|---|---|
| `/flyrat/odometry/odometry` | `nav_msgs/Odometry` | `odom` → `imu_link` | 25 Hz 实时位姿与机体系速度 |
| `/flyrat/odometry/path` | `nav_msgs/Path` | `odom` | 局部里程计轨迹 |
| `/flyrat/odometry/status` | `diagnostic_msgs/DiagnosticStatus` | — | 状态、帧率、关键帧/回环/高程格统计 |
| `/flyrat/velocity` / `/flyrat/velocity_body` | `geometry_msgs/Vector3Stamped` | `odom` / `imu_link` | 世界系与机体系速度 |
| `/flyrat/map/path` | `nav_msgs/Path` | `map` | 回环优化后的全局关键帧轨迹 |
| `/flyrat/map/cloud` | `sensor_msgs/PointCloud2` | `map` | 回环一致稀疏 3D 点云（`intensity=1` ToF，`0` 视觉） |
| `/flyrat/map/elevation` | `sensor_msgs/PointCloud2` | `map` | 2.5D 高程网格（`z=z_mean`，`intensity=z_max`，Foxglove 可按高度着色） |
| `/flyrat/map/loop_edges` | `visualization_msgs/Marker` | `map` | 绿色 `LINE_LIST`，直观展示已验证的回环约束边 |
| `/flyrat/sensors/imu`、`/flyrat/sensors/tof_0` | `Imu`、`TofFrame` | `imu_link`、`tof_0` | 机载原始遥测镜像 |

## 5. 标定与实测状态

- **当前标定状态**：`ov9281_640x400.yaml` 标记为 `calibrated: false`（名义焦距 `fx=fy=320`，名义下视外参），实飞前须按 [`../calibration/raw_recording.md`](../calibration/raw_recording.md) 完成 Kalibr 联合标定。
- **性能与算力基线**：详见 [`performance.md`](performance.md)（RK3566 实测 25.04 fps、`track_ms` 12.5 ms、CPU 105%/400%、RSS 353 MB）。

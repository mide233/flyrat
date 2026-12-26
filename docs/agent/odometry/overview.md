# 里程计、回环闭合与 2.5D 建图模块

最后更新：2026-12-26

面向当前硬件（**Radxa Cubie A7Z + GEPRC TAKER G4 35A AIO + 下视 OV9281 单目 + 双 VL53L5CX ToF**；历史 RK3566 + BETAFPV CUBE G4 同样兼容），本项目以 **OpenVINS（单目惯性 + 紧耦合下视 ToF 高度 EKF 更新）+ 异步 `LoopMapper`（DBoW2 BRIEF 回环 + 4-DoF Ceres PGO + 2.5D 高程建图）** 在嵌入式算力约束下兼顾低延迟控制与全局一致建图。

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
| `libflyrat/configs/camera/ov9281_640x400.yaml` | 下视单目内参、IMU 外参/噪声、ToF 外参/视场角（已完成 2026-12-25 TAKER G4 + OV9281 Kalibr + 3h Allan 标定，`calibrated: true`） |
| `libflyrat/configs/vocab/brief_pattern.yml` | 256-bit BRIEF 采样模板（二进制词典 `brief_k10L6.bin` 位于 Cubie A7Z `/home/radxa/flyrat/vocab/`，旧 RK3566 为 `/userdata/flyrat/vocab/`） |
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

- **`odom` 帧**：由 OpenVINS 直接输出重力对齐的 `T_odom_body`（机体 FLU），并由下视 ToF 做严格门控（`sigma = 0.05 m`、`chi2 <= 6.635`、步进差 `<= 0.08 m`、`tof_saw_step_jump` 防平地误重锚守卫、`|gyro| <= 1.5 rad/s`、倾角 `<= 25°`、平面 IQR `<= 0.12 m`）的 10 Hz 1-DoF EKF 更新，锁定单目真实尺度的同时自动拒绝桌椅、手掌与 360° 翻滚干扰。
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

关键实现细节（`openvins_backend.cpp`、`TrackKLT.cpp`、`UpdaterZeroVelocity.cpp`）：
- **纯 IMU 静态初始化**：放宽视觉视差要求（`init_max_disparity = -1`、`init_window_time = 0.75 s`），平放桌面无特征时 `0.76 s` 即可完成初始化；初始化前暂存晚于图像时间戳的 lookahead IMU，防止 `StaticInitializer` 时钟超前图像帧；
- **前后向 KLT 预滤波**：保持 `pyr_levels = 5`（240 px 捕获半径）同时在 `findFundamentalMat(..., FM_RANSAC, 0.99)` 前剔除前后向误差 `> 1.5 px` 的误跟踪点，彻底消除低空高速运动时的 RANSAC 卡顿；
- **悬停 / 翻转 / 冲击抗发散**：
  - `apply_visual_velocity_aiding()`：基于去旋转光流符号中值（`vec_med < 0.42 && derot_med < 0.55`）执行悬停 ZUPT（抗 180° 翻转看天花板条纹孔径噪声）、倾角 `< 25°` 时利用下视光流 + ToF 高度提供公制水平速度观测，以及低特征稳态 IMU 盲悬停阻尼；
  - `UpdaterZeroVelocity.cpp` 阻止高卡方（`chi2 > 3×` 阈值）时的空中折返误触发 ZUPT；
  - 冲击检测（`|a| > 28 m/s²` 或 `|Δa| > 20 m/s²`）仅膨胀 `P_vv`（`+(0.6 m/s)² I_3`，不引入 `P_pv` 位置拉扯），并配合 `0.12 s` 快速落地静止 ZUPT 防止跌落撞击后地下钻；
- **外参与配置**：显式将 IMU 内参初始化为单位阵；`T_ItoC` 按 `R_body_cam^T` 与 `-R_body_cam^T * p_cam_in_body` 换算为 OpenVINS 约定的 JPL 四元数；支持 `FLYRAT_WITH_OPENVINS=OFF` 编译桩版本。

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

- **当前标定状态（2026-12-25）**：[`ov9281_640x400.yaml`](../../../libflyrat/configs/camera/ov9281_640x400.yaml) 已完成 TAKER G4（ICM-42688-P）+ 下视 OV9281 的 Kalibr（`pinhole-radtan` + `imu-cam`，重投影均值 `0.706 px`，`time_offset = +0.000335 s`）与 3h Allan 方差标定并置 `calibrated: true`，详见 [`../calibration/raw_recording.md`](../calibration/raw_recording.md)。
- **Cubie A7Z 实飞验证（`r0005`，2026-12-26）**：138.3 s 飞行全程 `vio_valid=100%`，起飞首段尺度比 `d_vio/d_tof = 1.007`，131 s 线性拟合 **`vio_z = 1.0044·tof_h - 0.112 m`**，触发 **`16` 次真实 DBoW2 回环**、`253` 关键帧、`962` 高程格、`77.1 m` 3D 轨迹；机载 CPU `102.2% / 800%`、RSS `364 MB`。详见 [`performance.md`](performance.md)。
- **历史三段真实难例离线回归（RK3566 阶段）**：低空快移 75 s（终点 `(+6, 0, -2) cm`）、90° 贴墙悬停 110 s（终点 `(+1, -4, -2) cm`）、180° 倒扣翻转 10 s（终点 `(+4, +9, +3) cm`），全部实现 `0` 次 `> 8 cm` 跳变。

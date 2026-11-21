# 项目状态

最后更新：2026-11-21

## 1. 项目目标

flyrat 是一个面向 Betaflight 飞控的四旋翼自驾栈：

- `libflyrat/`：不依赖 ROS 的 C++17 核心库，包含 MSP 通信、IMU 读取、姿态控制、
  MPC、状态估计和硬件抽象。
- `flyrat_pilot/`：实机端程序。已支持机载 SchurVINS 和位姿回传；飞控主逻辑仍在实现中。
- `flyrat_play/`：Gazebo + Betaflight SITL 仿真与 ROS 2 适配层。
- `docs/`：构建、仿真、MSP 链路和传感器转发文档。

当前重点是把里程计从开发机搬到实机：RK3566 本地运行 SchurVINS，通过 TCP 回传
位姿，主机只负责可视化与录包；传感器转发路径继续保留用于调试和录包。

## 2. 已完成模块

### 2.1 核心库

- MSP v1 异步客户端 `flyrat::MspInteract`：TCP/串口、轮询、重连、回调与最新快照。
- `flyrat::hardware::Transport`：串口和 TCP 字节流抽象，单测可注入假传输。
- 姿态保持 `AttitudeHold`、on-manifold MPC `Ommpc`、`LocalEstimator`、`RcReceiver`。
- 单元测试 12 个，其中 `test_odometry_api` 覆盖里程计接口契约，`test_schurvins_integration` 覆盖 SchurVINS 初始化、跟踪与轨迹输出。

### 2.2 实机硬件

- `hardware::TofArray`：4 颗 VL53L5CX 共用 i2c2，4x4@60 Hz，裁剪结果块 128 B/帧。
  - 地址固定为 `0x60/0x62/0x64/0x66`，不再支持单独配置。
  - 每次启动逐颗释放 LPn，自动探测残留地址并改回固定地址。
  - 不做任何 I2C 访问前先把四路 LPn 拉低，避免上电都处于 0x52 时冲突。
  - 输出裁剪宏统一定义在 `platform/platform.h`，保证 C 驱动和 C++ 读取端
    的 `VL53L5CX_ResultsData` 布局一致。
- `hardware::Imu`：读取 `MspInteract` 的最新 `MSP_RAW_IMU` 快照。
- `hardware::StereoJpegSource`：不解码的原始 MJPEG 采集，供机载解码和 adb 转发使用；
  始终向 V4L2 请求传感器支持的最大采集率（1280x480 为 60 fps），按 `fps`
  丢帧交付，以限制自动曝光时长。
- `hardware::MppJpegDecoder`：`dlopen` 加载 `librockchip_mpp`，异步解码
  MJPEG 为 NV12/NV16 的 Y 平面；由 `flyrat_pilot --decode mpp` 使用。

### 2.3 实机传感器转发

完整启动、参数和话题说明见
[`hardware/sensor_forwarding.md`](../hardware/sensor_forwarding.md)。

设备端 `flyrat_sensor_forwarder`：

- IMU：`MspInteract`，`MSP_RAW_IMU` 200 Hz。
- ToF：4 颗 VL53L5CX，每颗约 57–58 Hz。
- 双目：相机原生 MJPEG，整幅左右拼接帧，不在设备端解码。
- TCP 服务：`127.0.0.1:5000`，单客户端；双目队列满时丢旧帧，IMU/ToF 不阻塞。

开发机 ROS 2：

- `flyrat_sensors_interfaces`：`TofZone` / `TofFrame` 自定义消息。
- `flyrat_sensors`：`sensor_receiver_node`，负责 TCP 接收、协议解析、图像解码和发布。
  IMU 默认 `imu_accel_axis=none`、`imu_gyro_axis=none`：加速度和陀螺仪原始
  数据都已是 ROS FLU（实测左偏航 `angular_velocity.z > 0`）。
- 默认话题：
  - `/flyrat/sensors/imu`
  - `/flyrat/sensors/tof_0` … `/flyrat/sensors/tof_3`
  - `/flyrat/sensors/stereo/left/image_raw`
  - `/flyrat/sensors/stereo/right/image_raw`
  - `/flyrat/sensors/stereo/compressed`（左右拼接 MJPEG，录制用）

#### 原始标定录制

重新标定双目/IMU 不能使用 `/flyrat/sensors/imu`，因为它已经应用旧 IMU
内参、轴映射和 `imu_time_offset`。新增独立设备端程序
`flyrat_raw_recorder`：

- 直接读取 `MSP_RAW_IMU` 的 `int16` counts 和 V4L2 原生 MJPEG；
- 相机始终按 60 fps 请求采集，再按交付帧率丢帧；
- 不加载标定 YAML，不做单位换算、轴翻转、时间偏移、去畸变或左右拆分；
- 输出 `raw_sensors.bin`，由 `flyrat_pilot/tools/raw_export.py` 导出
  `imu.csv`、`imu_counts.csv`、`cam0/`、`cam1/`；
- 可选 `preview:=true`：录制时通过同一 TCP 协议把 raw IMU/JPEG 发到主机，
  自动启动 sensor receiver 和 Foxglove bridge，默认 `imu_corrections:=false`。

一键脚本 `.script/bringup.sh raw`；完整流程见
[`calibration/raw_recording.md`](../calibration/raw_recording.md)。已在开发机
用 Radiolink F722（200 Hz）和 UVC 相机（测试机仅支持 30 fps 采集，交付
10 fps）完成端到端验证：3 秒录制得到 601 个 IMU 样本、28 帧图像，无队列丢帧，
导出正常。目标设备相机 1280×480@60 的录制、长时间运行和设备端存储清理
尚未验收。

### 2.4 里程计后端

完整接口、配置和接入方式见
[`odometry/overview.md`](../odometry/overview.md)。

- 默认后端为 **SchurVINS**（SVO 2.0 前端 + Schur complement EKF，CVPR 2024），
  源码内置在 `libflyrat/third_party/schurvins/`，许可证 **GPL-3.0**。
- `flyrat::odometry::Odometry`：ROS 无关的 C++17 接口，启用 SchurVINS 时仅支持
  `kImuStereo`；状态为 `kNotInitialized/kTracking/kRecentlyLost/kLost`。
- 输入使用非拥有型 `ImageView`（8 位灰度）和 `ImuSample` 序列，因此接口头文件
  不依赖 OpenCV；适配层和第三方代码依赖 OpenCV。
- 适配层 `libflyrat/src/odometry/schurvins_backend.cpp` 解析 Kalibr 标定、构造
  `svo::FrameHandlerStereo`、喂入 IMU、输出 `T_world_camera`。
- `CMake` 选项 `FLYRAT_WITH_SCHURVINS` 默认 `ON`；关闭后退化为桩实现，
  `track()` 返回 `kNotInitialized`，`saveTrajectory()` 抛异常。
- 标定文件 `libflyrat/configs/camera/uvc_640x480.yaml` 保留实机 Kalibr 数值
  （双目内参/畸变、`camera.T_left_right`、`imu.T_body_camera`、IMU 噪声）。
- 会导致进程退出的 IMU 时序已处理：只有帧时间戳落在 IMU 样本区间内才调用前端，
  ROS 节点提供 `imu_lookahead` 帧后样本。
- `test_odometry_api` 覆盖接口契约，`test_schurvins_integration` 覆盖初始化、
  跟踪和轨迹输出；12 个测试全部通过。
- 旧标定下实机 28 s 桌面 bag（静止 → 升高 35 cm → 回原位）回放验证：首帧开始
  跟踪，z 轨迹 0.008 → 0.364 → 0.016 m，最大水平偏移约 2.5 cm，结束时漂移约
  1.4 cm，输出约 39–45 Hz。
- 2026-11-13 更新的双目内参、`T_left_right`、`T_body_camera` 和 IMU 内参
  已在实机复跑 odometry 并接受；尚未形成新的量化指标。飞行/手持、长距离和
  长时间稳定性验证未开始。
- 深度范围已按近场调整为 0.25–20 m，初始化阈值为 40/40/30/10 px；上游默认
  1–50 m 和 60/80/70/30 在 0.4–1 m 桌面场景会初始化失败并导致纯 IMU 漂移。

### 2.5 ROS 2 里程计节点

坐标链和标定调整见 [`odometry/coordinates.md`](../odometry/coordinates.md)。

- `flyrat_play/ros2_ws/src/flyrat_odometry/`：双目/IMU 同步、IMU 缓冲、worker
  线程、TF、轨迹和状态，后端为 SchurVINS。
- 订阅实机转发的左右目和 IMU，双目用 `ApproximateTime` 同步，IMU 缓存约 1 s；
  每帧取上一帧到 `帧时间 + imu_lookahead` 的 IMU，首帧带约 100 ms 历史。
  跟踪线程忙时丢旧帧。
- 发布 `/flyrat/odometry/odometry`、`/flyrat/odometry/path`、
  `/flyrat/odometry/status`、`/flyrat/odometry/reset`；静态 TF
  `imu_link -> camera_left_optical_frame` 和
  `camera_left_optical_frame -> camera_right_optical_frame`，以及动态
  `odometry_map -> imu_link`。
- 参数 `camera_config_path` 指向标定文件，默认使用源码树
  `libflyrat/configs/camera/uvc_640x480.yaml` 或包内安装副本；`body_frame`
  默认 `imu_link`，`world_frame` 默认 `odometry_map`。
- `trajectory_path` 非空时，节点退出前写 TUM 轨迹。
- `bringup.launch.py` / `.script/bringup.sh sensors`：一条命令拉起 adb forward、
  设备 forwarder、接收节点和 `odometry_node`，可选 Foxglove；退出时自动清理。
- 已用旧标定下实机 28 s 桌面 bag 验证短时轨迹：0.35 m 升降、水平漂移约
  1 cm；2026-11-13 新标定已实机复跑并接受。飞行、长距离和长期稳定性验证
  未开始。
- IMU 的 scale/misalignment 仍由 `flyrat_sensors/config/imu_intrinsics.yaml`
  在发布前修正；IMU 时间戳扣除约 5.1 ms 的相机–IMU 固定时间差。
- `imu.T_body_camera` 使用 `kalibr_ws/` 标定的相机→IMU 外参：相机倒置安装，
  相机原点在 IMU 前方 0.042386 m、右侧 0.045652 m、上方 0.009188 m，基线 0.064667 m。

### 2.6 机载 SLAM 与位姿回传

- `flyrat_pilot`：设备端解码双目 MJPEG（1280x480，默认交付 25 fps，左右各
  640x480），读取 200 Hz MSP IMU，在本地运行 SchurVINS。
- 位姿语义为 `T_world_body`，body 为 `imu_link`；通过 TCP 5001 发送 88 字节
  `kPose` 包（位置、四元数、世界系速度、valid/state/velocity/vertical 标志、
  epoch 时间戳）。64 字节旧包仍可解码，速度按零处理。
- 同一连接还发送 18 字节 `kImu`（MSP 原始计数，200 Hz）和 260 字节 `kTof`
  （四路 ToF 各 64 区，约 60 Hz）；相机图像不回传。
- 主机 ROS 2 包 `flyrat_pilot_bridge` 发布 `/flyrat/odometry/*` 话题、
  `/flyrat/velocity`（VIO world）、`/flyrat/velocity_body`（FLU）、
  `/flyrat/sensors/imu`、`/flyrat/sensors/tof_0..3`，以及
  `odometry_map -> imu_link` 动态 TF 和相机静态 TF。
- 已支持 `--decode cpu|mpp`（MPP 失败自动回退 CPU）、`--trace DIR`、
  `--record/--replay DIR`、`--msp-raw-rc-hz N` 等选项。
- 进程内 benchmark 采样器已删除（2026-11-21）。逐帧耗时看 `--trace DIR`，
  CPU/RSS/温度用外部工具采样；历史数据仍保留在
  `docs/agent/odometry/performance.md`。
- `flyrat_pilot/src/` 已按职责拆分：`app_options`、`core/`、`capture/`、
  `control/`、`diagnostics/`、`pipeline/`、`slam/`，`main.cpp` 只负责装配
  和退出清理（约 500 行）。拆分只搬代码不改逻辑，`--check-config` 输出与
  拆分前逐字节一致。
- `--msp-raw-rc-hz` 已接入 MSP 243，但只完成固件/客户端单次查询验证；
  pilot 端到端联调和 `MSP_SET_RAW_RC` 注入后的 `actual != raw` 验证尚未验收。
- 相机固定以传感器最高帧率采集（1280x480 为 60 fps），按 `--fps` 丢帧交付，
  以限制自动曝光时间；统计行 `cam_throttled` 记录被丢弃的采集帧。
- 性能优化包括 NEON 金字塔/patch score/feature alignment、双目并行重投影、
  独立解码线程和最新帧队列；当前指标见 §3，过程数据见
  `docs/agent/odometry/performance.md`。
- `.script/build_pilot_arm.sh` 交叉构建；`.script/bringup.sh slam`
  推送二进制和标定、adb forward、启动设备 SLAM、主机 bridge 和可选
  Foxglove，退出时自动清理。
- 验证范围：RK3566 静态桌面短时运行；尚未做飞行、长距离和长期漂移验证。

### 2.7 下视 ToF + VIO 速度观测

- `libflyrat` 新增 `flyrat_estimation`：`tof_height` 从下视 4x4 ToF 有效区
  取中值，按姿态倾斜和安装杆臂补偿高度；`vertical_corrector` 用 ToF 高度
  对 VIO 的 z/vz 做互补修正。
- SchurVINS 新增只读 `StateSnapshot`，通过 `FrameHandlerBase::getImuState()`
  暴露 `quat/pos/vel/ba/bg/ts`；`odometry::Result` 增加世界系/机体系速度。
- pilot 在 `--tof` 时把 ToF 索引 0（下视）接入修正器；`--tof-lever-z`
  （向下为负）和 `--tof-delay-ms` 处理安装与时间延迟；`--velocity-log PATH`
  输出逐帧 `vio_z/vio_vz/tof_h/fused_z/fused_vz/error/tof_age/valid`。
- ToF 失效策略：200 ms 内保持修正并降级，2 s 后 `vertical_valid=0`，
  z/vz 退回原始 VIO；VIO 重定位时重置修正器。
- `flyrat_play` 传感器转发链路中的 `odometry_node` 也订阅
  `/flyrat/sensors/tof_0`，发布 `/flyrat/velocity_body` 并填充
  `odometry.twist`；ToF 参数可通过 `config/odometry.yaml` 或 launch 覆盖。
  2026-11-13 实机验收通过。
- 设计、公式和验收标准见 [`estimation/velocity.md`](../estimation/velocity.md)。
- 已完成 host/ARM 编译与 12 项单测；2026-11-13 实机静态/升降数据已验收：
  - `static_75cm`（60 s，静止）：`vertical_valid` 99.2%，`fused_z` 漂移
    0.3 mm，`fused_vz` 标准差 0.012 m/s，ToF 高度中值 0.749 m。
  - `sweep_30s`（0.5→1.5 m）：`vertical_valid` 98.1%，ToF 高度 0.41–1.28 m，
    高度误差标准差 10.9 mm、最大 27.5 mm，`fused_z` 漂移 10.1 mm。
  - 数据保存在 `flyrat_bags/20261113_tof_velocity/`（本地未提交），含原始
    bag、设备 CSV、主机回放 CSV 和说明。

### 2.8 VIO + ToF 速度保持

- `flyrat_pilot` 新增 `src/control/velocity_controller.{hpp,cpp}`，只依赖
  Eigen/标准库，不链接 OSQP/ROS。水平用 heading frame 速度误差，输出期望
  加速度、期望倾角和 ANGLE roll/pitch 杆量；垂直用世界 z 爬升率闭环输出油门。
- 约 50 Hz 控制线程读取 MSP 243 原始杆量、MSP STATUS armed、VIO 世界系速度
  与 yaw、ToF 高度/垂直修正，输出 16 通道 `MSP_SET_RAW_RC`；yaw 和 AUX 直通。
- 状态机 `MANUAL/WAIT/RAMP/VELOCITY/HOLD`；VIO 超时 200 ms 或 MSP 243 超时
  100 ms 进入 HOLD，回平、零偏航、ToF 定高或固定悬停，锁存到 AUX4 关闭再打开。
- `full` 阶段进入门控：油门杆必须在 1500±100 µs 内才允许从 WAIT 进入 RAMP，
  避免低位油门被解释为大下降率；`alt`/`forward` 不受此门控影响。
- ToF 无效但 VIO 有效时，ALT/FORWARD 用 VIO 世界 z 速度做垂直阻尼；两者都
  无效才回固定悬停油门。
- 参数：`--control`、`--control-dry-run`、`--control-stage alt|forward|full`、
  `--hover-throttle`、`--max-speed`、`--max-climb`、`--max-tilt`、
  `--min-height`、`--pitch-sign`、`--roll-sign`、`--control-log`、
  `--control-rate`、`--control-ignore-armed`。bringup 对应
  `control:=true`、`control_stage:=` 等。
- FC 已配置 ANGLE 常开、`angle_limit=20`、AUX4 高电平启用
  `BOXMSPOVERRIDE`、`msp_override_channels_mask=15`。设计、状态机和验收标准见
  [`control/velocity_hold.md`](../control/velocity_hold.md)。
- 已通过 host/ARM 构建、pilot 控制器 host 单测和 libflyrat 12 项测试。
- 台架 dry-run（未注入 MSP RC）：ALT 300 帧进入 `velocity`，油门约 0.5；
  FULL 100 帧在油门 880 µs 时保持 `wait`，门控生效。
- 未解锁 HIL（拆桨、动力电断开）：FULL 阶段 `actual` 跟随控制输出，`raw`
  保持接收机值；pitch/roll/油门方向均正确；AUX4 关闭立即回 `manual`；
  停发 MSP RC 后约 305–318 ms 回接收机值。
- 已加线程异常保护，避免栈展开时 joinable thread 触发 `std::terminate`。
- 2026-11-14 三级台架复验（拆桨、不 arm）：`alt` 定高误差 ≤11 mm、油门
  1531 µs、override 全程有效；`forward` 前推只产生前向速度；`full` 横滚/斜向/
  偏航/油门爬升率均正确，通道间无串扰。满杆行程 0.84（遥控端点约 1919 µs）。
- 悬停油门已确认 1535 µs（`hover_throttle=0.535`）；水平两轴曾改为条件积分，
  `full` 复测松杆 7.5 s 后残差仅 0.16°/0.10°（改前 0.87°）；首飞前按飞手
  要求**默认关闭全部积分项**（`ki = 0`），只留比例项。
- **尚未做系留悬停和飞行验证；低空 VIO 抖动、以及高处 `pose.valid` 仅约
  63% 的逐帧跳变待飞行中确认**。

## 3. 实测指标

| 项目 | 实测值 | 说明 |
|---|---:|---|
| IMU | 200.07 Hz | MSP UART3，921600 |
| ToF | 每颗 57–58 Hz | 4 颗 4x4，i2c2 750 kHz |
| ToF 初始化 | 约 7.2 s | 从进程启动到 TCP 监听 |
| 相机采集 | 60.04 Hz | 1280x480 MJPEG，单眼 640x480 |
| 相机交付 | 25 / 30 fps | pilot 默认 25，录制默认 30；多余采集帧计入 `cam_throttled` |
| 双目 MJPEG 带宽 | 约 3.2 MB/s | 1280x480@60，适合 adb |
| 双目原始 NV12 | 约 55 MB/s | 不适合当前 adb，不用于转发 |
| adb 吞吐 | 约 30 MB/s | USB2 链路，`adb exec-out` 实测 |
| ROS 2 IMU 输入 | 200.3–200.8 Hz | 开发机接收节点 |
| ROS 2 双目输入 | 60.0 Hz | 左右各 640x480 mono8 |
| ROS 2 里程计状态发布 | 1 Hz | `diagnostic_msgs` |
| 机载 SLAM（25 fps） | CPU 约 1.23 核，RSS 约 22 MB | `track()` p50/p95 16.6/18.2 ms，age 49.8/51.1 ms |
| 机载 SLAM（30 fps） | CPU 约 1.23–1.44 核，RSS 约 22 MB | `track()` p50/p95 16.0/18.3 ms，age 42.3/46.4 ms |
| 机载端到端延迟 | 约 70–100 ms | 采集到主机接收；设备时钟快 55–64 ms，`ros2 topic delay` 需校正 |
| 机载二进制 | 约 11 MB | 静态 OpenCV/glog/yaml-cpp，只依赖 libc/libm |
| 里程计后端 | SchurVINS | 旧标定下实机 28 s bag：0.35 m 升降，结束水平漂移约 1.4 cm |
| 机载 sensor bag（P0） | 11.3 s：253 相机 / 2257 IMU / 2541 ToF / 236 位姿 | `FLYRATB2`，4 颗 ToF 约 57 Hz，0 丢弃 |
| 机载全链路 5 min | 7475 帧 / 24.92 fps；CPU 1.34 核，RSS 32–36 MB，SoC 64.4 °C | `track` p50/p95 19.8/28.9 ms，`age` 26.3/30.5 ms；CPU 多数 816 MHz |
| 机载全链路 60 s 回放 | 1444 帧 / 24.05 fps；CPU 1.09 核，RSS 25 MB | ToF 有效 87.5%，垂直有效 86.8%；`track` p50/p95 20.3/28.5 ms |

优化前基线和分阶段数据见 `docs/agent/odometry/performance.md`。

## 4. 构建与运行

所有组件的编译、测试和运行命令见
[`build_and_run.md`](../build_and_run.md)。

## 5. 已知限制

以下事项在 2026-11-13 经项目确认：

- 机载 SLAM 的飞行/手持、长距离、长时间稳定性和温度测试：**未开始**。
- 双目/IMU 时间对齐、曝光延迟与 `imu_lookahead` 运动场景标定：**已计划，未开始**。
- 原始录制在目标设备 1280×480@60 相机上的验收、长时间录制和设备端存储清理：
  **未验收**。
- MSP 243 原始 RC 的 pilot 端到端联调与 `actual != raw` 验证：**未验收**。
- `flyrat_pilot` 飞控主逻辑（MSP 指令、失效保护、位置控制）：**未开始**。
- 跟踪失败后的自动重初始化：**未开始**。
- 里程计参数 YAML 化、bag 自动校验与回放回归：**未开始**。
- 下视 ToF + VIO 速度观测：**已实机验收**。VIO 内部速度、垂直互补修正和
  ROS 速度发布均已接入；静态 75 cm 与 0.5→1.5 m 升降数据通过验收，倾斜、
  遮挡和长时间漂移测试可按需补做。设计见
  [`estimation/velocity.md`](../estimation/velocity.md)。
- VIO + ToF 速度保持：**代码完成，无桨 HIL 与台架失效/限幅遍历通过，
  未飞行验证**。`hover_throttle` 已确认 1535 µs（0.535），积分项默认关闭
  （`ki = 0`）；`alt→forward→full` 三级台架通过，系留飞行验证
  未开始。设计见 [`control/velocity_hold.md`](../control/velocity_hold.md)。
- `--decode mpp` 下里程计偶发栈损坏：**已修复，未再复现**。现象是
  `SchurvinsBackend::track` 读到被覆盖的 `left ImageView`（宽高变成单调时钟
  纳秒）。已修复两个能写入调用方栈的真实缺陷：`track` 按引用读取调用方栈上的
  `ImageView`（改为按值传参），以及 raw-RC 回调引用捕获块作用域变量（改为
  按值捕获）。修复后台架 MPP + ToF 运行未再出现 `invalid image view`。

以下为其他已知限制：

- ToF 地址是易失的：断电后回到 0x52。当前程序会自动探测并恢复，但四颗初始化
  约 7.2 秒，其中主要是 ULD 固件下载和参数配置。
- ToF 地址扫描会遍历 0x08–0x77；如果总线上还有其他 I2C 器件，应避免地址冲突。
- 双目原生 MJPEG 有损；YUYV 采集实现已删除。需要原始画质时需外部采集或恢复
  历史实现，且 adb 带宽不足以承载未压缩双目。
- 双目与 ToF 没有硬件同步，时间戳来自各自采集/接收路径。
- 双目与 IMU 没有硬件同步；ROS 节点只用 1 Hz `TIME` 帧估计设备/主机偏移，
  避免把 JPEG 解码时间算进图像时间戳。
- ROS 节点使用设备时间戳 + 主机滑动偏移；不是硬实时同步。
- IMU 原始计数默认按 `acc_lsb_per_g=2048`、`gyro_lsb_per_dps=16.4` 换算；
  当前实机已用 Kalibr 标定 scale/misalignment 并在发布前修正，但这两个
  原始量程常数仍需与飞控实际配置一致。
- `flyrat_pilot` 已实现机载 SLAM、位姿回传和 VIO/ToF 速度保持控制，但速度
  保持尚未飞行验证；自动任务、位置控制和固件级 MSP 超时兜底仍未实现。
- adb 链路约 30 MB/s，不能直接转发 640x480/眼@60 的原始 NV12。
- 里程计已用单个实机桌面 bag 验证短时相对尺度和漂移，尚未验证飞行、长距离
  和长期稳定性。
- 相机采集统一使用传感器最高帧率（1280x480 为 60 fps），按 `--fps` 或
  `--camera-fps` 丢帧交付；左右目来自同一帧，时间戳与丢帧行为一致，
  自动曝光上限因此为 1/60 s。
- SchurVINS 为 GPL-3.0，链接后的 `odometry_node` 组合二进制受 GPL 约束；
  libflyrat 自身源文件仍为 MIT。
- 大段 IMU 断流或长时间跟踪失败后，SVO 可能停在 `kPaused`；需要手动调用
  `/flyrat/odometry/reset` 重新初始化，尚未实现自动重初始化。
- 里程计参数（`kfselect_*`、`max_n_kfs` 等）目前写死在适配层，尚未暴露为
  YAML 参数；实机调参需要重新编译。
- 实机标定数值已保留并迁移到 `configs/camera/`，并已在新后端上完成桌面
  短时验证。
- 泰山派没有系统 OpenCV；机载版本依赖交叉编译的最小静态 OpenCV，构建前缀
  默认为 `/opt/sysroots/arm64/usr/local`。
- 机载 SLAM 只在静态桌面场景短时验证；完全静止时跟踪质量会下降，进入
  `RECENTLY_LOST` 后需要移动恢复或发送 `SIGUSR1` 重建前端。
- 速度保持新增 50 Hz 控制线程、50 Hz MSP 243、10 Hz STATUS 和 25 Hz
  ATTITUDE，CPU、MSP 链路延迟和丢包尚未在实机复测。

## 6. 最近提交

```text
fcf46e4 refactor(pilot): move the frame loop into pipeline/pipeline_loop
a955961 refactor(pilot): move the MSP link setup into slam/msp_link
2c61b63 refactor(pilot): drop the duplicated Options and move shared helpers to core/
58920bf refactor(pilot): move the ToF/vertical correction step into pipeline/
4e8eec6 refactor(pilot): move the velocity-hold loop into control/control_thread
e27cd1a refactor(pilot): move camera and replay sources into capture/
fe87820 refactor(pilot): move clock mapper, IMU buffer and frame buffer into core/
ee5dcb8 refactor(pilot): move the CLI options into app_options
76d4901 refactor(pilot): move the per-frame trace writer into diagnostics/
004ee34 refactor(pilot): drop the benchmark sampler
2c735c0 fix(schurvins): do not abort on a frame/IMU timestamp gap
27692ba feat(pilot): integrate VIO and ToF velocity hold
4c41c4c docs: add VIO and ToF velocity hold plan
199c9be fix(bringup): validate ToF numeric options separately
6e538bc docs: record five-minute pilot performance benchmark
2bcdf61 feat(pilot): add full-chain benchmark instrumentation
73e15c8 feat(odometry): publish ToF-corrected body velocity
c1135a0 docs(status): record ToF vertical velocity validation
45b6440 fix(estimation): re-anchor ToF height bias when stationary
ab7aec1 feat(estimation): fuse down-facing ToF with VIO vertical velocity
7e56cbe revert(pilot): drop barometer input for ToF vertical estimation
```

## 7. 下一步

1. 机载 SLAM 的运动、长距离、长时间与温度稳定性验证（未开始，最高优先）。
2. 双目/IMU 时间对齐与曝光延迟标定，确认 `imu_lookahead` 在运动场景下仍然合适（已计划，未开始）。
3. 在目标设备 1280×480@60 相机上验收原始录制，并确定设备端存储清理策略（未验收）。
4. `flyrat_pilot` 接入 MSP 243 的端到端联调，以及注入 `MSP_SET_RAW_RC` 后 `actual != raw` 的验证（未验收）。
5. 在 `flyrat_pilot` 中加入飞控主逻辑、失效保护、链路健康状态和位置控制（未开始）。
6. 实现跟踪失败后的自动重初始化，减少对 `SIGUSR1` 人工干预的依赖（未开始）。
7. 将里程计参数 YAML 化，并补充录制 bag 的自动校验与回放回归测试（未开始）。
8. 下视 ToF 辅助 VIO 的垂直速度观测：代码、ROS 发布与 `flyrat_play`
   转发链路已完成并实机验收；倾斜、遮挡和长时间漂移测试仍可按需补做。
9. VIO + ToF 速度保持：代码完成，无桨 HIL、台架失效/限幅遍历与
   `alt→forward→full` 三级复验通过；`hover_throttle` 已确认 0.535，
   积分项默认关闭，只保留比例项；下一步为系留飞行验证。
10. 根据暗光拖影和带宽测试结果，评估更高采集帧率、分辨率或硬件编码方案（未开始，按需）。

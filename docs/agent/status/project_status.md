# 项目状态

最后更新：2026-12-15

## 1. 阶段目标与当前硬件平台

`flyrat` 是面向 Betaflight 飞控的灵巧室内探索四旋翼自驾栈。当前阶段目标是在新版轻量化硬件上实现**机载单目惯性里程计、真实尺度融合、回环闭合与 2.5D 高程建图**，主机仅承担可视化与录包，并在此基础上推进**新机架速度保持闭环控制**。

已完成硬件迭代、标定与机载 SLAM 验收（分支 `refactor/g4-mono-slam`）：

| 组件 | 规格与实测状态 | 详见 |
|---|---|---|
| 飞控 | **BETAFPV CUBE G4**（`BETAFPVG473_V3`，STM32G474 168 MHz，ICM42605 IMU，DPS310）；已刷定制 Betaflight 2025.12.6（含 MSP override 新鲜度 + `MSP 243` 补丁）；`UART4` ↔ `/dev/ttyS3` @ **921600 baud**，IMU 稳定 **200.2 Hz**（0 校验错 / 0 超时） | [`hardware/betafpv_g4_firmware.md`](../hardware/betafpv_g4_firmware.md) |
| 下视相机 | **OV9281** 黑白全局快门 USB 相机（`0bda:3035`，`/dev/video10`）；原生 MJPEG 640×400@**210 fps** 采集、25/30 fps 交付；Rockchip MPP 硬件解码实测 **5.79 ms/帧**、0 误差；已完成 Kalibr 联合标定（重投影 **0.422 px**，`calibrated: true`） | [`calibration/raw_recording.md`](../calibration/raw_recording.md) |
| 下视 ToF | 单颗 **VL53L5CX**（`/dev/i2c-2` @ 800 kHz，LPn GPIO 108，地址 `0x60`）；启动仅 **1.81 s**，4×4 @ 54.5 Hz 零错误，亦支持 8×8 @ 15 Hz | [`hardware/sensor_forwarding.md`](../hardware/sensor_forwarding.md) |
| 伴飞计算机 | **TaiShanPi RK3566**（4×Cortex-A55 锁频 `performance @ 1.80 GHz`，1.9 GiB RAM，Buildroot Linux 6.1.141）；所有里程计、回环与建图均在机载运行 | [`odometry/performance.md`](../odometry/performance.md) |

## 2. 已完成模块与验收结果

### 2.1 核心库 `libflyrat`（13/13 单元测试通过）

- **硬件与通信层**：移除旧双目 `StereoJpegSource`、4-ToF 假设、旧 `SchurVINS` 与 `VerticalCorrector`；新增单目 `MonoJpegSource`、单颗下视 ToF 3D 反投影 `project_tof_points()`、逐区 3D 射线倾角投影与平面度门控 `extract_downward_height()`，并扩展线协议 `kMonoJpeg` 与 `kMapTransform / kMapPoints / kElevationGrid / kLoopGraph`。
- **里程计后端（`flyrat::odometry`）**：集成去 ROS 精简版 **OpenVINS**（`Mode::kImuMono`），已完成 Kalibr 单目-IMU 联合标定与 3.5h Allan 方差噪声建模，并完成以下实机加固：
  - **纯 IMU 静态初始化**：桌面静置 `0.76 s` 即完成初始化（不依赖近地贴桌视觉特征）；
  - **6-DoF OpenVINS 主导垂直状态 + 温和门控 ToF EKF**：`sigma = 0.10 m`、`chi2 <= 3.841`、相邻帧阶跃差 `<= 0.08 m`、`|gyro| <= 1.5 rad/s`、倾角 `<= 25°`、平面 IQR `<= 0.12 m`，避免飞越桌椅/手掌或翻滚时拉偏高度；
  - **悬停 / 180° 翻转 / 冲击抗发散**：去旋转符号中值光流悬停 ZUPT + 下视光流-ToF 水平测速 + 盲悬停阻尼 + 冲击 `P_vv` 协方差定向膨胀与快速落稳检测；
  - **RK3566 实时性优化**：保留 5 层金字塔并增加前后向 KLT 预滤波（`fb_err <= 1.5 px`）消除 `findFundamentalMat` RANSAC 93 ms 卡顿，配合线程绑核 / `SCHED_FIFO` 与 CPU 1.80 GHz 锁频。
  - **三段真实难例离线回归全通过**：低空快移（75 s，终点误差 `(+6, 0, -2) cm`）、90° 贴墙悬停（110 s，终点 `(+1, -4, -2) cm`）、180° 倒扣翻转（10 s，终点 `(+4, +9, +3) cm`），均实现 **0 次 > 8 cm 跳变**。详见 [`odometry/overview.md`](../odometry/overview.md)。
- **异步回环与 2.5D 建图（`flyrat::mapping::LoopMapper`）**：集成去 ROS **DBoW2 BRIEF**（`brief_k10L6.bin` + `brief_pattern.yml`，缺词典自动回退 ORB）+ 下视 ToF 平面尺度 3D-2D PnP RANSAC + **Ceres 4-DoF PGO** + 关键帧锚定 2.5D 高程网格。

### 2.2 机载程序与 ROS 2 桥接

- **`flyrat_pilot`**：串联单目 MPP/CPU 解码、200 Hz MSP IMU、单颗下视 ToF、OpenVINS+ToF、异步 `LoopMapper`、速度保持控制与 TCP 5001 遥测流；ARM64 静态交叉编译产物与标定配置已部署至 RK3566 `/userdata/flyrat`（`FLYRAT_AUTOSTART=0`）。
- **RK3566 实机全栈动态验收**（640×400@25 fps，MPP 解码，ToF 4×4@60 Hz，200 Hz IMU，完整 DBoW2 词典，真实运动 + 回环）：
  - DBoW2 词典加载 **1.18 s**，ToF 初始化 **1.81 s**；
  - 稳态 **25.0 fps**（最低 `23.91 fps`，**0 相机丢帧**），常驻内存 **361 MB / 1.9 GiB**；
  - 实机室内手持绕圈成功触发 DBoW2 回环并生成 2.5D 高程地图（`kfs=88, loops=1, cells=91, tof_ekf=465`）。
- **ROS 2 桥接（4 包全部编译通过）**：`flyrat_pilot_bridge` 已实机验证与 RK3566 TCP 5001 连通，发布 REP-105 TF（`map -> odom -> imu_link -> camera_optical_frame / tof_optical_frame`）及 `/flyrat/odometry/*`、`/flyrat/map/{path,cloud,elevation,loop_edges}`、`/flyrat/sensors/{imu,tof_0}`。

### 2.3 实飞进展（截至 2026-12-15）

- **一飞（`alt`，带桨）**：确认新机架真实悬停油门 `0.41–0.44`；发现 `acc_noise_scale = 1.5` 在激进动作下导致 ToF 门控锁死并发散，改为 `3.5` 并修复；已验收。
- **二飞（`full`，约 80 s）**：25 fps、0 丢帧，约 35 s 免手控悬停（`1.63 ± 0.07 m`），触发 16 次回环、338 个 2.5D 栅格；速度环出现小幅等幅振荡。事后因无 RTC 的文件名碰撞，二飞完整 bag 丢失（已用 `run_seq` 修复）。
- **二飞后一路电调损坏，根因未确认**；发现飞控 `dshot_bidir` 被静默关闭（RPM 滤波失效），与烧毁的因果关系**未证实**；飞控黑匣子此前已写满，无事故数据。详见 [`hardware/safety_and_lessons.md`](../hardware/safety_and_lessons.md)。
- 已实现 200 Hz IMU 前向预测与 D 项重构（离线/仿真验证，**未实飞**），RK3566 ARM64 二进制已部署，待换件后复飞验证。

## 3. 已知限制与待办

1. **更换损坏电调并复飞（当前阻塞项）**：按 [`hardware/safety_and_lessons.md`](../hardware/safety_and_lessons.md) §3 完成配置核验与黑匣子清空，短飞温升验证后，再验证 IMU 前向预测对速度环等幅振荡的抑制效果（见 [`control/velocity_hold.md`](../control/velocity_hold.md) §3.4）。
2. **IMU 内参六面标定与时间抖动优化（可选提精）**：[`imu_intrinsics.yaml`](../../../flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml) 当前保持中性（`imu_intrinsics_enable: false`），`T_body_tof` 仍为尺量名义值；MSP IMU 时间戳抖动（`dt std = 1.58 ms`）可在采集侧进一步平滑。
3. **`loop_mapper` 的 ToF 无效回退高度**：旧关键帧无 ToF 时 PnP 地面高度写死 `1.0 m`，挑高 > 3.5 m 场地需改为 VIO 高度。
4. **大场景多回环评测与脱机运维**：待补充跨房间长航时多回环定量精度评测、地图持久化导出，以及电池上电自启（`FLYRAT_AUTOSTART=1`）+ WiFi 遥测全流程实测。

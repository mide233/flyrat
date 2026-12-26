# flyrat 文档

本目录保存项目全部技术文档，按主题维护；初次接触项目建议先读 **项目状态** 与 **编译与运行**，再按任务进入对应专题。

> 用户自行维护的飞控资料位于 `docs/drone/`（仓库未跟踪），不属于本目录，也不由 agent 修改。

## 推荐阅读顺序

1. [`status/project_status.md`](status/project_status.md)：当前硬件平台、架构总览、已完成模块、实测指标与下一步计划。
2. [`build_and_run.md`](build_and_run.md)：全栈编译、单测、固件刷写、ARM64 交叉编译（Cubie A7Z / RK3566）、机载 SLAM/建图与 ROS 2 启动命令。
3. 按任务选择专题文档：
   - **改飞控配置/上电/飞行前必读**：硬件安全红线、事故复盘与核验清单 → [`hardware/safety_and_lessons.md`](hardware/safety_and_lessons.md)
   - **Cubie A7Z + TAKER G4 接线图**：[`hardware/cubie_a7z_wiring.svg`](hardware/cubie_a7z_wiring.svg)（高清位图 [`cubie_a7z_wiring.png`](hardware/cubie_a7z_wiring.png)）
   - BETAFPV CUBE G4（旧平台）定制固件与共享补丁 → [`hardware/betafpv_g4_firmware.md`](hardware/betafpv_g4_firmware.md)
   - 实机传感器转发、线协议与机载 bag → [`hardware/sensor_forwarding.md`](hardware/sensor_forwarding.md)
   - 单目相机/IMU 原始录制与 Kalibr 标定 → [`calibration/raw_recording.md`](calibration/raw_recording.md)
   - 里程计、回环闭合与 2.5D 高程建图 → [`odometry/overview.md`](odometry/overview.md)
   - REP-105 双帧坐标系（`map / odom / imu_link`）与外参 → [`odometry/coordinates.md`](odometry/coordinates.md)
   - 机载性能基线与算力调优（Cubie A7Z / RK3566） → [`odometry/performance.md`](odometry/performance.md)
   - 下视 ToF + VIO 速度与垂直估计 → [`estimation/velocity.md`](estimation/velocity.md)
   - VIO + ToF 速度保持控制 → [`control/velocity_hold.md`](control/velocity_hold.md)
   - Gazebo + Betaflight SITL 仿真 → [`simulation/betaflight_sitl_gazebo.md`](simulation/betaflight_sitl_gazebo.md)

## 权威文档映射

同一事实只在一处维护，其他文档直接链接过去，避免多处漂移：

| 主题 | 权威文档 |
|---|---|
| 项目状态、硬件规格与实测里程碑 | [`status/project_status.md`](status/project_status.md) |
| 编译、测试、交叉构建、部署与日常运行命令 | [`build_and_run.md`](build_and_run.md) |
| 会损坏硬件的操作、事故复盘、配置核验清单、黑匣子导出与平台踩坑 | [`hardware/safety_and_lessons.md`](hardware/safety_and_lessons.md) |
| BETAFPV CUBE G4 固件补丁、编译、DFU 刷写与 CLI 配置 | [`hardware/betafpv_g4_firmware.md`](hardware/betafpv_g4_firmware.md) |
| 单目 OV9281 / 双 ToF（或单颗） / IMU 转发、线协议与 `FLYRATB2` bag | [`hardware/sensor_forwarding.md`](hardware/sensor_forwarding.md) |
| 原始传感器录制、导出与 Kalibr 单目+IMU 标定 | [`calibration/raw_recording.md`](calibration/raw_recording.md) |
| OpenVINS 单目+ToF 里程计、DBoW2 回环与 2.5D 高程建图 | [`odometry/overview.md`](odometry/overview.md) |
| 坐标系约定、外参矩阵与 TF 校验 | [`odometry/coordinates.md`](odometry/coordinates.md) |
| Cubie A7Z / RK3566 性能基线、解码基准与算力预算 | [`odometry/performance.md`](odometry/performance.md) |
| IMU 数据链路审计与离线评估工具 | [`odometry/imu_vio_input_eval.md`](odometry/imu_vio_input_eval.md) |
| 下视 ToF 高度提取与 6-DoF VIO 垂直状态估计 | [`estimation/velocity.md`](estimation/velocity.md) |
| VIO + ToF 速度保持控制设计与测试计划 | [`control/velocity_hold.md`](control/velocity_hold.md) |
| Betaflight SITL / Gazebo 仿真联调 | [`simulation/betaflight_sitl_gazebo.md`](simulation/betaflight_sitl_gazebo.md) |
| 开发容器镜像与 GitHub Actions CI | [`development/docker_image.md`](development/docker_image.md) |
| 脚本入口与参数分派 | [`.script/README.md`](../../.script/README.md) |

## 常用脚本入口

```sh
.script/bringup.sh slam       # 机载 OpenVINS+ToF+LoopMapper + 主机 ROS 2 bridge
.script/bringup.sh sensors    # 实机原始传感器转发（单目/ToF/IMU）+ 主机 ROS 2
.script/bringup.sh raw        # 原始 IMU/单目 MJPEG 录制与 Kalibr 导出
```

构建、固件刷写、部署和 WiFi 直连详见 [`build_and_run.md`](build_and_run.md) 与 [`.script/README.md`](../../.script/README.md)。

## 目录总览

- **`status/`**：[`project_status.md`](status/project_status.md)
- **`hardware/`**：[`safety_and_lessons.md`](hardware/safety_and_lessons.md)、[`cubie_a7z_wiring.svg`](hardware/cubie_a7z_wiring.svg)、[`betafpv_g4_firmware.md`](hardware/betafpv_g4_firmware.md)、[`sensor_forwarding.md`](hardware/sensor_forwarding.md)
- **`calibration/`**：[`raw_recording.md`](calibration/raw_recording.md)
- **`odometry/`**：[`overview.md`](odometry/overview.md)、[`coordinates.md`](odometry/coordinates.md)、[`performance.md`](odometry/performance.md)、[`imu_vio_input_eval.md`](odometry/imu_vio_input_eval.md)
- **`estimation/`**：[`velocity.md`](estimation/velocity.md)
- **`control/`**：[`velocity_hold.md`](control/velocity_hold.md)
- **`simulation/`**：[`betaflight_sitl_gazebo.md`](simulation/betaflight_sitl_gazebo.md)
- **`development/`**：[`docker_image.md`](development/docker_image.md)
- **`reports/`**（历史排查与复盘归档）：
  - [`arming_and_msp_link.md`](reports/arming_and_msp_link.md)：SITL 解锁锁存与 MSP 链路排查报告
  - [`vio_divergence_20261121.md`](reports/vio_divergence_20261121.md)：旧平台（RadioLinkF722 + 双目 SchurVINS + `VerticalCorrector`）飞行发散复盘

## 文档约定

- 正文统一使用中文，目录名与文件名使用英文。
- 编译与运行命令集中在 [`build_and_run.md`](build_and_run.md)，专题文档聚焦设计、接口、实测数据与边界条件。
- 所有实测数据注明平台、参数与场景；未标定的名义/占位参数必须显式标注。
- 历史问题排查与复盘归档在 `reports/`，并在文首注明适用平台与归档状态。

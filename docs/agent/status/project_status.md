# 项目状态

最后更新：2026-12-25

## 1. 阶段目标与当前硬件平台

`flyrat` 是面向 Betaflight 飞控的灵巧室内探索四旋翼自驾栈。当前阶段目标是在新版 **`Radxa Cubie A7Z + GEPRC TAKER G4 35A AIO + 双 VL53L5CX`** 硬件上完成**机载单目惯性里程计、真实尺度融合、回环闭合、2.5D 高程建图**以及**速度保持闭环控制**复飞验证。

已完成硬件更换、固件烧录、Phase-1 软件移植与全栈台架实测（分支 `feat/cubie-a7z`；历史 RK3566 + BETAFPV CUBE G4 阶段保存在 `refactor/g4-mono-slam` `880bf42`）：

| 组件 | 规格与实测状态 | 详见 |
|---|---|---|
| 飞控 | **GEPRC TAKER G4 35A AIO**（`TAKERG4AIO`，STM32G474 168 MHz，**ICM-42688-P** IMU，16 MB Flash）；已刷定制 Betaflight 2025.12.6（含 MSP override 新鲜度 + `MSP 243` 补丁）；`UART4` ↔ `/dev/ttyAS4` @ **500000 baud**（0% 误差，实测 200.0 Hz / 0 校验错）；`UART2` `SBUS` | [`firmware/configs/taker_g4_flyrat.txt`](../../../firmware/configs/taker_g4_flyrat.txt) |
| 电调 / 电机 | 4 路 **Bluejay 0.21.0**（`#J_H_15#`，EFM8BB21）+ **T-Motor M1104 7500KV**（`9N12P`）；已开启 `DSHOT300` + **`dshot_bidir = ON`** + `motor_poles = 12` + `dyn_notch_count = 1, q = 500`，已完成无桨回传验收 | [`hardware/safety_and_lessons.md`](../hardware/safety_and_lessons.md) §5.5 |
| 下视相机 | **OV9281** 黑白全局快门 USB 相机（`0bda:3035`，udev `ATTR{index}=="0"` → `/dev/flyrat_cam_down`）；原生 MJPEG 640×400@**210 fps** 采集、25 fps 交付；CPU 解码实测 **2.63 ms/帧**（CPU 9.1%，0 误差）；**待对新 IMU/安装位姿重做 Kalibr 标定** | [`calibration/raw_recording.md`](../calibration/raw_recording.md) |
| 双 ToF | 2 颗 **VL53L5CX** 共享 `/dev/i2c-7 @ 1 MHz`（Linux GPIO v2 `/dev/gpiochip0`）：`sensor 0` 下视（Pin 40 `PB7` / line 39，`0x60`）、`sensor 1` 前视（Pin 38 `PB8` / line 40，`0x62`）；启动 **3.30 s**，合计 **~113–115 Hz**（每颗 ~57 Hz）零错误 | [`hardware/cubie_a7z_wiring.svg`](../hardware/cubie_a7z_wiring.svg) |
| 伴飞计算机 | **Radxa Cubie A7Z**（Allwinner A733，6×A55 @ 1.79 GHz + 2×A76 @ 2.00 GHz，899 MiB RAM + 449.6 MiB `zram0` `pri=100` + 4 GiB `/swapfile` `pri=10`，Debian 13 CLI）；USB-C NCM `10.42.99.1`（`ssh flyrat-a7z`）与 Wi-Fi `192.168.5.243`（`ssh flyrat-a7z-wifi`，已关闭省电）均已打通 | [`build_and_run.md`](../build_and_run.md) |

## 2. 已完成模块与验收结果

### 2.1 核心库 `libflyrat`（14/14 单元测试通过）

- **硬件与通信层**：新增 `500000` 波特率支持、big.LITTLE 自动拓扑绑核（`pinThreadForRole()`：OpenVINS → A76 `{6,7}`、MSP/控制 → A55 `{0}`、相机/解码/ToF → A55 `{1,2,3}`、`LoopMapper` → A55 `{4,5}`，兼容 RK3566 4 核对称回退）、Linux GPIO v2 字符设备双 ToF 驱动（未启用槽位自动拉低防 `0x52` 冲突，保留空 `gpio_chip` 回退 sysfs）。
- **里程计后端（`flyrat::odometry`）**：去 ROS 精简版 **OpenVINS**（`Mode::kImuMono`），支持纯 IMU 静态初始化、6-DoF 主导垂直状态 + 温和门控 ToF EKF（`sigma = 0.10 m`、`chi2 <= 3.841`）、悬停 ZUPT / 180° 翻转 / 冲击抗发散、前后向 KLT 预滤波（`fb_err <= 1.5 px`）；历史 RK3566 三段真实难例回归均 0 次 > 8 cm 跳变。详见 [`odometry/overview.md`](../odometry/overview.md)。
- **异步回环与 2.5D 建图（`flyrat::mapping::LoopMapper`）**：去 ROS **DBoW2 BRIEF** + ToF 平面尺度 3D-2D PnP RANSAC + **Ceres 4-DoF PGO** + 2.5D 高程网格；已修复 `!old.tof_valid` 时写死 `1.0 m` 的问题（改为回退至 VIO 高度并动态放宽射线深度上限，新增 `4.5 m` 无 ToF 回归单测）。

### 2.2 机载程序 `flyrat_pilot` 与 Cubie A7Z 实测

- **`flyrat_pilot`** 已完成 ARM64（`-mcpu=cortex-a76.cortex-a55`）静态交叉编译并经 [`.script/deploy_a7z.sh`](../../../.script/deploy_a7z.sh) 部署至 `/home/radxa/flyrat`（含 `flyrat-pilot.service`，`Nice=-10` + `LimitRTPRIO=99` + `CAP_SYS_NICE` + `run_seq` 防撞 + 60 s 空中防重启保护，默认禁用开机自启且 `FLYRAT_CONTROL=0`）。
- **Cubie A7Z 全栈实机压测**（640×400@25 fps，CPU 解码，双 ToF 4×4@60 Hz，200 Hz IMU，完整 DBoW2 词典）：
  - DBoW2 词典加载 **531.9 ms**，双 ToF 初始化 **3.30 s**；
  - CPU MJPEG 解码：**avg 2.63 ms / p99 5.30 ms / max 7.92 ms**（CPU 9.1%，0 错）；
  - 全栈稳态 **25.0 fps**（`skipped=0`、`camera_drops=0`），`track_ms` 均值 **6.2–9.0 ms**（跑在 A76），`age_ms` 均值 **13.6–13.9 ms**；
  - 整机总 CPU 占用仅 **58%–71% / 800%**，RSS **353 MB**（剩余可用物理内存 **328 MiB**，**Swap 使用 0 B**），SoC 温度 **~50.7 °C**。
- **ROS 2 桥接（4 包）**：历史阶段已在 RK3566 实测连通 TCP 5001 与 Foxglove 可视化，发布 REP-105 TF 与里程计/建图/传感器话题。

### 2.3 历史实飞与控制进展

- **一飞（旧硬件 `alt`）**：确认悬停油门 `0.41–0.44`；`acc_noise_scale` 定为 `3.5`；已验收。
- **二飞（旧硬件 `full`，约 80 s）**：35 s 免手控悬停（`1.63 ± 0.07 m`），触发 16 次回环、338 个 2.5D 栅格；速度环存在小幅等幅振荡。二飞后旧飞控一路电调损坏（根因未确认，详见 [`hardware/safety_and_lessons.md`](../hardware/safety_and_lessons.md) §1），随后整机切换至 Cubie A7Z + TAKER G4 35A AIO 平台。
- **200 Hz IMU 前向状态预测 + D 项重构**：已完成离线/仿真验证（**未实飞**），待新硬件标定与 HIL 后首飞验证。

## 3. 待办事项（按优先级）

1. **新硬件 Kalibr 相机-IMU 联合标定 + 更新 `T_body_tof`**（P0）：新飞控 IMU 已由 `ICM42605` 换为 `ICM-42688-P` 且安装位姿变化，需用 `flyrat_raw_recorder` 重采数据并标定更新 `ov9281_640x400.yaml`。
2. **无线 Foxglove 遥测联调与无桨 HIL 验收**（P0）：验证无线 TCP 5001 → `pilot_bridge_node` → Foxglove、SBUS 接收机映射、`AUX4` (`MSP OVERRIDE`)、`MSP 243` 回读与线性 ANGLE 映射。
3. **新硬件短飞与 IMU 前向预测验证**（P0）：清黑匣子后首飞 20–30 s 检温升与 4 路 `eRPM`/振动噪声，再验证 200 Hz IMU 前向预测对速度环等幅振荡的抑制效果（[`control/velocity_hold.md`](../control/velocity_hold.md)）。
4. **前视 ToF（`sensor == 1`，`0x62`）接入 ROS 2 可视化与避障**（P1）：机载已 ~57 Hz 采集并下发，待在 `flyrat_pilot_bridge` 增加前视 TF/点云话题并设计避障逻辑。
5. **进阶能力（P2）**：评估级联/几何/MPC 轨迹跟踪控制、更高帧率/特征预算、USB-C 2.0 前视相机、VIP9000 NPU（3 TOPS）感知及跨房间多回环与地图持久化。

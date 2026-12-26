# 项目状态

最后更新：2026-12-26

## 1. 阶段目标与当前硬件平台

`flyrat` 是面向 Betaflight 飞控的灵巧室内探索四旋翼自驾栈。当前阶段目标是在新版 **`Radxa Cubie A7Z + GEPRC TAKER G4 35A AIO + 双 VL53L5CX`** 硬件上完成**机载单目惯性里程计、真实尺度融合、回环闭合、2.5D 高程建图**以及**速度保持闭环控制**验证。

已完成硬件更换、固件烧录、Kalibr/Allan 标定、Phase-1 软件移植、台架压测与 **`r0004` / `r0005` 两次实飞验收**（分支 `feat/cubie-a7z`；历史 RK3566 + BETAFPV CUBE G4 阶段保存在 `refactor/g4-mono-slam` `880bf42`）：

| 组件 | 规格与实测状态 | 详见 |
|---|---|---|
| 飞控 | **GEPRC TAKER G4 35A AIO**（`TAKERG4AIO`，STM32G474 168 MHz，**ICM-42688-P** IMU，16 MB Flash 当前已用 `11.37 / 16 MiB`，`r0004`/`r0005` 已导出备份，三飞前执行 `flash_erase`）；已刷定制 Betaflight 2025.12.6（含 MSP override 新鲜度 + `MSP 243` 补丁）；`UART4` ↔ `/dev/ttyAS4` @ **500000 baud**（0% 误差，实测 200.0 Hz / 0 校验错）；`UART2` `SBUS`（物理接在 **`T2 / TX2 / PB3`**，已启用 `serialrx_halfduplex = ON`，实测 70 Hz / 12 通道） | [`firmware/configs/taker_g4_flyrat.txt`](../../../firmware/configs/taker_g4_flyrat.txt) |
| 电调 / 电机 | 4 路 **Bluejay 0.21.0**（`#J_H_15#`，EFM8BB21）+ **T-Motor M1104 7500KV**（`9N12P`）；已开启 `DSHOT300` + **`dshot_bidir = ON`** + `motor_poles = 12` + `dyn_notch_count = 1, q = 500`；实飞黑匣子验证 4 路 `eRPM` 0 丢包、`443 Hz` 噪声抑制 `>99.2%` | [`hardware/safety_and_lessons.md`](../hardware/safety_and_lessons.md) §5.5 |
| 下视相机 | **OV9281** 黑白全局快门 USB 相机（`0bda:3035`，udev `ATTR{index}=="0"` → `/dev/flyrat_cam_down`）；原生 MJPEG 640×400@**210 fps** 采集、25 fps 交付；CPU 解码实测 **2.63 ms/帧**（CPU 9.1%，0 误差）；**已完成 3 h Allan 方差 + Kalibr 联合标定**（重投影均值 `0.706 px`，双段交叉验证 `0.085° / 4.08 mm / 0.345 ms`，`calibrated: true`） | [`calibration/raw_recording.md`](../calibration/raw_recording.md) |
| 双 ToF | 2 颗 **VL53L5CX** 共享 `/dev/i2c-7 @ 1 MHz`（Linux GPIO v2 `/dev/gpiochip0`）：`sensor 0` 下视（Pin 40 `PB7` / line 39，`0x60`）、`sensor 1` 前视（Pin 38 `PB8` / line 40，`0x62`，实飞 `55.3 Hz` / `72.6%` 有效）；启动 **3.30 s**，合计 **~113–115 Hz**（每颗 ~57 Hz）零错误 | [`hardware/cubie_a7z_wiring.svg`](../hardware/cubie_a7z_wiring.svg) |
| 伴飞计算机 | **Radxa Cubie A7Z**（Allwinner A733，6×A55 @ 1.79 GHz + 2×A76 @ 2.00 GHz，899 MiB RAM + 449.6 MiB `zram0` `pri=100` + 4 GiB `/swapfile` `pri=10`，Debian 13 CLI）；USB-C NCM `10.42.99.1`（`ssh flyrat-a7z`）与 Wi-Fi `192.168.5.243`（`ssh flyrat-a7z-wifi`，已关闭省电）均已打通 | [`build_and_run.md`](../build_and_run.md) |

## 2. 已完成模块与验收结果

### 2.1 核心库 `libflyrat`（14/14 单元测试通过）

- **硬件与通信层**：新增 `500000` 波特率支持、big.LITTLE 自动拓扑绑核（`pinThreadForRole()`：OpenVINS → A76 `{6,7}`、MSP/控制 → A55 `{0}`、相机/解码/ToF → A55 `{1,2,3}`、`LoopMapper` → A55 `{4,5}`，兼容 RK3566 4 核对称回退）、Linux GPIO v2 字符设备双 ToF 驱动（未启用槽位自动拉低防 `0x52` 冲突，保留空 `gpio_chip` 回退 sysfs）。
- **里程计后端（`flyrat::odometry`）**：去 ROS 精简版 **OpenVINS**（`Mode::kImuMono`），支持纯 IMU 静态初始化、6-DoF 状态 + 门控 ToF EKF（**`tof_sigma_m = 0.05 m`、`tof_chi2_threshold = 6.635`**，`99%`）；已新增 **`tof_saw_step_jump` 防平地静默重锚守卫**（仅在检测到真实 `> 0.08 m` 台阶跳变后才允许静默重锚，平地慢漂改为膨胀标准差 Huber 式拉回）。同时支持悬停 ZUPT / 180° 翻转 / 冲击抗发散与前后向 KLT 预滤波（`fb_err <= 1.5 px`）。详见 [`odometry/overview.md`](../odometry/overview.md)。
- **异步回环与 2.5D 建图（`flyrat::mapping::LoopMapper`）**：去 ROS **DBoW2 BRIEF** + ToF 平面尺度 3D-2D PnP RANSAC + **Ceres 4-DoF PGO** + 2.5D 高程网格；已修复 `!old.tof_valid` 时写死 `1.0 m` 的问题（改为回退至 VIO 高度并动态放宽射线深度上限，新增 `4.5 m` 无 ToF 回归单测）。

### 2.2 机载程序 `flyrat_pilot`（15/15 单元测试通过）与 Cubie A7Z 实测

- **`flyrat_pilot`** 已完成 ARM64（`-mcpu=cortex-a76.cortex-a55`）静态交叉编译并经 [`.script/deploy_a7z.sh`](../../../.script/deploy_a7z.sh) 部署至 `/home/radxa/flyrat`（含 `flyrat-pilot.service`，`Nice=-10` + `LimitRTPRIO=99` + `CAP_SYS_NICE` + `run_seq` 防撞 + 60 s 空中防重启保护，默认禁用开机自启且 `FLYRAT_CONTROL=0`）。
- **混合垂直控制架构**：水平环采用 **200 Hz IMU 前向预测 OpenVINS** 与尾部平均世界加速度 D 项；垂直环在 `VerticalKalmanFilter` 健康（`vertical_valid && !degraded && max_gyro <= 1.5`）时消费 `vertical_kalman_z / vertical_kalman_vz`，否则自动回退 OpenVINS Z，切源时执行无扰 `hold_z` 交接。默认参数已更新为 **`hover_throttle = 0.36`、`kd_vertical = 0.015`、`vertical_d_lpf_s = 0.12`**。
- **Cubie A7Z 台架全栈压测**（640×400@25 fps，CPU 解码，双 ToF 4×4@60 Hz，200 Hz IMU，完整 DBoW2 词典）：
  - DBoW2 词典加载 **531.9 ms**，双 ToF 初始化 **3.30 s**；
  - CPU MJPEG 解码：**avg 2.63 ms / p99 5.30 ms / max 7.92 ms**（CPU 9.1%，0 错）；
  - 全栈稳态 **25.0 fps**（`skipped=0`、`camera_drops=0`），`track_ms` 均值 **6.2–9.0 ms**（跑在 A76），`age_ms` 均值 **13.6–13.9 ms**；
  - 整机总 CPU 占用 **58%–71% / 800%**，RSS **353 MB**（剩余可用物理内存 **328 MiB**，**Swap 使用 0 B**），SoC 温度 **~50.7 °C**。
- **ROS 2 桥接（4 包）**：已在 Cubie A7Z 与旧 RK3566 上实测连通 TCP 5001 与 Foxglove 可视化（`25.0 Hz`），发布 REP-105 TF 与里程计/建图/传感器话题。

### 2.3 实飞验收里程碑

- **Cubie A7Z 一飞（`r0004`，2026-12-25，`full`）**：`41.8 s` 解锁、`30.6 s` `full` 速度保持，`vio_valid=100%`、`latched=0`、`|v_xy|` RMS `0.054 m/s`。黑匣子确认 4 路 `eRPM` **0 丢包**、`443 Hz` 电机噪声从 `44.74` 压至 `3.99 deg/s`（`>99.2%` 功率抑制）、`axisD` RMS 仅 `2.94 / 2.78`。定位并修复三大问题：① 真实悬停油门 `0.358`（旧默认 `0.43` 致切入下沉）；② 起飞 `vio_z` 压缩至 `0.607×` 且平地静默重锚（P0-2）；③ 丢弃 `VerticalKalmanFilter` 改用原始 `vio_vz` 致高度抖动。
- **Cubie A7Z 二飞（`r0005`，2026-12-26，`full`，全面验收）**：**`138.3 s` 解锁、`130.8 s` 连续 `full` 速度保持**（一飞的 4.3×），`vio_valid=100%`、`latched=0`、`dropped=0`；
  - 6 段免手控悬停（`0.35–1.63 m`）：`z_odom` 标准差 **`±0.9–±1.5 cm`**、油门标准差 **`0.008–0.012`**（较一飞减半），`corr(fused_vz, d(tof)/dt) = 0.872`（原始 `vio_vz` 仅 `0.323`）；
  - 尺度与建图：起飞首段 `d_vio/d_tof = 1.007`（一飞 `0.607`），131 s 拟合 `vio_z = 1.0044·tof_h - 0.112 m`；触发 **`16` 次真实 DBoW2 回环**、`253` 关键帧、`962` 高程栅格、`77.1 m` 3D 轨迹；
  - 算力与黑匣子：机载 CPU **`102.2% / 800%`**、RSS **`364 MB`**；增量导出黑匣子 `btfl_001.bbl`（`137.88 s`，`138,869` 样本，0 错）确认 4 路 `eRPM` **0 丢包**、`axisD` RMS 仅 **`2.38 / 2.26`**（悬停峰值 `9–10`，零电调过热风险）。
- **历史归档（RK3566 + BETAFPV CUBE G4）**：完成 `alt` 一飞与 `full` 二飞（约 80 s，35 s 悬停 `1.63 ± 0.07 m`，16 次回环）；二飞后旧飞控一路电调损坏（根因未确认，详见 [`hardware/safety_and_lessons.md`](../hardware/safety_and_lessons.md) §1），随后切换至 Cubie A7Z + TAKER G4 平台。

## 3. 待办事项（按优先级）

1. **检查/更换 3S 动力电池**（P0）：`r0005` 黑匣子显示仅耗电 `~148 mAh`（`1.56 Wh`）即在 `t=71.2 s` 后持续低于 `10.2 V`（`16,011` 帧），末段悬停 `10.28 V`（最低 `9.72 V`），落地触地瞬间跌至 **`7.54 V`（`2.51 V/cell`）**，高内阻/老化风险显著。
2. **三飞前清空飞控黑匣子**（P0）：`r0004` 与 `r0005` 已全部导出备份至 `flyrat_bags/`，当前 SPI Flash 已用 `11.37 / 16 MiB`（仅剩 `4.63 MiB`），在 0S 状态执行 `flash_erase`。
3. **修复 `VerticalKalmanFilter` 障碍物重锚瞬态 `fvz` 尖峰**（P0）：`r0005` 飞越 `~0.65 m` 障碍物停留 `~1.1 s`（`t=165.8–167.2 s`）触发 `reanchor_after_s = 1.0 s` 重锚时，短暂输出 `fvz = -0.98 / +1.92 m/s`（同期 `vio_vz = -0.04 m/s`）。
4. **前视 ToF（`sensor == 1`，`0x62`）接入 ROS 2 可视化与避障**（P1）：实飞已达 `55.3 Hz` / `72.6%` 有效率，待在 `flyrat_pilot_bridge` 增加前视 TF/点云话题并设计避障逻辑。
5. **`.script/bringup.sh` 适配 Cubie A7Z SSH 流程**（P1）：当前脚本仍默认面向旧 RK3566 ADB。
6. **进阶能力**（P2）：评估级联/几何/MPC 轨迹跟踪控制、更高帧率/特征预算、USB-C 2.0 前视相机、VIP9000 NPU（3 TOPS）感知及跨房间多回环与地图持久化。

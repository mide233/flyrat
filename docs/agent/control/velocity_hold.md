# VIO + ToF 速度保持控制

最后更新：2026-12-26

状态：面向当前硬件（**Radxa Cubie A7Z + GEPRC TAKER G4 35A AIO + 下视单目 OpenVINS + 双 VL53L5CX ToF**）已完成 **200 Hz IMU 前向预测 + 混合垂直架构（`VerticalKalmanFilter` 健康主导 + 无扰切源）** 落地、15/15 单元测试及 **`r0004` / `r0005` 两次实飞验收**。二飞（`r0005`）连续 **`130.8 s` `full` 速度保持**，6 段悬停 `z_odom` 标准差 **`±0.9–±1.5 cm`**、油门标准差 **`0.008–0.012`**（见 §4.3）。

## 1. 设计目标与安全原则

- **飞控模式**：Betaflight 运行 **ANGLE 模式**，AUX4 高电平激活 `BOXMSPOVERRIDE`（`msp_override_channels_mask = 15`，覆写 AETR）。
- **线性 ANGLE 映射**：Betaflight 2025.12 `pidLevel()` 会先把摇杆通过 Acro Rate 曲线再归一化到 `angle_limit`（默认 ACTUAL `70 -> 670 dps` 在小杆量处斜率只有线性的 1/10）。因此将飞控 `rateprofile 0` 设为**纯线性 ACTUAL Rate**（`roll/pitch_rc_rate = roll/pitch_srate = 30`，`expo = 0`，`angle_limit = 20°`），使控制器 `pulse_tilt_deg = 20°` 与飞控目标倾角严格 1:1 线性对应。
- **混合垂直控制架构**：水平环使用 200 Hz IMU 前向预测的 OpenVINS 速度与世界加速度；垂直环在 `VerticalKalmanFilter` 健康（`vertical_valid && !degraded && max_gyro <= 1.5 rad/s`）时消费 `vertical_kalman_z / vertical_kalman_vz`（消除原始 `vio_vz` 负偏与 EKF 锯齿抖动），异常或大机动时无扰切回 OpenVINS `z_odom / vz_world`；下视 ToF 同步提供最低高度（`0.2 m`）地板保护与 VIO 失效 `HOLD` 时的备用定高。
- **故障安全**：启动时必须先观测到一次 AUX4 低电平才允许接管；运行中 VIO（`> 0.2 s`）或 MSP 243（`> 0.1 s`）断流进入**锁存 `HOLD`**（水平回平、保留手动偏航与已学油门偏置、ToF 有效时自动定高），须拨低再拨高 AUX4 方可重新接管；pilot 进程退出后飞控 300 ms 内自动切回接收机直通。

## 2. 坐标系、摇杆整定与三种阶段

### 2.1 Heading Frame 与符号约定

```text
ψ = atan2(R_odom_body(1,0), R_odom_body(0,0))
vx_H =  cos(ψ)·vx_W + sin(ψ)·vy_W    （机头前向为正 → pitch 低头加速为正）
vy_H =  sin(ψ)·vx_W - cos(ψ)·vy_W    （机体右侧为正 → roll 右倾加速为正）
```

控制环始终消费平滑无跳变的 `odom` 帧位姿与速度，不受 `LoopMapper` 回环跳变影响。

### 2.2 摇杆整定与斜率限制

- 实测 SBUS 接收机行程约 `1081–1919 µs`，配置中心死区 `stick_deadband_us = 25 µs` 与半行程 `stick_half_range_us = 410 µs`，从死区边缘连续线性映射至 `[-1, +1]`，避免回中微偏导致慢漂且满杆可达 100% 目标速度。
- 期望速度经温和斜率限幅（水平 `4.0 m/s²`、垂直 `3.0 m/s²`）送入闭环，避免剧烈拨杆激发内环姿态过冲。

### 2.3 三个渐进阶段（`--control-stage`）

| 阶段 | 水平控制 | 垂直控制 | 偏航 |
|---|---|---|---|
| `alt` | 回平（`1500/1500`） | 锁定切入时 `z_odom` 定高 | 直通 |
| `forward` | 俯仰杆控前向速度，横向速度归零 | 锁定切入时 `z_odom` 定高 | 直通 |
| `full` | 俯仰+横滚控 heading 系全向水平速度 | **油门在死区外**：爬升率控制（`±0.8 m/s`）；**油门回中**：主动刹停（`|vz| <= 0.12 m/s` 或 `0.40 s`）后**自动锁定 `z_odom` 定高** | 直通 |

## 3. 控制律与默认参数

实现位于 [`flyrat_pilot/src/control/velocity_controller.{hpp,cpp}`](../../../flyrat_pilot/src/control/velocity_controller.cpp) 与 [`control_thread.cpp`](../../../flyrat_pilot/src/control/control_thread.cpp)（50 Hz，绑核 A55 Core 0；Cubie A7Z 上因内核 `CONFIG_RT_GROUP_SCHED` 采用 `Nice=-10` 独核隔离，见 [`hardware/safety_and_lessons.md`](../hardware/safety_and_lessons.md) §5.5）。

### 3.1 水平速度环（位置式 PI + 滤波 D-on-measurement）

```text
e      = v_des - v_H
a_pd   = Kp_h · e - Kd_h · dv_H_filt           // 仅在新鲜 25 Hz VIO 帧更新微分，消除重复帧锯齿
trim  += Ki_h · clamp(e, ±0.30) · dt           // 误差限幅 + 条件抗饱和，||trim|| <= 0.8 m/s²
a_cmd  = circular_clamp(a_pd + trim, 2.5 m/s²) // 圆形限幅，避免斜向超限
angle  = clamp(atan2(a_cmd, g), ±20°)
pulse  = 1500 + 500 · clamp(angle / 20°, -1, 1)
```

### 3.2 垂直高度/速度环 + 倾角推力补偿 + 无扰接管

```text
// 1. 外环（定高时）
vz_des   = clamp(Kp_height · (hold_z - z_odom), ±max_climb)
// 地板保护：ToF 有效且 tof_height < 0.2 m 时禁止向下指令

// 2. 内环（含倾角推力补偿与无扰偏置）
cos_tilt = clamp(cos(pitch) · cos(roll), 0.70, 1.0)
throttle = clamp((hover_throttle + trim_z) / cos_tilt + Kp_z·ez - Kd_z·dvz_filt, 0.1, 0.9)
```

- **无扰接管（Bumpless Transfer）**：由于 `MSP 243` 在 AUX4 拨高后才置 `valid=1`，控制器在空中且处于 `0.5 s` `kWait` 窗口（此时 `send_rc=false`，仍由飞手手飞）时低通采样真实悬停油门，进入 `kRamp` 时将其差值（限幅 `±0.12`）预置入 `trim_z_`；在地面（`tof_height < 0.2 m`）绝不学习地面油门。
- **混合垂直源无扰切换（`Kalman ↔ VIO`）**：垂直环在 `VerticalKalmanFilter` 健康时使用 `vertical_kalman_z / vertical_kalman_vz`，否则切回 OpenVINS `z_odom / vz_world`。切源瞬间同步对齐 `hold_z`（消除两者静态偏移引发的油门阶跃），已由 `testVerticalSourceHandoffBumpless` 单测验证。
- **已知待改进项**：当无人机在 `~0.65 m` 障碍物上方停留超过 `reanchor_after_s = 1.0 s` 触发 `VerticalKalmanFilter` 重锚时，会输出短暂 `fvz` 尖峰（`r0005` `t=165.8–167.2 s` 观测到 `-0.98 / +1.92 m/s`，同期 `vio_vz = -0.04 m/s`），计划在下一轮修复。

### 3.3 默认参数总览

| 参数 | 默认值 | CLI 开关 | 说明 |
|---|---:|---|---|
| `max_speed` / `max_climb` | `1.0` / `0.8 m/s` | `--max-speed` / `--max-climb` | 最大水平/垂直速度 |
| `max_accel` / `max_tilt` / `pulse_tilt` | `2.5 m/s²` / `20°` / `20°` | `--max-accel` / `--max-tilt` / `--pulse-tilt` | 线性 ANGLE 映射与圆形加速度限幅 |
| `kp_h` / `ki_h` / `kd_h` | `1.50` / `0.55` / `0.12` | `--kp-horizontal` / `--ki-horizontal` / `--kd-horizontal` | 水平位置式 PID（`trim` 上限 `0.8 m/s²`） |
| `kp_height` / `kp_z` / `ki_z` / `kd_z` | `0.95` / `0.18` / `0.09` / `0.015` | `--kp-vertical` / `--ki-vertical` / `--kd-vertical` | 垂直外环与内环（`trim_z` 上限 `±0.20`，`vertical_d_lpf_s = 0.12 s`） |
| `stick_deadband` / `stick_range` | `25` / `410 µs` | `--stick-deadband` / `--stick-range` | 中心死区与 SBUS 半行程归一化 |
| `hover_throttle` | `0.36` | `--hover-throttle` | 基准悬停油门（TAKER G4 实测 `0.357–0.360`；旧 RK3566 机架 `0.41–0.44`） |
| `imu_prediction` | 开 | `--no-imu-prediction`（关闭） | 控制线程 200 Hz IMU 前向预测，见 §3.4 |

### 3.4 200 Hz IMU 前向状态预测（2026-12-15）

**动机**：二飞 `full` 模式出现小幅等幅速度振荡。总环路滞后约 110–150 ms（VIO 处理 + 25 Hz 采样保持 + MSP/ANGLE 约 60–80 ms），原增益相位裕度偏低。

**实现**：[`imu_predictor.{hpp,cpp}`](../../../libflyrat/src/estimation/imu_predictor.cpp)——以最新 VIO 状态为锚点（含 OpenVINS 在线 `ba/bg`），对其后全部 200 Hz IMU 做 RK2 中点 SE(3) 惯导外推（预测上限 `0.15 s`，单步间隔 `> 50 ms` 停止，`> 35 m/s²` / `> 15 rad/s` 尖峰剔除）。控制线程每个 50 Hz 周期取预测的 `z / v / yaw / 姿态` 喂给控制器，同时用其 **25 ms 尾部平均世界加速度**作为 D 项（取代对 25 Hz 速度做差分，消除 VIO 帧跳变尖峰与相位滞后）。IMU 数据不足时自动回退原始 VIO 状态。开销约 `1.2%` 单核。

**离线评估**（一飞真实带桨数据有效段，975 个样本，以后续收敛 OpenVINS 状态为参考；采样保持 ZOH → IMU 预测）：

| 预测步长 | `v_xy` RMSE | `v_z` RMSE | `yaw` RMSE |
|---|---|---|---|
| +40 ms | 0.0493 → 0.0338 m/s | 0.1049 → 0.0239 m/s | 0.474° → 0.065° |
| +80 ms | 0.0854 → 0.0512 m/s | 0.2051 → 0.0366 m/s | 0.922° → 0.093° |
| +120 ms | 0.1193 → 0.0657 m/s | 0.3013 → 0.0481 m/s | 1.350° → 0.118° |

- 原始 IMU + OpenVINS 在线零偏最优；在预测前再加 25/40 Hz 低通反而增加滞后，不采用。
- 对真实加速度（参考的中心差分）的相关性：差分 ZOH 速度 `0.44`（水平）/ `0.60`（垂直）；预测世界加速度 `0.62` / `0.88`。
- 主机 15/15 单测含 60 ms VIO 延迟 + 20 ms MSP 延迟的闭环仿真（阶跃超调、悬停峰峰值均小于旧增益基线）与垂直切源无扰交接测试。实飞验收结果见 §4.3。

控制日志新增末列 `pred_horizon_ms`（实际预测时间跨度）。

## 4. 验证记录

### 4.1 主机单测与多速率闭环仿真（15/15 通过）

`ctest --test-dir build/host/flyrat_pilot`（[`test_velocity_controller.cpp`](../../../flyrat_pilot/tests/test_velocity_controller.cpp)）覆盖状态机、油门门控、死区/端点、Heading 帧与横向符号、饱和释放零幽灵偏置、桌椅经过 ToF 免疫、`full` 死区自动锁高、倾角推力补偿（物理公式断言）、空中无扰接管与地面保护、**`Kalman ↔ VIO` 垂直切源无扰 `hold_z` 交接**、以及 50 Hz 控制 + 25 Hz VIO + 80 ms 姿态滞后 + `0.35 m/s²` CG 扰动 + `+0.05` 电池压降闭环仿真。

### 4.2 历史 RK3566 + BETAFPV CUBE G4 实机 `full` 模式 HIL（115.5 s，2026-12-09）

> **事后警示**：`DISABLED` 会把 `dshot_bidir` 静默清零，恢复 `DSHOT300` 后必须手动 `set dshot_bidir = ON`（见 [`hardware/safety_and_lessons.md`](../hardware/safety_and_lessons.md)）。

测试条件：3S 电池给 SBUS 接收机供电，飞控通过 CLI 锁死 `set motor_pwm_protocol = DISABLED`（`Arming disable flags: MOTOR_PROTO`，确保电机物理上零输出），运行 `--control-stage full --control-ignore-armed --tof`（无 dry-run，真实发送 `MSP_SET_RAW_RC`）：

- **实时性能**：2862 帧全程 **25.0 fps / 50.00 Hz**（控制线程周期抖动 `< 0.05 ms`），0 相机丢帧，0 跳帧，`tof_ekf = 189`，CPU ~41%（静态）– 156%（抬机运动）。
- **启动联锁与状态机**：上电 AUX4 高位被安全联锁拦截 34.6 s → 拨低再拨高严格按 `wait (0.50 s) -> ramp (0.78 s) -> velocity (53.20 s)` 切入 → 拨低 AUX4 即刻退回 `manual`。
- **杆量与线性映射**：`vx/vy_desired` 满达 `±1.00 m/s`、`vz_desired` 满达 `±0.80 m/s`、`yaw` 直通 `1081–1919 µs`；最大加速度 `2.5 m/s²` 对应 `14.30° -> 1858 µs`（理论 `1857.5 µs`），倾角推力补偿 `0.500 -> 0.516` 与 `1/cos(14.3°)` 精确一致。
- **自动定高与手移闭环符号**：推拉油门杆时 `hold_height` 自动释放为 `0`、回中后自动锁回 `1`；离桌抬升至 0.48–0.64 m 时 `z_odom` 与 `tof_height` 吻合至 ~1 cm，且向前/向右/向上移动均产生正确方向的负反馈纠正（pitch 低头制动、roll 左倾制动、油门下压）。

### 4.3 Cubie A7Z + TAKER G4 实飞对比（`r0004` vs `r0005`）

| 指标 | 一飞 `r0004`（2026-12-25） | 二飞 `r0005`（2026-12-26） |
|---|---:|---:|
| 解锁时长 / `full` 速度保持时长 | `41.8 s` / `30.6 s` | **`138.3 s` / `130.8 s`**（4.3×） |
| `vio_valid` / `latched` / 丢帧 | `100%` / `0` / `0` | **`100%` / `0` / `0`** |
| 悬停油门（默认配置） | `0.358`（旧默认 `0.43`，切入下沉至 `0.217`） | **`0.357`**（默认 `0.360`，无扰切入） |
| 悬停 `z_odom` 标准差 | 存在 `38 cm` 反弹（原始 `vio_vz` 负偏） | **`±0.9–±1.5 cm`**（6 段，`0.35–1.63 m`） |
| 悬停油门标准差 | `~0.02+`（`p2p = 0.135`） | **`0.008–0.012`**（减半） |
| `corr(fused_vz / vio_vz, d(tof)/dt)` | `0.940` / `0.504` | **`0.872`** / `0.323` |
| 起飞首段尺度比 `d_vio / d_tof` | `0.607`（平地误重锚 `+0.489 m`） | **`1.007`**（131 s 拟合斜率 `1.0044`） |
| 水平 `|v_xy|` RMS（悬停） | `0.054 m/s` | 稳定零等幅振荡 |
| 黑匣子 `axisD` RMS / `eRPM` 丢包 | `2.94 / 2.78` / `0` 丢包 | **`2.38 / 2.26`**（悬停峰值 `9–10`）/ `0` 丢包 |

## 5. 实飞前检查清单

1. **飞控配置与黑匣子核对**：0S、拆桨状态下按 [`hardware/safety_and_lessons.md`](../hardware/safety_and_lessons.md) §3 核对 [`taker_g4_flyrat.txt`](../../../firmware/configs/taker_g4_flyrat.txt)，重点确认 **`dshot_bidir = ON`**、**`serialrx_halfduplex = ON`**、`motor_poles = 12`、`dyn_notch_count = 1 / q = 500`、`angle_limit = 20` 及线性 ACTUAL 速率，并执行 `flash_erase` 清空黑匣子（`r0005` 后仅剩 `4.63 MiB`）。
2. **电池健康检查**：`r0005` 暴露 3S 电池严重压降（`t=71.2 s` 后 `< 10.2 V`，落地瞬间跌至 `7.54 V / 2.51 V/cell`），三飞前须检查/更换电池。
3. **机载参数确认**：确认 `hover_throttle = 0.36`、`kd_vertical = 0.015`、`tof_ekf_sigma = 0.05`；起飞前拔掉 Cubie A7Z USB-C 线防止 5V 反灌。
4. **分级接管**：按 `alt -> forward -> full` 顺序验证；任何异常立即拨低 AUX4 切回手动 ANGLE。

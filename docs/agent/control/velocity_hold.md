# VIO + ToF 速度保持

最后更新：2026-11-14

状态：Phase 1 代码已实现；台架 dry-run 与未解锁 HIL（允许发送 MSP RC）
已跑通，待 Phase 3 系留验证。本文同时作为设计说明和分阶段实施计划。

## 1. 目标与非目标

目标：

- 飞控 **ANGLE 常开**，AUX4 高电平只启用 `BOXMSPOVERRIDE`。
- `flyrat_pilot` 以约 50 Hz 读取 MSP 243 的接收机原始杆量，把杆量解释为
  期望速度，用 VIO + ToF 速度观测做闭环，输出 16 通道
  `MSP_SET_RAW_RC` 覆写 AETR。
- 水平速度保持，垂直爬升率保持；ToF 有效时提供绝对高度和最低高度保护。
- VIO 或 MSP 243 失效时回平并保持高度/悬停，锁存到用户关闭 AUX4 再打开。

非目标（首版）：

- 定点悬停、位置保持、航向保持。
- Betaflight 原生 POS_HOLD / ALT_HOLD。
- ACRO 角速率闭环。
- 实时状态话题、蜂鸣器提示。
- 改固件做 pilot 死亡后的 MSP 超时安全兜底。

## 2. 已确认决策

- 飞机没有磁罗盘，也没有带罗盘的 GPS；首版不使用原生 POS_HOLD。
- 水平速度环使用 heading frame，不使用机体系速度误差。
- yaw 源使用 VIO `T_world_body`，不使用飞控 yaw。
- 偏航时期望速度方向连续跟随机头；接受偏航+横移的旋转耦合。
- 油门杆表示世界 z 方向爬升率，中位 1500 = 0；低于 0.2 m 禁止继续下降。
- 安全限幅：水平 1.0 m/s，垂直 ±0.8 m/s，最大倾角 20°，最低高度 0.2 m。
- FC 配置先只读备份，再修改。
- Phase 2 允许拆桨台架注入 MSP RC；不解锁、不装桨。
- VIO 失效后 ToF 定高的倾斜补偿回退飞控 `MSP_ATTITUDE`。
- MSP 243 `active=true` 但 `valid=false` 超过 100 ms 进入 HOLD。
- 首版接受 pilot 进程死亡后飞控约 300 ms 回接收机杆量；后续固件再补安全兜底。

## 3. 坐标系与速度定义

- `W`：VIO world，重力对齐，z 向上，yaw 任意。
- `ψ`：机体 x 轴在 `W` 水平面上的投影方向，即当前机体 yaw。
- `H`：`W` 绕 z 轴旋转 `ψ`。`x_H` 为机头水平投影，`y_H` 为右侧，
  `z_H` 仍为世界向上，不是机体 z。

```text
ψ = atan2(R_wb(1,0), R_wb(0,0))
v_H = Rz(-ψ) · v_W

vx_des = pitch_stick × Vmax
vy_des = roll_stick  × Vmax

ex = vx_des - v_H.x
ey = vy_des - v_H.y
```

**`y_H` 的正方向是右侧**，这一点必须与 Betaflight 的 roll 正方向（向右压）
一致。2026-11-22 的飞行里代码把 `y_H` 写成了 `-s·vx + c·vy`（左侧为正），
于是"检测到向左漂 → 向左压 → 更向左漂"构成正反馈：指令 `ay = -0.41` 时
实测 `dvy/dt = +0.45`，比值 −1.09；第二段 `ay = -0.75` 对应 `+0.85`，比值
−1.13。同一处符号也导致摇杆向右却要求向左飞。现已改为 `s·vx - c·vy`，
并有单测 `testLateralSignMatchesRollDirection` 守住。旧版脉冲只有约 110 µs、
机体几乎不倾，这个符号错误被"没有权限"掩盖了整整三轮飞行。

`R_wb` 来自 `T_world_body`。VIO world 的 yaw 偏置会在 `Rz(-ψ)·v_W` 中抵消，
不需要和飞控 yaw 对齐。VIO yaw 自身的缓慢漂移仍然存在，因此“前”会随时间
缓慢旋转；这是速度保持，不是航向保持。

垂直方向使用世界 z 速度：ToF 有效时用 `VerticalKalmanFilter` 输出的 `corrected_vz`，
ToF 无效时用 `VIO velocity.world.z()`。不使用机体系速度的 z 分量。
（控制环始终消费平滑无跳变的 `odom` 帧速度与航向，不受 `LoopMapper` 回环跳变影响。）

## 4. 数据流与线程

```text
MSP 243 raw (50 Hz) ─────┐
MSP STATUS armed (10 Hz) ─┤
VIO world velocity + yaw ─┼→ 50 Hz 控制线程 → 16ch MSP_SET_RAW_RC → FC ANGLE
ToF height/vz ────────────┤
MSP ATTITUDE (25–50 Hz) ──┘
```

- `flyrat_pilot` 主循环继续以相机帧驱动 VIO（约 25 fps），把最新
  `velocity.world`、`T_world_body`、ToF 高度/垂直修正、VIO 状态写入控制快照。
- 控制线程约 50 Hz，读取快照和 MSP 最新帧，计算 AETR 并调用
  `MspInteract::send_rc()`。
- `send_rc()` 要求恰好 16 通道，非阻塞单槽 mailbox；I/O 线程发送且不等 ACK。
- 控制线程必须在 `MspInteract` 销毁前停止并 join。
- 控制模式默认关闭；bringup 必须显式 `control:=true`。

MSP 轮询：

- `imu_hz=200`（保持现有 VIO 输入）。
- `raw_rc_hz=50`（MSP 243 原始杆量）。
- `rc_hz=0`（控制路径使用 MSP 243；手动悬停标定用 Betaflight Configurator
  或独立 MSP 工具读取油门）。
- `status_hz=10`（armed、msp_override、arming flags）。
- `attitude_hz=25–50`（仅控制模式启用，用于 HOLD 的 ToF 倾斜补偿和台架标定）。

## 5. 控制律

### 5.1 水平速度环

默认使用**增量式（velocity-form）PID**（`--horizontal-pid incremental`）：

```text
a_cmd += Kp_h·(e − e_prev) + Ki_h·e·dt        // 每周期累加
a_cmd  = clamp(a_cmd, ±a_max)                 // 限幅即抗饱和
e_prev = e

pitch_angle = atan2(a_cmd_x, g)
roll_angle  = atan2(a_cmd_y, g)

roll_pulse  = 1500 + sign_roll  × clamp(roll_angle  / pulse_tilt, ±1) × 500
pitch_pulse = 1500 + sign_pitch × clamp(pitch_angle / pulse_tilt, ±1) × 500
```

位置式（`--horizontal-pid positional`）保留用于 A/B：

```text
ax = clamp(Kp_h·ex + Ki_h·∫ex, ±a_max)
ay = clamp(Kp_h·ey + Ki_h·∫ey, ±a_max)
```

位置式的积分带条件门限 `|e| < horizontal_integral_error_mps (0.25)`，误差大时
积分冻结；实测接管时 vy 稳态误差 0.35–0.68 m/s 恰好高于门限，所以旧律即使
把 `Ki_h` 打开也基本不积分。增量律没有这个门限，且用 `a_cmd` 限幅做抗饱和。

参数（默认值）：

| 参数 | 默认 | 说明 |
|---|---|---|
| `Vmax` | 1.0 m/s | 杆量满舵对应速度 |
| `Kp_h` | 0.8 | 速度误差 → 加速度 |
| `Ki_h` | 0.3 /s | 增量律的积分增益（`--ki-horizontal`） |
| `a_max` | 2.0 m/s² | `a_cmd` 限幅（`--max-accel`），对应 11.5° |
| `max_tilt` | 20° | 角度硬上限（`--max-tilt`） |
| `pulse_tilt` | 8° | 映射到满杆的角度（`--pulse-tilt`） |

**为什么 `pulse_tilt` 与 `max_tilt` 分开**：飞控的"杆量 → 目标角度"是强压缩
的（实测约 `20° × (杆量比例)^2.5`）。若按 20° 线性映射，5.8° 的指令只发出
29% 杆量，飞控实际只给约 1° 倾角——2026-11-22 的接管漂移就是这么来的：
杆量一路拉到 −211 µs，机体只倾 0.3–1.3°。把满杆角度降到 8°，同样的 5.8°
会发出 72% 杆量，飞控才给出接近 9° 的真实倾角。该曲线是用同一架次里飞行员
手动杆量（79% 杆量 → 13.3° 实际倾角）与接管段对比拟合出来的，属于经验模型，
`pulse_tilt` 需要按飞行结果微调。

其它：
- `pitch/roll` 符号在 Phase 0 用 `MSP_ATTITUDE` 和杆量方向标定。
- 接管、切阶段、回 manual 时 `a_cmd`/`e_prev` 清零；wait/ramp 阶段用纯 P
  输出，保证切入瞬间连续。

### 5.1.1 2026-11-22 验证结果

修正 `y_H` 符号后的首个架次（`control_20261122_071314`）：

| 指标 | 修正前（`065737`） | 修正后（`071314`） |
|---|---|---|
| 单段接管时长 | 2.5 s / 1.9 s | **56.5 s 连续** |
| vy 轨迹 | −0.06 → +1.16（2.5 s） | −0.17 → 0，8–12 s 收敛 |
| 稳态 \|vy\| | 发散，末端 1.95 m/s | **mean 0.04、max 0.14 m/s** |
| 该段横向位移 | 5 s 内 1.1–1.9 m | **56.5 s 累计 0.70 m** |
| 指令 roll | −7…−11.5°（方向错） | +0.6…+4.7°，稳态约 +2.1° |
| `dvy/dt ÷ ay` | **−1.1**（正反馈） | **+0.55**（正确的负反馈） |

稳态 `ay ≈ +0.35 m/s²`，正好等于此前测到的常值横向扰动 —— 增量积分器把这
个扰动完整吃掉，剩余速度误差降到噪声量级（≈0.04 m/s）。`pulse_tilt=8°`
下稳态脉冲约 1628 µs，即飞控侧约 +2.1° 倾角，与实际需要的 g·sin(2°) 一致。

### 5.2 垂直速度环

默认也是增量式（`--vertical-pid incremental`）：

```text
vz_des = throttle_stick × 0.8

t_cmd += Kp_z·(e − e_prev) + Ki_z·e·dt         // e = vz_des − vz_meas
t_cmd  = clamp(t_cmd, throttle_min − hover, throttle_max − hover)
throttle = clamp(hover_throttle + t_cmd, throttle_min, throttle_max)
```

位置式（`--vertical-pid positional`）保留用于 A/B：

```text
throttle = clamp(hover_throttle + Kp_z·e + Ki_z·∫e, throttle_min, throttle_max)
```

参数：`Kp_z = 0.15`（`--kp-vertical`）、`Ki_z = 0.12 /s`（`--ki-vertical`）、
`hover_throttle` 由 `--hover-throttle` 给出（0.535）、输出限幅 `[0.1, 0.9]`。

**为什么保留 `hover_throttle` 前馈**：增量式累积的是一个"油门偏置"而不是绝对
油门。若从 0 开始积，进入接管的瞬间会掉高度。`hover_throttle` 作为基准，
`t_cmd` 从 0 起，等价于"以标定悬停油门为起点学习所需的修正量"。

**为什么必须冻结**：ToF 无效时垂直速度只能来自 VIO，可能缓慢漂移。此时
`t_cmd` 停止积分（只保留比例对误差变化的响应），避免对着一个漂移的观测值
把油门一路积到限幅。ToF 恢复后继续积分。

**2026-11-22 的动机**：该架次 56 s 接管里，飞行员几乎全程要求 0 爬升率，
但飞机从 2.25 m 沉到 0.31 m，稳定在 −0.10…−0.15 m/s，同时油门从 0.52
一路加到 0.57 仍压不住。用 `throttle`–`vz` 两点线性外推得到 vz=0 时的油门
为 **0.535**，与配置完全一致 —— 说明静态标定没错，缺的是积分：纯 P 只能以
"允许固定下沉速度"来换取那点额外油门，稳态误差 = 偏置 / (Kp·plant)。
实测 plant = −3.96 m/s per 1.0 throttle，`Kp_z·plant ≈ 0.99`，所以比例环
本身是合适的，加上 `Ki_z` 后稳态误差会被消掉。

其他：
- 中位 1500 = 0 爬升率；上限 ±0.8 m/s。
- ToF 高度 < `min_height` 时，若 `vz_des < 0`，强制置 0；ToF 无效时该保护不可用。
- `hover_throttle` 首飞前系留手动悬停 10–20 s 标定。

**2026-11-26 系留飞行的 1.5–2 Hz 抖动**：该架次稳态段油门在
`0.449 ± 0.037` 抖动，频谱主峰 `1.46–1.70 Hz`，ToF 高度同步有 ±1.3 cm 摆动。
关键是**同一架次的手飞段（未接管）也有同样的 1.6 Hz**，而且 VIO 的
`vio_vz`（不含 ToF）与 ToF 都看到它 —— 说明这是**机体/系留线的物理模态**，
不是垂直环自激。垂直环只是把它按 `Kp_z` 放大成油门动作
（实测 `Δthrottle/Δvz ≈ 0.25`，正好等于旧的 `Kp_z`）。

因此 `Kp_z` 从 0.25 降到 **0.15**：0.1 Hz 以下由积分主导，保持能力不变；
1.5–2 Hz 的反应降 40 %，油门抖动和电机负担随之下降。**物理摆动本身不会
被这个改动消除** —— 要验证这一点，下一次对比看 `tof_height` 的 1.6 Hz
分量是否基本不变、而 `throttle` 的 1.6 Hz 分量是否明显变小。

### 5.2.1 垂直观测链路（一维卡尔曼）与 2026-11-22 的掉高度

垂直速度由 `VerticalKalmanFilter`（`libflyrat/src/estimation/vertical_kalman.cpp`）
给出，**旧版 `VerticalCorrector` 已从仓库移除**：

```text
状态 x = [h, v]ᵀ        h = 离地高度, v = 爬升率（向上为正）

预测: h += v·dt
      P  = F P Fᵀ + Q      Q 由 --vertical-accel-noise 给出
量测: ToF 高度（--vertical-tof-sigma，默认 2 cm）
      y = z_tof − h,  K = P Hᵀ / (H P Hᵀ + R)
      x += K·y
```

要点：

- **速度由"高度实际怎么变"定义**，不是由某个增益乘位置残差凑出来的；
- 不消费 VIO 垂直速度 —— 实测它把下沉低估了 40%，接进来只能引入偏置；
- 卡方门限拒野值，连续被拒 1 s 后重锚定；
- ToF 丢失 0.2 s 内保持 valid、2 s 后置 invalid，控制器此时退回 VIO；
- 输出高度仍映射回 VIO 坐标系（`z = h − h0 + z0`），姿态流/轨迹不受影响。

离线验证（2026-11-22 架次，10 s 窗口积分位移 vs ToF 真值，单位 m）：

| 窗口 | Δh | **KF** | 旧 `fused_vz` |
|---|---:|---:|---:|
| 233–243 | −0.276 | **−0.266** | +0.158 |
| 243–253 | −0.101 | **−0.105** | −0.094 |
| 253–263 | +0.036 | **+0.036** | −0.084 |
| 263–273 | −0.178 | **−0.172** | −0.156 |
| 273–283 | −0.142 | **−0.163** | −0.174 |

误差从 0.43 m 降到 0.01–0.02 m。

### 5.2.2 旧链路的失效过程（历史）

油门环用的不是 VIO 原值，而是 `VerticalCorrector` 的输出：

```text
VIO vz ──► VerticalCorrector ──► corrected_vz ──► 增量油门 PID
                 │
                 └─ vz_out = vio_vz + kv·error + bias
                    error = ToF 高度 − (VIO 高度 + h0)
```

`--vertical-kv`（`kz`=0.25 同理）把**高度残差**直接注入**速度**。该架次实测：
常驻高度残差约 5 cm × kv 0.8 = **+0.04 m/s 的虚假爬升率**，而飞机实际正以
−0.04 m/s 下沉 —— 两者抵消后 `corrected_vz` 只剩 −0.01 m/s，油门环看不到
下沉，增量积分器几乎不积分，于是 20 s 内掉了 0.46 m（ToF 与 VIO 独立测量
一致）。

修正：`kv` 0.8 → **0.2**（虚假项缩到 1/4），`ki_vertical` 0.06 → **0.12**
（学习时间常数 4 s → 2 s）。

`bias_gain`（把常驻残差积分成速度偏置的状态）**保持关闭**。用同一架次数据
离线回放：开启 0.15 后 `vz_out` 与 ToF 微分之间的 rms 误差从 0.136 涨到
0.197 m/s、平均偏置 +0.139 m/s；加泄漏项只能回到不开启的水平。原因是这个
corrector 没有传播模型（融合高度不是由融合速度积分而来），常驻残差会把
bias 积到限幅。要用它，需要先把 vz→z 的预测补上。

### 5.3 偏航与 AUX

- yaw 直通 raw，首版不限制偏航角速率。
- AUX 直通 raw。
- 输出 16 通道；只有 AETR 被 MSP override 覆盖，AUX 仍由接收机控制。

### 5.4 HOLD 定高

- VIO 无效、ToF 有效：回平、零偏航，用 ToF 高度做定高。
  - ToF 高度低通；垂直速度由高度差分低通得到。
  - 外环 `vz_des = clamp(Kp_alt·(z_target - z_tof), ±0.5)`，再进入垂直速度环。
  - ToF 倾斜补偿使用飞控 `MSP_ATTITUDE` 的 roll/pitch。
- VIO 无效、ToF 无效：回平、零偏航，固定 `hover_throttle`。
- HOLD 进入时捕获当前 ToF 高度作为 `z_target`。
- HOLD 中 ToF 失效：固定悬停；ToF 恢复：恢复定高，但速度模式仍锁存。

## 6. 状态机

| 状态 | 进入条件 | 输出 | 退出 |
|---|---|---|---|
| `MANUAL` | AUX4 低 / 未解锁 / control 关闭 | 不发 RC | 条件满足 → `WAIT` |
| `WAIT` | active && valid && armed，VIO 就绪 | 不发 RC，保持手动 | 0.5 s 且（`full` 时油门回中）→ `RAMP` |
| `RAMP` | 进入条件满足 | raw AETR → 计算值，0.5–1 s 渐变 | 完成 → `VELOCITY`；失效 → `HOLD` |
| `VELOCITY` | 渐变完成 | 正常速度控制 | VIO 失效 >200 ms 或 243 invalid >100 ms → `HOLD` |
| `HOLD` | 上述失效 | 回平、零偏航；ToF 有效定高，否则固定悬停 | AUX4 关 → `MANUAL`；锁存，需关再开 |

补充：

- `WAIT` 不发 RC 时，飞控继续使用接收机 AETR；用户仍可手动飞行。
- `full` 阶段进入门控：油门杆必须在 `1500 ± 100 µs`（1400–1600）内才从
  `WAIT` 进入 `RAMP`。否则保持 `WAIT`、不覆写，避免油门杆在最低位时被
  解释为大下降率。`alt`/`forward` 的油门由控制器接管，不受此门控影响。
- AUX4 关闭时 `BOXMSPOVERRIDE` 立即失效，飞控立即回接收机；pilot 停止发送。
- `HOLD` 不响应杆量；VIO 恢复不自动恢复速度模式。
- `HOLD` 锁存，必须 AUX4 关闭再打开，且重新满足进入条件才恢复。
- 首版不实现 pilot 死亡后的固件兜底；飞控约 300 ms 后回接收机。

## 7. 失效矩阵

| VIO | ToF | 行为 |
|---|---|---|
| 有效 | 有效 | 正常速度控制，ToF 修正垂直速度 |
| 有效 | 无效 | 水平正常，垂直用 VIO `v_W.z`；ToF 恢复自动切回 |
| 无效 | 有效 | `HOLD`：回平 + ToF 定高；飞控姿态做倾斜补偿 |
| 无效 | 无效 | `HOLD`：回平 + 固定悬停油门 |
| 243 invalid >100 ms | — | `HOLD`，锁存 |
| pilot 死亡 | — | 飞控约 300 ms 后回接收机 |

## 8. 飞控配置

Phase 0A 只读备份，Phase 0B 修改。

已确认的当前基线：

- AUX4 高电平映射 `BOXMSPOVERRIDE`：`aux 4 50 3 1700 2100`。
- `msp_override_channels_mask=15`（AETR）。
- `msp_override_failsafe=OFF`。
- `msp_2_uart=UART1`，`msp_2_baud=921600`。

Phase 0B 已应用的配置（已保存并重启回读验证）：

```text
angle_limit = 20
aux 0 0 6 900 1700 0 0      # ARM，AUX7 低电平
aux 1 1 3 900 2100 0 0      # ANGLE 常开，AUX4 全范围
aux 2 0 0 900 900 0 0       # HORIZON 禁用
aux 3 0 0 900 900 0 0       # ALT HOLD 禁用
aux 4 50 3 1700 2100 0 0    # MSP OVERRIDE，AUX4 高电平
```

- `thr_mid=50`、`thr_expo=0`、rates ACTUAL 7/67/expo 0 未改。
- 保持 `msp_override_channels_mask=15`、`msp_override_failsafe=OFF`。
- 先手动解锁，再开 AUX4；确认 override 本身不触发
  `ARMING_DISABLED_MSP`。当前固件代码显示只有显式
  `MSP_SET_ARMING_DISABLED` 才会设置该标志，需台架复核。
- 备份和写入日志在 `/tmp/opencode/fc_backup/`。

## 9. 参数

已实现的 `flyrat_pilot` 参数：

```text
--control                         启用控制线程，默认关闭
--control-dry-run                 只计算并写 CSV，不发送 RC
--control-stage alt|forward|full  分阶段验证，默认 alt
--hover-throttle X                归一化悬停油门 (0,1)，默认 0.5
--max-speed X                     水平最大速度，默认 1.0 m/s
--max-climb X                     垂直最大速度，默认 0.8 m/s
--max-tilt X                      最大倾角，默认 20°
--min-height X                    最低高度，默认 0.2 m
--pitch-sign S                    pitch 杆量方向，+1 或 -1，默认 +1
--roll-sign S                     roll 杆量方向，+1 或 -1，默认 +1
--control-log PATH                控制 CSV
--control-rate HZ                 控制线程频率，默认 50
--control-ignore-armed            仅拆桨台架：忽略 MSP armed
```

bringup 对应参数：`control:=true`、`control_stage:=`、`hover_throttle:=`、
`max_speed:=`、`max_climb:=`、`max_tilt:=`、`min_height:=`、
`pitch_sign:=`、`roll_sign:=`、`control_log:=`、`control_rate:=`、
`control_dry_run:=true`、`control_ignore_armed:=true`。

内部配置 `entry_throttle_deadband_us` 默认 100 µs，仅用于 `full` 阶段进入
门控；设为 0 可关闭。该参数暂不暴露为 CLI，避免台架误关闭安全门控。

控制 CSV 实际字段：

```text
time, mode, latched, msp_active, msp_valid, armed, vio_valid, yaw,
vx_world, vy_world, vx_heading, vy_heading,
vx_desired, vy_desired, vz_desired, vz_measured,
ax, ay, pitch_deg, roll_deg, throttle, yaw_pulse,
tof_valid, tof_height, hold_height
```

`time` 是设备 `steady_clock` 秒。`control.csv` 默认写在设备端
`--control-log` 指定路径，bringup 退出时自动拉到仓库 `control/`。

## 10. 实施阶段

### Phase 0A：只读备份与台架核查

- 导出 `diff all` 并保存到 `/tmp/opencode/fc_backup/`。
- 读取 `aux` 表、`angle_limit`、`thr_mid`、`thr_expo`、`rc_rate`、
  `super_rate`、`rc_expo`、`msp_override_channels_mask`、
  `msp_override_failsafe`、`msp_2_uart`、`msp_2_baud`。
- 确认 `MSP_STATUS` 的 `armed`、`msp_override`、`flight_mode_flags`。
- 确认 `MSP 243` 的 `raw/actual/active/valid` 字段和 500 ms 窗口。
- 拆桨、未解锁、USB 供电；不注入 RC、不改配置。

### Phase 0B：FC 配置

- 在 Phase 0A 备份完成后修改。
- 应用第 8 节的目标配置。
- 用 `aux` 表和 `MSP_STATUS.flight_mode_flags` 验证 ANGLE 常开。
- 记录修改后的 `diff all`，保存为新的基线。

### Phase 1：控制器与 pilot 集成（已完成）

已实现并通过 host 构建、控制器单测和 libflyrat 12 项测试；ARM 交叉编译通过。

新增：

- `flyrat_pilot/src/control/velocity_controller.{hpp,cpp}`：纯数学 Eigen，
  不依赖 OSQP/ROS。
- `flyrat_pilot/tests/test_velocity_controller.cpp`：host-only 测试。

修改：

- `flyrat_pilot/src/control/control_thread.{hpp,cpp}`：控制快照和 50 Hz
  控制线程（AUX4 互锁、ToF 姿态回退、CSV）。
- `flyrat_pilot/src/slam/msp_link.{hpp,cpp}`：MSP 轮询和 IMU/RC/状态/姿态回调。
- `flyrat_pilot/src/main.cpp`：参数、装配、退出 join。
- `flyrat_pilot/CMakeLists.txt`：控制源文件、host-only 测试 target。
- `.script/bringup.sh`：控制参数、控制 CSV 拉取。
- `flyrat_pilot/README.md`、`docs/agent/build_and_run.md`、
  `docs/agent/status/project_status.md`。

### Phase 2：无桨 HIL

台架 dry-run 已完成：`control_dry_run:=true`、`--control-ignore-armed`，
ALT 阶段进入 `velocity` 并输出约 0.5 油门；FULL 阶段在油门 880 µs 时停在
`wait`，确认低油门不会进入速度模式。全程未发送 `MSP_SET_RAW_RC`。

台架 HIL 已完成（拆桨、动力电断开、未解锁）：

- AUX4 高后 MSP 243 `active=1 valid=1`；`raw` 始终是接收机杆量，`actual`
  跟随控制输出。FULL 阶段进入 `velocity`，油门约 1549 µs。
- 右摇杆前推：`vx_desired` 最大 0.474 m/s，`pitch_deg` 最大 3.09°，
  `actual[1]` 到 1522，pitch 方向正确。
- 横滚：`vy_desired` 最大 0.446 m/s，`roll_deg` 最大 2.81°，`actual[0]`
  到 1570，roll 方向正确。
- 油门推高：`vz_desired` 最大 0.469 m/s，控制器油门到 0.697，方向正确。
- AUX4 拨低后 CSV 立即回到 `manual`，主机探针确认 `MSP_RC` 全回 1500。
- 单独停发测试：停止 `MSP_SET_RAW_RC` 后约 305–318 ms，`actual` 回接收机值，
  与固件 300 ms 新鲜窗口一致。
- 线程异常保护已加：camera/replay/control 线程内部捕获异常，主线程用
  RAII guard 在栈展开时停止并 join，避免 `std::terminate` 掩盖原始错误。

2026-11-14 分级台架复验（拆桨、动力电断开、不 arm、`--control-ignore-armed`，
MSP 只做 override 输出；25 fps MPP + ToF）：

- `alt`：`manual → wait 0.5 s → ramp 0.82 s → velocity 17.6 s`；override
  880/880 行有效，`armed=0`、无 latched；油门目标均值 0.5309（1531 µs），
  243 `actual` 经 0.8 s 由 1500 渐变到 1533；定高目标 0.735 m，误差
  −9…+11 mm、均值 3 mm；pitch/roll 恒 0.000°；VIO 最长断点 0.06 s，
  未误入 HOLD。
- `forward`：三轮满杆前推，`vx_desired=0.81`、pitch +4.6°，`vy_desired`
  与 roll 恒 0，无横移串扰。
- `full`（`ki_horizontal = 0.3` 时复测，用于标定条件积分）：单轴横滚满杆 `vy_desired=+0.81`、
  roll +3.82°、`vx_desired=0`、pitch +0.03°；单轴前推 `vx_desired=+0.78`、
  pitch +3.7–3.8°、roll +0.02–0.10°；右上斜向两轴同时到 3.7–3.8°。
  限幅逐轴施加，对角总倾角可达 √2×3.9°=5.5°（比例项满杆），仍远低于
  FC `angle_limit=20`。
- `full` 偏航行直通：`yaw_pulse` 1500→1919 保持约 4 s 后回落 1500。
- `full` 阶段无定高（`hold_height=0`），油门杆即爬升率指令：
  `vz_desired=0.33` 时油门输出 0.627，方向正确。
- 摇杆归一化按 1500±500 µs，而接收机满舵约 1919 µs（与 FC
  `min_check=1085`/`max_check=1912` 一致），因此满杆只得到
  `vx_desired=0.838`：实际最大速度 0.84 m/s、最大倾角 4.8°。偏保守，
  暂不做端点归一化，留待 Phase 3 看实际控制余量。
- 条件积分台架复核（`ki = 0.3`）：连续三轮杆量后松杆保持 7.5 s，pitch 残差 +0.16°、
  roll +0.10°（此前 0.87°/0.88°），且不再随保持时间增长。残余来自误差
  穿越 `0.25 m/s` 门限的瞬间仍会计入少量积分，量级仅 `ki×0.03`，可接受。
- 低空（ToF 约 0.09 m）时 VIO 质量下降：出现逐帧 `tracking/recently_lost`
  抖动（CSV 中 `vio_valid` 交替），状态机在 `manual/wait` 间来回跳，未进
  速度环；同期 yaw 估计漂移约 0.5°/s。抬高到 0.5–1.5 m 且场景有纹理时
  VIO 稳定（`alt`/`forward` 两次运行 `vio_valid` 均 >99%）。
- 0.74 m 高度的 `full` 复测里 `state` 仍 99% 为 `tracking`，但
  `result.pose.valid` 仅 63%（1190 帧中 440 帧无效），导致 CSV 的
  `vio_valid` 以相机帧率（约 24 次/s）在 0/1 间跳。控制侧因此有约
  40% 的采样沿用上一帧速度，因间隔均 <0.1 s 而未触发 0.2 s HOLD，
  进入速度环与保持均正常。若首飞时该比例仍高，可考虑在 VIO 发布端
  对最近一帧有效位姿做短时外推/保持，而不是立刻置 `vio_valid=0`。

台架失效注入与限幅遍历已完成（临时合成 `v_W/ψ/ToF/RX` 输入，注入代码未提交）：

- 倾角实际到 5.82°（由 `max_accel_mps2=1.0` 决定，20° 未触达；FC 的
  `angle_limit=20` 作为第二层保护）；水平 1.0 m/s、垂直 ±0.8 m/s 限幅生效。
- 最低高度 0.2 m 时下降指令被阻断；ToF 掉线后油门升到 0.655（退化到 `v_W.z`）。
- VIO 断流 0.2 s 进 HOLD 并锁存，恢复后不自动退出；RAMP 中 RX 掉线直接进
  HOLD，不会进入 VELOCITY。
- ~~已知偏差：水平积分无泄漏~~ ~~已改为条件积分（2026-11-14）~~ 2026-11-14
  起**默认关闭全部积分项**（`ki_horizontal = ki_vertical = 0`）：首次飞行
  前只保留 PID 的比例项，避免误差累计。积分器代码与条件积分门限
  （`|e| < horizontal_integral_error_mps`，默认 0.25 m/s）保留但不再累加，
  待飞行数据确认确有稳态误差后再逐轴启用。此前的问题链：原 `ki = 0.3`、
  `limit = 0.5` 时饱和后常驻 `ki×limit = 0.15 m/s²`，即约 0.87° 倾角，
  台架满杆 4 s 松杆后 20 s 以上不衰减（台架无速度反馈，误差恒 0）。
- 输出始终有三层硬限幅，积分不会把指令放到物理限幅之外：加速度
  `max_accel_mps2 = 1.0` → 倾角约 5.8°，再由 `max_tilt_deg = 20` 和
  FC `angle_limit = 20` 兜底；油门限制在 `throttle_min/max = 0.1/0.9`。

### Phase 3：系留飞行

1. 标定 `hover_throttle`：~~待黑盒~~ 2026-11-14 已由 MSP RC 杆量确认：
   悬停时接收机油门约 1535 µs（该通道量程 1085/1500/1912），即
   `hover_throttle = 0.535`，已作为台架 HIL 与默认值使用。首次系留飞行后
   仍建议用一次 blackbox 记录交叉验证（取稳定窗口 `rcCommand[3]` 均值，
   按 `hover_throttle = (mean_us - 1000) / 1000` 换算；pilot 油门映射是
   `1000 + 1000 * throttle`，FC `thr_mid=50`、`thr_expo=0` 时为线性）。
   窗口要求高度变化 < 0.3 m、油门抖动 < ±20 µs。
2. `alt`：只回平 + 定高，不响应水平速度。
3. `forward`：只允许前向速度，0.3 m/s 步进。
4. `full`：完整速度保持，含横移和偏航。
5. 验收：定高误差 <0.2 m、无持续振荡、手动接管正常、无异常偏航。

#### 3.1 飞行前置检查（缺一不可）

- 装桨、电池固定；桨叶方向与电机顺序按机架复核。
- 系留：单点系留绳接到机架重心附近，绳长 ≤1.5 m，地面端固定。
  绳长要短于场地的可用净高与水平净距，绳不能缠桨。
- 场地：地面有纹理（VIO 需要），净高 ≥2.5 m，机身周围 2 m 无人；
  ToF 正下方为硬质平面，避免强反光/透明地砖。
- 飞手站在侧面，AUX4 开关随时可拨低；另有一人负责断电/灭火。
- 飞控 blackbox 已开启（本次用于交叉验证悬停油门）。
- 电池电压按组前测，低于阈值不飞。

#### 3.2 地面检查（装桨前做完）

```c
# 主机侧只读核对（AUX4 低）
msp_check /dev/ttyACM0 115200 3 50     # armed=0 override=0 flags=0x2
```
- 确认 `angle_limit=20`、`thr_mid=50`、`thr_expo=0`、`msp_override_channels_mask=15`。
- 确认 AUX4 = `AUX 4 50 1700 2100`（box 永久 ID 50 = MSP OVERRIDE）。
- 设备端：`md5sum /tmp/flyrat_pilot` 与 `build/arm/flyrat_pilot` 一致；
  `/tmp/flyrat/config/{camera,imu}.yaml` 存在。
- 先做一次无桨 dry-run：AUX4 高 → CSV 应出现 `wait→ramp→velocity`，
  AUX4 低 → 立即 `manual`。

#### 3.3 启动命令（设备端）

```bash
# 系留飞行：不加 --control-ignore-armed，必须真实解锁才会接管
/tmp/flyrat_pilot \
  --camera-config /tmp/flyrat/config/camera.yaml \
  --imu-config /tmp/flyrat/config/imu.yaml \
  --msp-device /dev/ttyS3 --camera-device /dev/video10 \
  --fps 25 --decode mpp --tof --control \
  --control-stage alt --hover-throttle 0.535 \
  --control-log /tmp/control_flight.csv \
  --trajectory /tmp/flight.tum
```

#### 3.4 分级流程

1. **手动起飞**：AUX4 低，pilot 处于 `manual`（不发 MSP RC，杆量直通）。
   手飞到 0.8–1.0 m 稳定悬停，油门回中位附近。
2. **alt**：拨高 AUX4。约 0.5 s 后进 `wait`，再 0.8 s 渐变到 `velocity`；
   观察飞机是否自行稳住高度、水平姿态回平。此时油门与俯仰/横滚杆量被接管，
   手动升降要拨低 AUX4 才能拿回。
3. **forward**：落地后把 `--control-stage` 改成 `forward` 重启 pilot，
   起飞后拨高 AUX4，按 0.3 m/s 步进推拉俯仰杆（约 1 s 一档），
   观察 `vx_heading` 是否跟随 `vx_desired`、松杆后是否平稳减速。
4. **full**：同样重启换成 `full`，加横滚与偏航。`full` 阶段没有定高，
   油门杆直接是爬升率指令，飞手必须自己保持高度。

#### 3.5 中止与接管

- 任何时候拨低 AUX4：立即回 `manual`，`send_rc=false`，杆量直通。
- 出现以下任一情况立即拨低 AUX4 并手动接管：持续振荡、越飞越远、
  高度不可控、VIO 报 `recently_lost` 超过 1 s、飞机朝人/墙漂移。
- VIO 或 243 断流超过 0.2/0.1 s 会进 latched HOLD：水平回平 + 定高。
  此时拨低再拨高 AUX4 会重新走 `wait→ramp`，不会自动恢复。
- pilot 进程崩溃 → FC 约 300 ms 后回接收机值，飞机按 ANGLE 模式响应手杆。

#### 3.6 落地后

- 断电后再拔设备，避免 ToF 异常。
- 拉取 `/tmp/control_flight.csv`、`/tmp/flight.tum` 与飞控 blackbox：
  ```bash
  adb pull /tmp/control_flight.csv /tmp/opencode/
  adb pull /tmp/flight.tum /tmp/opencode/
  ```
- blackbox 解码后取稳定悬停窗口 `rcCommand[3]` 均值，复核 `hover_throttle`。
- 用 `control_flight.csv` 复盘：`mode` 时间线、定高误差、`vx/vy_heading`
  跟随误差、`msp_valid`/`vio_valid` 断点、倾角是否触限。


### Phase 4：全速度环与收尾

- 阶跃、制动、扰动、失效注入、续航测试。
- 调参并记录。
- 更新文档和状态。
- 本地提交，不 push。

## 11. 验收标准

- host/ARM 构建通过；libflyrat 现有 12 项测试通过；新增控制器测试通过。
- Phase 2：覆写、300 ms 回退、AUX4 关、失效锁存、渐变、限幅全部通过。
- Phase 3：定高误差 <0.2 m；速度阶跃无持续振荡；手动接管无突跳。
- Phase 4：记录完整控制 CSV 和飞行日志，参数可复现。

## 12. 风险与限制

1. **pilot 死亡 → 300 ms 后回接收机**：用户杆量会直接变成 ANGLE 指令。
   首版靠 20° 倾角、1.0 m/s 限速和安全飞手控制；后续固件做 MSP 超时
   回平+保持油门。
2. **VIO yaw 漂移**：速度方向会缓慢旋转；这是速度保持，不是定点/航向保持。
3. **ToF 飞行中受桨流、倾斜、遮挡**：ToF 无效时退化到 VIO `v_W.z`；
   0.2 m 最低高度保护只在 ToF 有效时成立。
4. **CPU/链路负载**：当前 25 fps 平均 134% CPU；新增 50 Hz RC、
   10 Hz STATUS、25–50 Hz ATTITUDE 后需复测。
5. **飞控姿态回退延迟**：`MSP_ATTITUDE` 只用于 HOLD 的 ToF 倾斜补偿，
   不进入姿态内环。
6. **VIO/ToF 只在台架静态、升降验证过**：飞行倾斜、桨流、遮挡、
   长时间漂移需在 Phase 3/4 验证。

## 13. 待现场确认（Phase 3 前）

Phase 2 台架 HIL 已确认：FC 的 `angle_limit=20`、`thr_mid=50`、`thr_expo=0`、
rates 与 `aux` 规则回读值；拆桨未解锁时 override 不触发 `ARMING_DISABLED_MSP`；
`MSP 243` 的 `raw/actual` 行为与停发约 305–318 ms 回接收机；`MSP_ATTITUDE`
的速率与符号；50 Hz `MSP_SET_RAW_RC` 的 ACK 与延迟（飞行中需复测负载）。

仍待确认：

- 系留悬停的 `hover_throttle` 已于 2026-11-14 由飞手按 MSP 通道量程
  （低位 1085、高位 1912、中点 1500）确认：悬停油门 1535 µs，即
  `hover_throttle = 0.535`。
- ~~水平积分饱和后的常驻倾角是否在 Phase 3 前改为条件积分~~ 已改为条件
  积分并进一步在首飞前**默认关闭全部积分项**（`ki = 0`，见 Phase 2 说明）；
  是否重新启用取决于首飞实测的稳态速度误差。

## 14. 变更记录

- 2026-11-13：计划确认并落文档；水平速度误差从 body frame 改为 heading frame；
  确定 ANGLE 常开、失效锁存、飞控姿态回退、0.2 m 最低高度。
- 2026-11-13：Phase 0B 配置已写入并持久化；Phase 1 控制器、pilot 控制线程、
  bringup 参数和 host 单测已实现；host/ARM 构建和 libflyrat 12 项测试通过。
  `--pitch-sign` / `--roll-sign` 用于台架标定输出方向。
- 2026-11-14：无桨 HIL 通过（AUX4 override、方向、停发回退、AUX4 关闭回 manual）。
  针对 `--decode mpp` 下 `SchurvinsBackend::track` 的 `left ImageView` 栈损坏
  做了两项结构性修复：`ImageView` 改为按值传参（估计器持有自己的几何快照），
  并修正 raw-RC 回调对块作用域 `last_raw_rc_log` 的悬空引用捕获。修复后
  MPP + ToF 台架运行未再复现该损坏。
- 2026-11-14：台架失效注入与限幅遍历完成（临时合成输入，未提交）：限幅、
  最低高度、ToF/VIO/RX 失效锁存与渐变全部符合预期；记录水平积分无泄漏的
  已知偏差。Phase 3 第 1 步改为飞手手动悬停 + 飞控 blackbox 标定。
- 2026-11-14：`MSP_STATUS` 的 flag 位改为按 `MSP_BOXIDS` 顺序解码（握手缓存
  映射，重连刷新），`msp_override` 不再恒为 0。
- 2026-11-14：`alt` / `forward` / `full` 三级台架复验通过；定高误差 ≤11 mm，
  水平/横移/偏航通道无串扰；量化摇杆端点导致的 0.84 倍行程和一个
  0.15 m/s² 的积分饱和残余。
- 2026-11-14：悬停油门由飞手确认 1535 µs（`hover_throttle=0.535`，按 MSP
  通道量程 1085/1500/1912 折算）；水平两轴改为条件积分
  （`|e|<0.25 m/s` 才积分），单测覆盖“大误差不积分”和“小误差仍积分”。
- 2026-11-14：条件积分在 `full` 台架复测中生效：单轴 roll +3.82°、
  pitch +3.7–3.8°，两轴互不串扰；松杆保持 7.5 s 后残差仅 pitch +0.16°、
  roll +0.10°（改前 0.87°）。同次运行确认低空之外的高处 `pose.valid`
  仍只有约 63%，CSV `vio_valid` 会以相机帧率跳变，但未触发 HOLD。
- 2026-11-14：按飞手要求，飞行验证前**默认关闭水平与垂直积分**
  （`ki_horizontal = ki_vertical = 0`），只保留比例项；积分器与条件积分
  门限代码保留，`ki = 0` 时不再累加。新增单测 `testDefaultConfigHasNoIntegral`
  断言默认增益与比例输出；原两个条件积分单测改为显式设置 `ki = 0.3`。

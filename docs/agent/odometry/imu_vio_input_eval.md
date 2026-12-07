# 送入 VIO 的 IMU 数据：链路核对与离线评估

本文回答两个问题：

1. 录制（bag）、Foxglove 转发（`/flyrat/sensors/imu`）、真正送入 VIO 的
   IMU，三者是不是同一份数据？
2. 如何离线评估一份录制里的 IMU 是否"像"送入 VIO 的那份——采样完整性、
   窗口覆盖、零偏、频谱、az 区间占用。

工具：`flyrat_pilot/tools/evaluate_imu_vio.py`（只依赖 numpy）。
[`../reports/vio_divergence_20261121.md`](../reports/vio_divergence_20261121.md) 里的历史飞行复盘用的是同一套统计口径。

## 1. 结论

- **bag 里的 IMU 就是送入 VIO 的那一份**：`msp_link.cpp` 对每条 MSP 回包只做
  一次 `convertImuSample()`，同一个 `ImuSample` 对象既 `bag->writeImu()` 也
  `imu_buffer.push()`。不存在"录一套、算一套"。
- **`/flyrat/sensors/imu` 与 VIO 输入有且只有两处差异**：
  - bridge 只做 `raw / acc_lsb_per_g * g` 与 `raw / gyro_lsb_per_dps * π/180`，
    **不做 Kalibr 的尺度/非正交矩阵**，因此实时值比 VIO 输入大约 **+0.49%`；
  - bridge 时间戳没有 `imu_time_offset = 5.105770 ms`，比 VIO 输入晚 5.1 ms。
  - 这两点都只能造成 0.5% 量级和毫秒级的差别，**不可能产生 az 6～14 的
    ±4 m/s² 振荡**。
- **帧窗口是重叠的，但后端会去重**：相邻帧的 IMU 窗口按 `imu_lookahead`
  重叠约 10 ms（约 2 条），`openvins_backend`（以及历史版本的 `schurvins_backend`）用
  `s.timestamp <= last_imu_ts` 丢弃重复，积分流连续、每条样本
  恰好使用一次。历史 504 s 飞行包里 25 170 条被"重复提供"、238 条"从未提供"，
  但积分流只少 238 条（0.24%）。
- **现有录制里没有"40 s 以上 az 在 6～14 高频振荡"**：所有 40 s 级别的
  [6,14] 连续段都是静止段（az 稳定在 9.7，std ~0.01），振荡幅度在
  0.001～0.01 m/s² 量级。该现象要么来自未录制的实时运行，要么是显示/量程
  问题。

## 2. 数据链路

```
                                       ┌─ bag->writeImu(converted)      → sensor_bag.bin
MSP 回包 ──► ImuSample(raw counts) ──►─┤
                                       ├─ imu_buffer.push(converted)   → pipeline → VIO
                                       └─ telemetry->publishImu(raw)   → pose_stream(TCP)
                                                                          ↓
                                                              pilot_bridge → /flyrat/sensors/imu
```

要点：

- IMU 时间戳是 **MSP 回包的到达时间**（`libflyrat/src/msp_interact.cpp`
  的 `handle_frame()` 里 `Clock::now()`），不是设备时间戳。因此 dt 抖动、
  偶发长间隔反映的是串口/MSP 链路，而不是 IMU 本身。
- `convertImuSample()`（`libflyrat/src/slam/imu_converter.cpp`）：
  `acc = raw/acc_lsb_per_g*g`、`gyro = raw/gyro_lsb_per_dps*π/180`，
  再乘 Kalibr 的 `acc_M⁻¹`、`gyr_M⁻¹`，并做陀螺的加速度耦合补偿
  （`gyr_A`、`gyr_C`），最后 `t = device_time - time_offset`。
- 遥控/桥接方向传的是 **raw int16 计数**，所以标定只在 pilot 侧发生一次。

## 3. 代码位置

| 环节 | 文件 | 关键行 |
|---|---|---|
| MSP 回调、写 bag、发遥测 | `flyrat_pilot/src/slam/msp_link.cpp` | 55 `convertImuSample`、58 `writeImu`、61 `publishImu` |
| IMU 到达时间戳 | `libflyrat/src/msp_interact.cpp` | `handle_frame()` 的 `Clock::now()` |
| 标定/去偏 | `flyrat_pilot/src/slam/imu_converter.cpp` | `convertImuSample()` |
| 缓冲 | `flyrat_pilot/src/core/imu_buffer.cpp` | `push`（丢弃落后 5 s 的样本）、`collect(begin,end]`、`waitFor` |
| 每帧窗口 | `flyrat_pilot/src/pipeline/pipeline_loop.cpp` | `end=stamp+lookahead`、`begin=stamp-history` |
| 后端去重 | `libflyrat/src/odometry/openvins_backend.cpp` | `if (!std::isfinite(s.timestamp) || s.timestamp <= last_imu_ts) continue;` |
| 桥接换算 | `flyrat_play/ros2_ws/src/flyrat_pilot_bridge/src/pilot_bridge_node.cpp` | `publishImu()` |

## 4. 三者等价性

| 属性 | bag | VIO 输入 | `/flyrat/sensors/imu` |
|---|---|---|---|
| 原始计数 | 已转换 | 已转换 | 未转换（pilot 发 raw） |
| 单位 | m/s²、rad/s | m/s²、rad/s | m/s²、rad/s（bridge 换算） |
| Kalibr 尺度/非正交 | 有 | 有 | **无** |
| 陀螺加速度耦合补偿 | 有 | 有 | **无** |
| 时间戳 | 设备时间 − 5.105 ms | 同 bag | MSP 到达时间，无偏移 |
| 采样率 | 200 Hz | 200 Hz（去重后连续） | 200 Hz（TCP 转发，实际约 184 Hz/秒收到） |
| 数值一致性 | — | 与 bag 相同 | 幅值约 **+0.49%**，时间晚 5.1 ms |

0.49% 来自 Kalibr `acc_M` 对角线约 1.0044（VIO 侧把幅值放大 0.44%），
与实测 `bridge-vs-VIO +0.493%` 吻合。静止台架数据里 VIO 侧 `|a|` 比 g
低 0.5%～1.1%，其中约 0.4% 是标定矩阵贡献、其余是传感器本身的零偏。

## 5. 窗口、重叠与去重

- 每帧取 `(last_frame_stamp, frame_stamp + 10 ms]`；首帧取
  `(stamp − 100 ms, stamp + 10 ms]`。
- 相邻窗口重叠 10 ms ⇒ 边界处约 2 条样本被提供两次。历史 504 s 包里共
  25 170 条（24.9%）；因为 `openvins_backend` 按时间戳严格去重，**不会重复积分**。
- 反向的问题也存在：若某帧的 `stamp + 10 ms` 之前没有新样本（流水线抖动），
  该帧会拿到 0 条或很少的样本（工具报 `windows<90%`）。504 s 包里
  `<90%` 3 帧、`<50%` 1 帧，可接受。
- 采样"从未提供"的 238 条，基本都是每个窗口末端之后、下一窗口起点之前的
  边界样本，对积分影响可忽略（0.24%）。

## 6. 工具用法

```bash
# 直接读 bag（文件、目录或 stdin）
python3 flyrat_pilot/tools/evaluate_imu_vio.py flyrat_bags/20261113_tof_velocity/static_75cm
python3 flyrat_pilot/tools/evaluate_imu_vio.py /tmp/opencode/flight/sensor_bag.bin \
        --json /tmp/opencode/flight/flight_imu_vio.json

# 板上实时取流，不在板上落盘（板子没有 python3）
adb exec-out cat /userdata/flyrat/raw/<dir>/sensor_bag.bin \
  | python3 flyrat_pilot/tools/evaluate_imu_vio.py - --imu-config flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml
```

主要参数：`--history`（默认 0.1）、`--lookahead`（默认 0.01）、
`--static-len`（默认 5 s）、`--json`、`--imu-config`。

输出字段：

| 字段 | 含义 |
|---|---|
| `records` | 各类记录条数（camera/imu/tof/pose） |
| `imu dt p50/p95/p99/max`、`gaps>20ms` | 采样完整性与链路抖动 |
| `offered/frame`、`new/frame` | 每帧窗口提供的样本数、其中新样本数 |
| `windows<90%/<50%` | 窗口覆盖不足的帧占比 |
| `offered twice`、`never offered` | 重叠重复数、从未进入任何窗口的样本数 |
| `integrated stream` | 去重后实际送入后端的样本数与等效采样率 |
| `static` | 最低运动 5 s 窗口的 `|a|`、噪声、陀螺零偏 |
| `az spectrum` / `az band rms` | 2–95 Hz 峰值与分频段 RMS |
| `az band` | 落在 [6,14] 的比例、最长连续段、每秒统计 |

## 7. 判读指南

- **看均值，不只看波形**。`|a|` 相对 g 的偏差决定 VIO 的纵向漂移：
  −1% 已经足以在 200 s 内积出米级误差；−4.6% 就是上次发散的直接原因。
- **区分"处在该区间"和"在该区间振荡"**。静止时 az ≈ 9.7 天然落在 [6,14]，
  这不叫振荡。判断振荡要看：
  - 每秒 `std`（健康静止 0.005–0.04，冲击段 >1）；
  - 每秒 `ptp`（峰峰值）与 zero-crossing 次数；
  - 分频段 RMS，特别是 20–95 Hz 是否抬升（桨/电机振动会在这里出现）。
- **高频大幅振荡会伴随振动整流**：如果 20–95 Hz RMS 明显升高而均值仍接近 g，
  说明振动被滤掉了；如果均值同时偏低，说明整流已经污染了直流量。
- **对照 `--imu-config`**：`bridge-vs-VIO` 应稳定在 +0.5% 左右；偏离说明
  bridge 的量程参数（`acc_lsb_per_g`、`gyro_lsb_per_dps`）配置错了。

## 8. 已验证结果

| 数据 | 时长 | IMU | dt max | 静止 \|a\| | bridge-vs-VIO | az 在 [6,14] | 最长连续段 |
|---|---:|---:|---:|---:|---:|---:|---|
| 504 s 飞行包（本地） | 504.8 s | 100 947 @199.99 Hz | 34.5 ms（1 次） | 9.6958（−1.13%） | +0.493% | 99.8% | 224.5 s，std 0.225 |
| 12:31 台架 | 176.3 s | 35 262 @199.97 Hz | 12.1 ms | 9.7565（−0.51%） | +0.492% | 98.5% | 51.7 s，std 0.014 |
| `static_75cm` | 61.3 s | 12 263 @200.01 Hz | — | 9.7718（+0.36%） | — | 100% | 61.3 s，std 0.036 |

结论一致：**静止段的 `|a|` 偏差都在 1% 量级（飞行包 −1.13%）**，
`az` 长时间停在 [6,14] 是因为均值 9.7，而不是因为振荡；这些段的
20–95 Hz RMS 都低于 0–5 Hz 段。

## 9. 案例：2026-11-21 悬停测试（az 6～14）

原始包 `/userdata/flyrat/raw/20261121_131724_3001/sensor_bag.bin`（1 116 s，
1.83 GB）前 1 040 s 全是等链路的静止段，裁剪后为
`flyrat_bags/20261121_131724_3001/flight_1040s.bin`（76.5 s，128 MB）。

| 区间 | az（m/s²） | 陀螺 RMS |
|---|---|---:|
| 静止 1 000–1 045 s | 9.75 ± 0.01～0.05 | 0.3–0.5 °/s |
| 起转 1 048–1 050 s | 9.2–9.7，std 开始上升 | 7–10 °/s |
| 飞行 1 050–1 084 s | **9.71 ± 1.36**，min 4.36，max 16.09 | 6–11 °/s |
| 落地冲击 1 085–1 086 s | 峰值 58.97，min −1.86 | 119 °/s |
| 落地后 1 087–1 116 s | 9.74 ± 0.02 | 0.3 °/s |

飞行段 **99.6% 的样本落在 [6,14]**，逐秒 min/max 基本贴着 6 和 14，
连续约 34 s——与用户描述的"40 秒以上 az 在 6～14 高频振荡"一致。
这不是显示问题：

- 逐秒 std 1.0–1.7 m/s²（静止段 0.01），峰峰值约 10 m/s²；
- 频谱是**宽带**的，不是单根桨叶线：1–5 Hz 0.43、5–10 0.48、10–20 0.59、
  20–50 合计约 0.62、50–95 合计约 0.60 m/s² RMS，约 42% 的方差在 20 Hz 以上；
- 80–95 Hz 的 RMS（0.43）高于 40–60 Hz（0.20–0.22），**谱线向 Nyquist 抬升**，
  是 200 Hz 采样下 >100 Hz 内容折叠（混叠）的典型特征，真实振动频率可能更高；
- 陀螺在 20–95 Hz 只有 0.02–0.03 °/s，说明机体没有明显转动，是沿 z 的平移振动；
- 幅值随电机起转（t≈9.5 s）在 0.5 s 内从 0.05 升到 0.9 m/s² RMS，落地后
  立刻回到 0.01——与动力系统强相关。

对照同一天那次 504 s 飞行：悬停段 az std 0.63，20–95 Hz 约 0.27 m/s² RMS；
本次分别是 1.36 和 0.88，**振动水平约 3 倍**。均值仍接近 g（−0.2%），
没有明显的振动整流偏置，因此这次振动主要抬高协方差，而不是制造纵向漂移。

结论：该现象是**真实存在的机体/安装振动**，需要检查桨的动平衡与损伤、
电机轴承、机架与 IMU 安装螺丝/减震；200 Hz 的 MSP 采样无法分辨真实频率，
要进一步定位应提高采样率（飞控 blackbox 或更高速的 IMU 读取）。

## 10. 局限

- 离线工具只看 IMU，不重跑 VIO；"是否送入 VIO"是代码路径核对的结果，
  不是端到端回放。
- 板上 bag 只保留最新 3 个（`record.sh` 策略），历史飞行包可能已被轮换；
  需要长期对比时应先调大保留数量。
- `distinct_dt=1686` 说明到达时间抖动明显（µs 级量化），这属于 MSP 链路
  特性；后端按时间戳积分，抖动只会改变数值积分的局部步长，不影响总量。

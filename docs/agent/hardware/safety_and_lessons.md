# 硬件安全红线与实战经验

最后更新：2026-12-26

本文档沉淀**已经造成或可能造成硬件损坏的操作**，以及开发/飞行中踩过的坑。凡涉及 **GEPRC TAKER G4 35A AIO / BETAFPV CUBE G4** 飞控配置、**Cubie A7Z / RK3566** 部署、动力电上电的改动，动手前先读第 1–3 节。

> 置信度约定：**[已证实]** = 有源码/日志/实测直接证据；**[推断]** = 与证据相符但未被数据直接证明，不得当作定论。

---

## 1. 事故复盘：2026-12-12 二飞后一路电调损坏

### 1.1 事实

- 二飞（`full` 模式，连续约 80 s，室内悬停为主，末段下降速度约 −1 m/s）结束后，准备三飞时发现电调损坏（具体是哪一路、什么现象未记录）。
- 飞控主控（STM32G474、ICM42605、DPS310、SPI Flash、USB）经 CLI `status` 复核均正常。
- 实机飞控读出的 `dshot_bidir = OFF`，而仓库基准配置 [`betafpv_g473_flyrat.txt`](../../../firmware/configs/betafpv_g473_flyrat.txt) 与更早 `2025.12.2` 黑匣子头（`dshot_bidir:1`）里都是 **ON**。`diff` 输出里不出现 `dshot_bidir`，因为 OFF 是默认值，**`diff` 看不到“少了什么”**。

### 1.2 已证实的机制

- Betaflight 在 `validateAndFixConfig()` 中：只要电机协议不是 DShot，就静默把 `useDshotTelemetry`（即 `dshot_bidir`）置为 `false`（子模块 `src/main/config/config.c:515-516`）。
- 我们在无桨 HIL 台架测试时使用 `set motor_pwm_protocol = DISABLED`（见 [`control/velocity_hold.md`](../control/velocity_hold.md) §4.2）。**[已证实]** 这一步会把 `dshot_bidir` 清零，之后改回 `DSHOT300` **不会**自动恢复。
- 后果：双向 DShot 回传（eRPM）关闭 → **RPM 滤波整体失效**，仅剩 1 个动态陷波（`dyn_notch_count = 1`, `dyn_notch_q = 500`）与陀螺低通。

### 1.3 未证实 / 不知道的

- **[推断]** 一飞、二飞是否全程运行在 `dshot_bidir = OFF` 下：与证据相符（恢复协议时没有重设该项），但没有该时段的配置快照。
- **[推断]** RPM 滤波失效 → D 项高频噪声增大 → 电调/电机发热，是否导致了烧毁：**没有数据支持或否定**。一飞悬停振动实测是干净的（`|a|_sd = 0.82–0.96 m/s²`），所以“噪声一定很大”并不成立。
- **根因未确认。** 同样可能的因素还有：电调本身质量/散热、二飞末段较快落地时桨叶触地或堵转、80 s 连续室内悬停散热差、焊点/供电问题。
- **没有黑匣子可查**：飞控 16 MB Flash 在 `2025.12.2` 旧固件阶段就已写满（见 §4），刷 `2025.12.6` 后的所有飞行均未被记录。RK3566 上二飞的 `sensor_bag.bin` 与 `control_*.csv` 又因无 RTC 文件名碰撞被截断（已用 `run_seq` 修复，见 §5.1），所以事故前后飞控侧的电流、电机输出、eRPM 均无记录。

### 1.4 结论

把 `dshot_bidir` 静默丢失当作**确定的配置缺陷**修复并防呆；但不要对外宣称它就是烧电调的原因。换件后首飞按 §3.3 做温升与黑匣子验证，用数据来判断。

---

## 2. 会损坏硬件或造成危险的操作清单

| # | 禁止/必须 | 原因 | 证据 |
|---|---|---|---|
| 1 | 切换 `motor_pwm_protocol`（含 `DISABLED`）后，**必须重新检查 `dshot_bidir`**，恢复为 `ON` | 非 DShot 协议会静默清零 `dshot_bidir`，恢复协议不会还原 | **[已证实]** 子模块 `config.c:515` |
| 2 | 改完任何飞控设置后，**用 `get` 逐项核对，不要只看 `diff`** | OFF 等默认值在 `diff` 中不可见 | §1.1 |
| 3 | 台架通电调试一律**先拆桨**；HIL 用 `motor_pwm_protocol = DISABLED` 做电机物理锁死，并在恢复后走 §3 清单 | 误触发 `MSP OVERRIDE` + 解锁会让电机真转 | 控制器 HIL 验收 |
| 4 | 动力电池**不要**在 DFU 刷写、`bl` 进入 bootloader、CLI `defaults`/`exit` 期间接入 | 飞控重启/复位期间电机输出状态不确定 | 通用规程 |
| 5 | 首次给新电调/新板上电：**限流电源或烟雾阻断器**，无桨查 4 路电机方向与双向 DShot 错误率 | 短路/反接在第一次上电就会烧 | 通用规程 |
| 6 | 新电调首飞只悬停 **20–30 s** 即落地，**手摸电机与电调温度** | 长时间悬停无前飞气流，散热最差 | §1 |
| 7 | **起飞前清空黑匣子**（`flash_erase`），降落后立即检查是否写满 | Betaflight 黑匣子写满即停，不会覆盖；写满后所有飞行均无记录 | §4 |
| 8 | 同一时刻只能有一个进程占用 `/dev/ttyS3`（MSP）、`/dev/video10`、`/dev/i2c-2` | 多进程抢占会导致 `EBUSY` 或 MSP 乱序；`flyrat_pilot` 运行中不要再启动 `sensor_forwarder`/`raw_recorder` | `build_and_run.md` §8 |
| 9 | 不要在多个硬件 UART 上同时开 MSP | `validateAndFixSerialConfig()` 会在重启后静默重置串口配置 | [`betafpv_g4_firmware.md`](betafpv_g4_firmware.md) §3 |
| 10 | 刷固件/改配置后，**不要拿未经验证的 `save` 后配置直接上桨**，必须重新走 §3 | 配置丢失是静默的 | §1 |

---

## 3. 配置变更后核验清单（每次刷固件 / 恢复协议 / 换飞控后必做）

仅 USB 供电、**拆桨、断开动力电**。`screen /dev/ttyACM0 115200` 或脚本发送 `#` 进入 CLI。

### 3.1 逐项 `get` 核对

| 命令 | 期望值 | 备注 |
|---|---|---|
| `get motor_pwm_protocol` | `DSHOT300` | `DISABLED` 仅限无桨 HIL |
| `get dshot_bidir` | **`ON`** | 见 §1，最容易漏 |
| `get motor_poles` | `12` | 影响 RPM 滤波换算（M1104 `9N12P`） |
| `get dyn_notch_count` / `get dyn_notch_q` | `1` / `500` | 配合 RPM 滤波抑制电机谐波噪声 |
| `get pid_process_denom` | `2` | 4 kHz PID |
| `get angle_limit` | `20` | 与控制器 `pulse_tilt_deg = 20` 配套 |
| `get roll_rc_rate` / `get roll_srate` / `get roll_expo` | `30` / `30` / `0` | 线性 ACTUAL 速率，俯仰同理 |
| `get serialrx_provider` | `SBUS` | |
| `get serialrx_halfduplex` | **`ON`** | TAKER G4 接收机焊在 `T2 / TX2 / PB3`，须开半双工（见 §5.5） |
| `get msp_override_channels_mask` | `15` | 仅 AETR |
| `get serial_update_rate_hz` | `500` | 否则 MSP IMU 封顶 100 Hz |
| `aux`（`diff` 中） | `aux 1 1 6 1300 1700`(ANGLE)、`aux 4 50 3 1700 2100`(MSP OVERRIDE) | |

最直接的办法：`diff all`，与当前基准配置 [`taker_g4_flyrat.txt`](../../../firmware/configs/taker_g4_flyrat.txt)（旧平台为 [`betafpv_g473_flyrat.txt`](../../../firmware/configs/betafpv_g473_flyrat.txt)）逐行对照，**确认 `set dshot_bidir = ON` 与 `set serialrx_halfduplex = ON` 存在**。

### 3.2 无桨通电确认

1. Betaflight Configurator → Motors 页（或 `status`）确认 4 路电机转速回传，**DShot 错误率接近 0%**；
2. `Arming disable flags` 无异常项；
3. 4 路电机方向、桨型（顺/逆）核对。

### 3.3 首飞

1. 起飞前 `flash_erase` 清黑匣子并确认 `used = 0`；
2. 系留/低空悬停 **20–30 s** 落地，手摸电机与电调温升；
3. 导出黑匣子，确认 `axisD` 噪声与基线接近（TAKER G4 + Bluejay 0.21.0 + M1104 实飞验证：`r0004`/`r0005` 开启 RPM 滤波 + 1× dyn notch `Q=500` 将 `443 Hz` 电机噪声压低 `>99.2%`，`axisD[0/1]` RMS 仅 **`2.38–2.94 / 2.26–2.78`**，悬停峰值 `9–10`，4 路 `eRPM` 0 丢包；旧 `2025.12.2` 日志 `axisD` std ≈ 4.5 / 5.9）、四路 `eRPM` 均衡后再放开长时间飞行。

---

## 4. Betaflight 黑匣子（板载 16 MB SPI Flash）

- **写满即停，不循环覆盖。** 本项目配置（`blackbox_sample_rate = 1/4`，4 kHz PID）实测约 **36 KB/s**，16 MB ≈ **7.7 分钟**飞行数据。每个飞行日开始前必须清空。
- 查询占用：MSP `MSP_DATAFLASH_SUMMARY (70)`，`used == total` 即已写满；CLI `flash_info`。
- 清空：CLI `flash_erase`，之后再查一次 `used` 确认为 0。
- 导出（MSPv2）：请求 `MSP_DATAFLASH_READ (71)`，载荷 `uint32 addr, uint16 size, uint8 allowCompression(=0)`；应答 `uint32 addr, uint16 size, uint8 isCompressed, data[]`。
  - 经 USB `/dev/ttyACM0`：实测约 **93 KB/s**（16 MB 约 3 分钟）；
  - **经 Cubie A7Z `/dev/ttyAS4 @ 500000`**：**单块读长必须 `<= 1024 B`**（`4096 B` / `2048 B` 会溢出 A7Z UART4 RX FIFO）；使用 `1024 B` 实测 **`28–30 KiB/s`、0 重试**，并支持按偏移地址增量导出（`r0004` 全量 6.48 MiB 与 `r0005` 增量 4.89 MiB 均 MD5 校验通过）。
- 切分：文件按 `H Product:Blackbox flight data recorder` 头部分隔，每个头对应一次解锁会话，再交给 `blackbox_decode`。
- `blackbox_decode` 来自 Betaflight `blackbox-tools`，需要自行编译；**不要依赖 `/tmp` 下的临时副本**（会随容器清理消失）。
- 一个易误判点：旧固件黑匣子里 `motorOutput:238,2047`、`motor[x]` 是 DShot 值（~48–2047），不是 0–1000。

---

## 5. 平台踩坑与经验

### 5.1 RK3566（TaiShanPi，Buildroot）

- **无 RTC**：冷启动时钟为 `2017-08-04 09:00:xx`，`chronyd` 同步后会向前跳到真实日期。
  - 日志/bag 文件名曾因此碰撞导致二飞数据被截断；现已由 `/userdata/flyrat/data/run_seq`（持久自增，文件名前缀 `r0001_`…）解决，见 [`.script/deploy_pilot_autostart.sh`](../../../.script/deploy_pilot_autostart.sh)。
  - 所有控制/管线时钟已改用单调时钟 `ClockMapper`，不受 `chronyd` 跳变影响（曾导致 `flyrat_pilot` 把所有帧判为过期而冻死）。
- **接 ADB 线可能导致整机重启**，起飞前后都不要依赖插拔 ADB；飞行时用 WiFi（`ssh flyrat`，`root@192.168.5.220`）。
- **WiFi 传大文件会卡死**（AP6212 TX 弱，`scp` 150 MB 停滞）：大 bag 用 ADB 拉取，WiFi 只做监控和小文件。
- 板上**没有 `python3`、busybox 没有 `nc`**：分析 bag 要么 ADB 拉回主机，要么交叉编译静态 C 小工具。
- 自启策略：`flyrat_pilot` 运行超过 60 s 后**不会被自动重启**（避免空中重启后重新接管 MSP）；仅 60 s 内的启动失败会重试 3 次。
- 服务器重启会终止主机侧 `foxglove_bridge` 与 `pilot_bridge_node`，回放前需手动重启。

### 5.2 Betaflight 固件行为

- `MSP 243`（`MSP_RAW_RC_ORIGINAL`）仅在 `AUX4`（`BOXMSPOVERRIDE`）拨高时才 `valid=1`；因此悬停油门学习只能放在接管前 `0.5 s` 的 `kWait` 窗口内。
- 线性 ANGLE 映射：`rc_rate == srate == 30`、`expo = 0`、`angle_limit = 20` 时，杆量 → 目标角为严格 1:1 线性；改任何一项都会破坏控制器的 `pulse_tilt_deg` 假设。
- 真实悬停油门（Cubie A7Z + TAKER G4 机架）实测 **`0.357–0.360`**，默认 `hover_throttle = 0.36`；旧 RK3566 + BETAFPV 机架为 `0.41–0.44`（默认 `0.43`），不要混用。

### 5.3 VIO / 估计

- 带桨飞行的加速度噪声远大于静态：`acc_noise_scale` 必须 **3.5**（1.5 会在激进动作时与 ToF 打架、锁死 ToF 更新进而发散；扫描 3.0–4.5 内最优）。
- 时间戳间隔 > 0.35 s 或 `|v| > 8 m/s` 会触发 `kLost` 自动复位，不要关闭。
- **混合垂直架构**：6-DoF OpenVINS 经温和门控 ToF EKF（`tof_sigma_m = 0.05 m`、`chi2 <= 6.635` + `tof_saw_step_jump` 守卫防止平地慢漂误重锚）维护主尺度与里程计/建图输出；垂直控制环在 `VerticalKalmanFilter` 健康时（`vertical_valid && !degraded && max_gyro <= 1.5`）使用其滤波 `z / vz` 消除原始 `vio_vz` 负偏与 EKF 锯齿抖动，异常时无扰切回 OpenVINS `z / vz`。

### 5.4 VL53L5CX ToF 量程（最大约 3.5–4 m）

- 驱动只接受 `target_status` 为 5/9 的区域；`project_tof_points()` 与 `extract_downward_height()` 的 `max_range_m = 3.5 m`，超出返回无效。
- 光流-ToF 测速辅助只在 `0.10–3.0 m` 使用。
- 高度超出量程时自动退化为纯 VIO + IMU，高度控制不受影响（垂直主源为 OpenVINS）。
- **已修复**：[`loop_mapper.cpp`](../../../libflyrat/src/mapping/loop_mapper.cpp) 中旧关键帧 `tof_valid == false` 时，回环 PnP 的地面高度已改为回退至 VIO `z` 高度（并随高度放宽射线深度上限），不再写死 `1.0 m`，已补充 `4.5 m` 无 ToF 回归单测。

### 5.5 Radxa Cubie A7Z + GEPRC TAKER G4 35A AIO（新平台踩坑与基线）

- **严禁 5V 反灌**：当动力电池经飞控 5V BEC 给 Cubie A7Z 40-Pin（Pin 2/4）供电时，**切勿同时往 USB-C 2.0 接入电脑/外部 5V**。调试飞控 USB（`/dev/ttyACM0`）接动力电前先拔掉 A7Z USB-C 线。
- **Allwinner A733 `uartclk = 24 MHz`（整数分频限制）**：请求 `921600` 会被圆整到 `750000`（18.6% 误差，通信静默失败）；Betaflight CLI 又将 MSP 波特率封顶在 `1000000`。**统一使用 `500000` baud**（A733 与 STM32G474 均为 0.000% 误差，实测 200.0 Hz / 0 校验错）。
- **OV9281 udev 节点漂移与元数据节点**：`0bda:3035` 同时产生采集节点（`:capture:`）和元数据节点（`:`），udev 规则必须带 `ATTR{index}=="0"`，否则 `/dev/flyrat_cam_down` 会被元数据节点覆盖导致 `VIDIOC_S_FMT: Invalid argument`。
- **双 VL53L5CX `LPn` 误接 `INT`**：若 `LPn` 脚实测浮在 ~0.4 V 且无法完成四态隔离，先核查是否误焊到了 `INT`。已确认物理映射：Pin 40（`PB7`/line 39/`0x60`）为下视，Pin 38（`PB8`/line 40/`0x62`）为前视；未启用槽位由驱动默认拉低防 `0x52` 冲突。
- **电调与电机实测基线**：4 路电调出厂为 **Bluejay 0.21.0**（`#J_H_15#`，EFM8BB21），支持双向 DShot；电机 **T-Motor M1104 7500KV** 为 **`9N12P`**，因此 **`motor_poles = 12`**（配置已归档至 [`taker_g4_flyrat.txt`](../../../firmware/configs/taker_g4_flyrat.txt)）。
- **Wi-Fi 与 AP 隔离**：若 A7Z 能 ping 通网关与有线主机却与无线开发机 ARP/ping 100% 丢包，优先排查下挂 AP（如小米副路由）的无线客户端隔离；已通过 `/etc/NetworkManager/conf.d/99-wifi-powersave-off.conf` 关闭 `AIC8800D80` 省电模式（`powersave = 2`）消除唤醒尖峰。
- **Linux `SCHED_FIFO` 与 `CONFIG_RT_GROUP_SCHED` 限制**：Cubie A7Z 原厂内核 `6.6.98-8-aw2511` 开启了 `CONFIG_RT_GROUP_SCHED=y`，而 Debian 13 使用 cgroup v2（无 `cpu.rt_runtime_us` 接口），因此在 `system.slice`/`user.slice` 下即使具备 `CAP_SYS_NICE` 或 `root`，`SCHED_FIFO` 也会返回 `EPERM`。当前 `flyrat-pilot.service` 采用 **`Nice=-10` + `cpu0` 独核隔离**（同时保留 `LimitRTPRIO=99` + `LimitMEMLOCK=infinity` + `AmbientCapabilities=CAP_SYS_NICE`，以便未来更换无 `RT_GROUP_SCHED` 内核后自动生效）；8 核整机总负载 < 110% / 800%，实测 200 Hz IMU 稳定零丢包。
- **SBUS 信号误焊至 `T2 (TX2 / PB3)` 导致 `RXLOSS`**：在 STM32G4 上开启 `set serialrx_halfduplex = ON` 即可让硬件半双工在 `TX2` 稳定接收反相 100 kbps SBUS（实测 `70 Hz` / 12 通道，已写入 [`taker_g4_flyrat.txt`](../../../firmware/configs/taker_g4_flyrat.txt)），无需重新飞线焊接。
- **3S 电池严重压降警戒（`r0005` 黑匣子实测）**：二飞仅耗电 `~148 mAh`（`1.56 Wh`），`t=71.2 s` 后即有 `16,011` 帧 `< 10.2 V`，末段悬停 `10.28 V`（瞬时最低 `9.72 V`），落地触地瞬间跌至 **`7.54 V`（`2.51 V/cell`）**，属于高内阻/老化电芯信号；更换健康电池前单次悬停不要超过 ~70 s，并关注落地低压报警。

---

## 6. 飞行日工作流（建议）

1. 主机：`git status` 干净、最新二进制已部署（核对 `md5sum`）；
2. 飞控（0S、拆桨）：按 §3.1 核对 [`taker_g4_flyrat.txt`](../../../firmware/configs/taker_g4_flyrat.txt)（含 `dshot_bidir=ON`、`serialrx_halfduplex=ON`）+ `flash_erase` 清空黑匣子；
3. Cubie A7Z：`run_seq` 正常递增、`/` 剩余空间充足、WiFi 可 `ssh flyrat-a7z-wifi`，检查 `flyrat-pilot.service` 配置与电池状态；
4. 起飞前**拔掉 A7Z USB-C 线**（严禁 5V 反灌），通过 `flyrat-pilot.service` 启动机载程序；
5. 首飞新硬件/大改后：悬停 20–30 s → 落地摸温度 → 导出黑匣子与 `control_*.csv` → 再放开长时飞行；
6. 降落后：通过 `ssh flyrat-a7z` / `flyrat-a7z-wifi` 拉回 `data/` 与 `sensor_bag.bin`，按 §4（A7Z UART4 `1024 B` 分块或 USB `/dev/ttyACM0`）导出黑匣子并检查剩余容量。

> 旧平台 RK3566 飞行前须拔掉易引发重启的 ADB 线、用 `ssh flyrat` 监控、大 bag 用 ADB 拉回。

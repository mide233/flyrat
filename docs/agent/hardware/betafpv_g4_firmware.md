# BETAFPV CUBE G4 定制固件与串口配置

> **平台状态说明（2026-12-26）**：当前主平台已迁移至 **GEPRC TAKER G4 35A AIO**（构建脚本 [`firmware/build_taker_g4.sh`](../../../firmware/build_taker_g4.sh)，配置 [`firmware/configs/taker_g4_flyrat.txt`](../../../firmware/configs/taker_g4_flyrat.txt)，`UART4 @ 500000`、`UART2 SBUS` + `serialrx_halfduplex = ON`）。本文保留作为共享 Betaflight 补丁（`0001`/`0002`）与旧平台 BETAFPV CUBE G4 硬件的权威参考。

最后更新：2026-12-26

本文档记录新版飞控 **BETAFPV CUBE G4**（目标名 `BETAFPVG473_V3`）的定制 Betaflight 固件构建、DFU 刷写、CLI 配置与硬件验收结果。

## 1. 硬件规格

| 项目 | 参数 |
|---|---|
| 飞控板卡 | BETAFPV CUBE G4（`BETAFPVG473_V3`） |
| MCU | STM32G474（168 MHz，16 MB 外部 Flash） |
| IMU | **ICM42605**（8 kHz 陀螺、4 kHz PID；MSP 刻度 `2048 LSB/g` @ 16g、`16.4 LSB/dps` @ 2000 dps） |
| 气压计 | DPS310（本项目不使用气压计作为高度源，统一使用下视 ToF + VIO） |
| USB 调试口 | `/dev/ttyACM0`（开发机） |
| 伴飞计算机串口 | 飞控 **`UART4`** ↔ RK3566 **`/dev/ttyS3`** @ **921600 baud** |
| 接收机串口 | 飞控 `UART3`（SBUS，`serial 2 64`） |

## 2. 固件补丁与可复现构建

固件基于仓库子模块 `flyrat_play/gazebo/third_party/betaflight` 的 `origin/2025.12-maintenance` 分支（Betaflight 2025.12.6 / MSP API 1.47），打入两个版本化补丁：

1. [`firmware/patches/0001-rx-msp-override-freshness.patch`](../../../firmware/patches/0001-rx-msp-override-freshness.patch)
   移植上游 PR #15217，为 `BOXMSPOVERRIDE` 增加 MSP RC 帧新鲜度检查（补充 `#include "drivers/time.h"` 适配 2025.12），避免伴飞进程停止后飞控仍滞留过期覆写值。
2. [`firmware/patches/0002-msp-raw-rc-original-243.patch`](../../../firmware/patches/0002-msp-raw-rc-original-243.patch)
   新增 `MSP 243`（`MSP_RAW_RC_ORIGINAL`），在 `BOXMSPOVERRIDE` 激活时返回覆写前的真实接收机杆量、激活位与有效位，供 `flyrat_pilot` 速度保持环实时读取遥控指令。

一键构建（克隆本地仓库至 `build/firmware/betaflight`、应用补丁、编译 `CONFIG=BETAFPVG473_V3` 并校验 LTO 符号 `rawRcOriginal`/`lastRxMspRcFrameMs`）：

```sh
./firmware/build_betafpv_g473.sh
```

输出产物位于 `build/firmware/`：
- `betaflight_2025.12.6_STM32G47X_BETAFPVG473_V3.hex`
- `betaflight_2025.12.6_STM32G47X_BETAFPVG473_V3.bin`

> 本地非云构建中 `common_pre.h` 已默认开启 `USE_RX_MSP` 与 `USE_RX_MSP_OVERRIDE`，切勿重复通过 `EXTRA_FLAGS` 传入，否则会触发 `-Werror` 重定义报错。

## 3. DFU 刷写与 CLI 配置

> **安全前提**：刷写前必须断开动力电池并拆桨，仅通过 USB 给飞控供电。

1. 备份当前配置（已存档原厂备份至 [`firmware/configs/betafpv_g473_stock_backup.txt`](../../../firmware/configs/betafpv_g473_stock_backup.txt)）。
2. 通过 CLI 输入 `bl` 进入 STM32 DFU 模式（USB ID `0483:df11`），随后刷写：
   ```sh
   dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave \
     -D build/firmware/betaflight_2025.12.6_STM32G47X_BETAFPVG473_V3.bin
   ```
3. 导入最终飞控配置 [`firmware/configs/betafpv_g473_flyrat.txt`](../../../firmware/configs/betafpv_g473_flyrat.txt)，关键条目如下：
   ```text
   serial 2 64 115200 57600 0 115200     # UART3 = SBUS 接收机
   serial 3 1 921600 57600 0 115200      # UART4 = MSP @ 921600 <-> RK3566 /dev/ttyS3
   set serial_update_rate_hz = 500       # 解锁 200+ Hz MSP_RAW_IMU（默认 100 Hz 会封顶在 100 Hz）
   set align_board_yaw = 270             # 按机架安装方向对齐 FLU
   set msp_override_channels_mask = 15   # 仅允许覆写 AETR（通道 1-4）
   # aux: ANGLE 常开，AUX4 高电平触发 BOXMSPOVERRIDE (id=50)
   save
   ```

> **踩坑记录**：Betaflight 的 `validateAndFixSerialConfig()` 对同时启用 MSP 的硬件 UART 数量有上限（`MAX_MSP_PORT_COUNT`），切勿同时在多个硬件 UART 上打开 MSP，否则重启后串口配置会被固件静默重置。本项目仅在 `UART4` 开启 MSP。

## 4. 实机验收记录（2026-12-07）

- **USB CLI / MSP 核验**：
  - 固件版本 `Betaflight 2025.12.6 (API 1.47)`，`BOXIDS` 包含 `50`（`BOXMSPOVERRIDE`）；
  - `MSP 243` 应答正常（`ver=1, cnt=16, mask=15`）。
- **RK3566 `/dev/ttyS3 @ 921600` 链路压测**：
  - 3 秒连续轮询 `MSP_RAW_IMU`：**601 帧（200.2 Hz）**，校验错 `0`，超时 `0`，平均延迟 `1.00 ms`；
  - 水平静置原始计数 `acc = (18, -4, 2068)`（换算后 `z ≈ +9.90 m/s²`，标准 FLU）、`gyro = (0, 0, 0)`。

## 5. 配置恢复与黑匣子（2026-12-15 补充）

- **`dshot_bidir` 陷阱**：[`betafpv_g473_flyrat.txt`](../../../firmware/configs/betafpv_g473_flyrat.txt) 中为 `set dshot_bidir = ON`。固件在电机协议不是 DShot 时（含无桨 HIL 用的 `DISABLED`）会静默将其清零，改回 `DSHOT300` 后不会恢复，且 `diff` 里看不到（OFF 是默认值）。每次改协议/刷固件后必须 `get dshot_bidir` 确认为 `ON`。完整核验清单与事故复盘见 [`safety_and_lessons.md`](safety_and_lessons.md)。
- **黑匣子**：板载 16 MB Flash 写满即停，不会覆盖；`2025.12.6` 阶段的飞行曾因 Flash 被旧固件日志占满而全部未记录。每个飞行日前 `flash_erase`，导出方法见 [`safety_and_lessons.md`](safety_and_lessons.md) §4。


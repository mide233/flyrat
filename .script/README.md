# 脚本入口

日常构建统一使用 `.script/build_all.sh`（支持 `--lib`、`--pilot`、`--ros`、`--sim`、`--arm`、`--firmware`）。

**Cubie A7Z** 实机部署使用 `.script/deploy_a7z.sh`（SSH + `systemd`）；旧平台 **RK3566 ADB** 流程使用 `.script/bringup.sh`：

```sh
.script/deploy_a7z.sh         # 部署二进制、配置、词典与 flyrat-pilot.service 到 Cubie A7Z
.script/bringup.sh slam       # [RK3566 ADB] 机载 OpenVINS+ToF+LoopMapper + 主机 pilot_bridge_node
.script/bringup.sh wifi       # 脱离 USB/adb，经 WiFi 监听机载 flyrat_pilot + Foxglove
.script/bringup.sh sensors    # [RK3566 ADB] 实机原始传感器转发 + 主机 ROS 2
.script/bringup.sh raw        # [RK3566 ADB] 原始 IMU/单目 MJPEG 录制、预览与 Kalibr 导出
```

## 脚本一览

| 脚本 | 用途 | 权威文档 |
|---|---|---|
| `.script/deploy_a7z.sh` | 通过 SSH 部署 `flyrat_pilot`、配置、词典与 `systemd` 服务到 Cubie A7Z `/home/radxa/flyrat` | `docs/agent/build_and_run.md` |
| `.script/bringup.sh` | 实机入口（当前默认面向旧 RK3566 ADB），内置 `slam` / `wifi` / `sensors` / `raw` 四种模式 | `docs/agent/build_and_run.md` |
| `.script/build_all.sh` | 统一构建入口（`--lib` / `--pilot` / `--ros` / `--sim` / `--arm` / `--firmware`） | `docs/agent/build_and_run.md` |
| `.script/build_pilot_arm.sh` | 交叉编译 ARM64 程序（默认 Cubie A7Z `-mcpu=cortex-a76.cortex-a55`，兼容 RK3566） | `docs/agent/build_and_run.md` |
| `.script/build_ros2.sh` | 构建 ROS 2 工作区（支持透传任意 `colcon` 参数） | `docs/agent/build_and_run.md` |
| `.script/deploy_pilot_autostart.sh` | [旧 RK3566] 部署 `flyrat_pilot`、配置、词典与 sysvinit 服务到 `/userdata/flyrat` | `docs/agent/build_and_run.md` |
| `.script/clean_build.sh` | 清理构建产物（保留 `build/vocab/` 词典与飞控 eeprom） | `docs/agent/build_and_run.md` |
| `.script/foxglove.sh` | 单独启动 Foxglove bridge（默认 8765） | `docs/agent/build_and_run.md` |
| `.script/camera.sh` | 桥接 Gazebo 仿真相机和 `/clock` | `docs/agent/simulation/betaflight_sitl_gazebo.md` |
| `.script/export_compile_commands.sh` | 合并根目录 `compile_commands.json`（供 clangd） | `docs/agent/build_and_run.md` |
| `firmware/build_taker_g4.sh` | 构建 GEPRC TAKER G4 35A AIO（`TAKERG4AIO`）定制 Betaflight 固件 | `docs/agent/build_and_run.md` |
| `firmware/build_betafpv_g473.sh` | [旧平台] 构建 BETAFPV CUBE G4 定制 Betaflight 固件 | `docs/agent/hardware/betafpv_g4_firmware.md` |

## 约定

- 所有实机脚本均支持 `ADB_SERIAL` 环境变量；连接多台设备时必须显式设置。
- `ROS_DISTRO` 默认 `jazzy`，`FLYRAT_ROS_WS` 默认 `<repo>/flyrat_play/ros2_ws`。
- `bringup.sh` 临时推送到 `/tmp` 的二进制退出时自动优雅停止进程并清理 `adb forward`；持久化部署请使用 `deploy_pilot_autostart.sh`。
- 录制目录不会自动删除，确认已 `adb pull` 后再手动清理。

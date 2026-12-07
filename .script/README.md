# 脚本入口

日常实机操作优先使用统一入口 `.script/bringup.sh`，参数原样传入：

```sh
.script/bringup.sh slam       # 机载 OpenVINS+ToF+LoopMapper + 主机 pilot_bridge_node
.script/bringup.sh sensors    # 实机原始传感器转发（单目/ToF/IMU）+ 主机 ROS 2
.script/bringup.sh raw        # 原始 IMU/单目 MJPEG 录制、预览与 Kalibr 导出
```

构建、部署、固件刷写、清理和独立 Foxglove 直接使用对应脚本。

## 脚本一览

| 脚本 | 用途 | 权威文档 |
|---|---|---|
| `.script/bringup.sh` | 统一入口，内置 `slam` / `sensors` / `raw` 三条实机流程 | `docs/agent/build_and_run.md` |
| `.script/build_all.sh` | host、pilot、SITL、ROS 2 统一构建 | `docs/agent/build_and_run.md` |
| `.script/build_pilot_arm.sh` | 交叉编译 RK3566 程序（静态链接 OpenCV/Ceres/Boost 等） | `docs/agent/build_and_run.md` |
| `.script/deploy_pilot_autostart.sh` | 部署 `flyrat_pilot`、配置与 sysvinit 服务到 `/userdata/flyrat` | `docs/agent/build_and_run.md` |
| `.script/monitor_wifi.sh` | 脱离 adb，通过 WiFi 启动 `pilot_bridge_node` + Foxglove | `docs/agent/build_and_run.md` |
| `.script/build_ros2.sh` | 构建 ROS 2 工作区 | `docs/agent/build_and_run.md` |
| `.script/build_betaflight.sh` | 构建 Betaflight SITL | `docs/agent/build_and_run.md` |
| `.script/build_plugin.sh` | 构建 Gazebo Betaflight 插件 | `docs/agent/build_and_run.md` |
| `.script/clean_build.sh` | 清理构建产物 | `docs/agent/build_and_run.md` |
| `.script/foxglove.sh` | 单独启动 Foxglove bridge（默认 8765） | `docs/agent/build_and_run.md` |
| `.script/camera.sh` | 桥接 Gazebo 相机和 `/clock` | `docs/agent/simulation/betaflight_sitl_gazebo.md` |
| `.script/export_compile_commands.sh` | 合并根目录 `compile_commands.json` | `docs/agent/build_and_run.md` |
| `firmware/build_betafpv_g473.sh` | 构建 BETAFPV CUBE G4 定制 Betaflight 固件 | `docs/agent/hardware/betafpv_g4_firmware.md` |

## 约定

- 所有实机脚本均支持 `ADB_SERIAL` 环境变量；连接多台设备时必须显式设置。
- `ROS_DISTRO` 默认 `jazzy`，`FLYRAT_ROS_WS` 默认 `<repo>/flyrat_play/ros2_ws`。
- `bringup.sh` 临时推送到 `/tmp` 的二进制退出时自动停止进程并清理 `adb forward`；持久化部署请使用 `deploy_pilot_autostart.sh`。
- 录制目录不会自动删除，确认已 `adb pull` 后再手动清理。

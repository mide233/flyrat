# 编译、部署与运行指南

本文汇总 `flyrat` 全栈（核心库、飞控定制固件、**Cubie A7Z** / 旧 RK3566 机载程序、ROS 2 桥接、Gazebo SITL）的构建、测试与运行命令。所有命令默认在仓库根目录 `/workspaces/flyrat` 执行。

> 各模块的设计原理、接口细节与实测分析见 [`README.md`](README.md) 中的专题文档链接。

---

## 1. 环境与依赖

| 组件 | 依赖 |
|---|---|
| 基础工具链 | CMake ≥ 3.16、GCC/Clang (C++17)、`make` / `ninja` |
| `libflyrat`（主机） | Eigen3、OSQP、OpenCV（`core/imgproc/imgcodecs/highgui/calib3d/video/features2d/flann`）、Ceres 2.2、Boost（`system/filesystem/date_time`）、yaml-cpp、glog/gflags |
| RK3566 交叉编译 | `aarch64-linux-gnu-gcc/g++`、`/opt/sysroots/arm64` 静态依赖、`adb` |
| 飞控固件构建与刷写 | `arm-none-eabi-gcc`、`dfu-util` |
| ROS 2 工作区 | ROS 2 Jazzy、`colcon`、`foxglove_bridge`（可选） |
| 仿真 | Gazebo Harmonic（`gz-sim8`）、Python 3 |

使用说明：
- ROS 2 的 `setup.bash` 须在 `bash` 中 source（zsh 用户使用 `bash -lc '...'`）。
- 泰山派 RK3566（Buildroot Linux 6.1）无系统级 OpenCV/Ceres/Boost/glog，所有推往板端的程序由 `.script/build_pilot_arm.sh` 静态链接上述依赖。
- 推荐使用预构建开发容器，镜像说明见 [`development/docker_image.md`](development/docker_image.md)。

---

## 2. 飞控定制固件（GEPRC TAKER G4 / BETAFPV CUBE G4）

当前飞控型号为 **GEPRC TAKER G4 35A AIO**（`TAKERG4AIO`，STM32G474 / **ICM-42688-P**，Bluejay 0.21.0 电调 + M1104 7500KV 12 极电机）；旧平台为 **BETAFPV CUBE G4**（`BETAFPVG473_V3`，ICM42605）。均基于 Betaflight `2025.12-maintenance` 打入 MSP override 新鲜度检查与 `MSP 243` 补丁。

```sh
# 1. 可复现构建定制固件（产物输出至 build/firmware/）
./firmware/build_taker_g4.sh          # 新平台 TAKERG4AIO
./firmware/build_betafpv_g473.sh      # 旧平台 BETAFPVG473_V3

# 2. 进入 DFU 后通过 USB 刷写（仅在断开动力电/拆桨时操作）
dfu-util -d 0483:df11 -a 0 -s 0x08000000:leave -D build/firmware/betaflight_TAKERG4AIO.bin
```

新平台验证配置归档在 [`firmware/configs/taker_g4_flyrat.txt`](../../firmware/configs/taker_g4_flyrat.txt)（`UART4@500000`、`UART2 SBUS` + **`serialrx_halfduplex=ON`**、`dshot_bidir=ON`、`motor_poles=12`、`dyn_notch_count=1/q=500`）。旧平台补丁与刷写细节见 [`hardware/betafpv_g4_firmware.md`](hardware/betafpv_g4_firmware.md)。

---

## 3. 核心库 `libflyrat`

### 3.1 主机构建与单元测试

```sh
cmake -S libflyrat -B build/host/libflyrat -DCMAKE_BUILD_TYPE=Release
cmake --build build/host/libflyrat -j$(nproc)
ctest --test-dir build/host/libflyrat --output-on-failure
```

全部 **14 个单元测试**（含 `test_odometry_api`、`test_openvins_integration`、`test_loop_mapper`、`test_sensor_protocol`、`test_vertical_kalman`、`test_tof_height`、`test_msp_interact`、`test_imu_predictor`、`test_ommpc` 等）应全部通过。

常用 CMake 选项：

| 选项 | 默认 | 说明 |
|---|---|---|
| `FLYRAT_WITH_OPENVINS` | `ON` | 启用 OpenVINS 单目+ToF 后端；`OFF` 时退化为桩实现 |
| `FLYRAT_WITH_MAPPING` | `ON` | 启用 DBoW2 BRIEF 回环 + Ceres 4-DoF PGO + 2.5D 高程地图 |
| `FLYRAT_BUILD_CORE` | `ON` | 构建控制/MPC 核心（`flyrat_pilot` 嵌套构建时自动关闭以省去 OSQP 依赖） |
| `FLYRAT_BUILD_TESTS` | 独立构建 `ON` | 构建单元测试 |
| `FLYRAT_BUILD_TOOLS` | 独立构建 `ON` | 构建压测工具 `msp_interact_bench`、`tof_bench` |
| `FLYRAT_STATIC_DEPS` | `OFF` | 交叉编译时开启，静态链接 sysroot 中的 OpenCV/Ceres/SuiteSparse/ATLAS/Boost/glog/yaml-cpp |

### 3.2 硬件诊断工具

- **MSP 串口压测**（验证 200 Hz IMU 与零校验错误）：
  ```sh
  ./build/host/libflyrat/msp_interact_bench --device /dev/ttyAS4 --baud 500000 --seconds 10
  ```
- **双 ToF 压测**（4×4 @ 60 Hz 或 8×8 @ 15 Hz，Linux GPIO v2）：
  ```sh
  ./build/host/libflyrat/tof_bench --device /dev/i2c-7 --gpio-chip /dev/gpiochip0 --sensors 2 --resolution 4 --hz 60 --seconds 10
  ```
- **OV9281 解码压测**（Cubie A7Z 上推荐 `--mode cpu`）：
  ```sh
  /home/radxa/flyrat/bin/decode_bench --camera /dev/flyrat_cam_down --width 640 --height 400 --fps 25 --mode cpu --seconds 10
  ```

---

## 4. 机载程序 `flyrat_pilot`（主机 & RK3566 交叉编译）

### 4.1 主机构建与配置自检

```sh
.script/build_all.sh --pilot
# 等价于：
# cmake -S flyrat_pilot -B build/host/pilot -DCMAKE_BUILD_TYPE=Release
# cmake --build build/host/pilot -j$(nproc)
# ctest --test-dir build/host/pilot --output-on-failure

# 校验标定、外参与词典路径（不打开硬件）
./build/host/pilot/flyrat_pilot --check-config
```

产物：`flyrat_pilot`、`flyrat_sensor_forwarder`、`flyrat_raw_recorder`、`decode_bench`、`test_velocity_controller`（**15 个用例**全部通过）。

### 4.2 交叉编译到 Cubie A7Z / ARM64（aarch64）

```sh
.script/build_pilot_arm.sh           # 默认 JOBS=4, CPU_FLAGS=-mcpu=cortex-a76.cortex-a55
.script/build_pilot_arm.sh --clean   # 清理后全量重建
# 旧平台 RK3566 可显式覆盖：CPU_FLAGS="-mcpu=cortex-a55 -mtune=cortex-a55" .script/build_pilot_arm.sh
```

脚本会自动静态链接 `/opt/sysroots/arm64` 下的 OpenCV 4.10 NEON（含 `features2d`/`flann`）、Ceres 2.2、SuiteSparse、ATLAS BLAS/LAPACK、Boost、glog、gflags、yaml-cpp 以及 `libgfortran.a` / `libgomp.a` / `libstdc++.a`。验收动态依赖：

```sh
aarch64-linux-gnu-readelf -d build/arm/flyrat_pilot | grep NEEDED
# 预期仅依赖：libm.so.6、libc.so.6、ld-linux-aarch64.so.1（MPP 运行时 dlopen）
```

> 若需重建 `/opt/sysroots/arm64/usr/local` 下的最小静态 OpenCV，CMake `BUILD_LIST` 须包含 `core,imgproc,imgcodecs,highgui,calib3d,video,features2d,flann` 并开启 `-DCPU_BASELINE=NEON -DCPU_DISPATCH=`。

### 4.3 一键启动机载 SLAM + 建图回环 + Foxglove（旧 RK3566 ADB 入口）

> 注意：`.script/bringup.sh` 当前仍默认面向旧平台 RK3566 ADB。**Cubie A7Z** 请使用 §4.4 的 `.script/deploy_a7z.sh` + `systemd` 服务，并在主机运行 `pilot_bridge_node` + `foxglove_bridge` 查看。

```sh
# 推送二进制与配置 -> adb forward 5001 -> RK3566 运行 flyrat_pilot -> 主机运行 pilot_bridge_node + Foxglove
.script/bringup.sh slam start_foxglove:=true
```

常用参数：

```text
fps:=25                交付帧率（采集始终使用 OV9281 最高 210 fps）
decode:=mpp|cpu        MJPEG 解码器，默认 mpp（失败自动回退 cpu）
tof:=true|false        启用单颗下视 VL53L5CX（默认 true，占用 i2c-2）
max_frames:=N          处理 N 帧后自动退出，0 表示持续运行
record:=DIR            同步录制 FLYRATB2 bag（MJPEG + IMU + ToF + 姿态）
replay:=DIR            离线回放 FLYRATB2 bag
trace:=DIR             写出逐帧耗时 CSV（退出时自动拉回）
camera_config:=PATH    默认 libflyrat/configs/camera/ov9281_640x400.yaml
imu_config:=PATH       默认 flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml
```

运行中发 `SIGUSR1` 可重置里程计与地图；`SIGINT`/`SIGTERM` 优雅退出并写出 `odom` / `map` TUM 轨迹。

**DBoW2 词典说明**：
- 二进制词典 `brief_k10L6.bin`（约 58 MB，不提交 git）位于 **Cubie A7Z `/home/radxa/flyrat/vocab/brief_k10L6.bin`**（旧 RK3566 为 `/userdata/flyrat/vocab/brief_k10L6.bin`），采样模板位于 [`libflyrat/configs/vocab/brief_pattern.yml`](../../libflyrat/configs/vocab/brief_pattern.yml)。
- `flyrat_pilot` 启动时自动探测上述路径；未找到词典时自动回退至紧凑 ORB 匹配，不影响正常运行。

### 4.4 Cubie A7Z 部署（SSH + `systemd`）与旧平台 RK3566

**Radxa Cubie A7Z**（默认部署至 `/home/radxa/flyrat`，安装 `flyrat-pilot.service` 且默认禁用开机自启、`FLYRAT_CONTROL=0`）：

```sh
# 仅部署二进制、配置、词表（自动跳过同大小文件）与 systemd unit
.script/deploy_a7z.sh
# 经 Wi-Fi 部署：
HOST=flyrat-a7z-wifi .script/deploy_a7z.sh

# 实飞配置：开启控制 + full 阶段 + 录包 + 开机自启（务必先确认拆桨/配置校验）
.script/deploy_a7z.sh --control 1 --stage full --record 1 --enable --no-start

# 手动启停服务（内置 Nice=-10、LimitRTPRIO=99 + CAP_SYS_NICE 与 60 s 空中防重启保护）
ssh flyrat-a7z-wifi 'sudo systemctl start flyrat-pilot && sudo systemctl status flyrat-pilot'
ssh flyrat-a7z-wifi 'sudo systemctl stop flyrat-pilot'
```

**旧平台 RK3566**（`/userdata/flyrat`，SysVinit）：

```sh
# 仅部署二进制、配置与启动脚本，不开启开机自启
FLYRAT_AUTOSTART=0 .script/deploy_pilot_autostart.sh --no-start

# 部署并立即启动（开启开机自启 /etc/init.d/S60flyrat-pilot）
.script/deploy_pilot_autostart.sh --stage alt

# 实飞配置：full 阶段 + 开机录包（FLYRAT_RECORD 在部署时写入 pilot.sh 的默认值）
FLYRAT_RECORD=1 FLYRAT_HOVER_THROTTLE=0.43 .script/deploy_pilot_autostart.sh --stage full
```

> 部署或启动带 `--control` 的服务前，**先确认飞控已拆桨/断动力电**。开启录包时每次启动在 `data/run_seq` 递增并在 `raw/rNNNN_*` 新建 bag。

脱离 USB 线后通过 WiFi 直连主机 ROS 2 + Foxglove：

```sh
.script/bringup.sh wifi                              # 自动拉起 pilot_bridge_node + Foxglove (ws://localhost:8765)
.script/bringup.sh wifi 192.168.1.201 port:=5001
```

### 4.5 速度保持控制（可选）

控制默认关闭，设计、门控与安全策略见 [`control/velocity_hold.md`](control/velocity_hold.md)：

```sh
# 台架干跑（只写 control CSV，不发 MSP RC）
.script/bringup.sh slam tof:=true control:=true control_stage:=alt \
  control_dry_run:=true control_log:=/tmp/control_alt.csv

# 定高模式（需真机解锁且 AUX4 拨高触发 BOXMSPOVERRIDE；TAKER G4 实测基准 0.36，旧 RK3566 为 0.43）
.script/bringup.sh slam tof:=true control:=true control_stage:=alt hover_throttle:=0.36
```

---

## 5. 传感器转发与原始标定录制

- **原始标定录制（推荐 Kalibr 使用）**：绕过旧内参与偏移，直接录制原始 `MSP_RAW_IMU` 计数和 640×400 原生 MJPEG，详见 [`calibration/raw_recording.md`](calibration/raw_recording.md)：
  ```sh
  .script/bringup.sh raw check:=true
  .script/bringup.sh raw duration:=90s fps:=20 preview:=true export:=true
  ```
- **实机传感器转发至主机 ROS 2**：用于主机端实时查看图像或运行主机版 `odometry_node`，详见 [`hardware/sensor_forwarding.md`](hardware/sensor_forwarding.md)：
  ```sh
  .script/bringup.sh sensors start_foxglove:=true
  ```

---

## 6. ROS 2 工作区

```sh
.script/build_ros2.sh
# 或仅构建实机相关 4 个包：
bash -lc 'source /opt/ros/jazzy/setup.bash && cd flyrat_play/ros2_ws && \
  colcon build --packages-select flyrat_sensors_interfaces flyrat_sensors flyrat_odometry flyrat_pilot_bridge'
```

| 包 | 作用 |
|---|---|
| `flyrat_sensors_interfaces` | `TofZone` / `TofFrame` 自定义消息 |
| `flyrat_sensors` | `sensor_receiver_node`：接收 `5000` 端口单目 MJPEG、ToF 与 IMU 并发布 ROS 2 话题 |
| `flyrat_odometry` | `odometry_node`：主机端 OpenVINS 单目+ToF 里程计节点（用于离线/转发调试） |
| `flyrat_pilot_bridge` | `pilot_bridge_node`：接收 `5001` 端口机载 SLAM + 建图回环流，发布 REP-105 TF、Odometry、Path、PointCloud2 与回环边 Marker |
| `flyrat_msp` / `flyrat_control` | SITL 仿真 MSP 桥接与控制节点 |

---

## 7. Gazebo + Betaflight SITL 仿真

```sh
git submodule update --init --recursive
.script/build_all.sh --sim
flyrat_play/gazebo/scripts/launch_sim.sh
```

完整配置、起飞自检与 ROS 2 控制联调见 [`simulation/betaflight_sitl_gazebo.md`](simulation/betaflight_sitl_gazebo.md)。

---

## 8. 清理与常见排错

```sh
.script/clean_build.sh --dry-run          # 预览清理范围
.script/clean_build.sh --keep-sim         # 清理 host/arm/ROS 构建产物，保留仿真
.script/export_compile_commands.sh        # 合并根目录 compile_commands.json（供 clangd）
```

常见问题：
- **设备节点忙 (`EBUSY`)**：
  - Cubie A7Z（`/dev/flyrat_cam_down`、`/dev/i2c-7`、`/dev/ttyAS4`）：先执行 `ssh flyrat-a7z-wifi 'sudo systemctl stop flyrat-pilot'`；
  - 旧 RK3566（`/dev/video10`、`/dev/i2c-2`、`/dev/ttyS3`）：先停掉 `flyrat_pilot`、`flyrat_sensor_forwarder` 或 `/etc/init.d/S60flyrat-pilot stop`。
- **桌面静置时 `state=not_initialized`**：单目 VIO 需视觉纹理与微小视差（抬离桌面并轻微移动）才能初始化；镜头紧贴桌面时画面过曝且 ToF 距地面 < 3 cm 属正常现象。
- **`flyrat_pilot` 提示 `calibrated=false`**：表示正在使用名义参数，按 [`calibration/raw_recording.md`](calibration/raw_recording.md) 完成 Kalibr 标定后回填并改为 `calibrated: true`。
- **改过飞控电机协议/刷过固件后**：必须按 [`hardware/safety_and_lessons.md`](hardware/safety_and_lessons.md) §3 逐项 `get` 核对（尤其 `dshot_bidir = ON`），并起飞前 `flash_erase` 清空黑匣子。
- **RK3566 无 RTC**：日志/bag 文件名带持久自增 `rNNNN_` 前缀（`/userdata/flyrat/data/run_seq`），时间戳仅供参考；接 ADB 线可能导致整机重启，飞行前请拔线、用 WiFi（`ssh flyrat`）。
- **多台 adb 设备**：在命令前指定 `ADB_SERIAL=<序列号>`（当前泰山派为 `4c24d56142f3d0e3`）。

# flyrat_pilot

实机端程序，不依赖 ROS。面向当前硬件平台（**BETAFPV CUBE G4** + 下视 **OV9281** 单目全局快门相机 + 下视单颗 **VL53L5CX** ToF + **TaiShanPi RK3566** Buildroot），包含四个可执行文件：

- `flyrat_pilot`：在 RK3566 本地硬件解码下视单目 MJPEG（Rockchip MPP / CPU fallback），读取 200 Hz MSP IMU 与下视 ToF，运行 **OpenVINS（单目惯性 + 紧耦合下视 ToF 高度 EKF 更新）** 与 **异步 `LoopMapper`（DBoW2 BRIEF 回环检测 + 4-DoF Ceres PGO + 2.5D 高程地图与稀疏 3D 点云）**，并通过 TCP（默认 `5001`）向主机回传位姿、IMU、ToF、回环位姿图、点云和高程图。
- `flyrat_sensor_forwarder`：把原始 IMU、下视 ToF 和下视单目 MJPEG 转发给主机 ROS 2（`5000`），用于录包和开发机调试。
- `flyrat_raw_recorder`：为 Kalibr 重新标定直接录制 `MSP_RAW_IMU` 原始计数和原生单目 MJPEG，不应用旧内参、轴映射、时间偏移或去畸变。
- `decode_bench`：验证下视 OV9281 MJPEG 的 Rockchip MPP 硬件解码与 CPU 解码性能。

主机侧 `flyrat_pilot_bridge` 把 TCP 流转换成标准 REP-105 TF（`map -> odom -> imu_link -> camera_optical_frame / tof_optical_frame`）及 ROS 2 话题供 Foxglove 查看：

- `/flyrat/odometry/odometry`、`/flyrat/odometry/path`、`/flyrat/odometry/status`
- `/flyrat/velocity`、`/flyrat/velocity_body`
- `/flyrat/sensors/imu`、`/flyrat/sensors/tof_0`
- `/flyrat/map/path`（回环优化后的 `map` 帧轨迹）
- `/flyrat/map/cloud`（回环一致的 ToF + 视觉稀疏 3D 点云 `PointCloud2`）
- `/flyrat/map/elevation`（2.5D 高程网格 `PointCloud2`，`z=z_mean`、`intensity=z_max`）
- `/flyrat/map/loop_edges`（回环约束边 `visualization_msgs/Marker`）

## 1. 快速构建

宿主机构建：

```bash
cmake -S flyrat_pilot -B build/host/flyrat_pilot && cmake --build build/host/flyrat_pilot -j$(nproc)
```

配置自检（不打开相机和串口）：

```bash
./build/host/flyrat_pilot/flyrat_pilot --check-config \
  --camera-config libflyrat/configs/camera/ov9281_640x400.yaml \
  --imu-config flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml
```

## 2. 交叉编译到泰山派（RK3566）

设备是 RK3566 + Buildroot，系统不含 OpenCV/Ceres/Boost/glog/yaml-cpp。脚本静态链接 `/opt/sysroots/arm64` 中的依赖：

```bash
./.script/build_pilot_arm.sh
```

产物位于 `build/arm/`：
- `flyrat_pilot`
- `decode_bench`
- `flyrat_sensor_forwarder`
- `flyrat_raw_recorder`

## 3. 机载 SLAM 与建图回环

一键启动（推送、adb forward、设备端 `flyrat_pilot`、主机 `flyrat_pilot_bridge` 与可选 Foxglove）：

```bash
./.script/bringup.sh slam start_foxglove:=true
```

或在设备上直接运行：

```bash
/userdata/flyrat/bin/flyrat_pilot \
  --camera-config /userdata/flyrat/config/camera.yaml \
  --imu-config /userdata/flyrat/config/imu.yaml \
  --camera-device /dev/v4l/by-id/usb-Generic_USB_Camera_200901010001-video-index0 \
  --msp-device /dev/ttyS3 --msp-baud 921600 \
  --width 640 --height 400 --fps 25 --decode mpp \
  --tof --tof-resolution 4 --tof-hz 60 \
  --vocab /userdata/flyrat/vocab/brief_k10L6.bin \
  --brief-pattern /userdata/flyrat/vocab/brief_pattern.yml \
  --pose-address 0.0.0.0 --pose-port 5001
```

常用参数：

- `--tof` / `--tof-resolution 4|8` / `--tof-hz N`：启用单颗下视 VL53L5CX ToF（4x4 最高 60 Hz，8x8 最高 15 Hz）。
- `--num-pts N` / `--max-clones N` / `--max-slam N`：OpenVINS 特征点、滑动窗口与 SLAM 路标预算（默认 `150 / 11 / 25`）。
- `--no-tof-ekf` / `--tof-ekf-sigma M`：开关或调节 OpenVINS 紧耦合下视 ToF 高度 EKF 更新。
- `--no-mapping` / `--vocab PATH` / `--brief-pattern PATH` / `--map-grid-res M`：控制异步回环检测与 2.5D 高程地图；若未提供词典文件则自动回退至紧凑 ORB 描述子匹配。
- `--trajectory PATH` / `--map-trajectory PATH`：退出时分别保存 `odom` 与回环后 `map` 轨迹（TUM 格式）。
- 运行中发送 `SIGUSR1` 重置里程计与地图；`SIGINT`/`SIGTERM` 优雅停止并保存轨迹。

## 4. 标定与自启部署

- 当前 `libflyrat/configs/camera/ov9281_640x400.yaml` 标记为 `calibrated: false`（名义几何参数）。将机体抬离桌面后，使用 `./.script/bringup.sh raw` 录制原图与 200 Hz 原始 IMU，使用 Kalibr 标定后回填并设为 `calibrated: true`。
- 持久化部署到 `/userdata/flyrat`：

```bash
./.script/deploy_pilot_autostart.sh --no-start
```

# 原始传感器录制与 Kalibr 单目+IMU 标定

最后更新：2026-12-26

本文说明如何使用 `flyrat_raw_recorder` 为当前硬件（**下视 OV9281 640×400 单目相机 + GEPRC TAKER G4 35A AIO / ICM-42688-P IMU**，亦兼容旧平台 BETAFPV CUBE G4）采集**未经任何旧标定修正**的原始数据，导出 Kalibr 目录并回填至 [`libflyrat/configs/camera/ov9281_640x400.yaml`](../../../libflyrat/configs/camera/ov9281_640x400.yaml)。

> **为什么不用 `/flyrat/sensors/imu`**：转发链路会应用 `imu_intrinsics.yaml` 中的尺度/失准矩阵和时间偏移；标定必须使用完全原始的 `MSP_RAW_IMU` 整数计数与原生 MJPEG。

## 1. 录制内容

| 数据 | 内容 | 是否经过旧标定 |
|---|---|---|
| IMU | `MSP_RAW_IMU` 原始 `int16` acc/gyro/mag（200 Hz） | 否 |
| IMU 时间 | 设备端 `steady_clock`（ns） | 否（不减 `imu_time_offset`） |
| 相机 | V4L2 原生 640×400 黑白 MJPEG（`MonoJpegSource`，210 fps 采集、按交付率保留） | 否（不去畸变） |
| 相机时间 | V4L2 buffer 时间戳（ns） | 否 |
| 元数据 | lsb 刻度（`2048` / `16.4`）、设备路径、分辨率、fps、起止时钟对 | 仅记录，不应用 |

## 2. 硬件自检与录制

确保板上没有正在占用 `/dev/video10` 或 `/dev/ttyS3` 的进程（`.script/bringup.sh raw` 会自动停止旧进程）：

```sh
# 1. 只检查相机与 MSP 串口，不落盘
.script/bringup.sh raw check:=true
# 预期输出：
# raw recorder check: camera /dev/video10 640x400 capture 210.0 fps, delivery 20 fps, throttled 0
# raw recorder check: MSP /dev/ttyS3 @ 921600, IMU samples 301 in 1.5 s, timeouts 0, latency 1.00 ms

# 2. 边录边在 Foxglove 预览画面（确认标定板清晰、不过曝），录制 90 s 并自动拉回导出
.script/bringup.sh raw \
  output:=/userdata/flyrat_raw/g4_ov9281_calib \
  duration:=90s \
  fps:=20 \
  preview:=true \
  export:=true
```

关键参数：
- `duration:=90s`（支持 `s/m/h`，`0` 为持续至 `Ctrl-C`）；
- `fps:=20`（推荐 Kalibr 使用 15–20 fps，同时采集保持 210 fps 抑制运动模糊）；
- `preview:=true`：同步经 TCP 5000 把同一份原始数据发给主机 `sensor_receiver_node`（默认 `imu_corrections:=false`）与 Foxglove（`ws://<host>:8765`，话题 `/flyrat/sensors/mono/image_raw`、`/flyrat/sensors/imu`）；
- `local:=DIR`：主机拉取目录，默认 `flyrat_raw/`。

### 采集动作建议

1. **相机内参标定**：抬起无人机使下视 OV9281 对准平放的 AprilGrid 标定板，覆盖图像中心与四角及 0.4–1.5 m 不同距离，动作平缓避免过曝。
2. **相机-IMU 联合标定**：面向 AprilGrid 充分激励全部 6 个自由度（平移 + 滚转/俯仰/偏航，持续 60–90 s），避免纯平面平移。
3. **可选静态 IMU 噪声（Allan 方差）**：平稳静置录制 1–3 小时（可加 `--no-camera`），或先采用 ICM42605 典型噪声并由 OpenVINS 在线估计零偏。

## 3. 导出为 Kalibr 格式

若录制时未传 `export:=true`，可手动导出：

```sh
python3 flyrat_pilot/tools/raw_export.py \
  --input flyrat_raw/g4_ov9281_calib \
  --output flyrat_raw/g4_ov9281_calib_export
```

导出目录结构（单目默认 `layout=mono`）：

```text
g4_ov9281_calib_export/
├── imu.csv              # timestamp,ax,ay,az,gx,gy,gz（SI，Kalibr 用）
├── imu_counts.csv       # 原始 MSP int16 计数与纳秒时间戳
├── cam0/                # 640x400 灰度 PNG 帧
├── cam0.csv             # timestamp,filename
├── metadata.json        # 原始 header 与导出统计
└── make_kalibr_bag.sh   # 调用 kalibr_bagcreater 生成 calibration.bag
```

> 若需兼容旧版双目原始包，可加 `--layout side_by_side`。

## 4. 运行 Kalibr 并回填配置

在 Kalibr 环境中生成 ROS 1 bag 并标定：

```sh
cd flyrat_raw/g4_ov9281_calib_export
./make_kalibr_bag.sh

# 1. 单目内参与畸变（radtan；若换鱼眼镜片请改用 pinhole-equidistant）
kalibr_calibrate_cameras \
  --bag calibration.bag \
  --topics /cam0/image_raw \
  --models pinhole-radtan \
  --target april_6x6.yaml

# 2. 单目 + IMU 外参与时间偏移
kalibr_calibrate_imu_camera \
  --bag calibration.bag \
  --cam cam0-camchain.yaml \
  --imu imu_icm42605.yaml \
  --target april_6x6.yaml
```

回填至 [`libflyrat/configs/camera/ov9281_640x400.yaml`](../../../libflyrat/configs/camera/ov9281_640x400.yaml) 时务必核对以下约定：

1. **内参与畸变**：更新 `camera.{fx, fy, cx, cy, k1, k2, p1, p2}` 和 `camera.distortion_model`（支持 `radtan` 或 `equidistant`），图像分辨率须保持 `640×400`。
2. **外参方向**：`imu.T_body_camera` 定义为 **相机 → 机体（`p_body = T_body_camera * p_camera`）**，即 Kalibr 输出的 `T_cam_imu` **求逆**（`T_imu_cam`）。坐标系核对见 [`../odometry/coordinates.md`](../odometry/coordinates.md)。
3. **时间偏移**：将 Kalibr 得到的 `timeshift_cam_imu` 填入 `camera.time_offset`（`t_imu = t_cam + time_offset`，OpenVINS 亦默认开启 `calib_cam_timeoffset=true` 在线微调）。
4. **启用标志**：确认全部数值无误后，将文件顶部的 `calibrated: false` 改为 **`calibrated: true`**，再执行 `./build/host/pilot/flyrat_pilot --check-config` 校验无告警且 `calibrated=1`。
5. 若同步做了 IMU 尺度/失准标定，更新 [`flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml`](../../../flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml) 并将 `imu_intrinsics_enable` 设为 `true`。

## 5. 当前实机标定记录（2026-12-25，TAKER G4 + OV9281）

已完成 **GEPRC TAKER G4 35A AIO（ICM-42688-P @ 200 Hz）+ 下视 OV9281** 完整标定并回填至 [`libflyrat/configs/camera/ov9281_640x400.yaml`](../../../libflyrat/configs/camera/ov9281_640x400.yaml)（`calibrated: true`）：
- **Allan 方差**：3.0 h 静置录制（`allan_icm42688p_3h_20261225`，`2,159,990` 样本，`199.995 Hz`，0 丢包），陀螺底噪 `5.05–5.75e-5 rad/s/√Hz`；按 5× 陀螺 / 10× 加计安全裕度及飞行级下限写入 `noise_gyro = 1.5e-3, noise_acc = 2.0e-2, gyro_walk = 3.61e-5, acc_walk = 3.27e-3`；
- **相机内参（`pinhole-radtan`）**：`fx = 754.90, fy = 756.05, cx = 316.17, cy = 220.33`，`k1 = 0.0762, k2 = -0.2322`，重投影均值 **0.706 px**（中位 0.592 px，std 0.494 px，`363/859` 帧入模）；
- **相机-IMU 外参与时间偏移**：`p_cam_in_body = (-26.6, +10.4, -9.1) mm`（飞控后偏左，`cam +x -> -y, cam +y -> -x, cam +z -> -z`），`camera.time_offset = +0.000335 s`；陀螺 / 加计残差 `0.0048 rad/s / 0.1201 m/s²`（归一化 `0.594 / 0.487`）；与 `[0, 48]s` 独立段交叉验证一致性 **`dRot = 0.085°, dPos = 4.08 mm, dShift = +0.345 ms`**；
- **下视 ToF 外参**：随支架同步绕 Z 旋转 180°，名义位置更新为 `(-26, -5, -10) mm`。

> 历史记录（2026-12-09，旧平台 BETAFPV CUBE G4 / ICM42605）：3.5 h Allan + Kalibr（`fx = 755.02, fy = 757.07`，重投影 `0.422 px`，`p_cam_in_body = (+24.2, -6.6, -9.2) mm`，`time_offset = -0.000387 s`），产物归档于 `playground/kalibr_ws/g4_ov9281_20261209/`。

## 6. 常见问题

- **`EBUSY` 打不开 `/dev/video10`**：停掉板端 `flyrat_pilot` 或 `flyrat_sensor_forwarder` 后重试。
- **图像全白/过曝**：机体平放桌面时镜头紧贴桌面，抬离桌面 ≥ 25 cm 并保证标定板光线均匀即可恢复正常曝光。
- **标定后未生效**：检查是否推送了更新后的 `camera.yaml`（Cubie A7Z 重跑 `.script/deploy_a7z.sh`；旧 RK3566 用 `bringup.sh slam` 或重跑 `.script/deploy_pilot_autostart.sh --no-start`）。

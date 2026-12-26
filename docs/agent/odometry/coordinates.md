# 坐标系约定、外参与 TF 链

最后更新：2026-12-26

本文档定义当前下视单目+双 ToF 硬件平台（**GEPRC TAKER G4 35A AIO + OV9281 + 双 VL53L5CX**）的完整坐标系、外参方向、REP-105 TF 树以及实机验证步骤。

## 1. 矩阵记号与基础坐标系

全仓库统一使用右手系与“目标系 ← 源系”记号：
- `T_a_b` 将源系 `b` 中的点变换到目标系 `a`：`p_a = T_a_b * p_b`；
- 平移列 `t` 是源系原点在目标系中的坐标；旋转矩阵的列向量是源系三轴在目标系中的方向。

| 坐标系 | 帧名（TF） | 轴向约定 |
|---|---|---|
| 全局闭环地图系 | `map` | 重力对齐（z 向上），由 `LoopMapper` 4-DoF PGO 维护全局一致 |
| 局部里程计系 | `odom` | 重力对齐（z 向上，初始 yaw 任意），平滑无跳变，供飞控使用 |
| 机体 / IMU 系 | `imu_link` | ROS **FLU**：`+x` 前、`+y` 左、`+z` 上（水平静置加速度 `z ≈ +9.81 m/s²`） |
| 下视相机光学系 | `camera_optical_frame` | 标准光学系：`+x` 图像右、`+y` 图像下、`+z` 光轴（朝下） |
| 下视 ToF 光学系 | `tof_optical_frame` | `+z` 沿 ToF 测距光轴朝下，`+x` = col 增大，`+y` = row 增大（右手系，平面 Z 深度模型） |
| 前视 ToF 光学系 | `tof_front_optical_frame` | `+z` 沿 ToF 测距光轴朝前，`+x` = col 增大（机左），`+y` = row 增大（机上） |

## 2. 完整 REP-105 TF 树

```text
map                                      (LoopMapper 全局一致地图帧)
 └─► odom                                (动态 TF: T_map_odom，默认单位阵，回环后更新)
      └─► imu_link                       (动态 TF: T_odom_body，OpenVINS 输出)
           ├─► camera_optical_frame      (静态 TF: imu.T_body_camera)
           ├─► tof_optical_frame         (静态 TF: tof.T_body_tof)
           └─► tof_front_optical_frame   (静态 TF: tof.T_body_tof_front)
```

> **与旧版双目方案的关键变化**：OpenVINS 适配层内部已处理 `T_ItoC` 并直接输出机体位姿 **`T_odom_body`**，`flyrat_pilot` 与 `odometry_node` 不再在外部右乘 `T_camera_body`。

## 3. IMU 轴向与 GEPRC TAKER G4 核验

GEPRC TAKER G4 35A AIO 配置 `align_board_yaw = 90` 后，`MSP_RAW_IMU` 输出直接符合 ROS FLU（`imu_accel_axis=none`、`imu_gyro_axis=none`）：

| 物理动作 | `/flyrat/sensors/imu` 期望输出 | 实机核验状态 |
|---|---|---|
| 水平静置 | `linear_acceleration.z ≈ +9.81 m/s²`，x/y ≈ 0 | 已验证（标准 FLU） |
| 水平向左偏航（俯视逆时针） | `angular_velocity.z > 0` | 已通过 Kalibr 与实飞 6-DoF VIO 验证 |
| 抬头（机头上仰） | `angular_velocity.y < 0` | 已通过 Kalibr 与实飞 6-DoF VIO 验证 |
| 向右滚转（右侧下沉） | `angular_velocity.x > 0` | 已通过 Kalibr 与实飞 6-DoF VIO 验证 |

**ICM-42688-P** 刻度：`acc_lsb_per_g = 2048.0`（16g）、`gyro_lsb_per_dps = 16.4`（2000 dps）。[`imu_intrinsics.yaml`](../../../flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml) 当前保持 `imu_intrinsics_enable: false` 与 `imu_time_offset: 0.0`（中性占位，待后续可选六面加计标定后启用），由 OpenVINS 在线估计零偏并结合已标定的 **`camera.time_offset = +0.000335 s`** 运行。

## 4. 下视相机与双 ToF 外参标定值

配置文件 [`libflyrat/configs/camera/ov9281_640x400.yaml`](../../../libflyrat/configs/camera/ov9281_640x400.yaml) 已完成 **2026-12-25** Kalibr 联合标定并置 **`calibrated: true`**，并在 **2026-12-26** 通过 `r0005`/`r0007` 实飞数据 + 现场挥手与竖直平面拟合锁死双 VL53L5CX ToF 姿态（旧 BETAFPV G4 平台参数保存在 git 历史中）：

- **测距投影模型**：实飞平面拟合证实 VL53L5CX 输出为**沿光轴的平面 Z 深度**（`p = (d*tx, d*ty, d)`，平地 RMS `9.2 mm` vs 径向 `32.3 mm`）。
- **下视电池架遮挡**：`sensor 0` 的 `row 0 col 0..2` 被电池架永久遮挡在 `16–38 mm`，配置 `tof.min_range_m = 0.06` 予以滤除。

```yaml
# 实测标定下视安装（2026-12-25，相对旧支架绕 Z 旋转 180°，T_body_camera = inv(T_cam_imu)）：
#   cam +x (图像右) -> body -y (机右)
#   cam +y (图像下) -> body -x (机后)
#   cam +z (光轴)   -> body -z (机下)
#   p_cam_in_body   = (-26.6, +10.4, -9.1) mm，time_offset = +0.000335 s
imu:
  T_body_camera:
    [  0.055511431, -0.998395464,  0.011179368, -0.026645545,
      -0.998438324, -0.055577238, -0.005664211,  0.010427840,
       0.006276441, -0.010847481, -0.999921466, -0.009100627,
       0.0,          0.0,          0.0,          1.0 ]

# 下视 ToF 0x60（实飞 r0005+r0007 2571 帧验证，残差 0.93°；平移为尺量）：
#   tof +x (col 0->3) -> body -y (机右)
#   tof +y (row 0->3) -> body -x (机后)
#   tof +z (光轴)     -> body -z (机下，约 2° 轻微前倾)
tof:
  min_range_m: 0.06
  T_body_tof:
    [  0.0, -1.0,  0.0, -0.026,
      -1.0,  0.0,  0.0, -0.005,
       0.0,  0.0, -1.0, -0.010,
       0.0,  0.0,  0.0,  1.0 ]

# 前视 ToF 0x62（现场挥手 + 竖直平面拟合验证，RMS 0.66 mm，pitch +1.0° / yaw -2.0°）：
#   tof +x (col 0->3) -> body +y (机左)
#   tof +y (row 0->3) -> body +z (机上)
#   tof +z (光轴)     -> body +x (机前)
#   p_tof_front_in_body = (+23, -5, 0) mm（尺量相对飞控 IMU 中心）
  T_body_tof_front:
    [  0.0,  0.0,  1.0,  0.023,
       1.0,  0.0,  0.0, -0.005,
       0.0,  1.0,  0.0,  0.000,
       0.0,  0.0,  0.0,  1.0 ]
```

OpenVINS 内部换算关系（`openvins_backend.cpp`）：
- `R_ItoC = R_body_camera^T`
- `p_IinC = -R_body_camera^T * p_cam_in_body`

> **回填 Kalibr 外参时的方向检查**：Kalibr 输出的 `T_cam_imu` 是 `body -> camera`，写入 `imu.T_body_camera` 前必须**求逆**（`T_body_camera = T_cam_imu.inv()`），且旋转矩阵须满足正交且行列式为 `+1`。若下视 OV9281 模组在机架上相对上述名义方向旋转了 90°/180°，Kalibr 会自动求出准确旋转矩阵。

## 5. TF 与 Foxglove 快速校验

```sh
# 1. 验证静态与动态 TF
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom imu_link
ros2 run tf2_ros tf2_echo imu_link camera_optical_frame
ros2 run tf2_ros tf2_echo imu_link tof_optical_frame
```

Foxglove 3D 面板建议设置：
- **Fixed frame** 选 `map`（观察回环与 2.5D 高程地图）或 `odom`（观察局部平滑里程计）；
- 打开 TF（确认 `camera_optical_frame` 与 `tof_optical_frame` 的蓝色 z 轴均指向机体下方）；
- 手持无人机离地 0.6–1.5 m 做平移与偏航，确认 `imu_link` 运动方向与真实世界一致。

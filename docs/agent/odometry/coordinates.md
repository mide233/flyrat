# 坐标系约定、外参与 TF 链

最后更新：2026-12-09

本文档定义新版下视单目+ToF 硬件平台（BETAFPV CUBE G4 + OV9281 + 单颗 VL53L5CX）的完整坐标系、外参方向、REP-105 TF 树以及实机验证步骤。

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
| 下视 ToF 光学系 | `tof_optical_frame` | `+z` 沿 ToF 测距光轴朝下，用于 `project_tof_points()` 3D 反投影 |

## 2. 完整 REP-105 TF 树

```text
map                                 (LoopMapper 全局一致地图帧)
 └─► odom                           (动态 TF: T_map_odom，默认单位阵，回环后更新)
      └─► imu_link                  (动态 TF: T_odom_body，OpenVINS 25 Hz 输出)
           ├─► camera_optical_frame (静态 TF: imu.T_body_camera)
           └─► tof_optical_frame    (静态 TF: tof.T_body_tof)
```

> **与旧版双目方案的关键变化**：OpenVINS 适配层内部已处理 `T_ItoC` 并直接输出机体位姿 **`T_odom_body`**，`flyrat_pilot` 与 `odometry_node` 不再在外部右乘 `T_camera_body`。

## 3. IMU 轴向与 BETAFPV CUBE G4 核验

BETAFPV CUBE G4 配置 `align_board_yaw = 270` 后，`MSP_RAW_IMU` 输出直接符合 ROS FLU（`imu_accel_axis=none`、`imu_gyro_axis=none`）：

| 物理动作 | `/flyrat/sensors/imu` 期望输出 | 实机核验状态 |
|---|---|---|
| 水平静置 | `linear_acceleration.z ≈ +9.81 m/s²`，x/y ≈ 0 | 已验证（`+9.90 m/s²` 正放 / `9.56 m/s²` 倒放） |
| 水平向左偏航（俯视逆时针） | `angular_velocity.z > 0` | 已通过 Kalibr 与实机 6-DoF VIO 验证 |
| 抬头（机头上仰） | `angular_velocity.y < 0` | 已通过 Kalibr 与实机 6-DoF VIO 验证 |
| 向右滚转（右侧下沉） | `angular_velocity.x > 0` | 已通过 Kalibr 与实机 6-DoF VIO 验证 |

ICM42605 刻度：`acc_lsb_per_g = 2048.0`（16g）、`gyro_lsb_per_dps = 16.4`（2000 dps）。[`imu_intrinsics.yaml`](../../../flyrat_play/ros2_ws/src/flyrat_sensors/config/imu_intrinsics.yaml) 当前保持 `imu_intrinsics_enable: false` 与 `imu_time_offset: 0.0`（中性占位，待后续可选六面加计标定后启用），由 OpenVINS 在线估计零偏并结合已标定的 `camera.time_offset = -0.000387 s` 运行。

## 4. 下视外参标定值与名义 ToF 外参

配置文件 [`libflyrat/configs/camera/ov9281_640x400.yaml`](../../../libflyrat/configs/camera/ov9281_640x400.yaml) 已完成 2026-12-09 Kalibr 联合标定并置 **`calibrated: true`**（相机-IMU 外参已精确标定，ToF 外参 `T_body_tof` 仍为尺量名义值）：

```yaml
# 实测标定下视安装（p_body = T_body_camera * p_camera = inv(T_cam_imu)）：
#   cam +x (图像右) -> body +y (机左)
#   cam +y (图像下) -> body +x (机前)
#   cam +z (光轴)   -> body -z (机下)
#   p_cam_in_body   = (+24.2, -6.6, -9.2) mm，time_offset = -0.000387 s
imu:
  T_body_camera:
    [  0.017850793,  0.999360915,  0.030969529,  0.024197753,
       0.999798226, -0.017556097, -0.009761660, -0.006636015,
      -0.009211717,  0.031137533, -0.999472660, -0.009166093,
       0.0,          0.0,          0.0,          1.0 ]

# 下视 ToF 尺量名义值（p_body = T_body_tof * p_tof）：
tof:
  T_body_tof:
    [ 0.0,  1.0,  0.0,  0.024,
      1.0,  0.0,  0.0,  0.008,
      0.0,  0.0, -1.0, -0.010,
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

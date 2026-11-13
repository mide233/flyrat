# 下视 ToF + VIO 速度观测

最后更新：2026-11-13

## 1. 目标与范围

在室内 1–5 m 场景中，用 SchurVINS 的 VIO 位姿/速度加上下视 VL53L5CX ToF
高度，输出带垂直补偿的三维速度观测：

- 水平速度：直接使用 VIO 内部 `ImuState.vel`。
- 垂直速度：VIO 内部 `vz` 与下视 ToF 高度做互补修正。
- 输出世界系速度（VIO world，重力对齐、z 向上、yaw 任意）和机体系速度（FLU）。
- 本阶段只做观测、日志、回放和 ROS 发布，不接控制环。

明确不再使用气压计：

- 不轮询 `MSP_ALTITUDE` 作为高度源。
- 不使用 `MSP_RAW_BARO`。
- bag 中 type 4（baro）保留为 reserved，只读兼容旧文件，不再写入。

## 2. 数据流

```text
IMU ──► SchurVINS ──► ImuState snapshot
                         │  pos / quat / vel / ba / bg
                         │
                         ├─► v_world、v_body（水平直接用 VIO vel）
                         │
下视 ToF ──► 高度提取 ──► 垂直互补修正 ──► z_corr、vz_corr、健康标志
                         │
                         └─► pilot 日志 / bag / ROS
```

### 2.1 为什么只读 VIO 内部状态

SchurVINS 的 `curr_state` 已经包含 IMU 传播后的世界系速度，直接读取可以
避免在外部重复积分 IMU，也避免与 VIO 位姿不一致。ToF 只作为后端观测量，
不写回 SchurVINS 的优化状态，降低对第三方紧耦合优化器的侵入风险。

### 2.2 坐标系

| 名称 | 定义 |
|---|---|
| VIO world | SchurVINS 初始化时由重力对齐；z 向上，yaw 任意、不可观测 |
| body FLU | x 前、y 左、z 上，与 IMU 系一致 |
| ToF sensor | 下视安装，测量沿传感器 -z 方向到地面的距离 |

`curr_state.quat` 表示 body 到 world 的旋转，`curr_state.pos/vel` 是 body
原点在 world 系下的位置/速度。

由于 VIO world 的 yaw 任意，`/flyrat/velocity` 不能当作严格 ENU 直接送控制环；
本轮只用于观测、回放和可视化。

## 3. VIO 内部状态暴露

### 3.1 SchurVINS 只读快照

在 `libflyrat/third_party/schurvins/svo/include/svo/schur_vins.h` 增加：

```cpp
struct StateSnapshot {
    Eigen::Quaterniond quat = Eigen::Quaterniond::Identity();
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    Eigen::Vector3d vel = Eigen::Vector3d::Zero();
    Eigen::Vector3d ba = Eigen::Vector3d::Zero();
    Eigen::Vector3d bg = Eigen::Vector3d::Zero();
    double ts = -1.0;
};

StateSnapshot currentState() const;
```

实现位于 `schur_vins.cpp`，从 `curr_state` 拷贝，不暴露私有 `ImuState`。

### 3.2 后端接口

在 `libflyrat/include/flyrat/odometry/odometry.hpp` 增加：

```cpp
struct Velocity {
    Eigen::Vector3d world = Eigen::Vector3d::Zero();
    Eigen::Vector3d body = Eigen::Vector3d::Zero();
    bool valid = false;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

struct Result {
    State state = State::kNotInitialized;
    Pose pose;
    Velocity velocity;
    double timestamp = 0.0;
};
```

`SchurvinsBackend` 在 `State::kTracking` 时：

```text
velocity.world = snapshot.vel
velocity.body  = snapshot.quat.inverse() * snapshot.vel
velocity.valid = true
```

使用前先在台架对比 `snapshot.pos/quat` 与 `get_T_W_B()`：
位置差应 < 1 cm、姿态差 < 0.5°。若不一致，先查清原因，不能混用两套状态。

## 4. 下视 ToF 高度

### 4.1 高度提取

新增 `libflyrat/include/flyrat/estimation/tof_height.hpp`：

```cpp
struct TofHeightConfig {
    double lever_arm_z = 0.0;   // ToF 相对 IMU 的 z，向下为负
    int min_valid_zones = 4;
    double min_range_m = 0.03;
    double max_range_m = 3.5;
    double max_tilt_deg = 30.0;
};

struct TofHeightSample {
    double height_m = 0.0;
    double stamp_s = 0.0;
    bool valid = false;
};
```

算法：

1. 只取 `target_status == 5 || target_status == 9` 且 `nb_target > 0` 的区。
2. 有效区少于 `min_valid_zones` 时判无效。
3. 对有效距离取中值，抑制边缘区和多目标噪声。
4. 倾斜补偿：`h_sensor = median_distance * cos(roll) * cos(pitch)`。
5. 安装杆臂补偿：`h_body = h_sensor - lever_arm_z`。
6. 距离超出 `[0.03, 3.5] m` 或倾角超过 30° 判无效。

### 4.2 垂直互补修正

新增 `vertical_corrector.hpp/.cpp`，输入 VIO 的 `z`、`vz`、姿态和 ToF 高度，
输出修正后的 `z`、`vz` 与健康状态。

首次同时获得有效 ToF 和 VIO tracking 时：

```text
h0 = median(first 10 h_tof) - z_vio
```

之后：

```text
e = h_tof - (z_vio + h0)
```

有效时：

```text
vz_corr = vz_vio + Kv * e + b_v
z_corr  = z_vio + Kz * e
```

- 初值 `Kz = 0.25`、`Kv = 0.8`，按阶跃响应调整。
- `b_v` 为可选慢积分，时间常数约 10 s，限幅 ±0.2 m/s；第一版默认关闭。
- `e` 做 10–20 Hz 低通，避免 ToF 噪声直接进入速度。
- 门限：`|e| > max(0.15 m, 3σ)` 单帧拒绝；连续 1 s 超限则重新初始化 `h0`。
- `h0` 慢重锚：当 `|vz| < 0.03 m/s` 且 ToF 高度变化 < 1 cm 时，以约
  0.2 s⁻¹ 的增益把 `h0` 拉向 `h_tof - z`，消除起飞前 ToF/VIO 稳定过程
  捕获的常值偏置；运动时冻结，避免把真实升降当成偏置。

### 4.3 ToF 失效策略

| 失效时长 | 行为 |
|---|---|
| 0–200 ms | 保持上一修正量，继续输出，方差随时间放大 |
| 200 ms–2 s | 修正量缓慢衰减，`vertical_degraded = true` |
| > 2 s | `vertical_valid = false`，z/vz 退回原始 VIO，但继续发布并带 invalid 标志 |

重新有效：

- 同一地面且 VIO 未重锚：沿用 `h0`。
- VIO 重定位/重启：重置 `h0`、`b_v` 和修正量。
- 若误差长期超限，按连续 1 s 超限处理，重新初始化 `h0`。

### 4.4 时间同步

- ToF 的 `stamp` 是 `steady_clock`，bag 中通过 `Clock::toEpoch()` 转成 Unix 秒。
- pilot 缓存最近 0.5 s 的 VIO 状态，按时间戳找最近或线性插值。
- 增加 `tof_delay_ms` 参数（默认 0），补偿 I2C 读取和测距延迟；用静态阶跃实验标定。

## 5. ROS 与 bag

### 5.1 PosePayload 扩展

当前 `PosePayload` 为 64 B。扩展为 88 B，`decode_pose` 同时接受 64 B 和 88 B：

| 字段 | 大小 |
|---|---|
| position 3×f64 | 24 B |
| orientation 4×f64 | 32 B |
| velocity_world 3×f64 | 24 B |
| valid/state/velocity_valid/vertical_valid | 4 B |
| reserved | 4 B |
| 总计 | 88 B |

旧 64 B 报文解码后速度置零，保证旧 pilot / 旧 bag 仍可读。

### 5.2 ROS 话题

`flyrat_pilot_bridge`（机载 pilot 链路）：

- `odometry.twist.twist.linear`：机体系 FLU 速度。
- `/flyrat/velocity`：`geometry_msgs/Vector3Stamped`，VIO world 速度。
- `/flyrat/velocity_body`：机体系 FLU 速度，便于调试。
- `frame_id` 使用 `map`，文档和日志明确标注：重力对齐、z 向上、yaw 任意，不是 ENU。

`flyrat_odometry`（`flyrat_play` 传感器转发链路，`sensor_receiver_node` + `odometry_node`）：

- 只发布机体系速度，不发布 world 系 `/flyrat/velocity`，避免被控制节点误当成 ENU。
- `/flyrat/velocity_body`：`geometry_msgs/Vector3Stamped`，机体系 FLU 速度，
  `frame_id=imu_link`；`z` 为 ToF 修正后的 `vz`，水平来自 VIO。
- `nav_msgs/Odometry.twist.twist.linear`：同一机体系 FLU 速度。
- 原始 VIO 的 pose、path、TF 保持不变；ToF 只修正速度，不改位姿。
- `/flyrat/odometry/status` 增加 `velocity_valid`、`vertical_valid`、
  `vertical_degraded`、`tof_valid`、`tof_age_s`、`tof_height_m`、
  `tof_valid_zones`、`tof_frames`。
- ToF 失效超过 2 s 时仍发布 VIO 速度，但 `vertical_valid=0`、
  `vertical_degraded=1`，由消费方决定是否使用。
- 主要参数（`config/odometry.yaml` / launch）：

```text
enable_tof_vertical: true
tof_topic: /flyrat/sensors/tof_0
tof_lever_z: 0.0
tof_delay_ms: 0.0
vertical_kz: 0.25
vertical_kv: 0.8
```

- 纯双目模式（`use_imu=false`）不启用 ToF 垂直修正，节点会打印警告。

### 5.3 bag 与回放

- bag 仍为 `FLYRATB2`。
- type 1=相机、2=IMU、3=ToF、4=reserved、5=原始 VIO 位姿。
- 新增 `--velocity-csv <path>`：回放时读取 type 3 和 type 5，离线重跑垂直修正并输出：

```text
time,vio_z,vio_vz,tof_h,fused_z,fused_vz,err,tof_age,vertical_valid,degraded
```

- 运行时 pilot 每秒打印：
  `v_world`、`v_body`、`z`、`vz`、`tof_h`、`err`、`tof_age`、健康标志。

### 5.4 pilot 参数

```text
--tof                 启用四颗 ToF，索引 0 为下视
--tof-lever-z M       ToF 相对 IMU 的 z 偏移，向下为负
--tof-delay-ms MS     ToF 时间戳延迟补偿
--vertical-kz K       高度误差到 z 的增益
--vertical-kv K       高度误差到 vz 的增益
--velocity-log PATH   逐帧 CSV，含原始 VIO 与融合结果
```

回放带 ToF 记录的 `FLYRATB2` bag 时，pilot 会把 type 3 送入同一修正器，
因此可以用 `--replay DIR --velocity-log out.csv` 离线调参。

## 6. 阶段与验收

### R0 回退

- Betaflight revert 244，重烧 243-only，恢复配置。
- MSP 243 返回 72 B；MSP 244 返回 `$M!`。
- flyrat 新增部分回退提交，删除气压计代码，保留 ToF/pose/bag v2/两个 bug 修复。
- 全量 ctest 通过。

### V1 VIO 速度暴露

- pilot 能打印 `v_world` / `v_body`。
- 静止速度 RMS < 0.02 m/s。
- 与位姿差分对比，手持直线运动相位滞后 < 50 ms。
- `curr_state` 与 `get_T_W_B()` 一致性通过。

### V2 垂直修正

- 静态 5 min：ToF 高度噪声 σ < 10 mm；修正后 z 漂移 < 20 mm；vz RMS < 0.02 m/s。
- 0.3–3.0 m 高度扫掠：z 误差 < 30 mm，vz 误差 < 0.05 m/s，阶跃滞后 < 100 ms。
- ±20° 倾斜：高度误差 < 30 mm。
- ToF 遮挡 5 s：切换处 z 跳变 < 20 mm；2 s 后 `vertical_valid=false`；恢复后 1 s 内重新有效。

### V3 ROS 与回放

- `odometry.twist`、`/flyrat/velocity_body` 数值、时间戳、坐标系一致。
- `flyrat_play` 转发链路能收到 ToF 并发布修正后的机体系速度。
- 同段 bag 的离线 CSV 与在线日志误差 < 1 mm / 0.001 m/s。
- pilot CPU 增量 < 3% 单核，bag 无丢帧。

2026-11-13 实机验收通过：`flyrat_play` 传感器转发链路中的
`/flyrat/velocity_body` 与 `odometry.twist` 已能输出 ToF 修正后的机体系速度，
用户确认效果符合预期。

### V4 可选

- 水平速度与 VIO 位姿差分对比。
- ToF 失效退化策略调参。
- 下视光流或侧向测距（不在本轮）。

## 7. 风险与未决项

1. ToF 安装外参需要实测 `lever_arm_z`，最好也测 x/y 和安装倾角。
2. VIO world 的 yaw 任意，ROS 速度不是严格 ENU，不能直接接控制环。
3. ToF 量程约 3.5 m，室内 1–5 m 场景中高空会失效。
4. 相机、ToF、IMU 无硬件同步，需要 `tof_delay_ms` 和最近邻插值。
5. `curr_state` 与 `get_T_W_B()` 的一致性是前置验证项。
6. 当前下视 ToF 贴桌面（0 mm），精度验收必须抬起飞机后重新录 bag。
7. 固件整片擦除后依赖配置恢复，烧录前必须再次备份。

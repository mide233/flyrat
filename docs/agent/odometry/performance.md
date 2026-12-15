# RK3566 性能基线、MPP 硬件解码与算力调优

最后更新：2026-12-09

本文记录新架构（**OpenVINS 单目+ToF + 异步 DBoW2 BRIEF `LoopMapper` + MPP 硬件解码**）在实机 **TaiShanPi RK3566**（4×Cortex-A55 锁频 `performance @ 1.80 GHz`，1.9 GiB RAM，Buildroot Linux 6.1.141）上的实测性能基线与调优手段。

> 旧双目 `SchurVINS` 时代的性能优化记录（ARM NEON 宏修复、双目异步重投影等）留存于 git 历史中，当前架构已不再使用。

## 1. OV9281 硬件解码基准（`decode_bench`）

测试条件：RK3566 实机，`/dev/video10`（OV9281 640×400 MJPEG，原生 210 fps 采集、30 fps 交付），`--mode both --seconds 5`：

| 指标 | MPP 硬件解码 (`librockchip_mpp`) | CPU `cv::imdecode` |
|---|---:|---:|
| 成功帧 / 错误帧 | 150 / 0 | 150 / 0 |
| 平均耗时 | **5.79 ms** | 5.73 ms |
| p99 / 最大耗时 | **6.27 ms / 6.89 ms** | 6.50 ms / 6.54 ms |
| 输出格式 / info-change | NV12 Y 平面（零拷贝视图）/ 0 | GRAY8 |
| 像素一致性校验（MPP vs CPU） | `mean_abs = 0.00`，`max_abs = 1`（`PASS`） | — |
| 采集抖动（`gaps > 100 ms` / 错误） | 0 / 0（原生采集 210 fps，节流丢弃 811 帧） | — |

说明：640×400 分辨率下 MPP 硬件解码直接输出 NV12 亮度（Y）平面，不仅延迟稳定在 ~5.8 ms，还将解码算力从 Cortex-A55 卸载到 VPU，为 OpenVINS 与异步 `LoopMapper` 留出充足 CPU 预算。连续 10 帧失败时 `FrameDecoder` 自动回退至 CPU 解码。

## 2. 已落地的 RK3566 专项优化

- **CPU 调频锁定**：`.script/bringup.sh` 与 `.script/deploy_pilot_autostart.sh` 启动时自动将 `cpufreq` 切至 `performance`（锁定 1.80 GHz，消除默认 816 MHz 降频抖动）；
- **线程绑核与实时调度**（`libflyrat/include/flyrat/thread_name.hpp`）：MSP IMU 采控、单目采集/解码、OpenVINS 前端与异步 `LoopMapper` 分核隔离，关键采集链路配置 `SCHED_FIFO`；
- **编译与算法热路径**：启用 `-fno-math-errno -fno-trapping-math`；`TrackKLT.cpp` 在保持 `pyr_levels = 5`（240 px 捕获半径）的同时增加前后向 KLT 预滤波（`fb_err <= 1.5 px`）并将 RANSAC 置信度设为 `0.99`，彻底消除低空高速运动下的 `93 ms` RANSAC 长尾卡顿。

## 3. 全栈机载实测基线（`flyrat_pilot`）

测试条件：RK3566 实机全栈开启（1.80 GHz `performance`，OV9281 640×400@25 fps MPP 解码 + 单颗下视 VL53L5CX 4×4@60 Hz + BETAFPV G4 200 Hz IMU + 标定后 OpenVINS + 异步 `LoopMapper` 加载完整 `brief_k10L6.bin` 词典 + TCP 5001 遥测流）：

| 指标 | 实测值 | 预算 / 余量说明 |
|---|---:|---|
| DBoW2 词典加载时间（`brief_k10L6.bin`，58 MB） | **1.18 s** | 启动一次性加载 |
| 单颗下视 ToF 初始化时间 | **1.81 s** | 相比旧 4 颗方案（~7.2–10 s）大幅缩短 |
| 桌面纯 IMU 静态初始化时间 | **0.76 s** | 约 19 帧即可进入 `TRACKING` |
| 动态全栈稳态帧率（含回环与 2.5D 建图） | **25.0 fps（最低 23.91 fps）** | **0 相机丢帧**、0 MPP 回退 |
| 静置基线 `track_ms` / `age_ms`（avg / max） | **12.5 / 13.7 ms**；**12.9 / 14.3 ms** | 25 fps 帧周期 40 ms |
| 动态全栈常驻内存（`rss_mb`） | **361 MB** | 占 1.9 GiB 物理内存约 **19%**（含完整 DBoW2 词典） |
| 室内实机闭环建图（单圈绕行） | **`kfs=88, loops=1, cells=91, tof_ekf=465`** | 后台异步 PGO 不阻塞 25 Hz 前端 |
| 4-DoF Ceres PGO + 2.5D 高程重建（33 关键帧，主机单测） | **0.35 ms** | 在后台异步线程执行 |

### 3.1 带控制全栈余量（2026-12-12 实测）

含 `--control`（50 Hz）、200 Hz IMU 前向预测与 `--record` 录包：

| 项 | 台架静置 | 二飞空中满载（含回环建图） |
|---|---:|---:|
| `flyrat_pilot` CPU | ~43%（整机 12.5%） | 均值 100–122%，峰值 ~130%（总容量 400%） |
| `track_ms` | 3.7 ms | 均值 18–25 ms，峰值 ~56 ms（25 fps = 40 ms 预算，0 丢帧） |
| RSS | 353 MB | 362 MB（可用内存约 1.48 GB） |
| 控制线程 | ~1.2% 单核 | — |
| SoC 温度 | 60.6 °C（锁频 1.8 GHz） | 未测 |

结论：整机仍有约 2.7–3 个 A55 核心的余量；NPU 与 GPU 未使用。注意空中峰值 `track_ms` 偶发超过 40 ms，后续增加规划/跟踪任务时应绑到 Core 0/1，避免挤占 OpenVINS 的 Core 2/3。

## 4. 逐帧 Trace 与分析工具

开启逐帧计时日志：

```sh
.script/bringup.sh slam trace:=run1 max_frames:=600
python3 flyrat_pilot/tools/analyze_trace.py trace/run1 --skip 100
```

`trace_pilot.csv` 记录每帧的 `queue_ms`、`decode_ms`、`imu_wait_ms`、`collect_ms`、`track_ms`、`tof_ms`、`vertical_ms`、`pose_ms`、`publish_ms`、`interval_ms`、`age_ms` 及状态标志，便于定位任意阶段的延迟尖峰。

## 5. 算力与内存调优杠杆

若实飞场景纹理极密或需要进一步降低发热/功耗，可通过 `flyrat_pilot` 命令行参数直接调节（无需重编译）：

| 参数 | 默认值 | 调优方向与权衡 |
|---|---:|---|
| `--fps` | `25` | 降为 `20` 可扩大帧预算至 50 ms；最高不建议超过 `30` |
| `--num-pts` | `150` | OpenVINS 跟踪特征上限，降为 `100–120` 可显著降低 `track_ms` |
| `--max-clones` | `11` | 滑动窗口克隆数，降为 `8–9` 可减小 MSCKF 协方差更新开销 |
| `--max-slam` | `15` | 状态向量内 SLAM 路标数，对 EKF 矩阵维度影响最大（三次方复杂度），当前已调优至 `15` |
| `--acc-noise-scale` | `3.5` | 加计噪声放大系数；一飞带桨数据扫描 `3.0–4.5` 最优，`1.5` 会在激进动作时与 ToF 冲突并发散（勿调低） |
| `--tof-ekf-sigma` | `0.10` | 下视 ToF EKF 量测标准差（m），温和锁定尺度而不拉偏垂直态 |
| `--opencv-threads` | `2` | 留出 2 核给解码、MSP/ToF 与异步 `LoopMapper` |
| `--tof-resolution` / `--tof-hz` | `4` / `60` | 建图需要更高空间分辨率时可切 `8`（8×8 @ `15` Hz），CPU 影响极小 |
| `--vocab ""` | 自动加载 | 不加载 58 MB DBoW2 词典，自动回退 ORB 匹配，RSS 可从 ~361 MB 降至 ~60 MB |
| `--no-mapping` | 开启 | 仅跑纯里程计调试时可关闭回环与 2.5D 高程地图 |

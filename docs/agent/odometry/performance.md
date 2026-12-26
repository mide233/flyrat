# 机载性能基线与算力调优（Cubie A7Z / RK3566）

最后更新：2026-12-26

本文记录 **OpenVINS 单目+ToF + 异步 DBoW2 BRIEF `LoopMapper`** 在当前主平台 **Radxa Cubie A7Z**（Allwinner A733，6×Cortex-A55 @ 1.79 GHz + 2×Cortex-A76 @ 2.00 GHz，899 MiB RAM + `zram0` + 4 GiB swap，Debian 13）上的实测基线，以及历史平台 **TaiShanPi RK3566**（4×Cortex-A55 @ 1.80 GHz，MPP 硬件解码）的对照数据。

> 旧双目 `SchurVINS` 时代的性能优化记录留存于 git 历史中，当前架构已不再使用。

## 1. Cubie A7Z 全栈基线（当前主平台）

采用 `pinThreadForRole()` big.LITTLE 自动拓扑绑核：OpenVINS → A76 `{6,7}`、MSP/控制 → A55 `{0}`、相机/CPU 解码/双 ToF → A55 `{1,2,3}`、`LoopMapper` → A55 `{4,5}`；运行参数为 OV9281 640×400@25 fps CPU 解码 + 双 VL53L5CX 4×4@60 Hz + TAKER G4 200 Hz IMU + 完整 `brief_k10L6.bin` 词典。

| 指标 | 台架全栈压测 | 实飞满载 `r0005`（138.3 s，含控制+录包） |
|---|---:|---:|
| DBoW2 词典加载时间（58 MB） | **531.9 ms** | 同左 |
| 双 ToF 初始化时间 | **3.30 s** | 同左 |
| CPU MJPEG 解码 | **avg 2.63 ms / p99 5.30 ms / max 7.92 ms**（CPU 9.1%，0 错） | 0 错 |
| 稳态帧率 / 丢帧 | **25.0 fps / `skipped=0, dropped=0`** | **25.0 fps / `dropped=0`** |
| `track_ms`（运行在 A76） | **6.2–9.0 ms**（均值） | **~13.7–15.5 ms** |
| `age_ms`（均值） | **13.6–13.9 ms** | — |
| 闭环建图产出 | — | **`kfs=253, loops=16, cells=962, 77.1 m`** |
| 整机 CPU 占用 | **58%–71% / 800%** | **102.2% / 800%** |
| 常驻内存（`rss_mb`） | **353 MB**（剩余物理内存 328 MiB，Swap 0 B） | **364 MB** |
| SoC 温度 | **~50.7 °C** | 未测 |

结论：在 8 核 A733 平台上开启完整 SLAM + 双 ToF + 50 Hz 速度保持 + 16 次回环建图 + 录包，总 CPU 仅占 **~12.8%**，帧预算（40 ms）与内存余量均十分充足；VIP9000 NPU（3 TOPS）与 GPU 仍完全空闲。

## 2. 历史对照：RK3566 + OV9281 MPP 硬件解码

测试条件：RK3566 实机（4×Cortex-A55 锁频 `performance @ 1.80 GHz`，1.9 GiB RAM，Buildroot Linux 6.1.141），`/dev/video10`（640×400 MJPEG，210 fps 采集、30 fps 交付），`--mode both --seconds 5`：

| 指标 | MPP 硬件解码 (`librockchip_mpp`) | CPU `cv::imdecode` |
|---|---:|---:|
| 成功帧 / 错误帧 | 150 / 0 | 150 / 0 |
| 平均耗时 | **5.79 ms** | 5.73 ms |
| p99 / 最大耗时 | **6.27 ms / 6.89 ms** | 6.50 ms / 6.54 ms |
| 输出格式 / info-change | NV12 Y 平面（零拷贝视图）/ 0 | GRAY8 |
| 像素一致性校验（MPP vs CPU） | `mean_abs = 0.00`，`max_abs = 1`（`PASS`） | — |
| 采集抖动（`gaps > 100 ms` / 错误） | 0 / 0（原生采集 210 fps，节流丢弃 811 帧） | — |

连续 10 帧失败时 `FrameDecoder` 自动回退至 CPU 解码。

## 3. 历史对照：RK3566 全栈基线（`flyrat_pilot`）

| 指标 | 实测值 | 说明 |
|---|---:|---|
| DBoW2 词典加载 / 单颗 ToF 初始化 | **1.18 s / 1.81 s** | 58 MB 词典，单颗下视 ToF |
| 桌面纯 IMU 静态初始化 | **0.76 s** | 约 19 帧进入 `TRACKING` |
| 动态全栈稳态帧率 | **25.0 fps（最低 23.91 fps）** | 0 相机丢帧、0 MPP 回退 |
| 静置 `track_ms` / `age_ms`（avg / max） | **12.5 / 13.7 ms**；**12.9 / 14.3 ms** | 40 ms 帧预算 |
| 二飞空中满载 CPU / `track_ms` / RSS | **100–122%（峰 ~130%）/ 400%**；**18–25 ms（峰 ~56 ms）**；**362 MB** | 含 `--control` 与 `--record` |
| 室内实机闭环（单圈绕行） | **`kfs=88, loops=1, cells=91, tof_ekf=465`** | 后台 Ceres PGO 33 关键帧仅 `0.35 ms` |
| SoC 温度（台架静置） | **60.6 °C**（锁频 1.8 GHz） | — |

已落地的通用优化：编译期 `-fno-math-errno -fno-trapping-math`、`TrackKLT.cpp` 前后向 KLT 预滤波（`fb_err <= 1.5 px`）+ RANSAC 置信度 `0.99`（消除高速运动 `93 ms` 长尾卡顿）；RK3566 另开启 `cpufreq=performance`（1.80 GHz）与 `SCHED_FIFO`。

## 4. 逐帧 Trace 与分析工具

开启逐帧计时日志：

```sh
.script/bringup.sh slam trace:=run1 max_frames:=600
python3 flyrat_pilot/tools/analyze_trace.py trace/run1 --skip 100
```

`trace_pilot.csv` 记录每帧的 `queue_ms`、`decode_ms`、`imu_wait_ms`、`collect_ms`、`track_ms`、`tof_ms`、`vertical_ms`、`pose_ms`、`publish_ms`、`interval_ms`、`age_ms` 及状态标志，便于定位任意阶段的延迟尖峰。

## 5. 算力与内存调优杠杆

可通过 `flyrat_pilot` 命令行参数直接调节（无需重编译）：

| 参数 | 默认值 | 调优方向与权衡 |
|---|---:|---|
| `--fps` | `25` | 降为 `20` 可扩大帧预算至 50 ms；最高不建议超过 `30` |
| `--num-pts` | `150` | OpenVINS 跟踪特征上限，降为 `100–120` 可显著降低 `track_ms` |
| `--max-clones` | `11` | 滑动窗口克隆数，降为 `8–9` 可减小 MSCKF 协方差更新开销 |
| `--max-slam` | `15` | 状态向量内 SLAM 路标数，对 EKF 矩阵维度影响最大（三次方复杂度） |
| `--acc-noise-scale` | `3.5` | 加计噪声放大系数；带桨数据扫描 `3.0–4.5` 最优，`1.5` 会与 ToF 冲突发散（勿调低） |
| `--tof-ekf-sigma` | `0.05` | 下视 ToF EKF 量测标准差（m），配合 `chi2 <= 6.635` 与 `tof_saw_step_jump` 守卫 |
| `--opencv-threads` | `2` | 留出核心给解码、MSP/ToF 与异步 `LoopMapper` |
| `--tof-resolution` / `--tof-hz` | `4` / `60` | 建图需要更高空间分辨率时可切 `8`（8×8 @ `15` Hz），CPU 影响极小 |
| `--vocab ""` | 自动加载 | 不加载 58 MB DBoW2 词典，自动回退 ORB 匹配，RSS 可从 ~364 MB 降至 ~60 MB |
| `--no-mapping` | 开启 | 仅跑纯里程计调试时可关闭回环与 2.5D 高程地图 |

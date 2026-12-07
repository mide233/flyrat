# RK3566 性能基线、MPP 硬件解码与算力调优

最后更新：2026-12-07

本文记录新架构（**OpenVINS 单目+ToF + 异步 DBoW2 BRIEF `LoopMapper` + MPP 硬件解码**）在实机 **TaiShanPi RK3566**（4×Cortex-A55 @ ~816 MHz，1.9 GiB RAM，Buildroot Linux 6.1.141）上的实测性能基线与调优手段。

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

## 2. 全栈机载实测基线（`flyrat_pilot`）

测试条件：RK3566 实机全栈开启（OV9281 640×400@25 fps MPP 解码 + 单颗下视 VL53L5CX 4×4@60 Hz + BETAFPV G4 200 Hz IMU + OpenVINS + 异步 `LoopMapper` 加载完整 `brief_k10L6.bin` 词典 + TCP 5001 遥测流）：

| 指标 | 实测值 | 预算 / 余量说明 |
|---|---:|---|
| DBoW2 词典加载时间（`brief_k10L6.bin`，58 MB） | **1.18 s** | 启动一次性加载 |
| 单颗下视 ToF 初始化时间 | **1.81 s** | 相比旧 4 颗方案（~7.2–10 s）大幅缩短 |
| 稳态处理帧率（`slam_fps` / `camera_fps`） | **25.04 / 25.04 fps** | 0 丢帧、0 跳帧、0 MPP 回退 |
| OpenVINS 单帧耗时（`track_ms` avg / max） | **12.5 ms / 13.7 ms** | 25 fps 帧周期 40 ms，约 **3× 余量** |
| 端到端帧年龄（`age_ms` avg / max） | **12.9 ms / 14.3 ms** | 含 10 ms IMU lookahead 等待 |
| 进程 CPU 占用（4 核满载 = 400%） | **105%** | 总 SoC 利用率约 **26%** |
| 进程常驻内存（`rss_mb`） | **353 MB** | 占 1.9 GiB 物理内存约 **18%**（含完整 DBoW2 词典） |
| 4-DoF Ceres PGO + 2.5D 高程重建（33 关键帧，主机单测） | **0.35 ms** | 在后台异步线程执行，不阻塞前端 |

> 注：以上 RK3566 数据在静置桌面（未初始化）阶段测得；抬离桌面进入 `TRACKING` 状态并持续提取特征、三角化与触发关键帧后，预计 `track_ms` 升至 ~18–26 ms、CPU 升至 ~160–220%，仍处于 40 ms 帧预算与 400% 四核上限内。建议首次手持飞行时加 `--trace /tmp/trace` 复测并归档真实运动态数据。

## 3. 逐帧 Trace 与分析工具

开启逐帧计时日志：

```sh
.script/bringup.sh slam trace:=run1 max_frames:=600
python3 flyrat_pilot/tools/analyze_trace.py trace/run1 --skip 100
```

`trace_pilot.csv` 记录每帧的 `queue_ms`、`decode_ms`、`imu_wait_ms`、`collect_ms`、`track_ms`、`tof_ms`、`vertical_ms`、`pose_ms`、`publish_ms`、`interval_ms`、`age_ms` 及状态标志，便于定位任意阶段的延迟尖峰。

## 4. 算力与内存调优杠杆

若实飞场景纹理极密或需要进一步降低发热/功耗，可通过 `flyrat_pilot` 命令行参数直接调节（无需重编译）：

| 参数 | 默认值 | 调优方向与权衡 |
|---|---:|---|
| `--fps` | `25` | 降为 `20` 可扩大帧预算至 50 ms；最高不建议超过 `30` |
| `--num-pts` | `150` | OpenVINS 跟踪特征上限，降为 `100–120` 可显著降低 `track_ms` |
| `--max-clones` | `11` | 滑动窗口克隆数，降为 `8–9` 可减小 MSCKF 协方差更新开销 |
| `--max-slam` | `25` | 状态向量内 SLAM 路标数，对 EKF 矩阵维度影响最大（三次方复杂度），紧张时可降至 `15` |
| `--opencv-threads` | `2` | 留出 2 核给解码、MSP/ToF 与异步 `LoopMapper` |
| `--tof-resolution` / `--tof-hz` | `4` / `60` | 建图需要更高空间分辨率时可切 `8`（8×8 @ `15` Hz），CPU 影响极小 |
| `--vocab ""` | 自动加载 | 不加载 58 MB DBoW2 词典，自动回退 ORB 匹配，RSS 可从 ~353 MB 降至 ~60 MB |
| `--no-mapping` | 开启 | 仅跑纯里程计调试时可关闭回环与 2.5D 高程地图 |

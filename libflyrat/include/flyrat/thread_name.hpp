// SPDX-License-Identifier: MIT
#pragma once

#include <algorithm>
#include <fstream>
#include <initializer_list>
#include <string>
#include <thread>
#include <vector>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

namespace flyrat {

enum class ThreadRole {
    kRealtimeIo,   // 200 Hz MSP + 50 Hz SCHED_FIFO control loop
    kControlMpc,   // 100 Hz ACRO Ommpc/OSQP control loop (needs big core)
    kSensorIo,     // Camera V4L2 capture, JPEG decode, ToF reader
    kLoopMapper,   // Async DBoW2 BRIEF + Ceres 4-DoF PGO + elevation grid
    kSlamFrontend, // OpenVINS frontend + OpenCV workers
};

struct CpuTopology {
    unsigned ncpu = 0;
    bool heterogeneous = false;
    std::vector<int> little_cores;
    std::vector<int> big_cores;
};

// pthread_setname_np truncates names to 15 characters (plus the terminator).
inline void setThreadName(const char* name)
{
#if defined(__linux__)
    if (name != nullptr && name[0] != '\0') {
        (void)pthread_setname_np(pthread_self(), name);
    }
#else
    (void)name;
#endif
}

// Discover Linux CPU capacity topology once per process. On Allwinner A733
// (Cubie A7Z), cpu0..5 report capacity 385 (Cortex-A55) and cpu6..7 report
// 1024 (Cortex-A76). Symmetric SoCs (e.g., RK3566 4x A55) set heterogeneous=false.
inline const CpuTopology& cpuTopology()
{
    static const CpuTopology topo = []() {
        CpuTopology out;
#if defined(__linux__)
        out.ncpu = std::thread::hardware_concurrency();
        std::vector<std::pair<int, int>> caps;
        int min_cap = 0;
        int max_cap = 0;
        bool have_any = false;
        for (unsigned i = 0; i < out.ncpu; ++i) {
            const std::string path = "/sys/devices/system/cpu/cpu"
                + std::to_string(i) + "/cpu_capacity";
            std::ifstream in(path);
            int cap = 0;
            if (in >> cap && cap > 0) {
                caps.emplace_back(static_cast<int>(i), cap);
                if (!have_any) {
                    min_cap = max_cap = cap;
                    have_any = true;
                } else {
                    min_cap = std::min(min_cap, cap);
                    max_cap = std::max(max_cap, cap);
                }
            }
        }
        if (have_any && max_cap > min_cap && caps.size() == out.ncpu) {
            out.heterogeneous = true;
            for (const auto& entry : caps) {
                if (entry.second == max_cap) {
                    out.big_cores.push_back(entry.first);
                } else {
                    out.little_cores.push_back(entry.first);
                }
            }
        }
#endif
        return out;
    }();
    return topo;
}

inline bool pinThreadToCoreList(const std::vector<int>& cores)
{
#if defined(__linux__)
    const unsigned ncpu = std::thread::hardware_concurrency();
    if (ncpu < 4 || cores.empty()) {
        return false;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    bool any = false;
    for (int core : cores) {
        if (core >= 0 && static_cast<unsigned>(core) < ncpu) {
            CPU_SET(core, &set);
            any = true;
        }
    }
    if (!any) {
        return false;
    }
    return pthread_setaffinity_np(pthread_self(), sizeof(set), &set) == 0;
#else
    (void)cores;
    return false;
#endif
}

// Pin the calling thread to the given CPU cores when running on >= 4 cores
// (e.g., RK3566 quad-core Cortex-A55). Safe no-op on smaller hosts / non-Linux.
inline bool pinThreadToCores(std::initializer_list<int> cores)
{
    return pinThreadToCoreList(std::vector<int>(cores.begin(), cores.end()));
}

// Pin the calling thread according to its logical role, adapting cleanly
// between heterogeneous big.LITTLE SoCs (e.g., Cubie A7Z: 6x A55 + 2x A76)
// and symmetric quad-core SoCs (e.g., RK3566: 4x A55).
inline bool pinThreadForRole(ThreadRole role)
{
#if defined(__linux__)
    const CpuTopology& topo = cpuTopology();
    if (topo.ncpu < 4) {
        return false;
    }
    if (topo.heterogeneous && !topo.big_cores.empty() && !topo.little_cores.empty()) {
        switch (role) {
        case ThreadRole::kSlamFrontend:
        case ThreadRole::kControlMpc:
            return pinThreadToCoreList(topo.big_cores);
        case ThreadRole::kRealtimeIo:
            return pinThreadToCoreList({ topo.little_cores[0] });
        case ThreadRole::kSensorIo:
            if (topo.little_cores.size() >= 4) {
                return pinThreadToCoreList({
                    topo.little_cores[1], topo.little_cores[2], topo.little_cores[3]
                });
            }
            if (topo.little_cores.size() >= 2) {
                return pinThreadToCoreList({ topo.little_cores[1] });
            }
            return pinThreadToCoreList(topo.little_cores);
        case ThreadRole::kLoopMapper:
            if (topo.little_cores.size() >= 6) {
                return pinThreadToCoreList({
                    topo.little_cores[4], topo.little_cores[5]
                });
            }
            if (topo.little_cores.size() >= 2) {
                return pinThreadToCoreList({ topo.little_cores.back() });
            }
            return pinThreadToCoreList({ topo.big_cores.back() });
        }
    }
    switch (role) {
    case ThreadRole::kRealtimeIo:
    case ThreadRole::kControlMpc:
        return pinThreadToCores({ 0 });
    case ThreadRole::kSensorIo:
        return pinThreadToCores({ 0, 1 });
    case ThreadRole::kLoopMapper:
        return pinThreadToCores({ 1 });
    case ThreadRole::kSlamFrontend:
        return pinThreadToCores({ 2, 3 });
    }
    return false;
#else
    (void)role;
    return false;
#endif
}

// Elevate the calling thread to SCHED_FIFO real-time scheduling when permitted
// (e.g., running as root on RK3566). Silently returns false without CAP_SYS_NICE.
inline bool setThreadRealtimePriority(int priority)
{
#if defined(__linux__)
    const int min_p = sched_get_priority_min(SCHED_FIFO);
    const int max_p = sched_get_priority_max(SCHED_FIFO);
    if (min_p < 0 || max_p < 0) {
        return false;
    }
    sched_param param {};
    if (priority < min_p) {
        priority = min_p;
    } else if (priority > max_p) {
        priority = max_p;
    }
    param.sched_priority = priority;
    return pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0;
#else
    (void)priority;
    return false;
#endif
}

} // namespace flyrat

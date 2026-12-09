// SPDX-License-Identifier: MIT
#pragma once

#include <initializer_list>
#include <thread>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

namespace flyrat {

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

// Pin the calling thread to the given CPU cores when running on >= 4 cores
// (e.g., RK3566 quad-core Cortex-A55). Safe no-op on smaller hosts / non-Linux.
inline bool pinThreadToCores(std::initializer_list<int> cores)
{
#if defined(__linux__)
    const unsigned ncpu = std::thread::hardware_concurrency();
    if (ncpu < 4 || cores.size() == 0) {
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

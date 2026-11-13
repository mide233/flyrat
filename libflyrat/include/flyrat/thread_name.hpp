// SPDX-License-Identifier: MIT
#pragma once

#if defined(__linux__)
#include <pthread.h>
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

} // namespace flyrat

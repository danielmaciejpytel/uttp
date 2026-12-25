#pragma once
// Clock of the pose layers (performance counter units) that runs with the player's kinematics calls: from one call to the next it counts at
// most kMaxStepSeconds. One long picture (a hitch, a pause) is a short time on it, so the layers keep what they hold and take one normal
// step; a layer that is skipped, or a target that is no longer sent, while the pictures go on ages in full. The first call of a player and
// the time without one count nothing, except what Interrupt() adds. Atomics only: the kinematics hook drives it, any thread reads it.

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include <atomic>
#include <cstdint>

namespace utpp::mm::hookclock
{
inline constexpr double kMaxStepSeconds = 0.1;

inline std::atomic<int64_t> g_call{0};  // counter value of the last call, 0 = none yet
inline std::atomic<int64_t> g_clock{1}; // never 0: a stored 0 means "never" in the layers

inline int64_t Frequency()
{
    static const int64_t f = [] {
        LARGE_INTEGER q;
        QueryPerformanceFrequency(&q);
        return q.QuadPart > 0 ? static_cast<int64_t>(q.QuadPart) : int64_t{1};
    }();
    return f;
}

inline int64_t Read()
{
    return g_clock.load(std::memory_order_relaxed);
}

// Every kinematics call of the player, before any early return of the hook.
inline void NoteCall(int64_t aNowTicks)
{
    const int64_t most = static_cast<int64_t>(kMaxStepSeconds * static_cast<double>(Frequency()));
    const int64_t before = g_call.exchange(aNowTicks, std::memory_order_relaxed);
    if (before != 0 && aNowTicks > before)
        g_clock.fetch_add(aNowTicks - before < most ? aNowTicks - before : most, std::memory_order_relaxed);
}

// The player is gone: nothing held or sent before counts for the next one.
inline void Interrupt()
{
    g_clock.fetch_add(Frequency(), std::memory_order_relaxed);
}

// Seconds from aThen (a Read(), 0 = never) to aNow. Never negative: a message can carry a value newer than aNow.
inline float Age(int64_t aNow, int64_t aThen)
{
    if (aThen == 0)
        return 1e9f;
    return aNow > aThen ? static_cast<float>(static_cast<double>(aNow - aThen) / static_cast<double>(Frequency())) : 0.0f;
}
} // namespace utpp::mm::hookclock

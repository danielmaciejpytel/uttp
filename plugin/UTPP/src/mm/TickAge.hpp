#pragma once
#include <atomic>
#include <cstdint>

namespace utpp::mm
{
// Stamps seen ahead of the reader's clock and accepted (each one a frame that used to fall back to the game's pose); diagnostics only.
inline std::atomic<uint64_t> g_futureStamps{0};

// Age checks of QPC stamps written by one thread and read by another (camera heartbeat, published pose, mapping receipts).
// A reader takes its clock first and checks the stamp later; another thread may publish in between, so a fresh stamp can be a few
// microseconds AHEAD of the reader's clock. Such a stamp is fresh, not invalid: rejecting it dropped the published pose for that
// animation job, and V showed the game's own pose for one frame. A stamp is fresh while |now - stamp| <= maxAge (overflow safe).
inline bool TicksWithin(int64_t now, int64_t stamp, int64_t maxAge)
{
    const uint64_t a = static_cast<uint64_t>(now), b = static_cast<uint64_t>(stamp);
    const uint64_t diff = now >= stamp ? a - b : b - a;
    const bool within = diff <= static_cast<uint64_t>(maxAge);
    if (within && now < stamp)
        g_futureStamps.fetch_add(1, std::memory_order_relaxed);
    return within;
}

// Valid positive stamp within maxAge (maxAge <= 0 denies).
inline bool TicksFresh(int64_t now, int64_t stamp, int64_t maxAge)
{
    return stamp > 0 && maxAge > 0 && TicksWithin(now, stamp, maxAge);
}

// Stale check with an optional limit: maxAge <= 0 accepts any age.
inline bool TicksNotStale(int64_t now, int64_t stamp, int64_t maxAge)
{
    return maxAge <= 0 || TicksWithin(now, stamp, maxAge);
}
} // namespace utpp::mm

#pragma once
#include <atomic>
#include <cstdint>
#include "TickAge.hpp"

namespace utpp::mm
{
// Camera-owned heartbeat. A single atomic publishes permission and its age
// together: zero denies, a positive QPC timestamp allows only while fresh.
// False is published BEFORE entering FPP; true from the first written third-person camera frame on, also while the camera still pulls back
// (V's body is in view then; withheld until the end, the game's own kneeling or standing base showed for that time).
// The locomotion fade and delayed feed must never reopen this gate.
class PerspectiveWriteGate
{
public:
    void Publish(bool tpp, int64_t ticks)
    {
        m_stamp.store(tpp && ticks > 0 ? ticks : 0, std::memory_order_release);
    }
    void Reset() { m_stamp.store(0, std::memory_order_release); }
    // the last publish (0 = revoked / never): a re-arm that keeps V's pose restores it (Main.cpp ArmLocked)
    int64_t Stamp() const { return m_stamp.load(std::memory_order_acquire); }
    bool Allows(int64_t now, int64_t maxAge) const
    {
        const int64_t stamp = m_stamp.load(std::memory_order_acquire);
        return TicksFresh(now, stamp, maxAge);
    }
private:
    std::atomic<int64_t> m_stamp{0};
};
} // namespace utpp::mm

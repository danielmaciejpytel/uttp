// Walk by default (CET mm.walkByDefault): the pace V moves at, from one held / released sprint key.
//
// Nothing held = walk, the key held = run, pressed again within kPaceGapNs of its release and held = sprint. The run is also kept for
// kPaceGapNs after a release, so a double press goes walk - run - sprint without a walk in between. The walk toggle key flips the base pace
// (walk / run). Pure state logic on a caller clock (steady, nanoseconds): no game types, unit tested in tests/PaceCoreTest.cpp.
//
// The key is sampled (Step), not counted from events: the script reads the action value in every locomotion update and before every sprint
// decision, so several calls in one frame and a missed event (pause menu, save load) give the same result.
#pragma once

#include <cstdint>

namespace utpp::pace
{
inline constexpr int64_t kPaceGapNs = 250000000; // release -> second press, and the run kept after a release

// values the script compares (scripts/utpp_default_pace.reds)
enum Pace : int32_t
{
    kPaceWalk = 1,
    kPaceRun = 2,
    kPaceSprint = 3,
};

// option values (UTPPSetDefaultPace)
enum Mode : int32_t
{
    kModeOff = 0,
    kModeOn = 1,
};

class PaceCore
{
public:
    void Reset()
    {
        *this = PaceCore{};
    }

    void FlipBase()
    {
        m_baseRun = !m_baseRun;
    }

    bool BaseRun() const
    {
        return m_baseRun;
    }

    uint32_t Presses() const
    {
        return m_presses;
    }

    uint32_t DoublePresses() const
    {
        return m_doublePresses;
    }

    // seconds from the press to the last sample, 0 while the key is up
    float HeldSeconds() const
    {
        return m_held ? static_cast<float>(static_cast<double>(m_sampleNs - m_pressNs) * 1e-9) : 0.0f;
    }

    Pace Step(bool aHeld, int64_t aNowNs)
    {
        m_sampleNs = aNowNs;
        if (aHeld && !m_held)
        {
            m_held = true;
            m_pressNs = aNowNs;
            m_armed = InGap(aNowNs);
            ++m_presses;
            if (m_armed)
                ++m_doublePresses;
        }
        else if (!aHeld && m_held)
        {
            m_held = false;
            m_armed = false;
            m_released = true;
            m_releaseNs = aNowNs;
        }
        if (m_held)
            return m_armed ? kPaceSprint : kPaceRun;
        return m_baseRun || InGap(aNowNs) ? kPaceRun : kPaceWalk;
    }

private:
    bool InGap(int64_t aNowNs) const
    {
        return m_released && aNowNs >= m_releaseNs && aNowNs - m_releaseNs <= kPaceGapNs;
    }

    bool m_held = false;
    bool m_armed = false;    // this hold began as the second press
    bool m_released = false; // a release was seen (m_releaseNs valid)
    bool m_baseRun = false;
    int64_t m_pressNs = 0, m_releaseNs = 0, m_sampleNs = 0;
    uint32_t m_presses = 0;
    uint32_t m_doublePresses = 0;
};
} // namespace utpp::pace

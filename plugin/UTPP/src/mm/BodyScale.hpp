// Body scale of the third-person player (UTPPSetBodyScale): one uniform factor in the scale field of the Root bone, written right before
// the game's forward kinematics and taken back right after it. The kinematics multiply a bone's scale down the hierarchy, so the body, the
// clothes, the head and the hair grow or shrink about the floor point under V; every joint keeps its angle. Nothing of it stays in the
// pose buffer: the buffer is reused by the next frame, and the layers before the kinematics assume unit scale.
// Written only for the player's call while the third-person write permission holds and no ragdoll owns the pose; otherwise the size is the
// game's. Factor 1 (the default) = no write at all.
#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace utpp::mm::bodyscale
{
inline constexpr float kMin = 0.85f, kMax = 1.15f;
inline constexpr float kRatePerSecond = 0.5f;   // largest change of the factor
inline constexpr size_t kRecordFloats = 12;     // position, rotation, scale (4 floats each)
inline constexpr float kUnitTolerance = 1e-3f;  // the Root record must hold the unit transform the rig ships

inline float Clamp(float aScale) { return std::isfinite(aScale) ? std::clamp(aScale, kMin, kMax) : 1.0f; }

// The factor of this call: toward the target at a limited rate; a call without permission starts from the game's size again.
struct Fade
{
    float value = 1.0f;
    int64_t ticks = 0;
    float Step(bool aAllowed, float aTarget, int64_t aNow, int64_t aFrequency)
    {
        if (!aAllowed || aFrequency <= 0)
        {
            value = 1.0f;
            ticks = 0;
            return value;
        }
        const double dt = ticks ? std::clamp(static_cast<double>(aNow - ticks) / static_cast<double>(aFrequency), 0.0, 0.1) : 0.0;
        ticks = aNow;
        const float step = static_cast<float>(dt) * kRatePerSecond;
        value = std::clamp(Clamp(aTarget), value - step, value + step);
        return value;
    }
};

// Scale of one Root record for the duration of one kinematics call.
class RootWrite
{
public:
    // False = nothing written (factor 1, or a Root record that is not at the origin with unit scale).
    bool Begin(float* aRootRecord, float aScale)
    {
        m_scale = nullptr;
        if (!aRootRecord || !std::isfinite(aScale) || aScale == 1.0f)
            return false;
        float* s = aRootRecord + 8;
        for (int i = 0; i < 3; ++i)
            if (!(std::fabs(aRootRecord[i]) <= kUnitTolerance) || !(std::fabs(s[i] - 1.0f) <= kUnitTolerance))
                return false;
        for (int i = 0; i < 3; ++i)
        {
            m_before[i] = s[i];
            s[i] = aScale;
        }
        m_scale = s;
        return true;
    }
    void End()
    {
        if (m_scale)
            for (int i = 0; i < 3; ++i)
                m_scale[i] = m_before[i];
        m_scale = nullptr;
    }

private:
    float* m_scale = nullptr;
    float m_before[3] = {};
};

inline std::atomic<float> g_target{1.0f};
// Counters since the last setting call (read by the native's log line).
inline std::atomic<uint64_t> g_calls{0}, g_written{0}, g_refused{0};
inline std::atomic<float> g_last{1.0f};
} // namespace utpp::mm::bodyscale

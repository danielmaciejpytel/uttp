// Body height of the third-person player in centimetres against the game's height: one uniform factor in the scale field of the Root bone,
// written right before the game's forward kinematics and taken back right after it. The settings (body.statureMale / body.statureFemale)
// count from a height above the game's; utpp_motion adds that zero, everything here is against the game's height. The kinematics multiply a
// bone's scale down the hierarchy, so the body, the clothes, the head and the hair grow or shrink about the floor point under V and every
// joint keeps its angle. Nothing of it stays in the pose buffer: the buffer is reused by the next frame, and all layers before the
// kinematics work on the unscaled body ("body metres"; drawn = factor x body).
//
// One factor per frame. The game thread steps it at the start of a locomotion feed (Step); the kinematics hook, the camera and every
// conversion between the world and the body read the same published value (Applied). The capsule, its speed, obstacles, weapons and other
// actors are not scaled, so a world length that enters the body is divided by the factor and a body length that leaves it is multiplied.
// Conversions (each once, none at factor 1):
//   - capsule motion: play rate, root offset, foot lock and stride warp (MotionHost.cpp, MotionDriver.cpp, ChooserMatcher.hpp);
//   - ground feet: trace points, the stage's pose frame and its plan, the body height offset (GroundFeetRuntime.hpp, FkHook.cpp);
//   - aim, camera and look targets (Main.cpp); support-hand grips on the weapon (MotionPose.hpp);
//   - traversal: the clip view of the planner, the root offset and the contact space (MotionTraversal.hpp, TraversalContact.hpp);
//   - the planar root offset of a vehicle mount (VehicleTransition.hpp); the camera pivot height (utpp_camera).
// The raw feed, game speeds and thresholds, absolute positions and everything sent to the game stay in game units.
//
// Body length (mm/BodyShape.hpp, per cent): taller or shorter without getting wider. It is one more part of this factor (WithLength), and the
// body shape stage divides the width and the depth of the body by the same number in the same frame. 0 % leaves the height factor as it is.
//
// The game's size (factor 1) is used in vehicles and while the engine or the get-up owns the body (faded), in first person (at once, the
// body is not seen) and while the body is unknown. Factor 1 = no write at all.
#pragma once

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace utpp::mm::bodyscale
{
inline constexpr float kMaxCm = 20.0f;            // accepted range, both directions (the sliders reach -2.5 .. 17.5 female, 0 .. 20 male)
inline constexpr float kStandingCm[2] = {180.0f, 180.8f}; // crown height of the rest pose, 0 female / 1 male (integ::KnownBody)
inline constexpr float kRestSeconds = 0.4f;       // to the game's size (vehicle) and back to V's own
inline constexpr float kQuickRestSeconds = 0.033f; // ... when the engine takes the body (a ragdoll takes it 47 ms after the request at the earliest)
inline constexpr float kSizePerSecond = 0.15f;    // a moved slider
inline constexpr float kMaxStep = 0.1f;           // s, longest step used
inline constexpr double kStaleSeconds = 0.5;      // without a feed for this long the camera's permission decides alone

// Factor of a body for a height change in centimetres. An unknown body or a broken value = 1.
inline float FactorOf(int32_t aBody, float aCm)
{
    if (aBody < 0 || aBody > 1 || !std::isfinite(aCm))
        return 1.0f;
    const float cm = std::clamp(aCm, -kMaxCm, kMaxCm);
    return std::fabs(cm) < 0.05f ? 1.0f : 1.0f + cm / kStandingCm[aBody];
}

struct Inputs
{
    bool shown = false; // the third-person body can be seen (the camera's third-person signal of the feed)
    bool rest = false;  // a state with the game's size (vehicle, ragdoll, get-up)
    bool quick = false; // ... that begins at once (ragdoll)
    float size = 1.0f;  // V's own factor (FactorOf)
};

class Driver
{
public:
    void Reset() { *this = Driver{}; }
    float Step(const Inputs& aIn, float aDt)
    {
        const float size = std::isfinite(aIn.size) ? aIn.size : 1.0f;
        if (!aIn.shown)
        {
            m_shown = false;
            m_weight = 0.0f;
            return m_factor = 1.0f;
        }
        const float dt = std::isfinite(aDt) ? std::clamp(aDt, 0.0f, kMaxStep) : 0.0f;
        if (!m_shown) // the view just opens behind V: the wanted size at once
        {
            m_shown = true;
            m_size = size;
            m_share = aIn.rest ? 0.0f : 1.0f;
        }
        else
        {
            m_size = std::clamp(size, m_size - kSizePerSecond * dt, m_size + kSizePerSecond * dt);
            const float step = dt / (aIn.rest && aIn.quick ? kQuickRestSeconds : kRestSeconds);
            m_share = std::clamp(m_share + (aIn.rest ? -step : step), 0.0f, 1.0f);
        }
        const float w = m_share * m_share * (3.0f - 2.0f * m_share);
        m_weight = w;
        m_factor = w <= 0.0f ? 1.0f : w >= 1.0f ? m_size : 1.0f + (m_size - 1.0f) * w;
        return m_factor;
    }
    float Factor() const { return m_factor; }
    float Weight() const { return m_weight; } // 0 = the game's body, 1 = V's own (eased): the body shape fades with it
    bool Shown() const { return m_shown; }
    bool Settled() const { return m_factor == 1.0f && (!m_shown || m_share <= 0.0f || m_size == 1.0f); }

private:
    bool m_shown = false;
    float m_share = 1.0f;  // 0 = the game's size, 1 = V's own
    float m_size = 1.0f;   // rate-limited setting
    float m_factor = 1.0f;
    float m_weight = 0.0f;
};

// Height factor with the body length on it; 1 does no arithmetic.
inline float WithLength(float aFactor, float aLength) noexcept { return aLength == 1.0f ? aFactor : aFactor * aLength; }

// Settings (cm, 0 female / 1 male) and the published state.
inline std::atomic<float> g_cm[2] = {0.0f, 0.0f};
inline std::atomic<bool> g_armed{false};    // the kinematics hook draws the player (arm / disarm)
inline std::atomic<float> g_applied{1.0f};   // height and body length
inline std::atomic<float> g_heightOnly{1.0f}; // the same step without the body length: for a pose the shape stage did not write
inline std::atomic<int64_t> g_stepTicks{0}; // clock of the last step
inline std::atomic<uint64_t> g_written{0}, g_refused{0}; // Root writes since the last setting call

inline bool SetHeights(float aFemaleCm, float aMaleCm)
{
    if (!std::isfinite(aFemaleCm) || !std::isfinite(aMaleCm))
        return false;
    g_cm[0].store(std::clamp(aFemaleCm, -kMaxCm, kMaxCm), std::memory_order_relaxed);
    g_cm[1].store(std::clamp(aMaleCm, -kMaxCm, kMaxCm), std::memory_order_relaxed);
    return true;
}
inline float SizeOf(int32_t aBody)
{
    return aBody < 0 || aBody > 1 ? 1.0f : FactorOf(aBody, g_cm[aBody].load(std::memory_order_relaxed));
}
// The factor the body is drawn with in this frame.
inline float Applied() noexcept
{
    return g_armed.load(std::memory_order_acquire) ? g_applied.load(std::memory_order_relaxed) : 1.0f;
}
inline float AppliedHeightOnly() noexcept
{
    return g_armed.load(std::memory_order_acquire) ? g_heightOnly.load(std::memory_order_relaxed) : 1.0f;
}
inline void SetArmed(bool aArmed) noexcept { g_armed.store(aArmed, std::memory_order_release); }

// World length -> body length and back; factor 1 does no arithmetic.
inline float ToBody(float aWorld, float aScale) noexcept { return aScale == 1.0f ? aWorld : aWorld / aScale; }

// Scale of one Root record for the duration of one kinematics call. A scale the game itself put there is kept (multiplied).
class RootWrite
{
public:
    // False = nothing written (factor 1, no record or a broken one).
    bool Begin(float* aRootRecord, float aScale)
    {
        m_scale = nullptr;
        if (!aRootRecord || !std::isfinite(aScale) || aScale == 1.0f)
            return false;
        float* s = aRootRecord + 8; // position, rotation, scale: 4 floats each
        for (int i = 0; i < 3; ++i)
            if (!std::isfinite(aRootRecord[i]) || !(s[i] >= 0.5f && s[i] <= 2.0f))
                return false;
        for (int i = 0; i < 3; ++i)
        {
            m_before[i] = s[i];
            s[i] *= aScale;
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
} // namespace utpp::mm::bodyscale

// Body figure of the third-person player: the settings, the shares of one frame and what the other stages read of them.
//
// Two repairs hang on one share, `own`:
//   - the clavicle angle of both bodies, in the motion pose (mm/ClavicleAngle.hpp, game thread: g_ownShare, g_armDegNow);
//   - the bone lengths of the female mesh and the shoulder slider of both bodies, right before the kinematics (mm/BodyLengths.hpp,
//     pose thread: g_active first, then g_shares).
// While `own` rises the older narrowing and the figure pass go down by the same share, so nothing is ever done twice.
//
//   own    1 = the repaired figure; needs the setting, a known body and for the female body the skin helper program of her own lengths
//   arm    forearm and hand lengths (female), in vehicles the clavicle length too: everywhere in third person except while the engine or
//          the get-up owns the body
//   trunk  spine, neck, clavicle root (female), on foot the clavicle length and the shoulder slider: as `arm`, and off in vehicles, where
//          the seated head must not move
//
// The base figure of the body shape (mm/BodyShape.hpp kBaseFigure) belongs to the same setting, g_own, but not to these shares.
//
// Everything is off in first person at once. With nothing to do the pose thread reads one flag and no pose is touched.
#pragma once

#include "GameIntegration.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>

namespace utpp::mm::bodyfigure
{
inline constexpr float kShoulderCm[2][2] = {{-3.0f, 5.0f}, {-4.0f, 2.0f}}; // 0 female / 1 male; distance of the shoulder joints
inline constexpr float kArmDeg[2][2] = {{-1.0f, 7.0f}, {-2.0f, 5.0f}};     // above 0 = the arms hang further away
inline constexpr float kClavicleCosine = 0.91f; // of the clavicles against the line between the shoulder joints (median over the motion set)
inline constexpr float kShareSeconds = 0.4f;
inline constexpr float kQuickSeconds = 0.033f;   // a ragdoll takes the body
inline constexpr float kLongArmSeconds = 0.2f;   // arm cyberware drawn / put away
inline constexpr float kShoulderCmPerSecond = 10.0f;
inline constexpr float kArmDegPerSecond = 20.0f;
inline constexpr float kMaxStep = 0.1f;

// ---- settings: nothing changes until the scripts send them
inline std::atomic<bool> g_own{false};
inline std::atomic<float> g_shoulderCm[2] = {0.0f, 0.0f};
inline std::atomic<float> g_armDeg[2] = {0.0f, 0.0f};
inline std::atomic<bool> g_longArms{false};  // arm cyberware is drawn: its meshes need the long bones
inline std::atomic<bool> g_meshReady{false}; // the skin helper program for the female mesh lengths is armed (BodyHelperRuntime)

// All four or none: false = a value that is not a number, nothing changes.
inline bool SetFigure(float aFemaleShoulderCm, float aMaleShoulderCm, float aFemaleArmDeg, float aMaleArmDeg)
{
    const float shoulder[2] = {aFemaleShoulderCm, aMaleShoulderCm}, arm[2] = {aFemaleArmDeg, aMaleArmDeg};
    for (int b = 0; b < 2; ++b)
        if (!std::isfinite(shoulder[b]) || !std::isfinite(arm[b]))
            return false;
    for (int b = 0; b < 2; ++b)
    {
        g_shoulderCm[b].store(std::clamp(shoulder[b], kShoulderCm[b][0], kShoulderCm[b][1]), std::memory_order_relaxed);
        g_armDeg[b].store(std::clamp(arm[b], kArmDeg[b][0], kArmDeg[b][1]), std::memory_order_relaxed);
    }
    return true;
}

// ---- one frame, game thread -> pose thread
struct Shares
{
    float arm = 0.0f, trunk = 0.0f, longArms = 0.0f;
    float shoulderCm = 0.0f; // eased slider of this body
    int32_t body = -1;
};
struct Inputs
{
    bool shown = false;   // the third-person body can be seen
    bool enabled = false; // the mod's animations are on
    bool rest = false;    // vehicle, mounting, ragdoll, get-up
    bool quick = false;   // ... of these: ragdoll, get-up
    int32_t body = -1;    // 0 female / 1 male / -1 not reported
};

inline integ::SeqlockBuffer<Shares> g_shares;
inline std::atomic<bool> g_active{false};  // the pose thread has something to do
inline std::atomic<float> g_ownShare{0.0f};  // `own` of this frame, for the motion pose
inline std::atomic<float> g_armDegNow{0.0f}; // eased arm distance of the present body

class Driver
{
public:
    void Reset()
    {
        *this = Driver{};
        g_active.store(false, std::memory_order_release);
        g_ownShare.store(0.0f, std::memory_order_relaxed);
        g_armDegNow.store(0.0f, std::memory_order_relaxed);
    }

    const Shares& Step(const Inputs& aIn, float aDt)
    {
        const bool known = aIn.body == 0 || aIn.body == 1, woman = aIn.body == 0;
        const bool own = aIn.enabled && known && g_own.load(std::memory_order_relaxed) &&
                         (!woman || g_meshReady.load(std::memory_order_acquire));
        const bool drawn = aIn.shown && known && aIn.enabled && !aIn.quick;
        const bool arm = woman && own && drawn;
        const bool trunk = (woman ? own : true) && drawn && !aIn.rest;
        const bool longArms = known && g_longArms.load(std::memory_order_relaxed);
        const float shoulder = known ? g_shoulderCm[aIn.body].load(std::memory_order_relaxed) : 0.0f;
        const float armDeg = known ? g_armDeg[aIn.body].load(std::memory_order_relaxed) : 0.0f;

        // A view that just opened, a closed one and another body start with the wanted state: there is nothing on screen to fade from.
        const bool atOnce = !aIn.shown || !m_shown || aIn.body != m_out.body;
        const float dt = std::isfinite(aDt) ? std::clamp(aDt, 0.0f, kMaxStep) : 0.0f;
        const float step = dt / (aIn.quick ? kQuickSeconds : kShareSeconds);
        m_own = Toward(m_own, own, dt / kShareSeconds, atOnce);
        m_arm = Toward(m_arm, arm, step, atOnce);
        m_trunk = Toward(m_trunk, trunk, step, atOnce);
        m_long = Toward(m_long, longArms, dt / kLongArmSeconds, atOnce);
        m_armDeg = Follow(m_armDeg, armDeg, kArmDegPerSecond * dt, atOnce);

        m_out.arm = Smooth(m_arm);
        m_out.trunk = Smooth(m_trunk);
        m_out.longArms = Smooth(m_long);
        m_out.shoulderCm = Follow(m_out.shoulderCm, shoulder, kShoulderCmPerSecond * dt, atOnce);
        m_out.body = aIn.body;
        m_shown = aIn.shown;
        m_settled = m_own == Goal(own) && m_arm == Goal(arm) && m_trunk == Goal(trunk) && m_long == Goal(longArms) &&
                    m_out.shoulderCm == shoulder && m_armDeg == armDeg;

        const bool active = (woman && (m_arm > 0.0f || m_trunk > 0.0f || arm || trunk)) || (m_trunk > 0.0f && m_out.shoulderCm != 0.0f);
        if (active)
            g_shares.Publish(m_out);
        g_active.store(active, std::memory_order_release);
        g_ownShare.store(Own(), std::memory_order_relaxed);
        g_armDegNow.store(m_armDeg, std::memory_order_relaxed);
        return m_out;
    }

    float Own() const { return Smooth(m_own); }
    const Shares& Last() const { return m_out; }
    bool Settled() const { return m_settled; } // every share and slider has arrived

private:
    static float Goal(bool aOn) { return aOn ? 1.0f : 0.0f; }
    static float Toward(float aNow, bool aOn, float aStep, bool aAtOnce)
    {
        return aAtOnce ? Goal(aOn) : std::clamp(aNow + (aOn ? aStep : -aStep), 0.0f, 1.0f);
    }
    static float Follow(float aNow, float aGoal, float aStep, bool aAtOnce)
    {
        return aAtOnce ? aGoal : std::clamp(aGoal, aNow - aStep, aNow + aStep);
    }
    static float Smooth(float a) { return a <= 0.0f ? 0.0f : a >= 1.0f ? 1.0f : a * a * (3.0f - 2.0f * a); }

    Shares m_out;
    float m_own = 0.0f, m_arm = 0.0f, m_trunk = 0.0f, m_long = 0.0f, m_armDeg = 0.0f;
    bool m_shown = false, m_settled = true;
};
} // namespace utpp::mm::bodyfigure

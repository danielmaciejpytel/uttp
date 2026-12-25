// Straighter standing legs (a part of the setting mm.naturalStance, "Natural standing posture"). Header-only, no RED4ext / Windows
// types; unit-tested offline (tests/StandingLegsTest.cpp) and on the real host (tests/StandingLegsHostTest.cpp).
//
// While V stands the whole body above the legs moves as one piece: level along the line between the feet, so that both knees are bent
// about the same, and up until the straighter knee has Config::kneeDeg of bend. Both feet stay exactly where the leg layers put them,
// with their rotation; every bone above the legs keeps its rotation and its place against the pelvis.
//
//   - The goal is the pelvis offset that puts both hips at the length of a leg with that bend above their ankles (two spheres, closed
//     form), nothing across the line of the feet, the level part softly limited to maxLevel, the way up to 0 .. maxLift. It is taken anew
//     only while both feet are planted and held while one of them is up, so a step in place does not pump the hips. The first one waits
//     until both feet have been down for settleTime: the last steps of a stop are made without it.
//   - Turns in place aim at turnShare of the goal: a turning step stretches a leg within a few frames, and a whole lift, taken while the
//     knees were bent, would have to go as fast.
//   - Feet on ground of different height take it back between groundFull and groundNone, and a step over ground that differs by more than
//     groundStep releases it: the closing foot needs the bend of its own leg to reach its ground. The ground feet stage limits the fold of
//     a knee by the pose it gets (GroundFeet.hpp kneeFreeDeg); Straightened() is the bend it has to add for the pose before the raise.
//   - The offset follows the goal with a critically damped spring (rateIn; rateOut on the way back to zero). Offset, speed and goal are
//     kept in world axes: the character's axes turn under planted feet, the way of the hips does not.
//   - The output alone is scaled so that no leg gets longer than at kneeFloorDeg (softly from kneeDeg on) or than the pose had it; a leg
//     that bends again gives the offset back at rateOpen, not in one frame.
//   - Then the pelvis moves and both legs are solved back to their ankles, the knee direction carried from the pose.
// With no offset the pose is not touched at all.
//
// The host runs it as the last feed-side leg stage, after the knee guard and on the published pose only: the live pose history and the
// next feed's leg stages keep the pose without it. Shift is the way the drawn body stands off that pose, for the barrel. The history never
// contains the lift; while V aims, the barrel target moved against it turns the arms and the trunk of the next pose by less than the angle
// under which the shift is seen from the target (below 0.2 deg at 5 m, 0.05 deg at 20 m).
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "BodyHeightFilter.hpp" // LegRig
#include "KneeGuard.hpp"        // leg chain in model space
#include "LegIk.hpp"
#include "MMMath.hpp"

#ifndef UTPP_STANDING_LEGS_MUTATION
#define UTPP_STANDING_LEGS_MUTATION 0
#endif

namespace utpp::mm::standinglegs
{
using bodyheight::LegRig;

struct Config
{
    float kneeDeg = 10.0f;     // bend of the straighter knee the stage aims at (0 = straight); a leg slows down from here on
    float kneeFloorDeg = 4.0f; // no leg is stretched beyond this bend (or beyond its own length in the pose)
    float maxLevel = 0.04f;    // m
    float maxLift = 0.025f;    // m
    float rateIn = 4.0f;       // 1/s
    float rateOut = 12.0f;     // 1/s
    float rateOpen = 4.0f;     // 1/s, how fast the offset comes back after a leg limit
    float settleTime = 0.2f;   // s, both feet down before the first goal
    float turnShare = 0.3f;    // share of the goal while a turn in place plays
    float groundStep = 0.04f;  // m, height between the ground under the two feet from which a step releases the offset
    float groundFull = 0.12f;  // m, height between the ground under the two feet up to which the goal is whole
    float groundNone = 0.17f;  // m, ... from which it is zero
};
inline constexpr float kPlantedContact = 0.5f;  // both foot contacts at least this: the goal is taken anew
inline constexpr float kMaxExtension = 0.9994f; // reach of the solver, the bend of kneeFloorDeg; the output is limited before it
inline constexpr float kRestOffset = 1.0e-5f;   // m, a released offset below this ends (and its speed below ten times that per second)

struct Input
{
    bool allowed = false; // V stands in a clip of the motion database (the host's gate)
    bool planted = false; // both feet on the ground
    bool shown = true;    // the pose of the last feed was on the screen; false: nothing to fade from, the goal is taken at once
    float yaw = 0.0f;     // rad, world yaw of the axes of the pose (the capsule as it will be drawn)
    float dt = 0.0f;      // s
    float ground = 0.0f;  // m, height between the ground under the two feet (0 = level or not known)
    bool turning = false; // a turn in place plays
};

// Distance from hip to ankle with the knee bent by aDeg.
inline float LegLength(float aThigh, float aShin, float aDeg)
{
    return std::sqrt(aThigh * aThigh + aShin * aShin + 2.0f * aThigh * aShin * std::cos(aDeg * kneeguard::kDegToRad));
}

// The other way round: the bend (deg) of a leg whose ankle is aLength away from its hip.
inline float KneeBend(float aThigh, float aShin, float aLength)
{
    return std::acos(std::clamp((aLength * aLength - aThigh * aThigh - aShin * aShin) / (2.0f * aThigh * aShin), -1.0f, 1.0f)) / kneeguard::kDegToRad;
}

// Pelvis offset (axes of the pose) that gives both legs of the chain their standing length.
inline math::Vec3 Goal(const Config& c, const kneeguard::detail::Chain& aLegs)
{
    using legik::Len;
    float reach[2];
    for (int s = 0; s < 2; ++s)
        reach[s] = LegLength(Len(aLegs.knee[s].p - aLegs.hip[s].p), Len(aLegs.ankle[s].p - aLegs.knee[s].p), c.kneeDeg);
    // The offsets that give one leg its length lie on a sphere around the way from its hip to its ankle; the two spheres meet in a circle
    // and the goal is its upper point in the upright plane through both centres.
    const math::Vec3 cl = aLegs.ankle[0].p - aLegs.hip[0].p, cr = aLegs.ankle[1].p - aLegs.hip[1].p;
    math::Vec3 o{};
    const math::Vec3 d = cr - cl;
    const float dist = Len(d);
    const float across = std::sqrt(d.x * d.x + d.y * d.y);
    if (dist > 1.0e-4f && across > 1.0e-4f)
    {
        const math::Vec3 e = d * (1.0f / dist);
        const math::Vec3 n{d.y / across, -d.x / across, 0.0f};
        math::Vec3 m = math::Cross(n, e);
        if (m.z < 0.0f)
            m = m * -1.0f;
        const float x = (reach[0] * reach[0] - reach[1] * reach[1] + dist * dist) / (2.0f * dist);
        const float u = -math::Dot(cl, n);
        const float v2 = reach[0] * reach[0] - x * x - u * u;
        if (v2 > 0.0f)
        {
            const math::Vec3 p = cl + e * x + n * u + m * std::sqrt(v2);
            const float level = std::sqrt(p.x * p.x + p.y * p.y);
            const float share = level > 1.0e-6f ? c.maxLevel * std::tanh(level / c.maxLevel) / level : 1.0f;
            o.x = p.x * share;
            o.y = p.y * share;
        }
    }
    float up = c.maxLift;
    for (int s = 0; s < 2; ++s)
    {
        const math::Vec3 h = aLegs.hip[s].p + o, a = aLegs.ankle[s].p;
        const float dx = h.x - a.x, dy = h.y - a.y;
        up = std::fmin(up, a.z + std::sqrt(std::fmax(0.0f, reach[s] * reach[s] - dx * dx - dy * dy)) - h.z);
    }
    o.z = std::fmax(0.0f, up);
    return o;
}

// Share (1 .. 0) of the goal over ground that lies aHeight (m) apart under the two feet.
inline float GroundShare(const Config& c, float aHeight)
{
    const float h = std::isfinite(aHeight) ? std::fabs(aHeight) : 0.0f;
    return std::clamp((c.groundNone - h) / (c.groundNone - c.groundFull), 0.0f, 1.0f);
}

// Largest share (0 .. 1) of aOffset with which no leg gets longer than its limit.
inline float ReachShare(const Config& c, const kneeguard::detail::Chain& aLegs, math::Vec3 aOffset)
{
    using legik::Len;
    float share = 1.0f;
    const float a = math::Dot(aOffset, aOffset);
    if (!(a > 0.0f))
        return share;
    for (int s = 0; s < 2; ++s)
    {
        const float thigh = Len(aLegs.knee[s].p - aLegs.hip[s].p), shin = Len(aLegs.ankle[s].p - aLegs.knee[s].p);
        const math::Vec3 h = aLegs.hip[s].p - aLegs.ankle[s].p;
        const float own = Len(h), d = Len(h + aOffset);
        const float hard = std::fmax(LegLength(thigh, shin, c.kneeFloorDeg), own), soft = std::fmin(std::fmax(LegLength(thigh, shin, c.kneeDeg), own), hard);
        float reach = std::fmin(d, hard);
        if (d > soft)
            reach = hard > soft + 1.0e-9f ? soft + (hard - soft) * (1.0f - std::exp(-(d - soft) / (hard - soft))) : soft;
        if (d > reach + 1.0e-7f)
        {
            const float b = 2.0f * math::Dot(h, aOffset), q = own * own - reach * reach;
            share = std::fmin(share, std::fmax(0.0f, (-b + std::sqrt(std::fmax(0.0f, b * b - 4.0f * a * q))) / (2.0f * a)));
        }
    }
    return share;
}

// aOut = aPose with the pelvis moved by aOffset (axes of the pose) and both legs solved back to their ankles. False: a leg has no
// solution, aOut is not to be used.
inline bool Raise(const LegRig& aRig, const kneeguard::detail::Chain& aLegs, const BoneTransform* aPose, uint32_t aNumBones, math::Vec3 aOffset, BoneTransform* aOut)
{
    std::copy(aPose, aPose + aNumBones, aOut);
    const auto moved = [&](const BoneTransform& b) { return BoneTransform{b.p + aOffset, b.q}; };
    const BoneTransform pelvis = moved(aLegs.pelvis);
    for (int s = 0; s < 2; ++s)
    {
        BoneTransform toe = aLegs.ankle[s];
        for (int32_t i = 0; i < aRig.toePathLen[s]; ++i)
            toe = kneeguard::detail::Mul(toe, aPose[aRig.toePath[s][i]]);
        const legik::TwoBoneSolution leg = legik::SolveTwoBone(pelvis, moved(aLegs.hip[s]), moved(aLegs.knee[s]), moved(aLegs.ankle[s]), aLegs.ankle[s].p, toe.p + aOffset,
                                                               kMaxExtension, kMaxExtension, true, true);
        if (leg.status != legik::TwoBoneStatus::kOk)
            return false;
#if UTPP_STANDING_LEGS_MUTATION != 1 // mutation 1: the feet ride along
        for (int k = 0; k < 3; ++k)
            aOut[aRig.chain[s][k]].q = leg.local[k];
#endif
    }
    BoneTransform& root = aOut[aRig.pelvis];
    const math::Quat parent = math::QuatNormalize(math::QuatMul(aLegs.pelvis.q, math::QuatInv(root.q)));
    root.p = root.p + math::QuatRotate(math::QuatInv(parent), aOffset);
    return math::IsFinite(root.p);
}

class Stage
{
public:
    void SetConfig(const Config& aCfg) { m_cfg = aCfg; }
    void Reset() { *this = Stage(m_cfg); }

    Stage() = default;
    explicit Stage(const Config& aCfg) : m_cfg(aCfg) {}

    // aPose: the output of the leg chain (local transforms of aRig's bones). True: aOut holds the pose to publish; false: the pose stays
    // as it is, bit for bit (aOut may have been written).
    bool Update(const LegRig& aRig, const BoneTransform* aPose, uint32_t aNumBones, const Input& aIn, BoneTransform* aOut)
    {
        m_shift = {};
        m_straightened[0] = m_straightened[1] = 0.0f;
#if UTPP_STANDING_LEGS_MUTATION == 5 // mutation 5: a step over uneven ground keeps the offset
        const bool allowed = aIn.allowed;
#else
        const bool allowed = aIn.allowed && (aIn.planted || !(std::fabs(aIn.ground) > m_cfg.groundStep));
#endif
        const bool idle = !allowed && !m_active;
        if (idle || !aRig.Valid() || aNumBones != aRig.numBones || !aPose || !aOut || !std::isfinite(aIn.yaw))
            return false;
        const kneeguard::detail::Chain legs = kneeguard::detail::Fk(aRig, reinterpret_cast<const float*>(aPose));
        if (!legs.ok)
            return false;
#if UTPP_STANDING_LEGS_MUTATION == 2 // mutation 2: the offset turns with the character
        const float yaw = 0.0f;
#else
        const float yaw = aIn.yaw;
#endif
        const float dt = std::isfinite(aIn.dt) ? std::fmax(aIn.dt, 0.0f) : 0.0f;
        m_down = allowed && aIn.planted ? m_down + dt : 0.0f;
        m_settled = allowed && (m_settled || (aIn.planted && (!aIn.shown || m_down >= m_cfg.settleTime)));
        if (!allowed)
            m_goal = {};
        else if (aIn.planted && m_settled)
            m_goal = Turned(Goal(m_cfg, legs) * GroundShare(m_cfg, aIn.ground), yaw);
#if UTPP_STANDING_LEGS_MUTATION == 4 // mutation 4: turns in place aim at the whole goal
        Follow(m_goal, allowed, aIn.shown, dt);
#else
        Follow(aIn.turning ? m_goal * m_cfg.turnShare : m_goal, allowed, aIn.shown, dt);
#endif
        if (!m_active)
            return false;
        math::Vec3 o = Turned(m_offset, -yaw);
#if UTPP_STANDING_LEGS_MUTATION != 3 // mutation 3: no limit of the legs
        m_share = std::fmin(aIn.shown ? 1.0f - (1.0f - m_share) * std::exp(-m_cfg.rateOpen * dt) : 1.0f, ReachShare(m_cfg, legs, o));
#endif
        o = o * m_share;
        if (!(legik::Len(o) > 1.0e-6f) || !Raise(aRig, legs, aPose, aNumBones, o, aOut))
            return false;
        m_shift = Turned(o, yaw);
#if UTPP_STANDING_LEGS_MUTATION != 6 // mutation 6: the bend taken from the knees is not handed on
        for (int s = 0; s < 2; ++s)
        {
            const float thigh = legik::Len(legs.knee[s].p - legs.hip[s].p), shin = legik::Len(legs.ankle[s].p - legs.knee[s].p);
            const math::Vec3 h = legs.hip[s].p - legs.ankle[s].p;
            m_straightened[s] = std::fmax(0.0f, KneeBend(thigh, shin, legik::Len(h)) - KneeBend(thigh, shin, legik::Len(h + o)));
        }
#endif
        return true;
    }

    // How far the drawn body stands off the pose of the leg chain (m), in the axes of a character with the world yaw aYaw.
    math::Vec3 Shift(float aYaw) const { return Active() ? Turned(m_shift, -aYaw) : math::Vec3{}; }
    bool Active() const { return m_shift.x != 0.0f || m_shift.y != 0.0f || m_shift.z != 0.0f; }
    float Share() const { return m_share; } // of the offset drawn in the last update (1 = the legs had room)
    float Straightened(int s) const { return m_straightened[s]; } // deg, bend the last update took from the knee of leg s (>= 0)

private:
    static math::Vec3 Turned(math::Vec3 v, float aYaw)
    {
        math::Vec3 r = v;
        math::Rot2(aYaw, v.x, v.y, r.x, r.y);
        return r;
    }

    void Follow(math::Vec3 aGoal, bool aAllowed, bool aShown, float dt)
    {
        if (!aShown)
        {
            m_offset = aGoal;
            m_speed = {};
        }
        else if (dt > 0.0f)
        {
            // critically damped, exact for any step
            const float w = aAllowed ? m_cfg.rateIn : m_cfg.rateOut;
            const float e = std::exp(-w * dt);
            const math::Vec3 y = m_offset - aGoal, j = m_speed + y * w;
            m_offset = aGoal + (y + j * dt) * e;
            m_speed = (m_speed - j * (w * dt)) * e;
            if (m_offset.z < 0.0f)
            {
                m_offset.z = 0.0f;
                m_speed.z = std::fmax(m_speed.z, 0.0f);
            }
        }
        m_active = aAllowed || legik::Len(m_offset) > kRestOffset || legik::Len(m_speed) > 10.0f * kRestOffset;
        if (!m_active || !math::IsFinite(m_offset) || !math::IsFinite(m_speed))
            Reset();
    }

    Config m_cfg;
    math::Vec3 m_offset{}, m_speed{}, m_goal{}; // world axes
    math::Vec3 m_shift{};                       // world axes, the offset drawn in the last update
    float m_share = 1.0f;
    float m_straightened[2] = {}; // deg, see Straightened
    float m_down = 0.0f;    // s, how long both feet have been down while V stands
    bool m_settled = false; // they have been down for settleTime since V stands
    bool m_active = false;
};
} // namespace utpp::mm::standinglegs

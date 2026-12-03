// Knee guard (setting body.kneeGuard, "Keep V's knees natural"; DLL default on). Header-only, no RED4ext / Windows types; unit-tested
// offline (tests/KneeGuardTest.cpp).
//
// The last stage of the leg chain: whatever the leg layers of the mod do (knee swivel, foot lock, firm feet, pelvis placement, body
// height, feet on uneven ground), the knee may only turn about the hip-ankle line as far as the animation and the knee swivel ask. The
// knee direction is measured about the hip-ankle axis against the pelvis forward of the same pose (perpendicular to the hip joint line,
// horizontal), so a turned body or a turned root offset does not count as a knee rotation. The measure is only trusted where it is
// well conditioned: the knee at least kMinKneeOffset off the hip-ankle line and the knee bend below kMaxBendDeg (a nearly straight leg
// has no defined knee direction; a deeply folded swing leg flips it). The correction is a rigid rotation of thigh and shin about the
// hip-ankle axis: the ankle and the foot (model rotation) stay exactly where the leg layers put them, so foot locks are untouched.
//
// Two parts:
//   - feed thread (KneeGuard::Apply, the host leg tail after the foot locker): (a) the knee rotation the layers after the knee swivel
//     added (final against the swivel output) is held within maxAfterSwivel; (b) the knee rotation the whole tail added against the
//     source pose (the pose entering the tail) changes by at most maxRate per second. The knee swivel's own share is not clamped by
//     (a); (b) sits above the swivel's fastest intended motion (its filter). State: the added rotation of the last update per leg,
//     dropped on Reset (teleport, session / pose stream reset, pose owner change) and wherever the measure is not trusted.
//   - animation thread (ClampStage, after the body height / ground feet stages on the local copy of the published pose): the knee
//     rotation those stages add is held within maxAfterSwivel as well. Stateless.
#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>

#include "BodyHeightFilter.hpp" // LegRig
#include "MMMath.hpp"

namespace utpp::mm::kneeguard
{
using bodyheight::LegRig;
inline constexpr float kDegToRad = 0.017453293f;
inline constexpr float kMinKneeOffset = 0.03f;  // m, knee off the hip-ankle line: no trust below
inline constexpr float kFullKneeOffset = 0.06f; // m, full trust above
inline constexpr float kMaxBendDeg = 95.0f;     // knee bend: full trust below kMaxBendDeg - kBendFadeDeg, none above
inline constexpr float kBendFadeDeg = 10.0f;

struct Config
{
    float maxAfterSwivel = 12.0f * kDegToRad; // rad, (a)
    float maxRate = 240.0f * kDegToRad;       // rad/s, (b)
    static bool Valid(const Config& c)
    {
        return std::isfinite(c.maxAfterSwivel) && c.maxAfterSwivel >= 0.0f && c.maxAfterSwivel <= 3.2f && std::isfinite(c.maxRate) &&
               c.maxRate > 0.0f && c.maxRate <= 100.0f;
    }
};

struct Diagnostics
{
    uint64_t updates = 0;      // Apply calls with a valid pose
    uint64_t afterClamps = 0;  // leg updates where (a) acted
    uint64_t rateClamps = 0;   // leg updates where (b) acted
    uint64_t resets = 0;
    float maxCorrDeg = 0.0f;   // largest correction applied (deg) since ResetDiagnostics
    float lastCorrDeg[2] = {0.0f, 0.0f};
};

// Knee direction of one leg (see the header comment).
struct LegKnee
{
    float angle = 0.0f;  // rad, knee direction about the hip-ankle axis from the pelvis forward
    float trust = 0.0f;  // 0..1, how well conditioned the measure is
    bool ok = false;     // the leg could be measured at all
};

namespace detail
{
inline BoneTransform Load(const float* aPose, int32_t b)
{
    const float* v = aPose + size_t(b) * 7;
    return BoneTransform{math::Vec3{v[0], v[1], v[2]}, math::Quat{v[3], v[4], v[5], v[6]}};
}
inline void StoreQ(float* aPose, int32_t b, const math::Quat& q)
{
    float* v = aPose + size_t(b) * 7;
    v[3] = q.x, v[4] = q.y, v[5] = q.z, v[6] = q.w;
}
inline BoneTransform Mul(const BoneTransform& aParent, const BoneTransform& aLocal)
{
    return BoneTransform{aParent.p + math::QuatRotate(aParent.q, aLocal.p), math::QuatMul(aParent.q, aLocal.q)};
}
inline float Smooth(float x)
{
    x = std::fmin(1.0f, std::fmax(0.0f, x));
    return x * x * (3.0f - 2.0f * x);
}
inline float Wrap(float a)
{
    return std::remainder(a, 6.2831853f);
}
struct Chain
{
    BoneTransform pelvis, hip[2], knee[2], ankle[2];
    bool ok = false;
};
inline Chain Fk(const LegRig& aRig, const float* aPose)
{
    Chain c;
    BoneTransform g{};
    for (int32_t i = 0; i < aRig.pathLen; ++i)
        g = Mul(g, Load(aPose, aRig.path[i]));
    c.pelvis = g;
    for (int s = 0; s < 2; ++s)
    {
        c.hip[s] = Mul(g, Load(aPose, aRig.chain[s][0]));
        c.knee[s] = Mul(c.hip[s], Load(aPose, aRig.chain[s][1]));
        c.ankle[s] = Mul(c.knee[s], Load(aPose, aRig.chain[s][2]));
        if (!math::IsFinite(c.hip[s].p) || !math::IsFinite(c.knee[s].p) || !math::IsFinite(c.ankle[s].p))
            return c;
    }
    c.ok = true;
    return c;
}
} // namespace detail

// Pelvis forward of a pose from its two hip joints (horizontal, perpendicular to the hip joint line). False for a degenerate line.
inline bool PelvisForward(const math::Vec3& aHipL, const math::Vec3& aHipR, math::Vec3& aFwd)
{
    const math::Vec3 hl = aHipR - aHipL;
    math::Vec3 fwd{-hl.y, hl.x, 0.0f};
    const float fl = std::sqrt(fwd.x * fwd.x + fwd.y * fwd.y);
    if (!(fl > 1e-4f))
        return false;
    aFwd = fwd * (1.0f / fl);
    return true;
}

// One leg on model positions (hip, knee, ankle) against the pelvis forward aFwd of the same pose.
inline LegKnee MeasureLeg(const math::Vec3& aFwd, const math::Vec3& aHip, const math::Vec3& aKnee, const math::Vec3& aAnkle)
{
    LegKnee k;
    const math::Vec3 ax = aAnkle - aHip;
    const float al = std::sqrt(math::Dot(ax, ax));
    if (!(al > 1e-3f))
        return k;
    const math::Vec3 axis = ax * (1.0f / al);
    const math::Vec3 a = aKnee - aHip, b = aAnkle - aKnee;
    const math::Vec3 perp = a - axis * math::Dot(a, axis);
    const math::Vec3 ref = aFwd - axis * math::Dot(aFwd, axis);
    const float pl = std::sqrt(math::Dot(perp, perp)), rl = std::sqrt(math::Dot(ref, ref));
    if (!(rl > 1e-3f))
        return k; // leg along the pelvis forward: no reference
    k.ok = true;
    k.angle = std::atan2(math::Dot(axis, math::Cross(ref, perp)), math::Dot(ref, perp));
    const float la = std::sqrt(math::Dot(a, a)), lb = std::sqrt(math::Dot(b, b));
    const float cb = la > 1e-4f && lb > 1e-4f ? std::fmax(-1.0f, std::fmin(1.0f, math::Dot(a, b) / (la * lb))) : 1.0f;
    const float bendDeg = std::acos(cb) / kDegToRad;
    k.trust = detail::Smooth((pl - kMinKneeOffset) / (kFullKneeOffset - kMinKneeOffset)) *
              detail::Smooth((kMaxBendDeg - bendDeg) / kBendFadeDeg);
    if (!std::isfinite(k.angle) || !std::isfinite(k.trust))
        k = LegKnee{};
    return k;
}

// Both legs of aPose (numBones x 7 floats, database local space).
inline void Measure(const LegRig& aRig, const float* aPose, LegKnee (&aOut)[2])
{
    aOut[0] = aOut[1] = LegKnee{};
    if (!aRig.Valid() || !aPose)
        return;
    const detail::Chain c = detail::Fk(aRig, aPose);
    if (!c.ok)
        return;
    math::Vec3 fwd{};
    if (!PelvisForward(c.hip[0].p, c.hip[1].p, fwd))
        return;
    for (int s = 0; s < 2; ++s)
        aOut[s] = MeasureLeg(fwd, c.hip[s].p, c.knee[s].p, c.ankle[s].p);
}

// Turns thigh and shin of one leg of aPose about its hip-ankle axis by aAngle (rad); the foot keeps its model rotation. False (pose
// unchanged) on a degenerate leg.
inline bool RotateLeg(const LegRig& aRig, float* aPose, int aSide, float aAngle)
{
    if (!aRig.Valid() || !aPose || !std::isfinite(aAngle) || aAngle == 0.0f)
        return false;
    const detail::Chain c = detail::Fk(aRig, aPose);
    if (!c.ok)
        return false;
    const math::Vec3 ax = c.ankle[aSide].p - c.hip[aSide].p;
    const float al = std::sqrt(math::Dot(ax, ax));
    if (!(al > 1e-3f))
        return false;
    const math::Vec3 axis = ax * (1.0f / al);
    const float h = 0.5f * aAngle;
    const math::Quat r{axis.x * std::sin(h), axis.y * std::sin(h), axis.z * std::sin(h), std::cos(h)};
    const math::Quat qa = math::QuatNormalize(math::QuatMul(r, c.hip[aSide].q));
    const math::Quat qb = math::QuatNormalize(math::QuatMul(r, c.knee[aSide].q));
    const math::Quat la = math::QuatNormalize(math::QuatMul(math::QuatInv(c.pelvis.q), qa));
    const math::Quat lc = math::QuatNormalize(math::QuatMul(math::QuatInv(qb), c.ankle[aSide].q));
    if (!math::IsFinite(la) || !math::IsFinite(lc))
        return false;
    detail::StoreQ(aPose, aRig.chain[aSide][0], la); // shin local unchanged (turned with the thigh)
    detail::StoreQ(aPose, aRig.chain[aSide][2], lc);
    return true;
}

// Animation thread stage counters (ClampStage); read by the periodic log.
inline std::atomic<uint64_t> g_stageClamps{0};
inline std::atomic<bool> g_on{true}; // setting body.kneeGuard (the host mirrors it; DLL default on)
inline std::atomic<float> g_stageMax{Config{}.maxAfterSwivel}; // rad, limit of ClampStage (the host mirrors Config::maxAfterSwivel)
inline std::atomic<float> g_stageRate{Config{}.maxRate};       // rad/s, rate limit of the stateful stages on the animation thread (Config::maxRate)
inline bool Enabled() { return g_on.load(std::memory_order_relaxed); }

// Animation thread, stateless: aBefore = Measure of the pose before the stages that ran on it, aPose = the pose after them. The knee
// rotation they added is held within aMax (rad), scaled by the trust of both measures. True when a leg was turned back.
inline bool ClampStage(const LegRig& aRig, const LegKnee (&aBefore)[2], float* aPose, float aMax)
{
    LegKnee after[2];
    Measure(aRig, aPose, after);
    bool any = false;
    for (int s = 0; s < 2; ++s)
    {
        if (!aBefore[s].ok || !after[s].ok)
            continue;
        const float w = std::fmin(aBefore[s].trust, after[s].trust);
        const float d = detail::Wrap(after[s].angle - aBefore[s].angle);
        if (!(w > 0.0f) || std::fabs(d) <= aMax)
            continue;
        const float corr = (std::copysign(aMax, d) - d) * w;
        if (RotateLeg(aRig, aPose, s, corr))
        {
            any = true;
            g_stageClamps.fetch_add(1, std::memory_order_relaxed);
        }
    }
    return any;
}

// Feed thread part (one instance in the host leg tail).
class KneeGuard
{
public:
    bool SetConfig(const Config& aCfg)
    {
        if (!Config::Valid(aCfg))
            return false;
        m_cfg = aCfg;
        return true;
    }
    const Config& GetConfig() const { return m_cfg; }
    const Diagnostics& Diag() const { return m_diag; }
    void ResetDiagnostics() { m_diag = Diagnostics{}; }
    void Reset()
    {
        m_have[0] = m_have[1] = false;
        ++m_diag.resets;
    }

    // aSource: the pose entering the leg tail; aSwivel: the pose after the knee swivel (aSource when the swivel did not run); aPose:
    // the tail output, corrected in place. All numBones x 7 floats of aRig's topology. aDt: feed step (s); <= 0 = no rate limit.
    void Apply(const LegRig& aRig, const float* aSource, const float* aSwivel, float* aPose, float aDt)
    {
        if (!aRig.Valid() || !aSource || !aSwivel || !aPose)
            return;
        LegKnee src[2], sw[2], fin[2];
        Measure(aRig, aSource, src);
        Measure(aRig, aSwivel, sw);
        Measure(aRig, aPose, fin);
        ++m_diag.updates;
        for (int s = 0; s < 2; ++s)
        {
            m_diag.lastCorrDeg[s] = 0.0f;
            if (!src[s].ok || !sw[s].ok || !fin[s].ok)
            {
                m_have[s] = false;
                continue;
            }
            const float w = std::fmin(src[s].trust, std::fmin(sw[s].trust, fin[s].trust));
            if (!(w > 0.0f))
            {
                m_have[s] = false; // the measure is not trusted: nothing to hold against on the next update either
                continue;
            }
            float corr = 0.0f;
            // (a) what the layers after the swivel added
            const float da = detail::Wrap(fin[s].angle - sw[s].angle);
            if (std::fabs(da) > m_cfg.maxAfterSwivel)
            {
                corr += (std::copysign(m_cfg.maxAfterSwivel, da) - da) * w;
                ++m_diag.afterClamps;
            }
            // (b) rate of the whole tail's knee rotation against the source
            const float added = detail::Wrap(fin[s].angle + corr - src[s].angle);
            float shown = added;
            if (m_have[s] && aDt > 0.0f && std::isfinite(aDt))
            {
                const float step = m_cfg.maxRate * std::fmin(aDt, 0.1f);
                const float dv = detail::Wrap(added - m_added[s]);
                if (std::fabs(dv) > step)
                {
                    const float lim = (std::copysign(step, dv) - dv) * w;
                    corr += lim;
                    shown = detail::Wrap(added + lim);
                    ++m_diag.rateClamps;
                }
            }
            m_added[s] = shown;
            m_have[s] = true;
            if (corr != 0.0f && RotateLeg(aRig, aPose, s, corr))
            {
                m_diag.lastCorrDeg[s] = corr / kDegToRad;
                m_diag.maxCorrDeg = std::fmax(m_diag.maxCorrDeg, std::fabs(corr) / kDegToRad);
            }
        }
    }

private:
    Config m_cfg{};
    Diagnostics m_diag{};
    bool m_have[2] = {false, false};
    float m_added[2] = {0.0f, 0.0f}; // rad, knee rotation the tail added at the last update (after this guard)
};
} // namespace utpp::mm::kneeguard

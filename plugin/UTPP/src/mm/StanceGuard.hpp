// UTPP Phase 5.3c-2 (0.3.6) - stance-width guard. Header-only, deterministic, no allocations after Init().
//
// Measured (utpp_mm_steering_test, UTPP_TEST_STANCE=1, full_posture database): in the retargeted motion walk the ankles
// pass each other on the body midline - Walk_Loop_F passing clearance mean -0.7 cm, feet on the swapped side in 67 % of
// the passing frames, shins (knee-ankle segments) closer than 9 cm in 7.8 % of all frames (min 0.3 cm); Walk_Turn similar,
// run / sprint / crouch much less. The CP hip-joint width is ~14.5 cm, so legs pass through each other on the CP mesh.
// The crossing is in the database (retarget maps the narrow source ankle paths onto the wider CP pelvis); this guard is
// the runtime fix until a re-bake with a stance-width correction exists.
//
// Per leg, on the pose before the foot locker (character frame, x right): lateral ankle position relative to the
// midpoint of the two hip joints must be <= -minHalfWidth (left) / >= +minHalfWidth (right). The violation is passed
// through a C1 soft ramp (width softWidth) and capped at maxPush; the leg is rotated rigidly about the hip joint
// (UpLeg model rotation pre-multiplied by the minimal rotation taking hip->ankle onto hip->target), the foot keeps its
// model-space orientation. Knee follows the thigh, so the shins separate as well. Continuous in the input pose.
#pragma once

#include <cmath>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include "../BaseDatabase.hpp"
#include "MMMath.hpp"

namespace utpp::mm
{
struct StanceGuardConfig
{
    // 0.3.8 defaults from the CP female walk reference (tpp_fem_v_locomotion fpp_walk_slow_0 / fast_0: ankles pass
    // 5.3-5.9 cm apart, knees 6.7-7.9 cm, hip joints 15.3 cm; Source/tools/recon/stance_reference.py). 0.3.6/0.3.7: 5 / 10 cm.
    float minHalfWidth = 0.03f; // m, ankle distance from the pelvis midline
    float softWidth = 0.02f;    // m, smooth ramp half-width
    float maxPush = 0.12f;      // m, largest lateral correction per ankle
    // 0.3.7 swing mode (Apply with contacts): push changes only on the swinging foot, held while planted
    bool swingOnly = true;
    float minSeparation = 0.06f; // m, swing ankle vs the other ankle (lateral); 0.3.7: 0.10
    bool kneeIk = true;          // 0.3.8: two-bone IK keeping the knee (false = 0.3.7 rigid leg rotation, knees bow out)
    bool kneeSwivel = true;      // 0.3.8: rotate the leg about the hip-ankle axis towards a forward knee (false = off)
    float swivelWeight = 1.0f;   // fraction of the knee-to-forward-pole angle removed
    float maxSwivel = 0.9f;      // rad (~52 deg) per leg
    // 0.3.9 anti-jitter (0 = 0.3.8 path): first-order filter time of the knee swivel (s), straight-leg fade, continuous
    // knee floor; see Apply. Requires Apply(..., aDt).
    float smoothTime = 0.08f;
    float kneeMinHalf = 0.045f;  // m, knee distance from the midline kept by the swivel (reference knees ~9.4 cm apart)
    float contactOn = 0.5f;      // contact above = planted
    float pushRate = 0.8f;       // m/s, rate of change of the push during the swing
    // knee swivel pole: 0 = character +Y (the capsule forward), 1 = pelvis forward (perpendicular to the hip joint line),
    // 2 = the leg's own foot forward (ankle -> toe, horizontal). 1 / 2 fall back to 0 when the direction is degenerate.
    int32_t poleMode = 1;
};

struct StanceGuardDiagnostics
{
    float push[2] = {0.0f, 0.0f}; // m, applied lateral correction this update (left, right)
    float swivel[2] = {0.0f, 0.0f}; // rad, 0.3.8 knee swivel this update
    float maxPush = 0.0f;
    uint64_t updates = 0, activeUpdates = 0, nonFinite = 0;
};

class StanceGuard
{
public:
    bool Init(const Database& aDb, const StanceGuardConfig& aCfg = {})
    {
        m_ok = false;
        if (!aDb.Loaded() || !Valid(aCfg))
            return false;
        static constexpr std::string_view kNames[2][3] = {{"LeftUpLeg", "LeftLeg", "LeftFoot"},
                                                          {"RightUpLeg", "RightLeg", "RightFoot"}};
        const uint32_t nb = aDb.NumBones();
        m_parents.assign(nb, -1);
        for (uint32_t b = 0; b < nb; ++b)
        {
            const int32_t p = aDb.BoneParent(b);
            if (p >= static_cast<int32_t>(b))
                return false;
            m_parents[b] = p;
        }
        for (int s = 0; s < 2; ++s)
            for (int k = 0; k < 3; ++k)
            {
                m_chain[s][k] = -1;
                for (uint32_t b = 0; b < nb; ++b)
                    if (aDb.BoneName(b) == kNames[s][k])
                        m_chain[s][k] = static_cast<int32_t>(b);
                if (m_chain[s][k] < 0)
                    return false;
            }
        for (int s = 0; s < 2; ++s)
            if (m_parents[size_t(m_chain[s][1])] != m_chain[s][0] || m_parents[size_t(m_chain[s][2])] != m_chain[s][1] ||
                m_parents[size_t(m_chain[s][0])] < 0)
                return false;
        static constexpr std::string_view kToes[2] = {"LeftToeBase", "RightToeBase"};
        for (int s = 0; s < 2; ++s)
        {
            m_toe[s] = -1;
            for (uint32_t b = 0; b < nb; ++b)
                if (aDb.BoneName(b) == kToes[s]) // a descendant of the foot (not its direct child in the game rig)
                    m_toe[s] = static_cast<int32_t>(b);
        }
        m_cfg = aCfg;
        m_out.assign(nb, BoneTransform{});
        m_ok = true;
        return true;
    }
    bool Ready() const { return m_ok; }
    // 0.3.9: capsule speed (m/s) of this update, used to fade the knee swivel above walking speed (smooth path only).
    void SetSpeed(float aSpeed) { m_speed = std::isfinite(aSpeed) ? std::fabs(aSpeed) : 0.0f; }
    // How far the resting feet of the body point down beyond the source clips' (degrees; a raised heel): how level a planted foot is
    // (SetKneeOverFoot) is measured from there. 0 (default) = kFootLevelLo / kFootLevelHi as they are.
    void SetFootRest(float aDeg)
    {
        if (aDeg == m_footRest || !(aDeg >= 0.0f && aDeg <= 25.0f))
            return;
        m_footRest = aDeg;
        const float r = aDeg * math::kPi / 180.0f;
        m_levelLo = aDeg == 0.0f ? kFootLevelLo : std::cos(std::acos(kFootLevelLo) + r);
        m_levelHi = aDeg == 0.0f ? kFootLevelHi : std::cos(std::acos(kFootLevelHi) + r);
    }
    float FootLevelLo() const { return m_levelLo; }
    float FootLevelHi() const { return m_levelHi; }
    // batch 2 knee fix (UTPPSetMMKneeFix bit 1, the driver sets it per feed from the stance: crouch): knee swivel target 0 for
    // the next updates - on the smooth path the applied swivel fades out through its filter (no step), on the 0.3.8 path the
    // swivel is skipped. The bow-legged gait the swivel corrects is a standing walk problem; in crouch the forward pole (character
    // +Y, no stance gate) pushed the knee 15-35 cm inward. False (default) = the 0.3.9 path bit for bit.
    void SetSwivelSuppressed(bool aOn) { m_swivelOff = aOn; }
    bool SwivelSuppressed() const { return m_swivelOff; }
    // batch 5 knee fix (UTPPSetMMKneeFix bit 4; smooth path with contacts only, not while suppressed): the swivel filter gain is
    // scaled by g + (1 - g) * max(0, 1 - contact / contactOn), g = kPlantedSwivelGain - while the foot is planted the applied swivel
    // follows its target at 0.3 of the normal rate (no knee swing over a planted foot), the full rate returns as the contact falls
    // at lift-off. On standing turn starts (Reface / Start clips, utpp_base) the target swept by up to ~40 deg while the turning
    // foot was planted and the filtered swivel added 3-4 deg/frame to the raw knee swing (15 added break frames; all from the stance
    // guard: foot lock off gave the same count, stance guard off none). Measured and left out: a full hold (g 0: the held swivel
    // caught up after lift-off, standing restarts on v6 5 -> 11 break frames), a swivel rate limit 180 / 300 deg/s (no gain), a
    // pelvis-forward pole instead of +Y (turn starts 25 -> 22), a contact-independent 0.3 gain (turn starts about as good, but the
    // utpp_base steady gait got 3 added break frames - the contact gate keeps the full rate in the loops; review 2026-10-13).
    // False (default) = the 0.3.9 / batch 2 path bit for bit.
    static constexpr float kPlantedSwivelGain = 0.3f; // offline sweep 0 / 0.15 / 0.3 / 0.5 (v6, utpp_base): 0.3 best on both
    void SetPlantedHold(bool aOn) { m_plantedHold = aOn; }
    // Clips whose last step goes sideways into a standing pose (steer::EndsInSideStep: turns in place, sideways and diagonal stops): the
    // foot lands while the ankle is still near the pelvis midline and the hips move over it afterwards, so a push measured from the
    // midline stays in the standing pose (up to 12 cm on one side). There a swinging foot is pushed only while the ankles are near each
    // other (horizontal distance: full up to kPushNearFull, none from kPushNearOff on). Forward and backward stops keep the plain push:
    // their legs cross above ankles that are further apart. False (default) = the push without the distance, bit for bit.
    static constexpr float kPushNearFull = 0.12f, kPushNearOff = 0.20f; // m
    void SetPushNearOnly(bool aOn) { m_pushNearOnly = aOn; }
    // Standing idle: a planted foot gives back the part of its held push that the pose no longer asks for (critically damped,
    // kPushReleaseHalflife: 10 cm leave at 15 cm/s at most, near the settle speed of a locked toe). An interrupted step, or a clip whose
    // foot lands with a push, ends in the stance of the idle clip. False (default) = held while planted, bit for bit.
    static constexpr float kPushReleaseHalflife = 0.35f; // s
    void SetPushRelease(bool aOn) { m_pushRelease = aOn; }
    // Sideways axis of the drawn body: its yaw against the character frame (the offset root turns the pose before this stage). The width
    // of the stance, the push and the knee floor are measured along it. 0 (default) = the character's x axis, bit for bit.
    void SetLateralYaw(float aYaw)
    {
        m_lat = std::isfinite(aYaw) && aYaw != 0.0f ? math::Vec3{std::cos(aYaw), std::sin(aYaw), 0.0f} : math::Vec3{1.0f, 0.0f, 0.0f};
    }
    // Knee over the planted foot (host option mm.kneeOverFoot; false in a fresh guard = the poleMode path bit for bit). Smooth path
    // with contacts only: a planted leg keeps the knee direction of the animation instead of the swivel toward the pole; the share is
    // the foot's planted weight (contact, full at contactOn, x how level the foot is) through a kFootBlendTime filter, and the share
    // is rate limited so the knee angle it moves changes at most kKneeOverFootRate (also while the swivel is suppressed in crouch and
    // when the option is switched off: the share fades out, no knee pop). The swing leg keeps the poleMode swivel against the
    // bow-legged walk. Measured on the
    // female run stop (replay of the reported clip): the pelvis-forward pole turned the right knee of the out-turned planted foot 31 deg inward (knock-kneed) in every stand, creeping in over 2-3 s; a foot-forward pole instead
    // pushed it up to 27 deg outward of the animation while the stop clip pivots the foot, creeping as well; a knee following the foot
    // as the yaw lock shows it turned up to 51 deg at up to 500 deg/s in turn starts (the lock holds a planted foot up to 60 deg there).
    // aKeep (0..1): share of the planted weight in force now; the host passes 0 while a moving turn clip (reface, pivot, turn: the
    // planted foot pivots under a turning hip; not a turn in place) plays, so the swivel keeps undoing the hip twist of those clips as before; changes of the share go
    // through the same filter and rate limit (no knee pop at the clip change).
    void SetKneeOverFoot(bool aOn, float aKeep = 1.0f)
    {
        m_kneeOverFoot = aOn;
        m_keep = std::isfinite(aKeep) ? std::fmax(0.0f, std::fmin(1.0f, aKeep)) : 1.0f;
    }
    bool KneeOverFoot() const { return m_kneeOverFoot; }
    // Reset() plus: the next update starts the filtered knee swivel at its target instead of 0 (no knee turning in over the filter
    // time on a standing V after a session / pose stream reset or a guard setting change). Not for the airborne reset (the swivel
    // fades back in after a landing as before).
    void ResetAndSeed()
    {
        Reset();
        m_seed[0] = m_seed[1] = true;
    }
    // Share (0..1) of the lateral push and of the knee swivel written to the output; the held push and the swivel filter keep running
    // at their full values. 1 (default) = the full correction, bit for bit. Used to fade the guard out and in (ground loss).
    void SetOutputWeight(float aWeight) { m_weight = std::isfinite(aWeight) ? std::fmax(0.0f, std::fmin(1.0f, aWeight)) : 1.0f; }
    float OutputWeight() const { return m_weight; }
    void Reset()
    {
        m_held[0] = m_held[1] = m_swivel[0] = m_swivel[1] = m_heldVel[0] = m_heldVel[1] = 0.0f;
        m_seed[0] = m_seed[1] = false;
        m_footW[0] = m_footW[1] = 0.0f;
        m_share[0] = m_share[1] = 0.0f;
        m_shareValid[0] = m_shareValid[1] = false;
    }
    void ResetDiagnostics() { m_diag = StanceGuardDiagnostics{}; } // b5 testorder (driver session reset)
    // b5 testorder repair: the filtered knee swivel / held push is non-zero (state Reset() clears)
    bool FilterActive() const
    {
        return m_held[0] != 0.0f || m_held[1] != 0.0f || m_swivel[0] != 0.0f || m_swivel[1] != 0.0f || m_heldVel[0] != 0.0f ||
               m_heldVel[1] != 0.0f;
    }
    static bool Valid(const StanceGuardConfig& c)
    {
        return std::isfinite(c.minHalfWidth) && c.minHalfWidth >= 0.0f && c.minHalfWidth <= 0.3f && std::isfinite(c.softWidth) &&
               c.softWidth > 0.0f && c.softWidth <= 0.1f && std::isfinite(c.maxPush) && c.maxPush >= 0.0f && c.maxPush <= 0.3f &&
               std::isfinite(c.minSeparation) && c.minSeparation >= 0.0f && c.minSeparation <= 0.4f && std::isfinite(c.contactOn) &&
               c.contactOn > 0.0f && c.contactOn < 1.0f && std::isfinite(c.pushRate) && c.pushRate > 0.0f && c.pushRate <= 10.0f &&
               std::isfinite(c.swivelWeight) && c.swivelWeight >= 0.0f && c.swivelWeight <= 1.0f && std::isfinite(c.maxSwivel) &&
               c.maxSwivel >= 0.0f && c.maxSwivel <= 1.6f && std::isfinite(c.kneeMinHalf) && c.kneeMinHalf >= 0.0f &&
               c.kneeMinHalf <= 0.3f && std::isfinite(c.smoothTime) && c.smoothTime >= 0.0f && c.smoothTime <= 1.0f &&
               c.poleMode >= 0 && c.poleMode <= 2;
    }
    bool SetConfig(const StanceGuardConfig& c)
    {
        if (!Valid(c))
            return false;
        m_cfg = c;
        return true;
    }
    const StanceGuardConfig& Config() const { return m_cfg; }
    const StanceGuardDiagnostics& Diagnostics() const { return m_diag; }
    std::span<const BoneTransform> Output() const { return m_out; }

    // aIn: NumBones local transforms (Root/Trajectory identity: model space == character frame). Result in Output().
    // 0.3.7 swing mode: aContactL/R in [0,1] (database contact of the played frame) and aDt (s) given and
    // Config().swingOnly: the push of a foot only changes while that foot swings (contact < contactOn), at most pushRate
    // m/s, and is HELD unchanged while it is planted (no lateral slide of a planted foot -> no extra foot-lock correction).
    // The swing foot also keeps minSeparation from the other ankle (crossing resolved by the swinging leg). Without
    // contacts (or swingOnly off) the 0.3.6 instantaneous push.
    void Apply(std::span<const BoneTransform> aIn, float aContactL = -1.0f, float aContactR = -1.0f, float aDt = 0.0f)
    {
        if (!m_ok || aIn.size() != m_out.size())
            return;
        for (size_t b = 0; b < m_out.size(); ++b)
            m_out[b] = aIn[b];
        ++m_diag.updates;
        m_diag.push[0] = m_diag.push[1] = 0.0f;
        m_diag.swivel[0] = m_diag.swivel[1] = 0.0f;
        const BoneTransform hipL = Model(m_chain[0][0]), hipR = Model(m_chain[1][0]);
        const float mid = 0.5f * (Lateral(hipL.p) + Lateral(hipR.p));
        if (!std::isfinite(mid))
        {
            ++m_diag.nonFinite;
            return;
        }
        const bool swing = m_cfg.swingOnly && aContactL >= 0.0f && aContactR >= 0.0f && std::isfinite(aContactL) &&
                           std::isfinite(aContactR);
        float outward0[2] = {0.0f, 0.0f};
        BoneTransform gcs[2];
        for (int s = 0; s < 2; ++s)
        {
            const BoneTransform gp = Model(m_parents[size_t(m_chain[s][0])]);
            gcs[s] = Mul(Mul(Mul(gp, m_out[size_t(m_chain[s][0])]), m_out[size_t(m_chain[s][1])]), m_out[size_t(m_chain[s][2])]);
            outward0[s] = (s == 0 ? -1.0f : 1.0f) * (Lateral(gcs[s].p) - mid);
        }
        if (!swing)
            m_held[0] = m_held[1] = 0.0f;
        const float contacts[2] = {aContactL, aContactR};
        bool any = false;
        for (int s = 0; s < 2; ++s)
        {
            const float sign = s == 0 ? -1.0f : 1.0f; // outward direction (lateral axis) of this leg
            const BoneTransform gp = Model(m_parents[size_t(m_chain[s][0])]);
            const BoneTransform ga = Mul(gp, m_out[size_t(m_chain[s][0])]);
            const BoneTransform gb = Mul(ga, m_out[size_t(m_chain[s][1])]);
            const BoneTransform gc = Mul(gb, m_out[size_t(m_chain[s][2])]);
            const float outward = sign * (Lateral(gc.p) - mid); // >= minHalfWidth wanted
            float need = m_cfg.minHalfWidth;
            if (swing) // the other ankle (with its held push) must stay minSeparation away
                need = std::fmax(need, m_cfg.minSeparation - (outward0[1 - s] + m_held[1 - s]));
            const float e = need - outward;                  // violation (> 0)
            const float k = m_cfg.softWidth;
            float push = e <= -k ? 0.0f : (e >= k ? e : (e + k) * (e + k) / (4.0f * k));
            push = std::fmin(push, m_cfg.maxPush);
            if (swing && m_pushNearOnly)
            {
                const math::Vec3 d = gcs[0].p - gcs[1].p;
                const float across = outward0[0] + outward0[1] + m_held[1 - s], along = d.y * m_lat.x - d.x * m_lat.y;
                const float u = (kPushNearOff - std::sqrt(across * across + along * along)) / (kPushNearOff - kPushNearFull);
                const float c = std::fmin(1.0f, std::fmax(0.0f, u));
                push *= c * c * (3.0f - 2.0f * c);
            }
            if (swing)
            {
                const float dt = (std::isfinite(aDt) && aDt > 0.0f) ? std::fmin(aDt, 0.1f) : 0.0f;
                if (m_cfg.smoothTime > 0.0f && dt > 0.0f)
                {
                    // 0.3.9: critically damped spring instead of the rate limit (the 0.3.8 rate limit switched the push
                    // velocity on / off at 0.8 m/s = a 13 mm/update kink at every swing start / end -> leg jitter). The
                    // goal is the wanted push while swinging and the current value while planted, so a planted foot only
                    // settles its residual velocity (no lateral slide target).
                    const bool release = m_pushRelease && !(contacts[s] < m_cfg.contactOn) && push < m_held[s];
                    const float goal = contacts[s] < m_cfg.contactOn || release ? push : m_held[s];
                    math::SimpleSpringDamperExact(m_held[s], m_heldVel[s], goal, release ? kPushReleaseHalflife : m_cfg.smoothTime, dt);
                    m_held[s] = std::fmax(0.0f, std::fmin(m_cfg.maxPush, m_held[s]));
                    if (!std::isfinite(m_held[s]) || !std::isfinite(m_heldVel[s]))
                        m_held[s] = m_heldVel[s] = 0.0f;
                }
                else if (contacts[s] < m_cfg.contactOn) // swinging: move towards the wanted push, rate limited
                {
                    const float step = m_cfg.pushRate * dt;
                    m_held[s] += std::fmax(-step, std::fmin(step, push - m_held[s]));
                }
                push = m_held[s]; // planted: held
            }
            push *= m_weight;
            if (!(push > 1e-6f))
                continue;
            math::Quat qa{}, qb{};
            const math::Vec3 t = gc.p + m_lat * (sign * push);
            bool solved = false;
            // 0.3.9: with smoothing on the push uses the rigid hip rotation and the (filtered) knee swivel brings the knee
            // forward; the knee-keeping IK was the jitter source (offline jerk with only the IK off 0.79 vs 0.71 mm/update^2
            // guard off, with the IK 0.97-1.08; its pole flips when the knee crosses the hip-ankle line mid-stance).
            if (m_cfg.kneeIk && !(m_cfg.smoothTime > 0.0f))
                solved = SolveKeepKnee(ga, gb, gc, t, qa, qb); // 0.3.8: ankle moves, knee stays where it was (as far as possible)
            if (!solved)
            {
                const math::Quat r = FromTo(gc.p - ga.p, t - ga.p); // 0.3.6/0.3.7: rigid leg rotation about the hip
                qa = math::QuatNormalize(math::QuatMul(r, ga.q));
                qb = math::QuatNormalize(math::QuatMul(r, gb.q));
            }
            const math::Quat la = math::QuatNormalize(math::QuatMul(math::QuatInv(gp.q), qa));
            const math::Quat lb = math::QuatNormalize(math::QuatMul(math::QuatInv(qa), qb));
            const math::Quat lc = math::QuatNormalize(math::QuatMul(math::QuatInv(qb), gc.q)); // foot keeps model rotation
            if (!math::IsFinite(la) || !math::IsFinite(lb) || !math::IsFinite(lc))
            {
                ++m_diag.nonFinite;
                continue;
            }
            m_out[size_t(m_chain[s][0])].q = la;
            if (solved)
                m_out[size_t(m_chain[s][1])].q = lb;
            m_out[size_t(m_chain[s][2])].q = lc;
            m_diag.push[s] = push;
            m_diag.maxPush = std::fmax(m_diag.maxPush, push);
            any = true;
        }
        // 0.3.8 knee swivel: the retargeted motion walk is bow-legged - knees ~26 cm apart (character x) with the hip joints
        // 15 cm and the ankles on the midline, while the CP female walk (fpp_walk_slow_0) has knees ~9 cm apart. The
        // leg (thigh + shin) is rotated about the hip-ankle axis so the knee moves towards the forward pole: ankle and foot
        // stay exactly where they are (foot locks and ground contact unaffected).
        if (m_cfg.kneeSwivel)
            for (int s = 0; s < 2; ++s)
            {
                const BoneTransform gp = Model(m_parents[size_t(m_chain[s][0])]);
                const BoneTransform ga = Mul(gp, m_out[size_t(m_chain[s][0])]);
                const BoneTransform gb = Mul(ga, m_out[size_t(m_chain[s][1])]);
                const BoneTransform gc = Mul(gb, m_out[size_t(m_chain[s][2])]);
                math::Vec3 axis = gc.p - ga.p;
                const float al = std::sqrt(math::Dot(axis, axis));
                if (!(al > 1e-3f))
                    continue;
                axis = axis * (1.0f / al);
                math::Vec3 off = (gb.p - ga.p) - axis * math::Dot(gb.p - ga.p, axis);
                const math::Vec3 fwd = PoleForward(s);
                math::Vec3 pole = fwd - axis * math::Dot(axis, fwd);
                const float ol = std::sqrt(math::Dot(off, off)), pl = std::sqrt(math::Dot(pole, pole));
                if (m_cfg.smoothTime > 0.0f)
                {
                    // 0.3.9 anti-jitter path (C1 in time): (a) the swivel target fades out for an almost straight leg
                    // (the knee offset direction is ill-conditioned when the knee crosses the hip-ankle line - the 0.3.8
                    // angle flipped there, mid-stance); (b) the knee floor is met by a continuous bisection instead of the
                    // 0.3.8 quarter steps; (c) the applied angle follows the target with a first-order filter (smoothTime);
                    // (d) no per-frame on/off: the filtered angle is applied every frame.
                    float tgt = 0.0f;
                    const float sgn = s == 0 ? -1.0f : 1.0f;
                    auto rotS = [&](float aAng) {
                        const float hh = 0.5f * aAng;
                        return math::Quat{axis.x * std::sin(hh), axis.y * std::sin(hh), axis.z * std::sin(hh), std::cos(hh)};
                    };
                    if (ol > 1e-4f && pl > 1e-2f && !m_swivelOff)
                    {
                        const math::Vec3 offn = off * (1.0f / ol), polen = pole * (1.0f / pl);
                        float a0 = std::atan2(math::Dot(axis, math::Cross(offn, polen)), math::Dot(offn, polen)) * m_cfg.swivelWeight;
                        a0 = std::fmax(-m_cfg.maxSwivel, std::fmin(m_cfg.maxSwivel, a0));
                        const float u = std::fmin(1.0f, std::fmax(0.0f, (ol - 0.01f) / 0.04f));
                        a0 *= u * u * (3.0f - 2.0f * u); // fade for an almost straight leg (ol < 5 cm)
                        // fade with speed (2 -> 4 m/s): the bow-legged gait is a walk problem; at run / sprint the swivel
                        // pulled the shins together (DB Sprint_Loop_F shins < 6 cm 0 -> 1.1 %)
                        const float vs = std::fmin(1.0f, std::fmax(0.0f, (m_speed - 2.0f) / 2.0f));
                        a0 *= 1.0f - vs * vs * (3.0f - 2.0f * vs);
                        const float kneeFloor = std::fmax(m_cfg.kneeMinHalf, sgn * (Lateral(gc.p) - mid));
                        auto meets = [&](float aScale) {
                            const math::Vec3 kb = ga.p + math::QuatRotate(rotS(a0 * aScale), gb.p - ga.p);
                            return sgn * (Lateral(kb) - mid) >= kneeFloor;
                        };
                        float sc = 1.0f;
                        if (!meets(1.0f))
                        {
                            float lo = 0.0f, hi = 1.0f;
                            for (int it = 0; it < 8; ++it)
                            {
                                const float mid2 = 0.5f * (lo + hi);
                                (meets(mid2) ? lo : hi) = mid2;
                            }
                            sc = meets(0.0f) ? lo : 0.0f;
                        }
                        tgt = a0 * sc;
                    }
                    const float dt = (std::isfinite(aDt) && aDt > 0.0f) ? std::fmin(aDt, 0.1f) : 0.0f;
                    float kf = dt > 0.0f ? 1.0f - std::exp(-dt / m_cfg.smoothTime) : 1.0f;
                    // batch 5 knee fix bit 4 (see SetPlantedHold): slowed while planted, full gain again with the lift-off
                    if (m_plantedHold && swing && !m_swivelOff)
                        kf *= kPlantedSwivelGain + (1.0f - kPlantedSwivelGain) * std::fmax(0.0f, 1.0f - contacts[s] / m_cfg.contactOn);
                    const bool seed = m_seed[s] && m_kneeOverFoot; // ResetAndSeed, honoured with the foot pole option on
                    m_seed[s] = false;
                    if (seed)
                        m_swivel[s] = tgt; // start at the target
                    else
                        m_swivel[s] += (tgt - m_swivel[s]) * kf;
                    if (!std::isfinite(m_swivel[s]))
                        m_swivel[s] = 0.0f;
                    // knee over the planted foot (SetKneeOverFoot): a planted leg keeps the animation's knee direction instead of the
                    // swivel toward the pole. applied = swivel x (1 - share): the share follows the foot weight through its own filter
                    // (kFootBlendTime, not slowed while planted) and then a rate limit, so the knee angle it moves changes at most
                    // kKneeOverFootRate (a lifting foot or a turn clip lets the swivel back in without a knee pop). The share is limited,
                    // not the angle taken away: the applied angle then follows the filtered swivel itself where that moves (the swivel
                    // fading out in crouch, or back in when V stands up) instead of lagging behind it to the other side. It keeps running
                    // while the swivel is suppressed (crouch: the planted knee stays where it is while the swivel fades) and fades out
                    // the same way when the option is switched off or the contacts are missing; with no share left the swivel is the
                    // poleMode swivel exactly.
                    float applied = m_swivel[s];
                    const bool overFoot = m_kneeOverFoot && swing;
                    if (overFoot || m_share[s] > 0.0f)
                    {
                        const float w = overFoot ? FootWeight(s, gc.p, contacts[s]) * m_keep : 0.0f;
                        if (seed)
                            m_footW[s] = w;
                        else
                            m_footW[s] += (w - m_footW[s]) * (dt > 0.0f ? 1.0f - std::exp(-dt / kFootBlendTime) : 1.0f);
                        float share = m_footW[s];
                        if (!seed && m_shareValid[s] && dt > 0.0f)
                        {
                            const float step = kKneeOverFootRate * dt / std::fmax(std::fabs(m_swivel[s]), 1e-3f);
                            share = m_share[s] + std::fmax(-step, std::fmin(step, share - m_share[s]));
                        }
                        share = std::fmax(0.0f, std::fmin(1.0f, share));
                        if (!overFoot && !(share > 1e-4f))
                            share = 0.0f; // faded out: back on the poleMode path
                        m_share[s] = share;
                        m_shareValid[s] = share > 0.0f || overFoot;
                        applied -= m_swivel[s] * share;
                    }
                    else
                    {
                        m_footW[s] = 0.0f;
                        m_share[s] = 0.0f;
                        m_shareValid[s] = false;
                    }
                    if (!(std::fabs(applied) > 1e-6f))
                        continue;
                    const math::Quat r = rotS(applied * m_weight);
                    const math::Quat qa = math::QuatNormalize(math::QuatMul(r, ga.q));
                    const math::Quat qb = math::QuatNormalize(math::QuatMul(r, gb.q));
                    const math::Quat la = math::QuatNormalize(math::QuatMul(math::QuatInv(gp.q), qa));
                    const math::Quat lc = math::QuatNormalize(math::QuatMul(math::QuatInv(qb), gc.q));
                    if (!math::IsFinite(la) || !math::IsFinite(lc))
                    {
                        ++m_diag.nonFinite;
                        m_swivel[s] = 0.0f;
                        continue;
                    }
                    m_out[size_t(m_chain[s][0])].q = la;
                    m_out[size_t(m_chain[s][2])].q = lc;
                    m_diag.swivel[s] = applied;
                    any = true;
                    continue;
                }
                if (!(ol > 2e-3f) || !(pl > 1e-2f) || m_swivelOff)
                    continue; // straight leg or leg along +y: no defined swivel
                off = off * (1.0f / ol);
                pole = pole * (1.0f / pl);
                float ang = std::atan2(math::Dot(axis, math::Cross(off, pole)), math::Dot(off, pole)) * m_cfg.swivelWeight;
                ang = std::fmax(-m_cfg.maxSwivel, std::fmin(m_cfg.maxSwivel, ang));
                // never knock-kneed: the knee stays at least kneeMinHalf from the midline and not inside its own ankle
                const float sgn = s == 0 ? -1.0f : 1.0f;
                const float kneeFloor = std::fmax(m_cfg.kneeMinHalf, sgn * (Lateral(gc.p) - mid));
                auto rot = [&](float aAng) {
                    const float hh = 0.5f * aAng;
                    return math::Quat{axis.x * std::sin(hh), axis.y * std::sin(hh), axis.z * std::sin(hh), std::cos(hh)};
                };
                {
                    float scale = 1.0f;
                    for (int it = 0; it < 4; ++it, scale -= 0.25f)
                    {
                        const math::Vec3 kb = ga.p + math::QuatRotate(rot(ang * scale), gb.p - ga.p);
                        if (sgn * (Lateral(kb) - mid) >= kneeFloor || sgn * (Lateral(gb.p) - mid) < kneeFloor)
                            break; // ok (or the animated knee is already inside the floor: only reduce further)
                    }
                    ang *= std::fmax(scale, 0.0f) * m_weight;
                }
                if (!(std::fabs(ang) > 1e-4f))
                    continue;
                const math::Quat r = rot(ang);
                const math::Quat qa = math::QuatNormalize(math::QuatMul(r, ga.q));
                const math::Quat qb = math::QuatNormalize(math::QuatMul(r, gb.q));
                const math::Quat la = math::QuatNormalize(math::QuatMul(math::QuatInv(gp.q), qa));
                const math::Quat lc = math::QuatNormalize(math::QuatMul(math::QuatInv(qb), gc.q));
                if (!math::IsFinite(la) || !math::IsFinite(lc))
                {
                    ++m_diag.nonFinite;
                    continue;
                }
                m_out[size_t(m_chain[s][0])].q = la; // shin local unchanged (rotated together with the thigh)
                m_out[size_t(m_chain[s][2])].q = lc;
                m_diag.swivel[s] = ang;
                any = true;
            }
        if (any)
            ++m_diag.activeUpdates;
    }

private:
    // Two-bone IK: hip a fixed, ankle onto t, knee on the side of the ORIGINAL knee relative to the new hip-target line
    // (pole = original knee), so a lateral ankle push bends the leg instead of swinging the knee outward (0.3.7 rigid
    // rotation made the knees bow outward in the pad slow walk). Model-space rotations of thigh / shin out.
    static bool SolveKeepKnee(const BoneTransform& ga, const BoneTransform& gb, const BoneTransform& gc, math::Vec3 t,
                              math::Quat& aQa, math::Quat& aQb)
    {
        const math::Vec3 a = ga.p, b = gb.p, c = gc.p;
        const math::Vec3 ab = b - a, bc = c - b;
        const float lab = std::sqrt(math::Dot(ab, ab)), lbc = std::sqrt(math::Dot(bc, bc));
        const math::Vec3 at = t - a;
        float lt = std::sqrt(math::Dot(at, at));
        if (!(lab > 1e-4f) || !(lbc > 1e-4f) || !(lt > 1e-4f))
            return false;
        const float reach = 0.999f * (lab + lbc);
        const float lac = std::sqrt(math::Dot(c - a, c - a));
        lt = std::fmin(lt, std::fmax(reach, lac));
        const math::Vec3 atn = at * (1.0f / std::sqrt(math::Dot(at, at)));
        math::Vec3 pole = ab - atn * math::Dot(ab, atn);
        const float pl = std::sqrt(math::Dot(pole, pole));
        if (!(pl > 1e-5f))
            return false; // straight leg: keep the rigid rotation
        pole = pole * (1.0f / pl);
        const float cosA = std::fmin(1.0f, std::fmax(-1.0f, (lab * lab + lt * lt - lbc * lbc) / (2.0f * lab * lt)));
        const float sinA = std::sqrt(std::fmax(0.0f, 1.0f - cosA * cosA));
        const math::Vec3 nb = a + atn * (cosA * lab) + pole * (sinA * lab);
        const math::Vec3 nc = a + atn * lt;
        const math::Quat ra = FromTo(ab, nb - a);
        const math::Quat rb = FromTo(math::QuatRotate(ra, bc), nc - nb);
        aQa = math::QuatNormalize(math::QuatMul(ra, ga.q));
        aQb = math::QuatNormalize(math::QuatMul(rb, math::QuatMul(ra, gb.q)));
        return math::IsFinite(aQa) && math::IsFinite(aQb);
    }

    static BoneTransform Mul(const BoneTransform& aParent, const BoneTransform& aLocal)
    {
        return BoneTransform{aParent.p + math::QuatRotate(aParent.q, aLocal.p), math::QuatMul(aParent.q, aLocal.q)};
    }
    static math::Quat FromTo(math::Vec3 u, math::Vec3 v)
    {
        const float lu = std::sqrt(math::Dot(u, u)), lv = std::sqrt(math::Dot(v, v));
        if (!(lu > 1e-6f) || !(lv > 1e-6f))
            return math::Quat{};
        const math::Vec3 un = u * (1.0f / lu), vn = v * (1.0f / lv);
        const float dot = math::Dot(un, vn);
        if (dot < -0.9999f)
            return math::Quat{};
        const math::Vec3 cr = math::Cross(un, vn);
        return math::QuatNormalize(math::Quat{cr.x, cr.y, cr.z, 1.0f + dot});
    }
    BoneTransform Model(int32_t aBone) const
    {
        int32_t path[64];
        int32_t n = 0;
        for (int32_t b = aBone; b >= 0 && n < 64; b = m_parents[size_t(b)])
            path[n++] = b;
        BoneTransform g{};
        for (int32_t i = n - 1; i >= 0; --i)
            g = Mul(g, m_out[size_t(path[i])]);
        return g;
    }

    // horizontal forward direction of the knee swivel pole (model space), see StanceGuardConfig::poleMode
    math::Vec3 PoleForward(int aSide) const
    {
        math::Vec3 f{0.0f, 0.0f, 0.0f};
        if (m_cfg.poleMode == 1)
        {
            const math::Vec3 hl = Model(m_chain[1][0]).p - Model(m_chain[0][0]).p;
            f = math::Vec3{-hl.y, hl.x, 0.0f};
        }
        else if (m_cfg.poleMode == 2 && m_toe[aSide] >= 0)
        {
            const math::Vec3 d = Model(m_toe[aSide]).p - Model(m_chain[aSide][2]).p;
            f = math::Vec3{d.x, d.y, 0.0f};
        }
        const float l = std::sqrt(f.x * f.x + f.y * f.y);
        if (!(l > 1e-3f) || !std::isfinite(l))
            return math::Vec3{0.0f, 1.0f, 0.0f};
        return f * (1.0f / l);
    }

    // SetKneeOverFoot: how planted the leg's foot is, 0..1 = contact share (full at contactOn) x level share (a foot pointing down in a deep
    // swing is not standing on anything).
    float FootWeight(int aSide, math::Vec3 aAnkle, float aContact) const
    {
        if (!std::isfinite(aContact) || !(aContact > 0.0f))
            return 0.0f;
        auto smooth = [](float x) {
            x = std::fmin(1.0f, std::fmax(0.0f, x));
            return x * x * (3.0f - 2.0f * x);
        };
        float level = 1.0f;
        if (m_toe[aSide] >= 0)
        {
            const math::Vec3 d = Model(m_toe[aSide]).p - aAnkle;
            const float len = std::sqrt(math::Dot(d, d)), h = std::sqrt(d.x * d.x + d.y * d.y);
            level = len > 1e-3f ? smooth((h / len - m_levelLo) / (m_levelHi - m_levelLo)) : 0.0f;
        }
        return smooth(aContact / m_cfg.contactOn) * level;
    }
    float Lateral(const math::Vec3& aP) const { return aP.x * m_lat.x + aP.y * m_lat.y; }
    static constexpr float kFootLevelLo = 0.5f, kFootLevelHi = 0.85f; // horizontal share of ankle -> toe: not / fully level
    static constexpr float kFootBlendTime = 0.12f; // s, filter time of the planted share (SetKneeOverFoot)
    static constexpr float kKneeOverFootRate = 1.0471976f; // rad/s (60 deg/s), largest knee angle change from the planted share (SetKneeOverFoot)

    float m_footRest = 0.0f, m_levelLo = kFootLevelLo, m_levelHi = kFootLevelHi; // SetFootRest
    bool m_ok = false;
    StanceGuardConfig m_cfg{};
    int32_t m_toe[2] = {-1, -1};
    std::vector<int32_t> m_parents;
    std::vector<BoneTransform> m_out;
    int32_t m_chain[2][3] = {{-1, -1, -1}, {-1, -1, -1}};
    StanceGuardDiagnostics m_diag{};
    float m_held[2] = {0.0f, 0.0f};
    float m_swivel[2] = {0.0f, 0.0f};
    float m_heldVel[2] = {0.0f, 0.0f}; // 0.3.9 push spring velocity
    bool m_swivelOff = false;          // batch 2 knee fix (SetSwivelSuppressed)
    bool m_plantedHold = false;        // batch 5 knee fix bit 4 (SetPlantedHold)
    bool m_pushNearOnly = false;       // SetPushNearOnly
    bool m_pushRelease = false;        // SetPushRelease
    math::Vec3 m_lat{1.0f, 0.0f, 0.0f}; // SetLateralYaw: sideways axis of the drawn body
    bool m_kneeOverFoot = false;           // SetKneeOverFoot (knee over the planted foot)
    bool m_seed[2] = {false, false};    // ResetAndSeed: the next filtered swivel starts at its target
    float m_footW[2] = {0.0f, 0.0f};    // SetKneeOverFoot: filtered planted share per leg
    float m_share[2] = {0.0f, 0.0f};    // SetKneeOverFoot: rate-limited planted share of the last update (applied = swivel x (1 - share))
    bool m_shareValid[2] = {false, false};
    float m_keep = 1.0f;                // SetKneeOverFoot: share of the planted weight in force (0 in turn clips)
    float m_weight = 1.0f;             // SetOutputWeight: share of the push / swivel applied to the output
    float m_speed = 0.0f;              // 0.3.9 capsule speed (SetSpeed) // 0.3.9 filtered knee swivel per leg (rad) // 0.3.7 swing mode: current push per foot (m)
};
} // namespace utpp::mm

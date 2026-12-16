// Upright posture with a drawn gun (setting mm.uprightPosture, DLL default off): the two-handed weapon poses bend the trunk and crane the
// neck forward. This pass turns the chest and the neck back toward the posture of the locomotion pose of the same frame:
//   - Spine1..Spine3 back by the trunk's extra forward pitch over the locomotion pose, at most the weight-blended trunk cap;
//   - Neck back by the neck's extra forward pitch that is left after the spine turn, at most the neck cap; where the spine turn alone
//     takes the neck past the locomotion pose (a weapon pose with less neck bend than trunk bend), the neck keeps the smaller bend;
//   - Head and both upper arms keep their mesh rotation: the gaze, the hands' orientation and the barrel direction stay.
// Never more upright than the locomotion pose. The pitch of a segment that lies level or points sideways (vaults, rolls) is not defined:
// the turns fade out there, at a limited rate. Runs before the aim offset, so the barrel loop measures the moved
// muzzle and the grip passes put the support hand back on the gun. Caps per composed weapon pose (standing Ready / Aim, also moving):
// two-handed pistol full, long gun less (the head moves away from the stock), one-handed pistol and crouch 0.
#pragma once

#include "Additive.hpp"
#include "Overlay.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>

namespace utpp::mm::upright
{
inline constexpr float kPistolTrunkDeg = 8.0f, kPistolNeckDeg = 14.0f;
inline constexpr float kRifleTrunkDeg = 5.0f, kRifleNeckDeg = 8.0f;
inline constexpr float kFadeSeconds = 0.25f; // the option switched on / off, a traversal clip: 0 <-> 1
inline constexpr float kTurnRateDeg = 150.0f; // deg/s, largest change of a turn (fast clips, weapon state changes)
inline constexpr float kReadyTrunkMaxDeg = 15.0f, kReadyNeckMaxDeg = 20.0f; // largest turns of the lean limit in Ready
inline constexpr float kPitchValidRise = 0.2f; // share of a segment's length that points up: full turn from here, none at 0

struct Bones
{
    int hips = -1, spine[3] = {-1, -1, -1}, neck = -1, neck1 = -1, head = -1, armL = -1, armR = -1;
    bool Valid() const
    {
        return hips >= 0 && spine[0] >= 0 && spine[1] >= 0 && spine[2] >= 0 && neck >= 0 && neck1 >= 0 && head >= 0 && armL >= 0 && armR >= 0;
    }
};

template <class NameOf>
inline Bones FindBones(int aCount, NameOf&& aName)
{
    Bones b;
    for (int i = 0; i < aCount; ++i)
    {
        const std::string_view n = aName(i);
        if (n == "Hips") b.hips = i;
        else if (n == "Spine1") b.spine[0] = i;
        else if (n == "Spine2") b.spine[1] = i;
        else if (n == "Spine3") b.spine[2] = i;
        else if (n == "Neck") b.neck = i;
        else if (n == "Neck1") b.neck1 = i;
        else if (n == "Head") b.head = i;
        else if (n == "LeftArm") b.armL = i;
        else if (n == "RightArm") b.armR = i;
    }
    return b;
}

struct Caps
{
    float trunkDeg = 0.0f, neckDeg = 0.0f;
    // Lean limit: the share of the standing Ready poses in the composition and the forward pitch those poses were made with.
    float readyShare = 0.0f, readyTrunkDeg = 0.0f, readyNeckDeg = 0.0f;
};

// Forward pitch of the authored standing Ready poses, per weapon (Pistol2H, Rifle) and idle / moving.
struct ReadyLean
{
    float trunkDeg[2][2] = {}, neckDeg[2][2] = {};
    bool have[2][2] = {};
};

// Caps of the composed weapon poses (weights of the crossfade; an empty composition gives 0).
inline Caps CapsOf(const ov::OverlayMachine& aMachine, const ReadyLean* aLean = nullptr)
{
    Caps c;
    float sum = 0.0f;
    for (int i = 0; i < aMachine.poses.count; ++i)
    {
        const float w = aMachine.poses.w[i];
        if (!(w > 0.0f))
            continue;
        sum += w;
        ov::PoseOverlay o;
        ov::AimState a;
        bool crouch = false, moving = false;
        ov::DecodePoseKey(aMachine.poses.key[i], o, a, crouch, moving);
        if (crouch || a == ov::AimState::Relaxed)
            continue;
        if (o == ov::PoseOverlay::Pistol2H)
            c.trunkDeg += w * kPistolTrunkDeg, c.neckDeg += w * kPistolNeckDeg;
        else if (o == ov::PoseOverlay::Rifle)
            c.trunkDeg += w * kRifleTrunkDeg, c.neckDeg += w * kRifleNeckDeg;
        const int gun = o == ov::PoseOverlay::Pistol2H ? 0 : o == ov::PoseOverlay::Rifle ? 1 : -1;
        if (aLean && gun >= 0 && a == ov::AimState::Ready && aLean->have[gun][moving])
            c.readyShare += w, c.readyTrunkDeg += w * aLean->trunkDeg[gun][moving], c.readyNeckDeg += w * aLean->neckDeg[gun][moving];
    }
    if (c.readyShare > 0.0f)
        c.readyTrunkDeg /= c.readyShare, c.readyNeckDeg /= c.readyShare;
    if (sum > 0.0f)
        c.trunkDeg /= sum, c.neckDeg /= sum, c.readyShare /= sum;
    return c;
}

// forward pitch (deg, + = forward) of the segment aA -> aB in the pose frame (+Y forward, Z up)
inline float PitchDeg(const math::Vec3& aA, const math::Vec3& aB)
{
    const math::Vec3 d = aB - aA;
    return std::atan2(d.y, d.z) * 180.0f / math::kPi;
}

// 1 = the segment's pitch is usable, 0 = it lies level or hangs (the pitch may flip between two frames there).
inline float PitchShare(const math::Vec3& aA, const math::Vec3& aB)
{
#if defined(UTPP_UPRIGHT_MUTATION) && UTPP_UPRIGHT_MUTATION == 5
    (void)aA, (void)aB;
    return 1.0f; // mutation 5: the pitch is trusted everywhere
#else
    const math::Vec3 d = aB - aA;
    const float len = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    const float s = len > 1e-5f ? std::clamp(d.z / (len * kPitchValidRise), 0.0f, 1.0f) : 0.0f;
    return s * s * (3.0f - 2.0f * s);
#endif
}

struct Result
{
    bool applied = false;
    float trunkDeg = 0.0f, neckDeg = 0.0f;             // applied backward turns (neck < 0: kept from following the whole spine turn)
    float trunkExcessDeg = 0.0f, neckExcessDeg = 0.0f; // extra forward pitch over the reference before the pass
};

// The turns of the last frame (deg, before the weight), for the rate limit. No history = the target at once.
struct State
{
    bool have = false;
    float trunkDeg = 0.0f, neckDeg = 0.0f;
};

// aRef: the locomotion pose of the frame (same skeleton). aWeight 0..1 scales the turns (option fade, overlay weight, reload share: each
// comes with its own fade). False = aPose untouched.
inline bool Apply(const ov::Skeleton& aSk, const Bones& aB, const ov::Pose& aRef, const Caps& aCaps, float aWeight, float aDt,
                  State& aState, ov::Pose& aPose, Result& aOut)
{
    aOut = Result{};
    const float w = std::isfinite(aWeight) ? std::clamp(aWeight, 0.0f, 1.0f) : 0.0f;
#if defined(UTPP_UPRIGHT_MUTATION) && UTPP_UPRIGHT_MUTATION == 1
    return false; // mutation 1: the pass never runs
#endif
    if (!aB.Valid() || !(w > 0.0f))
        return false;
    const bool capped = aCaps.trunkDeg > 1e-3f || aCaps.neckDeg > 1e-3f || aCaps.readyShare > 1e-3f;
    if (!capped && !(aState.have && (aState.trunkDeg != 0.0f || aState.neckDeg != 0.0f)))
    {
        aState = State{true};
        return false;
    }
    math::Vec3 rp[ov::kMaxBones], p[ov::kMaxBones];
    math::Quat rq[ov::kMaxBones], keep[ov::kMaxBones], q[ov::kMaxBones];
    ov::MeshPositions(aSk, aRef, rp, rq);
    ov::MeshPositions(aSk, aPose, p, keep);
    aOut.trunkExcessDeg = PitchDeg(p[aB.hips], p[aB.neck1]) - PitchDeg(rp[aB.hips], rp[aB.neck1]);
    aOut.neckExcessDeg = PitchDeg(p[aB.neck], p[aB.neck1]) - PitchDeg(rp[aB.neck], rp[aB.neck1]);
    if (!std::isfinite(aOut.trunkExcessDeg) || !std::isfinite(aOut.neckExcessDeg))
        return false;
    const float trunkShare = PitchShare(p[aB.hips], p[aB.neck1]) * PitchShare(rp[aB.hips], rp[aB.neck1]);
    const float neckShare = PitchShare(p[aB.neck], p[aB.neck1]) * PitchShare(rp[aB.neck], rp[aB.neck1]);
    float wantTrunk = std::clamp(aOut.trunkExcessDeg, 0.0f, aCaps.trunkDeg) * trunkShare;
    // Ready adds the lean of its stance to that of the clip, and a run start leans far already: V folded over the gun. The trunk and the
    // neck may lean as far as the clip or as the Ready pose, whichever is more, not the sum. Standing, this rule turns nothing.
#if defined(UTPP_UPRIGHT_MUTATION) && UTPP_UPRIGHT_MUTATION == 9
    const float allowT = 0.0f, allowN = 0.0f; // mutation 9: the Ready pose's own lean is not allowed for
#else
    const float allowT = std::fmax(aCaps.readyTrunkDeg - PitchDeg(rp[aB.hips], rp[aB.neck1]), 0.0f);
    const float allowN = std::fmax(aCaps.readyNeckDeg - PitchDeg(rp[aB.neck], rp[aB.neck1]), 0.0f);
#endif
    if (aCaps.readyShare > 1e-3f)
        wantTrunk = std::fmax(wantTrunk, aCaps.readyShare * std::clamp(aOut.trunkExcessDeg - allowT, 0.0f, kReadyTrunkMaxDeg) * trunkShare);
    // the neck segment follows the spine turn: what is left of its excess, or back to the smaller bend of both poses
#if defined(UTPP_UPRIGHT_MUTATION) && UTPP_UPRIGHT_MUTATION == 6
    float wantNeck = std::clamp(aOut.neckExcessDeg - wantTrunk, 0.0f, aCaps.neckDeg) * neckShare; // mutation 6: follows the spine too far
#else
    float wantNeck = std::clamp(std::fmax(aOut.neckExcessDeg, 0.0f) - wantTrunk, -wantTrunk, aCaps.neckDeg) * neckShare;
#endif
    if (aCaps.readyShare > 1e-3f)
        wantNeck = std::fmax(wantNeck, aCaps.readyShare * std::fmin(std::fmax(aOut.neckExcessDeg, 0.0f) - allowN - wantTrunk, kReadyNeckMaxDeg) * neckShare);
    float step = std::isfinite(aDt) && aDt > 0.0f ? kTurnRateDeg * std::fmin(aDt, 0.1f) : 0.0f;
#if defined(UTPP_UPRIGHT_MUTATION) && UTPP_UPRIGHT_MUTATION == 7
    step = 1e3f; // mutation 7: no rate limit
#endif
    const auto toward = [&](float aFrom, float aTo) { return aState.have ? std::clamp(aTo, aFrom - step, aFrom + step) : aTo; };
    aState.trunkDeg = toward(aState.trunkDeg, wantTrunk);
    aState.neckDeg = toward(aState.neckDeg, wantNeck);
    aState.have = true;
    const float trunk = aState.trunkDeg * w, neck = aState.neckDeg * w;
    if (!(trunk > 1e-3f || std::fabs(neck) > 1e-3f))
        return false;
    const math::Vec3 side{1.0f, 0.0f, 0.0f}; // a positive turn about +X leans the top back
    ov::ApplyChainAxisTurn(aSk, aPose, aB.spine, 3, side, trunk * math::kPi / 180.0f);
    ov::ApplyChainAxisTurn(aSk, aPose, &aB.neck, 1, side, neck * math::kPi / 180.0f);
#if !(defined(UTPP_UPRIGHT_MUTATION) && UTPP_UPRIGHT_MUTATION == 2) // mutation 2: the head and the arms turn with the chest
    ov::MeshRotations(aSk, aPose, q);
    for (const int b : {aB.head, aB.armL, aB.armR})
        aPose.b[b].r = math::QuatNormalize(math::QuatMul(math::QuatInv(q[aSk.parent[b]]), keep[b]));
#endif
    aOut.trunkDeg = trunk;
    aOut.neckDeg = neck;
    aOut.applied = true;
    return true;
}
} // namespace utpp::mm::upright

// Natural standing posture (setting mm.naturalStance, DLL default off), unarmed and with a gun, both bodies. In every clip the pelvis of V is
// tipped forward, the middle of the back bends ahead of the chest and both shoulders are turned forward: standing, V slouches. In this order:
//   1. pelvis: turned back about its own lateral axis;
//   2. chest (Spine3): turned by a small amount per weapon pose and, unarmed, a few degrees toward the heading of the pelvis (its own motion in
//      the clip stays);
//   3. Spine, Spine1, Spine2: put on the smooth curve between the pelvis and the chest (pitch from the bind pose);
//   4. the head keeps its mesh rotation (the gaze stays) plus, unarmed, a small lift; the neck follows (an amount of its own: 0);
//   5. the hips move forward under the chest, so the neck joint keeps its place over the feet, and never up: a lift would follow the swinging
//      leg of a turn in place; both legs are solved back onto their ankles, the feet keep their rotation;
//   6. clavicles: turned back about the chest's vertical axis and up;
//   7. a free arm keeps its direction plus a small turn back; the hands of a held gun keep their height, side and rotation, and move straight
//      back only as far as an arm would otherwise be straighter than it was.
// 1 - 5 and the arm swing belong to the standing poses: they fade out with the weapon pose when V moves, crouches or is in the air. The
// clavicles stay turned in every pose, so starting and stopping never moves the shoulders. Runs after the upright pass (it is measured against the locomotion pose)
// and before the aim offset, so the barrel loop, the stock pass and the grip IK work on the moved pose.
#pragma once

#include "Additive.hpp"
#include "GripIK.hpp"
#include "LegIk.hpp"
#include "Overlay.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>

namespace utpp::mm::standing
{
enum Pose { kUnarmed, kPistolRelaxed, kPistolReady, kPistolAim, kRifleRelaxed, kRifleReady, kRifleAim, kPoses };

// Amounts of one weapon pose at full weight (deg, + = back / up).
struct Amounts
{
    float pelvis = 0.0f, chest = 0.0f, chestYaw = 0.0f /* + = left, toward the pelvis */, neck = 0.0f, head = 0.0f;
    float clavBackL = 0.0f, clavBackR = 0.0f, clavUp = 0.0f;
    float armBackL = 0.0f, armBackR = 0.0f, armIn = 0.0f; // free arms
    float follow = 0.0f; // share of the shoulders' way back that a held gun takes at least (its support arm is almost straight)
};
// clang-format off
//                                        pelvis chest yaw   neck  head  clavL  clavR  up    armL  armR    in    follow
inline constexpr Amounts kWoman[kPoses] = {{7.0f, 2.0f, 7.0f, 0.0f, 2.0f, 19.8f, 19.8f, 3.0f, 4.0f, -8.0f, 0.0f, 0.0f},
                                           {6.0f, -3.0f, 0.0f, 0.0f, 0.0f, 14.0f, 20.0f, 3.0f},
                                           {5.5f, 0.0f, 0.0f, 0.0f, 0.0f, 18.0f, 20.0f, 3.0f},
                                           {4.0f, 3.0f, 0.0f, 0.0f, 0.0f, 20.0f, 20.0f, 3.0f},
                                           {6.0f, -4.0f, 0.0f, 0.0f, 0.0f, 7.0f, 18.0f, 3.0f},
                                           {5.5f, 4.0f, 0.0f, 0.0f, 0.0f, 6.0f, 16.0f, 3.0f, 0.0f, 0.0f, 0.0f, 1.0f},
                                           {4.0f, 5.0f, 0.0f, 0.0f, 0.0f, 9.0f, 13.0f, 3.0f, 0.0f, 0.0f, 0.0f, 1.0f}};
inline constexpr Amounts kMan[kPoses] = {{8.5f, 1.0f, 7.0f, 0.0f, 2.0f, 13.0f, 13.0f, 3.0f, 4.0f, -11.0f, -1.0f, 0.0f},
                                         {7.0f, -3.0f, 0.0f, 0.0f, 0.0f, 14.0f, 17.0f, 3.0f},
                                         {6.5f, 1.0f, 0.0f, 0.0f, 0.0f, 14.0f, 16.0f, 3.0f},
                                         {5.0f, 5.0f, 0.0f, 0.0f, 0.0f, 18.0f, 20.0f, 3.0f},
                                         {7.0f, -4.0f, 0.0f, 0.0f, 0.0f, 3.0f, 15.0f, 3.0f},
                                         {6.5f, 5.0f, 0.0f, 0.0f, 0.0f, 1.0f, 14.0f, 3.0f, 0.0f, 0.0f, 0.0f, 1.0f},
                                         {5.0f, 8.0f, 0.0f, 0.0f, 0.0f, 8.0f, 14.0f, 3.0f, 0.0f, 0.0f, 0.0f, 1.0f}};
// clang-format on
inline constexpr float kFadeSeconds = 0.25f;                    // the option switched on / off, a traversal clip: 0 <-> 1
inline constexpr float kCurveAt[3] = {0.2f, 0.5f, 0.8f};        // Spine, Spine1, Spine2 on the way from the pelvis to the chest
inline constexpr float kLegReach = 0.99f;                       // longest hip - ankle distance (share of thigh + shin) the hips may ask for
inline constexpr float kArmReach = 0.90f;                       // a gun moves back when an arm would be straighter than this and than before
// The figure pass of the woman (FeminineFigure.hpp) and her shoulder width were tuned on the turned-forward shoulders.
inline constexpr float kFigureDownDeg = 6.0f, kFigureBackDeg = 0.0f, kNarrowLessM = 0.008f;

inline constexpr float kRad = math::kPi / 180.0f;

struct Bones
{
    int hips = -1, spine[4] = {-1, -1, -1, -1}, neck = -1, neck1 = -1, head = -1, clav[2] = {-1, -1}, arm[2] = {-1, -1};
    int leg[2][4] = {{-1, -1, -1, -1}, {-1, -1, -1, -1}}; // thigh, shin, foot, toe
    math::Quat bind[ov::kMaxBones];                        // mesh rotations of the bind pose
    bool ok = false;
};

// aRestLocal: local rotations of the bind pose in the order of aSk (parents first).
template <class NameOf>
inline Bones FindBones(const ov::Skeleton& aSk, const math::Quat* aRestLocal, NameOf&& aName)
{
    Bones b;
    static constexpr std::string_view kSpine[4] = {"Spine", "Spine1", "Spine2", "Spine3"};
    static constexpr std::string_view kClav[2] = {"LeftShoulder", "RightShoulder"}, kArm[2] = {"LeftArm", "RightArm"};
    static constexpr std::string_view kLeg[2][4] = {{"LeftUpLeg", "LeftLeg", "LeftFoot", "LeftToeBase"},
                                                    {"RightUpLeg", "RightLeg", "RightFoot", "RightToeBase"}};
    for (int i = 0; i < aSk.n; ++i)
    {
        const std::string_view n = aName(i);
        if (n == "Hips") b.hips = i;
        else if (n == "Neck") b.neck = i;
        else if (n == "Neck1") b.neck1 = i;
        else if (n == "Head") b.head = i;
        for (int k = 0; k < 4; ++k)
        {
            if (n == kSpine[k]) b.spine[k] = i;
            for (int s = 0; s < 2; ++s)
                if (n == kLeg[s][k]) b.leg[s][k] = i;
        }
        for (int s = 0; s < 2; ++s)
        {
            if (n == kClav[s]) b.clav[s] = i;
            if (n == kArm[s]) b.arm[s] = i;
        }
        b.bind[i] = aSk.parent[i] < 0 ? aRestLocal[i] : math::QuatNormalize(math::QuatMul(b.bind[aSk.parent[i]], aRestLocal[i]));
    }
    b.ok = b.hips > 0 && aSk.parent[b.hips] >= 0 && b.neck >= 0 && b.neck1 >= 0 && b.head >= 0;
    for (int k = 0; k < 4; ++k)
        b.ok = b.ok && b.spine[k] >= 0 && b.leg[0][k] >= 0 && b.leg[1][k] >= 0;
    for (int s = 0; s < 2; ++s)
        b.ok = b.ok && b.clav[s] >= 0 && b.arm[s] >= 0;
    return b;
}

struct Result
{
    bool applied = false;
    float stand = 0.0f;              // weight of the standing part (before the option weight)
    float shiftM = 0.0f, liftM = 0.0f; // way of the hips (liftM <= 0)
    float gunBackM = 0.0f;           // way of a held gun
    float holdL = 0.0f;              // share of the poses whose gun the left hand holds
    float handErr[2] = {};           // held hand against its target (m)
};

inline float PitchFromBind(const math::Quat& aQ, const math::Quat& aBind) // deg, + = forward, in the bone's own heading
{
    const math::Vec3 f = math::QuatRotate(math::QuatMul(aQ, math::QuatInv(aBind)), math::Vec3{0.0f, 1.0f, 0.0f});
    return -std::asin(std::clamp(f.z, -1.0f, 1.0f)) / kRad;
}
inline math::Vec3 Lateral(const math::Quat& aQ, const math::Quat& aBind) // the level axis to the right of the bone
{
    const math::Vec3 f = math::QuatRotate(math::QuatMul(aQ, math::QuatInv(aBind)), math::Vec3{0.0f, 1.0f, 0.0f});
    const float l = std::sqrt(f.x * f.x + f.y * f.y);
    return l > 1e-4f ? math::Vec3{f.y / l, -f.x / l, 0.0f} : math::Vec3{1.0f, 0.0f, 0.0f};
}

// aWeight 0..1: option fade x overlay weight x reload share. aMachine: composed weapon poses (weights of the crossfade). aAirW: weight of a
// jump or a fall. aGirdleL, aGirdleR: share of the clavicle amounts on each side, 1 - the share of the pass that sets the angle itself
// (ClavicleAngle.hpp). False = aPose untouched.
inline bool Apply(const ov::Skeleton& aSk, const Bones& aB, const gik::Rig& aRig, const ov::OverlayMachine& aMachine, const Amounts* aTable,
                  float aWeight, float aAirW, ov::Pose& aPose, Result& aOut, float aGirdleL = 1.0f, float aGirdleR = 1.0f)
{
    aOut = Result{};
    const float u = std::isfinite(aWeight) ? std::clamp(aWeight, 0.0f, 1.0f) : 0.0f;
#if defined(UTPP_STANDING_MUTATION) && UTPP_STANDING_MUTATION == 1
    return false; // mutation 1: the pass never runs
#endif
    if (!aB.ok || !aRig.Valid(aSk) || !(u > 0.0f))
        return false;
    // --- amounts of the composition
    Amounts m;
    float sum = 0.0f, standing = 0.0f, two = 0.0f, one = 0.0f, own = 0.0f;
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
        if (o == ov::PoseOverlay::Game || o == ov::PoseOverlay::Injured)
            continue; // the game's upper body; the injured walk bends V on purpose
        own += w;
        const int aim = a == ov::AimState::Relaxed ? 0 : a == ov::AimState::Ready ? 1 : 2;
        const int k = o == ov::PoseOverlay::Rifle ? kRifleRelaxed + aim
                      : o == ov::PoseOverlay::Pistol1H || o == ov::PoseOverlay::Pistol2H ? kPistolRelaxed + aim : kUnarmed;
        const Amounts& s = aTable[k];
        if (o == ov::PoseOverlay::Pistol2H || o == ov::PoseOverlay::Rifle)
            two += w;
        else if (o == ov::PoseOverlay::Pistol1H && aim != 0)
            one += w; // relaxed: the gun hangs in a free arm
        m.clavBackL += w * s.clavBackL, m.clavBackR += w * s.clavBackR, m.clavUp += w * s.clavUp;
#if !(defined(UTPP_STANDING_MUTATION) && UTPP_STANDING_MUTATION == 2) // mutation 2: the standing part stays when V moves or crouches
        if (crouch || moving)
            continue;
#endif
        standing += w;
        m.pelvis += w * s.pelvis, m.chest += w * s.chest, m.chestYaw += w * s.chestYaw, m.neck += w * s.neck, m.head += w * s.head;
        m.armBackL += w * s.armBackL, m.armBackR += w * s.armBackR, m.armIn += w * s.armIn, m.follow += w * s.follow;
    }
    if (!(sum > 0.0f) || !(own > 0.0f))
        return false;
    const float inv = 1.0f / sum, invStand = standing > 1e-4f ? 1.0f / standing : 0.0f; // the standing amounts fade with st only
    m.clavBackL *= inv, m.clavBackR *= inv, m.clavUp *= inv;
    for (float* v : {&m.pelvis, &m.chest, &m.chestYaw, &m.neck, &m.head, &m.armBackL, &m.armBackR, &m.armIn, &m.follow})
        *v *= invStand;
    const float holdR = std::clamp((two + one) * inv, 0.0f, 1.0f), holdL = std::clamp(two * inv, 0.0f, 1.0f);
    aOut.stand = standing * inv * (1.0f - (std::isfinite(aAirW) ? std::clamp(aAirW, 0.0f, 1.0f) : 0.0f));
    const float st = aOut.stand * u;
    aOut.holdL = holdL;

    math::Vec3 p0[ov::kMaxBones], p[ov::kMaxBones];
    math::Quat q0[ov::kMaxBones], q[ov::kMaxBones], n[ov::kMaxBones]; // before, scratch, new mesh rotations of the turned bones
    ov::MeshPositions(aSk, aPose, p0, q0);
    const auto turned = [](const math::Quat& aTurn, const math::Quat& aR) { return math::QuatNormalize(math::QuatMul(aTurn, aR)); };
    const auto setMesh = [&](int aBone, const math::Quat& aMesh, const math::Quat& aParentMesh) {
        aPose.b[aBone].r = math::QuatNormalize(math::QuatMul(math::QuatInv(aParentMesh), aMesh));
    };
    const math::Vec3 up{0.0f, 0.0f, 1.0f};
    const math::Vec3 latHips = Lateral(q0[aB.hips], aB.bind[aB.hips]), latChest = Lateral(q0[aB.spine[3]], aB.bind[aB.spine[3]]);

    // --- 1 - 3: pelvis, chest, the curve between them
    n[aB.hips] = turned(legik::AxisAngle(latHips, m.pelvis * st * kRad), q0[aB.hips]);
#if defined(UTPP_STANDING_MUTATION) && UTPP_STANDING_MUTATION == 7 // mutation 7: the whole twist of the clip is taken out
    const auto heading = [&](int aBone) { const math::Vec3 l = Lateral(q0[aBone], aB.bind[aBone]); return std::atan2(l.y, l.x) / kRad; };
    float twist = heading(aB.hips) - heading(aB.spine[3]);
    twist -= 360.0f * std::round(twist / 360.0f);
    const float yaw = m.chestYaw > 0.0f ? twist * st : 0.0f;
#else
    const float yaw = m.chestYaw * st;
#endif
    n[aB.spine[3]] = turned(legik::AxisAngle(up, yaw * kRad), turned(legik::AxisAngle(latChest, m.chest * st * kRad), q0[aB.spine[3]]));
    const float pitchHips = PitchFromBind(n[aB.hips], aB.bind[aB.hips]), pitchChest = PitchFromBind(n[aB.spine[3]], aB.bind[aB.spine[3]]);
    for (int k = 0; k < 3; ++k)
    {
        const int s = aB.spine[k];
        const float back = (PitchFromBind(q0[s], aB.bind[s]) - (pitchHips + (pitchChest - pitchHips) * kCurveAt[k])) * st;
        n[s] = turned(legik::AxisAngle(up, yaw * kCurveAt[k] * kRad), turned(legik::AxisAngle(Lateral(q0[s], aB.bind[s]), back * kRad), q0[s]));
    }
    setMesh(aB.hips, n[aB.hips], q0[aSk.parent[aB.hips]]);
    setMesh(aB.spine[0], n[aB.spine[0]], n[aB.hips]);
    for (int k = 1; k < 4; ++k)
        setMesh(aB.spine[k], n[aB.spine[k]], n[aB.spine[k - 1]]);
    // --- 4: neck and head
    const math::Quat neckTurn = legik::AxisAngle(Lateral(q0[aB.neck], aB.bind[aB.neck]), m.neck * st * kRad);
    n[aB.neck] = turned(neckTurn, q0[aB.neck]);
    n[aB.neck1] = turned(neckTurn, q0[aB.neck1]);
    n[aB.head] = turned(legik::AxisAngle(Lateral(q0[aB.head], aB.bind[aB.head]), m.head * st * kRad), q0[aB.head]);
#if defined(UTPP_STANDING_MUTATION) && UTPP_STANDING_MUTATION == 3
    n[aB.head] = turned(math::QuatMul(n[aB.spine[3]], math::QuatInv(q0[aB.spine[3]])), q0[aB.head]); // mutation 3: the head turns with the chest
#endif
    setMesh(aB.neck, n[aB.neck], n[aB.spine[3]]);
    setMesh(aB.neck1, n[aB.neck1], n[aB.neck]);
    setMesh(aB.head, n[aB.head], n[aB.neck1]);
    // --- 6 and 7: clavicles about the turned chest's axes, free arms
    const math::Quat chestTurn = math::QuatNormalize(math::QuatMul(n[aB.spine[3]], math::QuatInv(q0[aB.spine[3]])));
    const math::Quat chestFromBind = math::QuatMul(n[aB.spine[3]], math::QuatInv(aB.bind[aB.spine[3]]));
    const math::Vec3 chestUp = math::QuatRotate(chestFromBind, math::Vec3{0.0f, 0.0f, 1.0f});
    const math::Vec3 chestFwd = math::QuatRotate(chestFromBind, math::Vec3{0.0f, 1.0f, 0.0f});
    for (int s = 0; s < 2; ++s)
    {
        const float side = s == 0 ? 1.0f : -1.0f, girdle = std::clamp(s == 0 ? aGirdleL : aGirdleR, 0.0f, 1.0f);
        const float back = (s == 0 ? m.clavBackL : m.clavBackR) * girdle * u, rise = m.clavUp * girdle * u;
        const math::Quat d = math::QuatMul(legik::AxisAngle(chestUp, side * back * kRad), legik::AxisAngle(chestFwd, side * rise * kRad));
        n[aB.clav[s]] = turned(d, turned(chestTurn, q0[aB.clav[s]]));
        setMesh(aB.clav[s], n[aB.clav[s]], n[aB.spine[3]]);
        const float swing = (s == 0 ? m.armBackL : m.armBackR) * st;
        const math::Quat a = math::QuatMul(legik::AxisAngle(math::Vec3{0.0f, 1.0f, 0.0f}, side * -m.armIn * st * kRad),
                                           legik::AxisAngle(latHips, -swing * kRad));
        setMesh(aB.arm[s], turned(a, q0[aB.arm[s]]), n[aB.clav[s]]);
    }
    // --- 5: the hips under the chest, both legs back on their ankles
    if (st > 0.0f)
    {
        ov::MeshPositions(aSk, aPose, p, q);
        math::Vec3 d = p0[aB.neck] - p[aB.neck];
        d.z = 0.0f;
        float room = 1.0f; // highest place of the pelvis both legs reach from
        for (int s = 0; s < 2; ++s)
        {
            const int* l = aB.leg[s];
            const math::Vec3 hip = p[l[0]] + d, ankle = p0[l[2]];
            const float full = legik::Len(p0[l[1]] - p0[l[0]]) + legik::Len(p0[l[2]] - p0[l[1]]);
            const float reach = full * std::fmax(kLegReach, legik::Len(p0[l[2]] - p0[l[0]]) / std::fmax(full, 1e-3f));
            const float flat2 = (hip.x - ankle.x) * (hip.x - ankle.x) + (hip.y - ankle.y) * (hip.y - ankle.y);
            room = std::fmin(room, ankle.z + std::sqrt(std::fmax(reach * reach - flat2, 0.0f)) - hip.z);
        }
#if defined(UTPP_STANDING_MUTATION) && UTPP_STANDING_MUTATION == 8
        d.z = std::fmin(0.012f * st, room); // mutation 8: up while both legs have the room
#else
        d.z = std::fmin(0.0f, room); // down where the way forward alone would straighten a leg
#endif
        aOut.shiftM = std::sqrt(d.x * d.x + d.y * d.y);
        aOut.liftM = d.z;
        aPose.b[aB.hips].t = aPose.b[aB.hips].t + math::QuatRotate(math::QuatInv(q0[aSk.parent[aB.hips]]), d);
        for (int s = 0; s < 2; ++s)
            setMesh(aB.leg[s][0], q0[aB.leg[s][0]], n[aB.hips]); // the thighs keep their direction, then the two-bone solve
#if !(defined(UTPP_STANDING_MUTATION) && UTPP_STANDING_MUTATION == 4) // mutation 4: the legs go with the hips
        ov::MeshPositions(aSk, aPose, p, q);
        for (int s = 0; s < 2; ++s)
        {
            const int* l = aB.leg[s];
            const BoneTransform gp{p[aB.hips], q[aB.hips]}, ga{p[l[0]], q[l[0]]}, gb{p[l[1]], q[l[1]]}, gc{p[l[2]], q0[l[2]]};
#if defined(UTPP_STANDING_MUTATION) && UTPP_STANDING_MUTATION == 9 // mutation 9: the knee of a straight leg goes where the clip has it
            const auto r = legik::SolveTwoBone(gp, ga, gb, gc, p0[l[2]], p0[l[3]], 0.998f, 0.99f, true, true);
#else
            // the toe at the moved ankle: the solver takes the direction of the foot from it and keeps an almost straight knee to the front
            const math::Vec3 toe = p[l[2]] + (p0[l[3]] - p0[l[2]]);
            const auto r = legik::SolveTwoBone(gp, ga, gb, gc, p0[l[2]], toe, 0.998f, 0.99f, true, false);
#endif
            if (r.status == legik::TwoBoneStatus::kOk)
                for (int k = 0; k < 3; ++k)
                    aPose.b[l[k]].r = r.local[k];
        }
#endif
    }
    // --- 7: the hands of a held gun
#if !(defined(UTPP_STANDING_MUTATION) && UTPP_STANDING_MUTATION == 5) // mutation 5: the gun goes with the shoulders
    if (holdR > 1e-3f)
    {
        ov::MeshPositions(aSk, aPose, p, q);
        const gik::ArmChain* arm[2] = {&aRig.left, &aRig.right};
        const float hold[2] = {holdL, holdR};
        const math::Vec3 back{0.0f, -1.0f, 0.0f};
        for (int s = 0; s < 2; ++s)
        {
            if (!(hold[s] > 1e-3f))
                continue;
            const math::Vec3 socket = p[arm[s]->upper], v = p0[arm[s]->hand] - socket;
            aOut.gunBackM = std::fmax(aOut.gunBackM, m.follow * st * math::Dot(socket - p0[arm[s]->upper], back));
            const float full = legik::Len(p0[arm[s]->lower] - p0[arm[s]->upper]) + legik::Len(p0[arm[s]->hand] - p0[arm[s]->lower]);
            const float before = legik::Len(p0[arm[s]->hand] - p0[arm[s]->upper]) / std::fmax(full, 1e-3f);
            const float reach = full * std::fmax(before, kArmReach);
            const float over = math::Dot(v, v) - reach * reach, along = math::Dot(v, back);
            if (over > 0.0f) // the way back along which the hand comes into reach
                aOut.gunBackM = std::fmax(aOut.gunBackM, hold[s] * (-along - std::sqrt(std::fmax(along * along - over, 0.0f))));
        }
        gik::Params params;
        params.softStart = 0.985f;
        params.maxReach = 0.998f;
        for (int s = 0; s < 2; ++s)
        {
            if (!(hold[s] > 1e-3f))
                continue;
            const math::Vec3 target = p0[arm[s]->hand] + back * aOut.gunBackM;
            gik::Result r;
            gik::SolveArm(aSk, aPose, *arm[s], target, &q0[arm[s]->hand], hold[s], params, r);
            math::Quat rot;
            math::Vec3 at;
            gik::ModelOf(aSk, aPose, arm[s]->hand, rot, at);
            aOut.handErr[s] = legik::Len(at - target);
        }
    }
#endif
    aOut.applied = true;
    return true;
}
} // namespace utpp::mm::standing

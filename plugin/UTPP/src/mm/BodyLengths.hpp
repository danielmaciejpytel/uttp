// Bone lengths of the drawn body, set on the finished pose right before the skin helpers and the kinematics.
//
// The skeleton both bodies share has longer clavicles, forearms and hands, a longer neck and a shorter chest than the female mesh. On a
// pose that carries the skeleton's lengths her shoulders are 6 cm too wide. This stage gives her the lengths of her own mesh, whoever made
// the pose; the shoulder slider of both bodies is a change of the clavicle length on top of it.
//
//   lengths   l' = own + (l - clamp(l, 0.88 min, 1.12 max)) for spine, neck, clavicle, forearm and hand, along the present direction: a
//             pose that has any length between the two bodies lands on `own`, a deliberate stretch beyond 12 % keeps its extra part.
//             The clavicle root goes to the mesh's own place in the same way; a clip that moves it by more than 2 cm keeps the rest of
//             that way. Joint rotations of spine, neck, head and clavicles stay. Where the arms have their share and the trunk has none, on
//             a vehicle, the clavicle length goes with the arms: seat clips have hers, the clips of the way in and out do not.
//   hands     a free hand follows its arm (no rotation is written). A gun stays on the line of its barrel: a long gun moves along it with
//             the right shoulder, a pistol with the right hand. The other hand of a two-handed grip keeps its place on it, a hand on an
//             obstacle keeps its place in the world. The arm is solved in its present bend plane and the hand keeps its rotation; with the
//             muzzle down, or both hands on a pistol close to the body, her left elbow goes outward as far as the shoulders came in, so that
//             the upper arm stays beside the chest, and no further than the wrist can be twisted.
//             In the game's own pose the hands hold the last weapon of the motion pose; it fades in and out and is gone in a vehicle. While
//             a reload or a strike has the arms, a hand near the gun belongs to it, and a left arm that hangs beside the trunk keeps its
//             place there; the more the arm is folded, the more its hand goes with the shoulder instead. The rule of the arms passes from
//             the motion pose to the reload and back in a few pictures, also when the arms are taken in a single one.
//   give-way  a held hand is never out of reach. In this order: the arm gets length back up to the skeleton's, more and more from 94 % of its
//             reach on; the gun comes back until both hands reach it; the trunk goes back toward its old lengths. No arm uses the last
//             hundredth of its length, where the elbow would snap straight, unless the pose had it so. The gun never comes back for an arm
//             that has length left: how far it stands from the shoulder is decided with the pose, not here. The male body has no arm
//             length to give back.
//   floor     the shoulder joints never come closer than 24 cm, or than they were when they were closer before.
//
// Pure: no globals, no Windows. All or nothing: a pose that does not look like the expected skeleton is left alone. One call per pose:
// with a share between 0 and 1 a second call would go on from the first one.
#pragma once

#include "BodyFigure.hpp"
#include "GameIntegration.hpp"
#include "MMMath.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <span>

namespace utpp::mm::bodylengths
{
using math::Quat;
using math::Vec3;

#ifndef UTPP_HELD_GUN_MUTATION
#define UTPP_HELD_GUN_MUTATION 0 // tests only (tests/HeldGunTest.cpp): one rule for held guns is taken away
#endif
#ifndef UTPP_BODY_LENGTHS_MUTATION
#define UTPP_BODY_LENGTHS_MUTATION 0 // tests only: 1 difference instead of the band, 2 no gun line, 3 no width floor, 4 no helper gate
#endif
inline constexpr int kMutation = UTPP_BODY_LENGTHS_MUTATION;

inline constexpr uint32_t kRecordFloats = 12; // position 0-2, rotation 4-7 (x y z w), scale 8-10

struct Lengths // metres; 0 left, 1 right
{
    float spine[4], neck, arm[2], fore[2], hand[2];
    Vec3 root[2];
};
inline constexpr Lengths kRig = {{0.0860107616f, 0.0595167764f, 0.0780565664f, 0.102907628f},
                                 0.174461707f,
                                 {0.174225301f, 0.174197748f},
                                 {0.290434837f, 0.290434837f},
                                 {0.275283694f, 0.275283694f},
                                 {{0.142556325f, -0.0869799629f, -0.019920107f}, {0.142568171f, -0.0869736522f, 0.0199498311f}}};
inline constexpr Lengths kWoman = {{0.0707248481f, 0.0788191856f, 0.0868112213f, 0.1210291396f},
                                   0.1451511362f,
                                   {0.1363806807f, 0.1361485415f},
                                   {0.2707265193f, 0.2707264515f},
                                   {0.2567656043f, 0.2567656292f},
                                   {{0.1268228584f, -0.0674833412f, -0.0177501956f}, {0.1269261348f, -0.0673776835f, 0.0179718063f}}};

inline constexpr float kBandLow = 0.88f, kBandHigh = 1.12f;
inline constexpr float kRootSlack = 0.02f;        // m around the way between the two places of a clavicle root
inline constexpr float kLongest = 0.40f;          // m: a longer spine bone or clavicle root is no pose
inline constexpr float kFitTolerance = 0.10f;     // forearms and hands of the first pose
inline constexpr float kRefuseTolerance = 0.40f;  // any bone of any pose
inline constexpr float kScaleTolerance = 0.001f;
inline constexpr float kNoChange = 0.00005f;      // m: below this no length changes and nothing is written
inline constexpr float kStraight[2] = {0.99f, 0.995f}; // share of the longest arm a hand on a gun may use before the gun comes back, woman and man; or what the pose has
inline constexpr float kSoftReach = 0.94f;        // from this share of the arm length on a held hand gets length back, without a corner
inline constexpr float kReachable = 0.99999f;
inline constexpr float kMissTolerance = 0.00005f; // m
inline constexpr int kGiveSteps = 12;
inline constexpr float kGivePerSecond = 12.0f;    // the trunk gives way at most this fast
inline constexpr float kGiveBackPerSecond = 6.0f; // and returns to its share at most this fast
inline constexpr float kWidthFloor = 0.24f;       // m
inline constexpr float kGunBackLimit = 0.04f;     // m
inline constexpr float kGunForwardPerSecond = 0.3f; // m: a gun that came back for the left arm goes forward again at most this fast
inline constexpr float kElbowTurn = 0.28f;        // rad: the left elbow about the line from the joint to the hand, for shoulders kElbowWay closer
inline constexpr float kElbowWay = 0.045f;        // m
inline constexpr float kElbowRoom = 0.05f;        // m: an elbow nearer to that line turns less
inline constexpr float kElbowIn = 0.12f;          // rad: the other way, for a wrist that is twisted too far without any turn
inline constexpr float kWristTwist = 1.658f;      // rad: the turn ends where the hand is twisted this far against the forearm
inline constexpr float kFoldedReach = 0.93f, kFoldedBand = 0.07f; // share of its length an arm uses that holds a pistol out / less: close to the body
inline constexpr float kMuzzleDown = -0.45f, kMuzzleLevel = -0.05f; // sine of the barrel against the trunk: the whole turn, none

// ---- bones
struct Bones // 0 left, 1 right
{
    int32_t top = -1; // the parent of the hips
    int32_t hips = -1, spine[4] = {-1, -1, -1, -1}, neck = -1, root[2] = {-1, -1}, arm[2] = {-1, -1}, fore[2] = {-1, -1}, hand[2] = {-1, -1};
    int32_t weaponRight = -1;
    uint32_t count = 0; // records a pose needs at least
    bool ok = false;
};

// By name and parent; a name that is missing, exists twice or hangs on another bone refuses the rig.
inline Bones FindBones(std::span<const uint64_t> aNameHashes, std::span<const int16_t> aParents)
{
    Bones b;
    if (aNameHashes.size() != aParents.size() || aNameHashes.empty())
        return b;
    bool ok = true;
    const auto find = [&](const char* aName, int32_t aParent) {
        const uint64_t hash = integ::CNameHash(aName);
        int32_t at = -1;
        for (size_t i = 0; i < aNameHashes.size(); ++i)
            if (aNameHashes[i] == hash)
            {
                ok = ok && at < 0;
                at = static_cast<int32_t>(i);
                b.count = std::max(b.count, static_cast<uint32_t>(i) + 1);
            }
        ok = ok && at >= 0 && (aParent < 0 || aParents[static_cast<size_t>(at)] == aParent);
        return at;
    };
    b.hips = find("Hips", -1);
    if (!ok)
        return b;
    b.top = aParents[static_cast<size_t>(b.hips)];
    ok = b.top >= 0 && static_cast<size_t>(b.top) < aParents.size() && aParents[static_cast<size_t>(b.top)] < 0;
    int32_t parent = b.hips;
    constexpr const char* kSpine[4] = {"Spine", "Spine1", "Spine2", "Spine3"};
    for (int i = 0; ok && i < 4; ++i)
        parent = b.spine[i] = find(kSpine[i], parent);
    if (ok)
        b.neck = find("Neck", b.spine[3]);
    constexpr const char* kArm[2][4] = {{"LeftShoulder", "LeftArm", "LeftForeArm", "LeftHand"},
                                        {"RightShoulder", "RightArm", "RightForeArm", "RightHand"}};
    for (int s = 0; ok && s < 2; ++s)
    {
        b.root[s] = find(kArm[s][0], b.spine[3]);
        b.arm[s] = ok ? find(kArm[s][1], b.root[s]) : -1;
        b.fore[s] = ok ? find(kArm[s][2], b.arm[s]) : -1;
        b.hand[s] = ok ? find(kArm[s][3], b.fore[s]) : -1;
    }
    if (ok)
        b.weaponRight = find("WeaponRight", b.hand[1]);
    b.ok = ok;
    return b;
}

// ---- what the hands hold, already combined (0..1): longGun + pistol = the right hand holds a gun, two = the left hand belongs to the
// right one, ledge = the hand rests on an obstacle
struct Hands
{
    float longGun = 0.0f, pistol = 0.0f, two = 0.0f, ledge[2] = {};
    float elbow = 1.0f; // share of the way the left elbow goes outward for a gun
};
struct Memory
{
    float trunkGive = 0.0f; // part of the trunk share that is given back for a hand
    float gunBack = 0.0f;   // m, way back of her gun for the left arm
    bool fresh = true;      // no pose yet: the first one gives way at once
};
struct Result // metres, shares
{
    bool written = false, refused = false;
    float jointsBefore = 0.0f, jointsAfter = 0.0f;
    float armBack[2] = {}; // extra arm length, 0.05 = 5 %
    float trunkBack = 0.0f;
    float missM[2] = {};   // a held hand from its target
    float gunAlongM = 0.0f; // way of the right hand's target along the barrel, + = forward
};

namespace detail
{
inline float Clamp01(float a) { return a >= 1.0f ? 1.0f : a > 0.0f ? a : 0.0f; } // not a number: 0
inline float Len(Vec3 a) { return std::sqrt(math::Dot(a, a)); }
inline float Smooth(float a)
{
    a = Clamp01(a);
    return a * a * (3.0f - 2.0f * a);
}
inline const float* At(const float* aRecords, int32_t aBone) { return aRecords + static_cast<size_t>(aBone) * kRecordFloats; }
inline float* At(float* aRecords, int32_t aBone) { return aRecords + static_cast<size_t>(aBone) * kRecordFloats; }
inline Vec3 Pos(const float* aRecord) { return {aRecord[0], aRecord[1], aRecord[2]}; }
inline Quat Rot(const float* aRecord) { return {aRecord[4], aRecord[5], aRecord[6], aRecord[7]}; }
inline void SetRot(float* aRecord, const Quat& aQ)
{
    aRecord[4] = aQ.x, aRecord[5] = aQ.y, aRecord[6] = aQ.z, aRecord[7] = aQ.w;
}
// Shortest arc between two unit vectors; aSide = the axis of a half turn.
inline Quat Arc(Vec3 aFrom, Vec3 aTo, Vec3 aSide)
{
    const float d = math::Dot(aFrom, aTo);
    if (d < -0.99999f)
        return math::QuatNormalize({aSide.x, aSide.y, aSide.z, 0.0f});
    const Vec3 c = math::Cross(aFrom, aTo);
    return math::QuatNormalize({c.x, c.y, c.z, 1.0f + d});
}

struct Range
{
    float low, high;
};
inline Range RangeOf(float aRig, float aOwn) { return {std::min(aRig, aOwn), std::max(aRig, aOwn)}; }
inline bool Inside(float aLength, Range aRange, float aTolerance)
{
    return aLength >= aRange.low * (1.0f - aTolerance) && aLength <= aRange.high * (1.0f + aTolerance); // false for not a number
}
// The body's own length for a present one; aExtra = the slider's part, which a pose that went through here already carries.
inline float Own(float aLength, float aRig, float aOwn, float aExtra = 0.0f)
{
    if constexpr (kMutation == 1)
        return aLength + (aOwn - aRig);
    else
    {
        const Range r = RangeOf(aRig, aOwn);
        return aOwn + (aLength - std::clamp(aLength, r.low * kBandLow + std::min(aExtra, 0.0f), r.high * kBandHigh + std::max(aExtra, 0.0f)));
    }
}
// The same for the place of a clavicle root: every place on the way between the two bodies, and kRootSlack around it, is the mesh's own.
inline Vec3 OwnRoot(Vec3 aRoot, Vec3 aRig, Vec3 aOwn)
{
    const Vec3 way = aRig - aOwn, from = aRoot - aOwn;
    const Vec3 rest = from - way * Clamp01(math::Dot(from, way) / math::Dot(way, way));
    const float length = Len(rest);
    return length > kRootSlack ? aOwn + rest * (1.0f - kRootSlack / length) : aOwn;
}

// The share of the way aClosing that leaves two joints aAcross apart no closer than aFloor.
inline float UpToWidth(Vec3 aAcross, Vec3 aClosing, float aFloor)
{
    const Vec3 at = aAcross + aClosing;
    if (!(math::Dot(at, at) < aFloor * aFloor))
        return 1.0f;
    const float a = math::Dot(aClosing, aClosing), b = math::Dot(aAcross, aClosing), c = math::Dot(aAcross, aAcross) - aFloor * aFloor;
    return a > 0.0f ? Clamp01((-b - std::sqrt(std::max(0.0f, b * b - a * c))) / a) : 0.0f;
}

inline bool Sound(const float* aRecord)
{
    for (int i : {0, 1, 2, 4, 5, 6, 7, 8, 9, 10})
        if (!std::isfinite(aRecord[i]))
            return false;
    const float n = aRecord[4] * aRecord[4] + aRecord[5] * aRecord[5] + aRecord[6] * aRecord[6] + aRecord[7] * aRecord[7];
    return n > 0.9f && n < 1.1f;
}
inline bool PlainScale(const float* aRecord)
{
    return std::fabs(aRecord[8] - 1.0f) <= kScaleTolerance && std::fabs(aRecord[9] - 1.0f) <= kScaleTolerance &&
           std::fabs(aRecord[10] - 1.0f) <= kScaleTolerance;
}
inline bool EvenScale(const float* aRecord)
{
    const float s = aRecord[8];
    return s > 0.0f && std::fabs(aRecord[9] - s) <= kScaleTolerance * s && std::fabs(aRecord[10] - s) <= kScaleTolerance * s;
}

// One side of the pose before the stage, in the frame of the hips (the stage never moves them).
struct Arm
{
    Vec3 joint, hand;       // shoulder joint, hand
    Vec3 upper, lower;      // directions of the two arm bones
    Vec3 shoulder;          // direction of the clavicle
    Vec3 hinge;             // the elbow's axis in the upper arm, for a straight arm
    Quat rootRot, armRot, foreRot, handRot;
    float lengthClavicle = 0.0f, lengthFore = 0.0f, lengthHand = 0.0f;
};
struct Pose
{
    Vec3 spine[4];          // the four bone vectors
    float lengthSpine[4] = {}, lengthNeck = 0.0f;
    Quat chest;
    Arm arm[2];
    Vec3 barrel;
};

inline void Measure(const float* aRecords, const Bones& aB, Pose& aP)
{
    Quat q;
    Vec3 chest;
    for (int i = 0; i < 4; ++i)
    {
        const float* r = At(aRecords, aB.spine[i]);
        const Vec3 t = Pos(r);
        aP.lengthSpine[i] = Len(t);
        aP.spine[i] = i ? math::QuatRotate(q, t) : t;
        chest = chest + aP.spine[i];
        q = i ? math::QuatNormalize(math::QuatMul(q, Rot(r))) : math::QuatNormalize(Rot(r));
    }
    aP.chest = q;
    aP.lengthNeck = Len(Pos(At(aRecords, aB.neck)));
    for (int s = 0; s < 2; ++s)
    {
        Arm& a = aP.arm[s];
        const float *root = At(aRecords, aB.root[s]), *arm = At(aRecords, aB.arm[s]), *fore = At(aRecords, aB.fore[s]), *hand = At(aRecords, aB.hand[s]);
        a.lengthClavicle = Len(Pos(arm)), a.lengthFore = Len(Pos(fore)), a.lengthHand = Len(Pos(hand));
        a.rootRot = math::QuatNormalize(math::QuatMul(q, Rot(root)));
        a.armRot = math::QuatNormalize(math::QuatMul(a.rootRot, Rot(arm)));
        a.foreRot = math::QuatNormalize(math::QuatMul(a.armRot, Rot(fore)));
        a.handRot = math::QuatNormalize(math::QuatMul(a.foreRot, Rot(hand)));
        const Vec3 clavicle = math::QuatRotate(a.rootRot, Pos(arm)), upper = math::QuatRotate(a.armRot, Pos(fore)),
                   lower = math::QuatRotate(a.foreRot, Pos(hand));
        a.joint = chest + math::QuatRotate(q, Pos(root)) + clavicle;
        a.hand = a.joint + upper + lower;
        a.shoulder = clavicle * (1.0f / a.lengthClavicle);
        a.upper = upper * (1.0f / a.lengthFore);
        a.lower = lower * (1.0f / a.lengthHand);
        a.hinge = math::QuatRotate(a.armRot, {0.0f, 0.0f, -1.0f});
    }
    aP.barrel = math::QuatRotate(math::QuatNormalize(math::QuatMul(aP.arm[1].handRot, Rot(At(aRecords, aB.weaponRight)))), {0.0f, 1.0f, 0.0f});
}

// Twist of a hand of rotation aHand against a forearm of rotation aFore along aAlong (a unit vector), without its sign.
inline float WristTwist(const Quat& aFore, const Quat& aHand, Vec3 aAlong)
{
    const Quat h = math::QuatMul(math::QuatInv(aFore), aHand);
    const Vec3 x = math::QuatRotate(math::QuatInv(aFore), aAlong);
    return 2.0f * std::atan2(std::fabs(h.x * x.x + h.y * x.y + h.z * x.z), std::fabs(h.w));
}

// The arm of lengths aUpper, aLower from aJoint to aTarget in its present bend plane; the hand keeps its rotation. aOut: the way the elbow
// goes about the line from the joint to the hand, of length 1 for the whole kElbowTurn (hand and joint stay).
inline void Solve(const Arm& aArm, Vec3 aJoint, Vec3 aTarget, float aUpper, float aLower, Vec3 aOut, Quat (&aLocal)[3], Vec3& aHand)
{
    const Vec3 way = aTarget - aJoint;
    const float asked = Len(way), full = aUpper + aLower;
    const float d = std::clamp(asked, std::fabs(aUpper - aLower) + 0.001f * full, kReachable * full);
    // the bend: the forearm turns in the plane of the two bones until the hand is at distance d
    Vec3 axis = math::Cross(aArm.upper, aArm.lower);
    const float sine = Len(axis);
    axis = sine > 1e-3f ? axis * (1.0f / sine) : aArm.hinge;
    const float cosine = std::clamp((d * d - aUpper * aUpper - aLower * aLower) / (2.0f * aUpper * aLower), -1.0f, 1.0f);
    const Vec3 lower = aArm.upper * cosine + math::Cross(axis, aArm.upper) * std::sqrt(std::max(0.0f, 1.0f - cosine * cosine));
    const Vec3 reach = aArm.upper * aUpper + lower * aLower;
    // the aim: the whole arm by the shortest way
    const Vec3 to = asked > 1e-6f ? way * (1.0f / asked) : reach * (1.0f / Len(reach));
    Quat swing = Arc(reach * (1.0f / Len(reach)), to, axis);
    if (math::Dot(aOut, aOut) > 0.0f)
    {
        Vec3 elbow = math::QuatRotate(swing, aArm.upper) * aUpper;
        elbow = elbow - to * math::Dot(elbow, to);
        const float off = Len(elbow);
        if (off > 1e-4f)
        {
            // never beyond aOut: the turn is less than the sine of the angle that is left
            const float room = Smooth(off / kElbowRoom), whole = kElbowTurn * room * math::Dot(math::Cross(elbow, aOut), to) / off;
            const Quat fore = math::QuatMul(Arc(aArm.lower, lower, axis), aArm.foreRot);
            const auto turned = [&](float a) { return math::QuatMul(math::QuatFromScaledAngleAxis(to * a), swing); };
            const auto twist = [&](float a) {
                const Quat q = turned(a);
                return WristTwist(math::QuatNormalize(math::QuatMul(q, fore)), aArm.handRot, math::QuatRotate(q, lower));
            };
            // The turn takes the elbow outward; the other way, never further than that one, it goes for the wrist only.
            const float less = std::min(kElbowIn * room * std::min(Len(aOut), 1.0f), std::fabs(whole)), in = whole < 0.0f ? less : -less, still = twist(0.0f);
            float turn = whole;
            const float limit = std::max(kWristTwist, std::min(still, twist(in))) + 1e-4f;
            if (twist(whole) > limit && UTPP_HELD_GUN_MUTATION != 4)
            {
                float fits = still > limit ? in : 0.0f, over = whole;
                for (int i = 0; i < 12; ++i)
                {
                    const float mid = 0.5f * (fits + over);
                    (twist(mid) > limit ? over : fits) = mid;
                }
                turn = fits;
            }
            swing = turned(turn);
        }
    }
    const Quat armRot = math::QuatNormalize(math::QuatMul(swing, aArm.armRot));
    const Quat foreRot = math::QuatNormalize(math::QuatMul(swing, math::QuatMul(Arc(aArm.lower, lower, axis), aArm.foreRot)));
    aLocal[0] = math::QuatNormalize(math::QuatMul(math::QuatInv(aArm.rootRot), armRot));
    aLocal[1] = math::QuatNormalize(math::QuatMul(math::QuatInv(armRot), foreRot));
    aLocal[2] = math::QuatNormalize(math::QuatMul(math::QuatInv(foreRot), aArm.handRot));
    aHand = aJoint + math::QuatRotate(swing, reach);
}
} // namespace detail

// Where the hands of a pose are.
struct HandPlace
{
    Vec3 left{1.0f, 0.0f, 0.0f}; // m, the left hand in the frame of the right one
    float hang = 0.0f;           // 0..1: the left arm hangs down along the trunk, bent
    float open = 1.0f;           // 0..1: how far the left arm is unfolded
};
inline constexpr float kHangFrom = 0.50f, kHangFull = 0.85f;    // cosine between the line from the shoulder to the hand and the trunk
inline constexpr float kHangBent = 0.93f, kHangStraight = 0.98f; // share of its length: a straight arm hangs clear of the waist
// Share of its length from which on an arm counts as unfolded. A shoulder that comes in by a few centimetres turns the line to a hand
// close to it by a large angle, and the elbow with it: below this share the hold is as much weaker as the hand is nearer, so that the
// elbow is never turned further than at it.
inline constexpr float kUnfolded = 0.40f;
inline HandPlace PlaceOfHands(const float* aRecords, uint32_t aCount, const Bones& aB)
{
    HandPlace o;
    if (!aRecords || !aB.ok || aCount < aB.count)
        return o;
    detail::Pose p;
    detail::Measure(aRecords, aB, p);
    const Vec3 left = math::QuatRotate(math::QuatInv(p.arm[1].handRot), p.arm[0].hand - p.arm[1].hand);
    if (std::isfinite(detail::Len(left)))
        o.left = left;
    const Vec3 trunk = p.spine[0] + p.spine[1] + p.spine[2] + p.spine[3], arm = p.arm[0].hand - p.arm[0].joint;
    const float down = -math::Dot(arm, trunk) / std::max(detail::Len(arm) * detail::Len(trunk), 1e-4f);
    const float used = detail::Len(arm) / (p.arm[0].lengthFore + p.arm[0].lengthHand);
    if (std::isfinite(used))
        o.open = detail::Clamp01(used / kUnfolded);
    if (std::isfinite(down) && std::isfinite(used))
        o.hang = detail::Clamp01((down - kHangFrom) / (kHangFull - kHangFrom)) * detail::Clamp01((kHangStraight - used) / (kHangStraight - kHangBent));
    return o;
}
inline Vec3 LeftHandInRight(const float* aRecords, uint32_t aCount, const Bones& aB) { return PlaceOfHands(aRecords, aCount, aB).left; }

// Does the left hand of the game's own pose belong to what the right one holds? Only the pose can say: the hand is near, and it rests there.
// The guard of a one-handed weapon swings the free hand past the right one; the weight rises only while the left hand is still against the
// right one, and falls with the distance. In a reload the hand comes to the gun for its magazine: there it need not be still.
class Grip
{
public:
    static constexpr float kNear = 0.25f, kFar = 0.35f; // m
    static constexpr float kStillSpeed = 0.5f;          // m/s
    static constexpr float kRiseSeconds = 0.30f, kReloadRiseSeconds = 0.10f;

    // One call per pose; the first pose of a view is taken as it is.
    float Step(Vec3 aLeftInRight, float aDt, bool aReload = false)
    {
        const float reach = 1.0f - detail::Smooth((detail::Len(aLeftInRight) - kNear) / (kFar - kNear));
        const bool still = detail::Len(aLeftInRight - m_left) <= kStillSpeed * aDt;
        const float rise = aReload ? aDt / kReloadRiseSeconds : still ? aDt / kRiseSeconds : 0.0f;
        m_weight = std::min(reach, m_known ? m_weight + rise : 1.0f);
        m_left = aLeftInRight;
        m_known = true;
        return m_weight;
    }

private:
    Vec3 m_left;
    float m_weight = 0.0f;
    bool m_known = false;
};

// ---- the weights of the hands: motion = share of the motion pose on the arms; the rest of the picture is the game's own pose
struct HandInputs
{
    float motion = 0.0f;
    float lent = 0.0f;                                              // of the rest: arms a running motion pose leaves to the game, in a reload or a strike
    float longGun = 0.0f, pistol = 0.0f, two = 0.0f, ledge[2] = {}; // of the motion pose
    float gameLongGun = 0.0f, gamePistol = 0.0f;                    // of the game's pose: the last weapon the motion pose held (GameHands)
    float gameTwo = 0.0f, gameHang = 0.0f;                          // of the game's pose: Grip, the left arm hangs beside the trunk
    float gameOpen = 1.0f;                                          // ... how far the left arm is unfolded
    float handDistance = 1.0f;                                      // of the pose as it is
};

// What the hands hold in the game's own pose, from pose to pose. Nothing there names the weapon: it is the last one of the motion pose. When
// the motion pose comes back it may hold another one while its share is still 0, and a vehicle takes the gun out of the hands: the weapon
// goes over in kFadeSeconds. A shot can take the arms from the motion pose in one picture: what the hands hold then goes over in kLendSeconds.
// The fades of a reload and a strike take longer than that and pass as they are, but for the steepest part of the shortest one.
class GameHands
{
public:
    static constexpr float kFadeSeconds = 0.30f, kLendSeconds = 0.10f;

    // One call per pose, with `motion` and `lent` set; the first pose of a view is taken as it is.
    void Step(const HandPlace& aPlace, bool aLongGun, bool aPistol, bool aVehicle, bool aReload, float aDt, HandInputs& aIn)
    {
        const float step = m_known ? aDt / kFadeSeconds : 1.0f;
        const auto go = [step](float& aNow, float aTo) { aNow += std::clamp(aTo - aNow, -step, step); };
        go(m_longGun, aLongGun && !aVehicle ? 1.0f : 0.0f);
        go(m_pistol, aPistol && !aVehicle ? 1.0f : 0.0f);
        go(m_hang, aPlace.hang);
        m_known = true;
        // the two shares of a motion pose that is drawn; without one there is nothing to go over from
        const float drawn = detail::Clamp01(aIn.motion) + detail::Clamp01(aIn.lent);
        if (drawn > 0.0f)
        {
            const float lent = detail::Clamp01(aIn.lent) / drawn, most = aDt / kLendSeconds;
            m_lent = m_drawn ? m_lent + std::clamp(lent - m_lent, -most, most) : lent;
            aIn.lent = drawn * m_lent;
            aIn.motion = drawn - aIn.lent;
        }
        m_drawn = drawn > 0.0f;
        // smooth ends: the elbow of a nearly straight arm goes with the root of the weight
        aIn.gameLongGun = detail::Smooth(m_longGun);
        aIn.gamePistol = detail::Smooth(m_pistol);
        aIn.gameHang = detail::Smooth(m_hang);
        aIn.gameOpen = aPlace.open;
        aIn.gameTwo = m_grip.Step(aPlace.left, aDt, aReload);
        aIn.handDistance = detail::Len(aPlace.left);
    }

private:
    Grip m_grip;
    float m_longGun = 0.0f, m_pistol = 0.0f, m_hang = 0.0f, m_lent = 0.0f;
    bool m_known = false, m_drawn = false;
};

inline Hands Combine(const HandInputs& aIn)
{
    using detail::Clamp01;
    const float a = Clamp01(aIn.motion), rest = 1.0f - a;
    Hands h;
    const float gameLongGun = Clamp01(aIn.gameLongGun), gamePistol = Clamp01(aIn.gamePistol), gameTwo = Clamp01(aIn.gameTwo);
    h.longGun = Clamp01(a * Clamp01(aIn.longGun) + rest * gameLongGun);
    h.pistol = std::min(Clamp01(a * Clamp01(aIn.pistol) + rest * gamePistol), 1.0f - h.longGun);
    // `two` says which pose the motion set plays, not where the hand is: it leaves the gun in climbs and while a weapon is drawn. No grip of
    // the set is wider than 0.35 m, on a pistol than 0.15 m; a hand on its way to or from the gun passes the band in several pictures. The
    // narrower band is for a pistol alone: in a change to or from a long gun the hand is faster than that.
    const float small = h.pistol > h.longGun && UTPP_HELD_GUN_MUTATION != 8 ? 2.0f * h.pistol / (h.pistol + h.longGun) - 1.0f : 0.0f;
    const float close = 1.0f - detail::Smooth((aIn.handDistance - (0.40f - 0.20f * small)) / (0.30f - 0.15f * small));
    // The game's reloads and strikes with a long gun hold it as wide as the motion set does. A left arm that hangs there has the trunk beside
    // it: it keeps the place of the clip, a shoulder that comes in would take it into the waist. The elbow is where the clip bends it: a wrist
    // passes the end of its twist there in the middle of a move. A folded arm holds less (kUnfolded).
    const float lent = std::min(Clamp01(aIn.lent), rest), firm = lent * Clamp01(aIn.gameOpen), onGun = std::max(gameTwo, gameLongGun * close);
    h.two = Clamp01(a * Clamp01(aIn.two) * close + (rest - lent) * gameTwo + firm * onGun);
    h.ledge[0] = Clamp01(a * Clamp01(aIn.ledge[0]) + firm * Clamp01(gameLongGun + gamePistol) * Clamp01(aIn.gameHang) * (1.0f - onGun));
    h.ledge[1] = a * Clamp01(aIn.ledge[1]);
    h.elbow = 1.0f - lent;
    return h;
}

// Rig check: forearms and hands of a pose are near the lengths of this body.
inline bool LengthsFit(const float* aRecords, uint32_t aCount, const Bones& aB, int32_t aBody)
{
    using namespace detail;
    if (!aRecords || !aB.ok || (aBody != 0 && aBody != 1) || aCount < aB.count)
        return false;
    const Lengths& own = aBody == 0 ? kWoman : kRig;
    for (int s = 0; s < 2; ++s)
        if (!Inside(Len(Pos(At(aRecords, aB.fore[s]))), RangeOf(kRig.fore[s], own.fore[s]), kFitTolerance) ||
            !Inside(Len(Pos(At(aRecords, aB.hand[s]))), RangeOf(kRig.hand[s], own.hand[s]), kFitTolerance))
            return false;
    return true;
}

// ---- how far the skin helpers follow the drawn lengths: the share the stage may use
enum class Helpers : uint32_t
{
    Ready,   // they were computed for the drawn lengths
    Waiting, // they would be, the last call has none
    No,      // they are not
    Quick,   // the engine takes the body
    Closed,  // no third-person view
};
class Gate
{
public:
    static constexpr float kFadeSeconds = 0.4f, kQuickSeconds = 0.033f, kPatienceSeconds = 0.10f;

    void Restart() { *this = Gate{}; }
    // Returns the share. The helper stage keeps the drawn helpers as long as this waits and leads them to the engine's in the same time, on
    // foot and in a seat.
    float Step(Helpers aHelpers, float aDt)
    {
        const float dt = std::isfinite(aDt) ? std::clamp(aDt, 0.0f, 0.1f) : 0.0f;
        m_fell = false;
        if constexpr (kMutation == 4)
            return 1.0f;
        else
            Follow(aHelpers, dt);
        return Share();
    }
    float Share() const { return m_x >= 1.0f ? 1.0f : detail::Smooth(m_x); }
    bool Fell() const { return m_fell; } // this step began to give up a waiting helper

private:
    void Follow(Helpers aHelpers, float dt)
    {
        switch (aHelpers)
        {
        case Helpers::Ready:
            m_x = m_new ? 1.0f : std::min(1.0f, m_x + dt / kFadeSeconds);
            m_new = false;
            m_waited = 0.0f;
            break;
        case Helpers::Waiting:
        {
            // the first picture of a view has the wanted lengths; the helpers are computed from this very pose
            if (m_new)
                m_x = 1.0f, m_new = false;
            const bool patient = m_waited <= kPatienceSeconds;
            m_waited += dt;
            if (m_waited > kPatienceSeconds)
            {
                m_fell = patient && m_x > 0.0f;
                m_x = std::max(0.0f, m_x - dt / kFadeSeconds);
            }
            break;
        }
        case Helpers::Closed:
            Restart();
            break;
        default:
            m_x = std::max(0.0f, m_x - dt / (aHelpers == Helpers::Quick ? kQuickSeconds : kFadeSeconds));
            m_new = false;
            m_waited = 0.0f;
            break;
        }
    }

    float m_x = 0.0f, m_waited = 0.0f;
    bool m_new = true, m_fell = false;
};

// ---- the stage. aGate multiplies both shares. Writes at most 13 translations and 6 rotations, never a scale.
inline void Apply(float* aRecords, uint32_t aCount, const Bones& aB, const bodyfigure::Shares& aShares, float aGate, const Hands& aHands,
                  float aDt, Memory& aMemory, Result& aOut)
{
    using namespace detail;
    aOut = Result{};
    const float dt = std::isfinite(aDt) ? std::clamp(aDt, 0.0f, 0.1f) : 0.0f;
    const float most = aMemory.fresh ? 1.0f : aMemory.trunkGive + kGivePerSecond * dt; // what the trunk may give at this pose
    const float kept = std::max(0.0f, aMemory.trunkGive - kGiveBackPerSecond * dt);    // what it still gives of the poses before
    const float backKept = std::max(0.0f, aMemory.gunBack - kGunForwardPerSecond * dt); // the same for the way back of her gun
    aMemory.trunkGive = kept;
    aMemory.gunBack = backKept;
    aMemory.fresh = false;
    const bool woman = aShares.body == 0;
    const float gate = Clamp01(aGate), trunk = Clamp01(aShares.trunk) * gate;
    const float arms = woman ? Clamp01(aShares.arm) * gate * (1.0f - Clamp01(aShares.longArms)) : 0.0f;
    const float slider = std::isfinite(aShares.shoulderCm) ? aShares.shoulderCm * 0.01f / 2.0f / bodyfigure::kClavicleCosine : 0.0f;
    if ((!woman && aShares.body != 1) || (woman ? !(trunk > 0.0f) && !(arms > 0.0f) : !(trunk > 0.0f) || slider == 0.0f))
        return;
    if (!aRecords || !aB.ok || aCount < aB.count)
    {
        aOut.refused = true;
        return;
    }

    // ---- the pose, or nothing
    const Lengths& own = woman ? kWoman : kRig;
    bool sound = Sound(At(aRecords, aB.top)) && EvenScale(At(aRecords, aB.top));
    for (const int32_t bone : {aB.hips, aB.spine[0], aB.spine[1], aB.spine[2], aB.spine[3], aB.neck, aB.root[0], aB.root[1], aB.arm[0], aB.arm[1],
                               aB.fore[0], aB.fore[1], aB.hand[0], aB.hand[1]})
        sound = sound && Sound(At(aRecords, bone)) && PlainScale(At(aRecords, bone));
    sound = sound && Sound(At(aRecords, aB.weaponRight));
    Pose p;
    if (sound)
    {
        Measure(aRecords, aB, p);
        for (int s = 0; s < 2; ++s)
            sound = sound && Inside(p.arm[s].lengthClavicle, RangeOf(kRig.arm[s], own.arm[s]), kRefuseTolerance) &&
                    Inside(p.arm[s].lengthFore, RangeOf(kRig.fore[s], own.fore[s]), kRefuseTolerance) &&
                    Inside(p.arm[s].lengthHand, RangeOf(kRig.hand[s], own.hand[s]), kRefuseTolerance) &&
                    (!woman || Len(Pos(At(aRecords, aB.root[s]))) < kLongest);
        // the game stretches the spine and moves the clavicle roots in some clips: only their size is checked
        for (int i = 0; woman && i < 4; ++i)
            sound = sound && p.lengthSpine[i] >= std::min(kRig.spine[i], own.spine[i]) * (1.0f - kRefuseTolerance) && p.lengthSpine[i] < kLongest;
        sound = sound && (!woman || Inside(p.lengthNeck, RangeOf(kRig.neck, own.neck), kRefuseTolerance));
    }
    if (!sound)
    {
        aOut.refused = true;
        return;
    }
    Vec3 across = p.arm[0].joint - p.arm[1].joint;
    aOut.jointsBefore = aOut.jointsAfter = Len(across);
    const float floorWidth = kMutation == 3 ? 0.0f : std::min(aOut.jointsBefore, kWidthFloor);

    // ---- The trunk rests in a vehicle, and a seat clip has her clavicles; the clips of the way in and out have the skeleton's. There the
    // clavicle length alone goes with the arms, first, so that everything below finds the joints where it leaves them; but only as far as a
    // held hand has let go, whose reach is made up from the trunk.
    float seated[2] = {}; // factor - 1
    float change = 0.0f;
    const float letGo = 1.0f - Clamp01(std::max({aHands.longGun + aHands.pistol, aHands.ledge[0], aHands.ledge[1]}));
    if (const float alone = woman ? (arms - trunk) * letGo : 0.0f; alone > 0.0f)
    {
        Vec3 way[2];
        for (int s = 0; s < 2; ++s)
        {
            seated[s] = alone * (Own(p.arm[s].lengthClavicle, kRig.arm[s], own.arm[s]) / p.arm[s].lengthClavicle - 1.0f);
            way[s] = p.arm[s].shoulder * (p.arm[s].lengthClavicle * seated[s]);
        }
        const float share = UpToWidth(across, way[0] - way[1], floorWidth);
        for (int s = 0; s < 2; ++s)
        {
            seated[s] *= share;
            p.arm[s].joint = p.arm[s].joint + way[s] * share;
            change = std::max(change, share * Len(way[s]));
        }
        across = p.arm[0].joint - p.arm[1].joint;
    }

    // ---- the lengths at the full share. The way of a joint is linear in the share, for the trunk below the clavicles and for the girdle.
    float spine[4] = {1.0f, 1.0f, 1.0f, 1.0f}, neck = 1.0f; // factors
    Vec3 rise, girdle[2], root[2]; // way of both joints by the spine, of one joint by its root and clavicle, of the root in the chest
    float clavicle[2], fore[2], hand[2];
    if (woman)
    {
        for (int i = 0; i < 4; ++i)
        {
            spine[i] = Own(p.lengthSpine[i], kRig.spine[i], own.spine[i]) / p.lengthSpine[i];
            rise = rise + p.spine[i] * (spine[i] - 1.0f);
            change = std::max(change, trunk * p.lengthSpine[i] * std::fabs(spine[i] - 1.0f));
        }
        neck = Own(p.lengthNeck, kRig.neck, own.neck) / p.lengthNeck;
        change = std::max(change, trunk * p.lengthNeck * std::fabs(neck - 1.0f));
    }
    for (int s = 0; s < 2; ++s)
    {
        const Arm& a = p.arm[s];
        const float to = (woman ? Own(a.lengthClavicle, kRig.arm[s], own.arm[s], slider) : a.lengthClavicle) + slider;
        clavicle[s] = std::max(to, 0.01f) / a.lengthClavicle;
        girdle[s] = a.shoulder * (a.lengthClavicle * (clavicle[s] - 1.0f));
        change = std::max(change, trunk * Len(girdle[s]));
        fore[s] = a.lengthFore;
        hand[s] = a.lengthHand;
        if (woman)
        {
            const Vec3 now = Pos(At(aRecords, aB.root[s]));
            root[s] = OwnRoot(now, kRig.root[s], own.root[s]) - now;
            girdle[s] = girdle[s] + math::QuatRotate(p.chest, root[s]);
            change = std::max(change, trunk * Len(root[s]));
            fore[s] += arms * (Own(a.lengthFore, kRig.fore[s], own.fore[s]) - a.lengthFore);
            hand[s] += arms * (Own(a.lengthHand, kRig.hand[s], own.hand[s]) - a.lengthHand);
            change = std::max({change, std::fabs(fore[s] - a.lengthFore), std::fabs(hand[s] - a.lengthHand)});
        }
    }
    if (!(change > kNoChange))
        return; // the pose has these lengths already

    // ---- where the joints and the hands go for a share of the trunk
    const float gun = (kMutation == 2 ? 0.0f : 1.0f) * Clamp01(aHands.longGun + aHands.pistol);
    const float longPart = gun > 0.0f ? Clamp01(aHands.longGun / gun) : 0.0f, two = Clamp01(aHands.two);
    const float ledge[2] = {Clamp01(aHands.ledge[0]), Clamp01(aHands.ledge[1])};
    const float hold[2] = {std::max(two, ledge[0]), std::max(gun, ledge[1])};
    const Vec3 closing = girdle[0] - girdle[1];
    struct Place
    {
        float trunk = 0.0f, girdle = 0.0f; // shares
        Vec3 joint[2], target[2];
        float length[2] = {1.0f, 1.0f};    // factor on both arm bones
        float miss[2] = {};                // of a held hand, with all the length the arm can get back
        float along = 0.0f, back = 0.0f;
    };
    const auto place = [&](float aTrunk) {
        Place o;
        o.trunk = o.girdle = aTrunk;
        // width floor: the joints come together only as far as the floor
        const Vec3 at = across + closing * aTrunk;
        if (math::Dot(at, at) < floorWidth * floorWidth)
        {
            const float a = math::Dot(closing, closing), b = math::Dot(across, closing), c = math::Dot(across, across) - floorWidth * floorWidth;
            o.girdle = a > 0.0f ? std::clamp((-b - std::sqrt(std::max(0.0f, b * b - a * c))) / a, 0.0f, aTrunk) : 0.0f;
        }
        Vec3 ride[2];
        for (int s = 0; s < 2; ++s)
        {
            o.joint[s] = p.arm[s].joint + rise * o.trunk + girdle[s] * o.girdle;
            ride[s] = o.joint[s] + p.arm[s].upper * fore[s] + p.arm[s].lower * hand[s];
        }
        const float alongLong = math::Dot(o.joint[1] - p.arm[1].joint, p.barrel), alongPistol = math::Dot(ride[1] - p.arm[1].hand, p.barrel);
        o.along = alongPistol + (alongLong - alongPistol) * longPart;
        const Vec3 between = p.arm[0].hand - p.arm[1].hand;
        if (gun > 0.0f)
        {
            // No arm length to give back: the gun goes back until both hands reach it, his as they did before, hers as far as the left hand
            // needs it with all the length its arm can get.
            float back = 0.0f;
            for (int s = 0; s < (woman ? 1 : 2); ++s)
            {
                const float weight = s ? gun : gun * two;
                if (!(weight > 0.0f))
                    continue;
                const float full = fore[s] + hand[s], before = p.arm[s].lengthFore + p.arm[s].lengthHand;
                const float longest = woman ? std::max({full, before, kRig.fore[s] + kRig.hand[s]}) : full;
                // an arm at its full length would have its elbow snap straight: the last part of it stays unused
                const float straight = UTPP_HELD_GUN_MUTATION == 15 ? kReachable : kStraight[woman ? 0 : 1];
                const float radius = std::max(straight * longest, std::min(Len(p.arm[s].hand - p.arm[s].joint), kReachable * longest));
                const Vec3 v = p.arm[1].hand + p.barrel * o.along + (s ? Vec3{} : between) - o.joint[s];
                const float over = math::Dot(v, v) - radius * radius, b = math::Dot(v, p.barrel);
                if (over > 0.0f)
                    back = std::max(back, weight * std::max(0.0f, b - std::sqrt(std::max(0.0f, b * b - over))));
            }
            o.back = std::max(std::min(back, kGunBackLimit), woman ? backKept : 0.0f);
            o.along -= o.back;
        }
        const Vec3 right = math::Lerp(ride[1], p.arm[1].hand + p.barrel * o.along, gun);
        o.target[1] = math::Lerp(right, p.arm[1].hand, ledge[1]);
        o.target[0] = math::Lerp(math::Lerp(ride[0], right + between, two), p.arm[0].hand, ledge[0]);
        for (int s = 0; s < 2; ++s)
        {
            if (!(hold[s] > 0.0f))
                continue;
            const float full = fore[s] + hand[s], before = p.arm[s].lengthFore + p.arm[s].lengthHand;
            const float most = woman ? std::max(1.0f, std::max(before, kRig.fore[s] + kRig.hand[s]) / full) : 1.0f;
            const float d = Len(o.target[s] - o.joint[s]), reach = d / full;
            // the arm nears its length without ever using all of it: no corner for an arm that goes straight. As far as the hand is not held
            // the arm may be as straight as the pose has it, so the length needs no weight of its own.
            const float room = 1.0f - kSoftReach, soft = reach > kSoftReach ? kSoftReach + room * (1.0f - std::exp((kSoftReach - reach) / room)) : reach;
            const float posed = std::min(Len(p.arm[s].hand - p.arm[s].joint) / before, kReachable);
            const float straight = std::max(soft, posed + (soft - posed) * hold[s] * arms);
            const float back = std::clamp(reach / std::clamp(straight, 0.01f, kReachable), 1.0f, most);
            o.length[s] = back;
            o.miss[s] = std::max(0.0f, d - kReachable * full * back);
        }
        return o;
    };

    // ---- give-way of the trunk: only for a hand that the arm cannot serve, and only as far as it helps
    Place now = place(trunk);
    float give = 0.0f;
    for (int s = 0; s < 2; ++s)
    {
        if (!(now.miss[s] > kMissTolerance) || !(trunk > 0.0f))
            continue;
        const float allowed = std::max(kMissTolerance, place(0.0f).miss[s]);
        float low = 0.0f, high = 1.0f; // share of the trunk that stays
        if (!(now.miss[s] > allowed))
            continue;
        for (int i = 0; i < kGiveSteps; ++i)
        {
            const float mid = 0.5f * (low + high);
            (place(trunk * mid).miss[s] > allowed ? high : low) = mid;
        }
        give = std::max(give, (1.0f - low) * hold[s]);
    }
    give = std::max(std::min(give, most), kept);
    aMemory.trunkGive = aOut.trunkBack = give;
    if (give > 0.0f)
        now = place(trunk * (1.0f - give));
    aMemory.gunBack = woman ? now.back : 0.0f;

    // the left elbow beside the chest: only with the muzzle down or with the arm folded over a pistol, and only as far as the shoulders came in
    const Vec3 between = now.joint[0] - now.joint[1];
    aOut.jointsAfter = Len(between);
    Vec3 elbow;
    if (woman && gun > 0.0f && two > 0.0f && aOut.jointsAfter < aOut.jointsBefore)
    {
        const Vec3 trunkWay = p.spine[0] + p.spine[1] + p.spine[2] + p.spine[3];
        const float pitch = math::Dot(p.barrel, trunkWay) / std::max(Len(trunkWay), 1e-3f);
        const float down = Smooth((kMuzzleLevel - pitch) / (kMuzzleLevel - kMuzzleDown));
        const float used = Len(now.target[0] - now.joint[0]) / (fore[0] + hand[0]), folded = UTPP_HELD_GUN_MUTATION == 7 ? 0.0f : (1.0f - longPart) * Smooth((kFoldedReach - used) / kFoldedBand);
        elbow = between * (Clamp01(aHands.elbow) * gun * two * std::max(down, folded) *
                           Clamp01((aOut.jointsBefore - aOut.jointsAfter) / kElbowWay) / std::max(aOut.jointsAfter, 1e-3f));
    }

    // ---- write
    const auto stretch = [&](int32_t aBone, float aFactor) {
        float* r = At(aRecords, aBone);
        r[0] *= aFactor, r[1] *= aFactor, r[2] *= aFactor;
    };
    if (woman)
    {
        for (int i = 0; i < 4; ++i)
            stretch(aB.spine[i], 1.0f + now.trunk * (spine[i] - 1.0f));
        stretch(aB.neck, 1.0f + now.trunk * (neck - 1.0f));
    }
    for (int s = 0; s < 2; ++s)
    {
        const Arm& a = p.arm[s];
        stretch(aB.arm[s], 1.0f + now.girdle * (clavicle[s] - 1.0f) + seated[s]);
        if (woman)
        {
            float* r = At(aRecords, aB.root[s]);
            r[0] += root[s].x * now.girdle, r[1] += root[s].y * now.girdle, r[2] += root[s].z * now.girdle;
            stretch(aB.fore[s], fore[s] * now.length[s] / a.lengthFore);
            stretch(aB.hand[s], hand[s] * now.length[s] / a.lengthHand);
        }
        aOut.armBack[s] = now.length[s] - 1.0f;
        if (!(hold[s] > 0.0f))
            continue; // a free hand follows its arm
        Quat local[3];
        Vec3 at;
        Solve(a, now.joint[s], now.target[s], fore[s] * now.length[s], hand[s] * now.length[s], s ? Vec3{} : elbow, local, at);
        SetRot(At(aRecords, aB.arm[s]), local[0]);
        SetRot(At(aRecords, aB.fore[s]), local[1]);
        SetRot(At(aRecords, aB.hand[s]), local[2]);
        aOut.missM[s] = Len(at - now.target[s]);
    }
    aOut.gunAlongM = gun * now.along;
    aOut.written = true;
}
} // namespace utpp::mm::bodylengths

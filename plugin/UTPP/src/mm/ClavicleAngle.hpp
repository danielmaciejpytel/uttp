// Clavicle angle of both bodies (the figure repair of mm/BodyFigure.hpp, share `own`). In the clips of the motion set both clavicles are
// turned forward by one constant angle, so the shoulder joints stand too far apart. This pass, right after the standing posture:
//   1. measures each clavicle in the frame of the chest: back (+ = behind the lateral axis) and down (+ = below it);
//   2. adds the constant angle and, for the woman, the slope of her shoulders;
//   3. keeps the angle inside a band by its slow average, so the swing of the shoulders in walking and running stays as it is;
//   4. lets a held gun decide how much of the turn is possible: a shouldered long gun goes back, up and sideways with the right shoulder and
//      with nothing else, and with what the later stages do to that shoulder: they bring hers in, and they draw the body larger than the gun.
//      The aimed one of the man stops a little ahead of his shoulder, as far as the support hand still reaches it: the chest beside the
//      shoulder does not go back with it. Any gun goes back a little more while a hand of the pose would be too far; what is still missing
//      takes the turn away from that shoulder, completely after a few centimetres. A part of the turn is no way out for a free arm: on the way
//      back a clavicle passes the lateral axis, where the shoulders are at their widest. The arm that supports a long gun is nearly straight
//      before the turn: its shoulder takes only a part of it, and gives that back when the place of the hand on the gun would get out of reach.
//      Under a grip that hangs low the arm lies across the chest, where the gun may hardly come closer: the left shoulder stays, the right one
//      nearly. The arms of an aimed pistol never reach with turned shoulders, so there the turn goes with the crossfade of the pose already and
//      not in the last centimetres of the raise. The share of the turn itself moves at a limited speed, and a hand that swings away from the
//      gun takes nothing from it;
//   5. turns the clavicles; free arms go with the shoulders and hang a little closer to the body, held hands are solved back onto the gun,
//      which keeps its direction and its place at the shoulder. The left hand that swings away from a lowered pistol is solved back to its
//      own place: its shoulder starts so far ahead that the arm would swing behind the body. That arm is straight at times, so its elbow
//      bends about its own hinge and never to the other side, and a nearly straight one is not stretched further than the clip has it.
//      While its place is too far away from the turned shoulder, as in a landing to the side, the shoulder gives back what is missing.
// The weight is own x the share of the pose that comes from the clips of the motion set. Weight 0 = the pose is not touched.
#pragma once

#include "ForearmTwist.hpp"
#include "GripIK.hpp"
#include "LegIk.hpp"
#include "Overlay.hpp"
#include "StandingPosture.hpp"
#include "SupportGrip.hpp"

#include <algorithm>
#include <cmath>

#ifndef UTPP_HELD_GUN_MUTATION
#define UTPP_HELD_GUN_MUTATION 0 // tests only (tests/HeldGunTest.cpp): one rule for held guns is taken away
#endif

namespace utpp::mm::clavangle
{
inline constexpr float kForwardDeg = 19.8f;                         // the constant angle in the clips
inline constexpr float kSlopeDeg = 12.0f, kSlopeAimDeg = 6.0f;      // slope of the woman's shoulders; while aiming
inline constexpr float kArmInDeg = 1.1f;                            // the woman's free arms hang this much closer to the body
inline constexpr float kAverageSeconds = 0.4f, kChangeSeconds = 0.1f; // time constant of the slow average; half way from one weapon pose to another
inline constexpr float kLeashDeg = 12.0f;                           // the average never stays further behind than this
inline constexpr float kRestartSeconds = 0.25f;                     // a larger step of the time starts a new average
inline constexpr float kSoftDeg = 3.0f, kOutside = 0.2f;            // edge of a band: half width of its bend, slope beyond it
inline constexpr float kReachLow = 0.96f, kReachHigh = 0.985f;      // longest shoulder - hand distance of a holding arm (share of its length)
inline constexpr float kSupportReach = 0.95f, kSupportSlideM = 0.015f; // the same for the place of the left hand on a long gun, unless the grip stage says otherwise; what that stage may go on doing itself
inline constexpr float kGunMoreM = 0.04f, kYieldM = 0.03f;          // way back of the gun for reach; missing reach that takes the whole turn
inline constexpr float kGunSteep = 3.0f, kGunAheadM = 0.20f;        // that way per missing reach at most; no help for a hand less than this ahead of its shoulder
inline constexpr float kSupportTurn[2] = {0.3f, 0.22f}, kSupportTurnLow[2] = {1.0f, 0.7f}; // share of the turn for the shoulder of the support arm, woman and man: long gun at the shoulder, lowered
inline constexpr float kGunGripM = 0.6f; // furthest grip of a long gun ahead of the shoulder
inline constexpr float kGiveEarlyM = 0.006f, kGiveM = 0.02f, kGiveSeconds = 0.1f; // the shoulder of the support arm gives its turn back from this little before the reach ends, over this way, in no less
inline constexpr float kPistolSupportTurn = 0.75f;                  // the same for the second hand on a pistol
inline constexpr float kGunSide[2] = {0.4f, 0.7f};                  // share of the right joint's way across the barrel that the shoulder point of the stock makes
inline constexpr float kGunRise[2] = {1.0f, 0.5f};                  // share of its way up that a long gun makes: the wrists of the man bend too far for more
inline constexpr float kStockAheadM[2] = {0.0f, 0.025f};            // the stock of an aimed long gun stands this much further ahead of the shoulder: the chest beside it does not go back
inline constexpr float kJointInM[2] = {0.045f, 0.0f}; // m: the shoulder joint comes in by this much more with the real bone lengths (BodyLengths.hpp)
inline constexpr float kGripLowM = 0.10f, kGripLowestM = 0.16f, kGripLowTurn = 0.3f; // support grip this far under the gun: the shoulders begin to stay, they stay; the right one with this share of its turn
inline constexpr float kGunSeconds = 0.15f;                         // the whole of it takes no less, there and back
inline constexpr float kAimYield = 0.7f;                            // share of an aimed pistol that takes the whole turn from its arms
inline constexpr float kTurnBackSeconds = 0.25f, kTurnAwaySeconds = 0.15f; // the turn of a holding arm comes back / gives way in no less
inline constexpr float kHandNearM = 0.20f, kHandFarM = 0.35f, kHandSeconds = 0.15f; // left hand to a pistol: on it / swinging free; from one to the other
inline constexpr float kSwingReach[2] = {0.95f, 0.99f};              // an arm that swings free, shares of its length: straightens softly from the first on, never past the second
inline constexpr float kSwingRoom = 0.97f;                          // ... and its shoulder gives its turn back for what is missing beyond this one
inline constexpr float kSwingEarly = 4.0f;                          // ... and is all the way back from a quarter of the turn and of the way off the pistol on
inline constexpr float kElbowOutDeg = 25.0f, kElbowRoomM = 0.05f, kElbowSeconds = 0.25f; // elbow of the support arm under a long gun held down; its bend for that; there or back
inline constexpr float kMuzzleDown = -0.45f, kMuzzleLevel = -0.05f; // sine of the barrel against the trunk: the whole way out, none
inline constexpr float kFadeSeconds = 0.25f;                        // onto and off a pose that is not from the clips of the motion set

struct Band
{
    float lo = 0.0f, hi = 0.0f;
};
inline constexpr Band kBackWoman[2] = {{20.0f, 26.0f}, {18.0f, 24.0f}}; // deg: free arms / with a weapon
inline constexpr Band kDownWoman[2] = {{12.0f, 18.0f}, {10.0f, 18.0f}};
inline constexpr Band kBackMan[2] = {{21.0f, 25.0f}, {21.0f, 25.0f}};

struct Params
{
    float weight = 0.0f; // own x share of the clips of the motion set
    bool woman = false;
    float armDistanceDeg = 0.0f; // slider: + = the free arms further away from the body
    float freeShare = 0.0f, aim = 0.0f, pistolAim = 0.0f, longHeld = 0.0f, longGun = 0.0f, holdL = 0.0f, holdR = 0.0f; // see Composition
    float leftAsRight = 0.0f; // the left arm is shown as the mirror image of the right one: its shoulder turns as much as the right one
    math::Vec3 support;       // place of the left hand on the gun after the grip stage (model)
    float supportW = 0.0f, supportReach = kSupportReach; // its weight; share of the arm at which that stage lets go of the gun
    float gripBelow = 0.0f; // m, how far that place hangs under the gun
    float size = 1.0f;      // of the drawn body against the pose
    bool settled = true;    // the left hand is not on its way to a long gun or away from it
    float dt = 0.0f;
};
// Slow averages of the corrected angles, the shares of the turn (0 left, 1 right) and of the left hand on a pistol; give: share of its turn
// that the shoulder of the support arm or of a hand that swings free gives back; low: share of a grip that hangs low.
struct State
{
    bool have = false;
    float back[2] = {}, down[2] = {}, turn[2] = {}, handOn = 0.0f, give = 0.0f, low = 0.0f, more = 0.0f, room = 1.0f, elbow = 0.0f; // more, room, elbow: shares of kGunMoreM, kStockAheadM and kElbowOutDeg
    float elbowDeg = 0.0f; // the angle ElbowOut turned last
    void Reset() { *this = State{}; }
};
struct Result
{
    bool applied = false;             // the pose was changed
    float keep = 1.0f;                // share of the turn the holding arms allow (the smaller one)
    float gunBackM = 0.0f;            // way of a held gun
    float gunUpM = 0.0f;              // way of a long gun at the shoulder, up
    float stockAheadM = 0.0f;         // room between the shoulder and the stock of an aimed long gun, for the stage that puts the two together
    math::Vec3 gunSide;               // way of a long gun across its barrel, level (m)
    float back[2] = {}, down[2] = {}; // the angles after the pass (deg)
    float handErr[2] = {};            // held hand against its target (m)
    float holdL = 0.0f;               // Params::holdL without a left hand that swings free
    float elbowDeg = 0.0f;            // for ElbowOut
    float taken[2] = {};              // share of the wanted turn both shoulders took
};

// What the composed poses hold, from the weights of their crossfade.
struct Composition
{
    float game = 0.0f;                                   // the game's own upper body
    float freeShare = 0.0f, aim = 0.0f, longHeld = 0.0f; // no weapon pose; an aimed weapon pose; a shouldered long gun (ready or aimed)
    float pistolAim = 0.0f;                              // an aimed pistol, in one hand or two
    float holdL = 0.0f, holdR = 0.0f;                    // hands on a gun; a pistol lowered in one hand hangs in a free arm
    float longGun = 0.0f, pistol = 0.0f, twoHand = 0.0f; // weapon poses by their kind; a pistol lowered in one hand rides with that arm and is none
};
inline Composition Of(const ov::OverlayMachine& aMachine)
{
    Composition c;
    float sum = 0.0f;
    for (int i = 0; i < aMachine.poses.count; ++i)
    {
        const float w = aMachine.poses.w[i];
        if (!(w > 0.0f))
            continue;
        ov::PoseOverlay o;
        ov::AimState a;
        bool crouch = false, moving = false;
        ov::DecodePoseKey(aMachine.poses.key[i], o, a, crouch, moving);
        sum += w;
        const bool rifle = o == ov::PoseOverlay::Rifle, two = o == ov::PoseOverlay::Pistol2H, one = o == ov::PoseOverlay::Pistol1H;
        if (o == ov::PoseOverlay::Game)
            c.game += w;
        else if (!rifle && !two && !one)
            c.freeShare += w;
        c.longGun += rifle ? w : 0.0f;
        c.pistol += two || (one && (a != ov::AimState::Relaxed || UTPP_HELD_GUN_MUTATION == 9)) ? w : 0.0f;
        c.twoHand += rifle || two ? w : 0.0f;
        c.holdR += rifle || two || (one && a != ov::AimState::Relaxed) ? w : 0.0f;
        c.longHeld += rifle && a != ov::AimState::Relaxed ? w : 0.0f;
        c.aim += (rifle || two || one) && a == ov::AimState::Aiming ? w : 0.0f;
        c.pistolAim += (two || one) && a == ov::AimState::Aiming ? w : 0.0f;
    }
    if (!(sum > 0.0f))
        return Composition{};
    for (float* v : {&c.game, &c.freeShare, &c.aim, &c.pistolAim, &c.longHeld, &c.holdR, &c.longGun, &c.pistol, &c.twoHand})
        *v = std::clamp(*v / sum, 0.0f, 1.0f);
    c.holdL = c.twoHand;
    return c;
}

inline float Smooth(float aX)
{
    const float x = std::isfinite(aX) ? std::clamp(aX, 0.0f, 1.0f) : 0.0f;
    return x * x * (3.0f - 2.0f * x);
}
// Share of the turn that an aimed pistol takes from an arm holding it.
inline float AimYield(float aPistolAim) { return Smooth(aPistolAim / kAimYield); }

// x below the edge h, bent into the slope kOutside beyond it.
inline float Under(float aX, float aH)
{
    const float e = aX - aH;
    if (e <= -kSoftDeg)
        return aX;
    if (e >= kSoftDeg)
        return aH + kOutside * e;
    return aX - (1.0f - kOutside) * (e + kSoftDeg) * (e + kSoftDeg) / (4.0f * kSoftDeg);
}
inline float Into(float aX, const Band& aBand) { return -Under(-Under(aX, aBand.hi), -aBand.lo); }
inline Band Mix(const Band (&aBands)[2], float aFree)
{
    return {aBands[1].lo + (aBands[0].lo - aBands[1].lo) * aFree, aBands[1].hi + (aBands[0].hi - aBands[1].hi) * aFree};
}
// The slow average of one angle after aDt.
inline float Average(float aOld, float aNew, bool aHave, float aDt, float aSeconds = kAverageSeconds)
{
#if defined(UTPP_CLAVANGLE_MUTATION) && UTPP_CLAVANGLE_MUTATION == 3
    return aNew; // mutation 3: no average, every frame is pulled into the band
#endif
    if (!aHave || !(aDt <= kRestartSeconds))
        return aNew;
    const float slow = aOld + (aNew - aOld) * (1.0f - std::exp(-std::fmax(aDt, 0.0f) / aSeconds));
    return std::clamp(slow, aNew - kLeashDeg, aNew + kLeashDeg);
}

// A share that takes at least aFall seconds from 1 to 0 and aRise seconds back.
inline float Limited(float aOld, float aNew, bool aHave, float aDt, float aFall, float aRise)
{
    if (!aHave || !(aDt <= kRestartSeconds))
        return aNew;
    const float dt = std::fmax(aDt, 0.0f);
    return std::clamp(aNew, aOld - dt / aFall, aOld + dt / aRise);
}

struct Angles
{
    float back = 0.0f, down = 0.0f;
};
// aDir: clavicle in the frame of the chest (x right, y forward, z up); aSign: -1 left, +1 right.
inline Angles AnglesOf(const math::Vec3& aDir, float aSign)
{
    const float x = aDir.x * aSign;
    return {-std::atan2(aDir.y, x) / standing::kRad, -std::atan2(aDir.z, std::sqrt(x * x + aDir.y * aDir.y)) / standing::kRad};
}
inline math::Vec3 DirOf(const Angles& aA, float aSign)
{
    const float b = aA.back * standing::kRad, d = aA.down * standing::kRad;
    return {aSign * std::cos(d) * std::cos(b), -std::cos(d) * std::sin(b), -std::sin(d)};
}

// Way straight back that brings a hand at aV from its shoulder within aLimit.
inline float WayBack(const math::Vec3& aV, float aLimit)
{
    const float over = math::Dot(aV, aV) - aLimit * aLimit, along = -aV.y;
    if (!(over > 0.0f))
        return 0.0f;
    const float way = -along - std::sqrt(std::fmax(along * along - over, 0.0f));
    return std::clamp(std::fmin(way, kGunSteep * (legik::Len(aV) - aLimit)), 0.0f, kGunMoreM) * Smooth(aV.y / kGunAheadM);
}
// The last step, after the limits of the hands (Result::elbowDeg): the left elbow goes out about the line from the shoulder to the hand, as
// far as the hand, which keeps its place and rotation, may be twisted and bent against the forearm.
inline void ElbowOut(const ov::Skeleton& aSk, const standing::Bones& aB, const gik::ArmChain& aArm, float aDeg, State& aState, ov::Pose& aPose)
{
    aState.elbowDeg = 0.0f;
    math::Quat upper, lower, hand, chest;
    math::Vec3 shoulder, elbow, at, unused;
    gik::ModelOf(aSk, aPose, aB.spine[3], chest, unused);
    gik::ModelOf(aSk, aPose, aArm.upper, upper, shoulder);
    gik::ModelOf(aSk, aPose, aArm.lower, lower, elbow);
    gik::ModelOf(aSk, aPose, aArm.hand, hand, at);
    const math::Vec3 to = legik::Norm(at - shoulder);
    math::Vec3 off = elbow - shoulder;
    off = off - to * math::Dot(off, to);
    const float bend = legik::Len(off), length = legik::Len(aPose.b[aArm.hand].t);
    if (!(bend > 1e-4f) || !(length > 1e-4f))
        return;
    const math::Vec3 out = math::QuatRotate(math::QuatMul(chest, math::QuatInv(aB.bind[aB.spine[3]])), math::Vec3{-1.0f, 0.0f, 0.0f});
    const float whole = aDeg * standing::kRad * Smooth(bend / kElbowRoomM) * math::Dot(math::Cross(off, out), to) / bend; // the sine: never beyond out
    const math::Vec3 along = aPose.b[aArm.hand].t * (1.0f / length);
    const auto handAt = [&](float a) { return math::QuatNormalize(math::QuatMul(math::QuatInv(math::QuatMul(legik::AxisAngle(to, a), lower)), hand)); };
    const auto twist = [&](float a) { return std::fabs(ov::TwistAngleDeg(handAt(a), along)); };
    const float limit = std::fmax(ov::kSupportHandTwistLimitDeg, twist(0.0f)) + 1e-3f;
    const float bent = std::fmax(sgrip::kSupportWristBendLimitDeg, sgrip::WristBendDeg(handAt(0.0f))) + 1e-3f;
    const auto over = [&](float a) { return twist(a) > limit || sgrip::WristBendDeg(handAt(a)) > bent; };
    float angle = whole;
    if (over(whole))
    {
        float lo = 0.0f, hi = whole;
        for (int i = 0; i < 10; ++i)
        {
            const float mid = 0.5f * (lo + hi);
            (over(mid) ? hi : lo) = mid;
        }
        angle = lo;
    }
    aState.elbowDeg = whole != 0.0f ? aDeg * angle / whole : 0.0f;
    const math::Quat turn = legik::AxisAngle(to, angle);
    aPose.b[aArm.upper].r = math::QuatNormalize(math::QuatMul(aPose.b[aArm.upper].r, math::QuatMul(math::QuatInv(upper), math::QuatMul(turn, upper))));
    aPose.b[aArm.hand].r = handAt(angle);
}

// The hand of an arm that swings free goes to aTarget with the rotation aHand, as far as the arm reaches without a straight elbow (aReach: the
// share of its length it used before). The elbow bends about the axis of its joint, z of the upper arm, and the arm turns to the target by the
// shortest way: the bend plane of an arm that is straight, or bent a little to the wrong side, does not tell where its elbow belongs.
inline void SwingBack(const ov::Skeleton& aSk, const gik::ArmChain& aArm, const math::Vec3& aTarget, const math::Quat& aHand, float aReach,
                      float aWeight, ov::Pose& aPose)
{
    math::Quat parent, upper, lower;
    math::Vec3 joint, unused;
    gik::ModelOf(aSk, aPose, aSk.parent[aArm.upper], parent, unused);
    gik::ModelOf(aSk, aPose, aArm.upper, upper, joint);
    gik::ModelOf(aSk, aPose, aArm.lower, lower, unused);
    const math::Vec3 to = aTarget - joint, first = math::QuatRotate(upper, aPose.b[aArm.lower].t), second = math::QuatRotate(lower, aPose.b[aArm.hand].t);
    const float a = legik::Len(first), b = legik::Len(second), full = a + b;
    if (!(a > 1e-4f) || !(b > 1e-4f) || !(legik::Len(to) > 1e-4f) || !math::IsFinite(aTarget))
        return;
    gik::Params limits;
    limits.softStart = std::fmax(kSwingReach[0], aReach);
    limits.maxReach = std::fmax(kSwingReach[1], aReach);
    // An arm that was straighter than the bounds has no soft part left, and a straight one has no side for its elbow: the bound holds for both.
    const float most = full * (UTPP_HELD_GUN_MUTATION == 25 ? 1.0f : limits.maxReach);
    const float d = std::fmin(gik::SoftReach(legik::Len(to), full, limits, std::fabs(a - b) + 1e-4f * full), most);
    const float cosine = std::clamp((d * d - a * a - b * b) / (2.0f * a * b), -1.0f, 1.0f);
    const math::Vec3 u = first * (1.0f / a), axis = UTPP_HELD_GUN_MUTATION == 23 ? math::Cross(first, second) : math::QuatRotate(upper, math::Vec3{0.0f, 0.0f, -1.0f});
    const math::Vec3 fore = u * cosine + legik::Norm(math::Cross(axis, u)) * std::sqrt(1.0f - cosine * cosine);
    const math::Quat turn = legik::FromTo(u * a + fore * b, to);
    const math::Quat upperNow = math::QuatNormalize(math::QuatMul(turn, upper));
    const math::Quat lowerNow = math::QuatNormalize(math::QuatMul(turn, math::QuatMul(legik::FromTo(second, fore), lower)));
    const math::Quat want[3] = {math::QuatMul(math::QuatInv(parent), upperNow), math::QuatMul(math::QuatInv(upperNow), lowerNow),
                                UTPP_HELD_GUN_MUTATION == 27 ? aPose.b[aArm.hand].r : math::QuatMul(math::QuatInv(lowerNow), aHand)};
    const int bone[3] = {aArm.upper, aArm.lower, aArm.hand};
    for (int i = 0; i < 3; ++i)
        aPose.b[bone[i]].r = ov::Nlerp(aPose.b[bone[i]].r, math::QuatNormalize(want[i]), aWeight);
}

// False = aPose untouched.
inline bool Apply(const ov::Skeleton& aSk, const standing::Bones& aB, const gik::Rig& aRig, const Params& aParams, State& aState,
                  ov::Pose& aPose, Result& aOut)
{
    aOut = Result{};
    const auto share = [](float a) { return std::isfinite(a) ? std::clamp(a, 0.0f, 1.0f) : 0.0f; };
    const float k = share(aParams.weight);
    if (!aB.ok || !aRig.Valid(aSk) || !(k > 0.0f))
    {
        aState.Reset(); // the next turn starts from the angle of its own first frame
        return false;
    }
    const float dt = std::isfinite(aParams.dt) ? aParams.dt : 0.0f;
    const math::Vec3 back{0.0f, -1.0f, 0.0f};
    const gik::ArmChain* arm[2] = {&aRig.left, &aRig.right};

    math::Vec3 p0[ov::kMaxBones];
    math::Quat q0[ov::kMaxBones];
    ov::MeshPositions(aSk, aPose, p0, q0);
    const math::Quat chest = math::QuatNormalize(math::QuatMul(q0[aB.spine[3]], math::QuatInv(aB.bind[aB.spine[3]])));
    const math::Quat toChest = math::QuatInv(chest);
    // A lowered pistol of two hands is a pose for standing: in motion the left arm swings free, half a metre away from it.
    const float handOn = 1.0f - Smooth((legik::Len(p0[aRig.left.hand] - p0[aRig.weaponRight]) - kHandNearM) / (kHandFarM - kHandNearM));
    aState.handOn = Limited(aState.handOn, handOn, aState.have, dt, kHandSeconds, kHandSeconds);
    const float longGun = std::fmin(share(aParams.longGun), share(aParams.holdL));
    aOut.holdL = longGun + (share(aParams.holdL) - longGun) * aState.handOn;
    // the weights of a crossfade run at a constant speed; shoulders, arms and gun start and stop softly
    const float loose = share(aParams.holdL) > 0.0f && UTPP_HELD_GUN_MUTATION != 22 ? 1.0f - aOut.holdL / share(aParams.holdL) : 0.0f; // of the left hand: away from its pistol
    const float swing = Smooth(aParams.holdL) * Smooth(kSwingEarly * loose) * (UTPP_HELD_GUN_MUTATION == 24 ? 1.0f : 1.0f - share(aParams.leftAsRight)); // its share that goes back to its own place
    const float free = Smooth(aParams.freeShare), hold[2] = {Smooth(aOut.holdL), Smooth(aParams.holdR)}, longHeld = Smooth(aParams.longHeld);
    const int body = aParams.woman ? 0 : 1;
    // how much of the turn a long gun leaves to each shoulder
    const float below = UTPP_HELD_GUN_MUTATION == 3 ? 0.0f : Smooth((aParams.gripBelow - kGripLowM) / (kGripLowestM - kGripLowM)) * share(aParams.supportW);
    aState.low = Limited(aState.low, below, aState.have, dt, kTurnBackSeconds, kTurnBackSeconds);
    const float stay = Smooth(longGun) * aState.low;
    const float lowered = UTPP_HELD_GUN_MUTATION == 17 ? kSupportTurn[body] : kSupportTurnLow[body];
    const float support = UTPP_HELD_GUN_MUTATION == 1 || UTPP_HELD_GUN_MUTATION == 20 ? 1.0f : lowered + (kSupportTurn[body] - lowered) * longHeld;
    const float part[2] = {(1.0f - stay) * (1.0f - (1.0f - support) * Smooth(longGun)), 1.0f - (1.0f - kGripLowTurn) * stay};

    // --- the wanted direction of both clavicles
    struct Side
    {
        float sign = 1.0f, length = 0.0f, full = 0.0f, reach = 0.0f, limit = 0.0f; // m; reach = shoulder - hand / full before the pass
        math::Vec3 root, d0, d1, joint1, hand;
        float turn = 1.0f; // share of the turn this side takes
    } side[2];
    const Band backBand = Mix(aParams.woman ? kBackWoman : kBackMan, free), downBand = Mix(kDownWoman, free);
    const float slope = aParams.woman ? kSlopeDeg + (kSlopeAimDeg - kSlopeDeg) * Smooth(aParams.aim) : 0.0f;
    float change = 0.0f; // a weapon pose on its way to another one: its angle is no swing to keep
    for (const float v : {aParams.freeShare, aParams.aim, aParams.longGun, aParams.longHeld, aParams.holdR})
        change = std::fmax(change, 4.0f * share(v) * (1.0f - share(v)));
    const float seconds = kAverageSeconds + (kChangeSeconds - kAverageSeconds) * change;
    for (int s = 0; s < 2; ++s)
    {
        Side& c = side[s];
        c.sign = s == 0 ? -1.0f : 1.0f;
        c.root = p0[aB.clav[s]];
        c.hand = p0[arm[s]->hand];
        const math::Vec3 v = p0[aB.arm[s]] - c.root;
        c.length = legik::Len(v);
        c.full = legik::Len(p0[arm[s]->lower] - p0[arm[s]->upper]) + legik::Len(c.hand - p0[arm[s]->lower]);
        if (!(c.length > 1e-3f) || !(c.full > 1e-3f) || !std::isfinite(c.length) || !std::isfinite(c.full))
        {
            aState.Reset();
            return false;
        }
        c.d0 = v * (1.0f / c.length);
        c.reach = legik::Len(c.hand - p0[aB.arm[s]]) / c.full;
        c.limit = c.full * std::fmin(std::fmax(c.reach, kReachLow), kReachHigh);
        Angles a = AnglesOf(math::QuatRotate(toChest, c.d0), c.sign);
        a.back += kForwardDeg;
        a.down += slope;
        aState.back[s] = Average(aState.back[s], a.back, aState.have, dt, seconds);
        aState.down[s] = Average(aState.down[s], a.down, aState.have, dt, seconds);
        a.back += Into(aState.back[s], backBand) - aState.back[s];
        if (aParams.woman)
            a.down += Into(aState.down[s], downBand) - aState.down[s];
        c.d1 = math::QuatRotate(chest, DirOf(a, c.sign));
        if (part[s] < 1.0f)
            c.d1 = legik::Norm(c.d0 + (c.d1 - c.d0) * part[s]);
        c.joint1 = c.root + c.d1 * c.length;
    }

    // --- how much of it the hands of a held gun allow
    math::Vec3 rise; // the way up or down of a long gun at the shoulder
    const auto distance = [&](const Side& c, float aTurn, float aGun) { // shoulder - hand after a share of the turn and of the gun's way
        const math::Vec3 joint = c.root + legik::Norm(c.d0 + (c.d1 - c.d0) * aTurn) * c.length;
        return legik::Len(c.hand + back * aGun + rise - joint);
    };
    const math::Vec3 shoulderWay = side[1].joint1 - p0[aB.arm[1]];
    float gun = longHeld * std::fmax(0.0f, math::Dot(shoulderWay, back)), more = 0.0f; // the stock stays at the shoulder
    // The body is drawn larger than the pose and the gun is not: by that much more its grip would stand ahead of the shoulder. The gun of the
    // woman ends nearer to hers than without the pass until she aims, and the arm on a grip that hangs low has no room for it.
    const float larger = aParams.size > 1.0f && aParams.size < 2.0f && UTPP_HELD_GUN_MUTATION != 11
                             ? longHeld * (1.0f - stay) * (aParams.woman ? Smooth(aParams.aim) : 1.0f) * (1.0f - 1.0f / aParams.size)
                             : 0.0f;
    const math::Vec3 grip = p0[aRig.weaponRight] - p0[aB.arm[1]];
    gun += larger * std::clamp(math::Dot(grip, back * -1.0f), 0.0f, kGunGripM);
    // With the trunk bent forward the shoulder goes back and up. Never down, where the support arm meets the chest; an aimed gun keeps the
    // height of the aim.
    const float up = UTPP_HELD_GUN_MUTATION == 12 ? 0.0f : kGunRise[UTPP_HELD_GUN_MUTATION == 14 ? 0 : body];
    rise.z = up * (1.0f - Smooth(aParams.aim)) * (1.0f - stay) * longHeld * std::fmax(0.0f, shoulderWay.z);
    // The room between the stock and the shoulder, as far as the support hand reaches its place on the gun with it.
    float ahead = UTPP_HELD_GUN_MUTATION == 13 ? 0.0f : kStockAheadM[body];
    if (ahead > 0.0f)
    {
        const float lack = legik::Len(aParams.support + back * (gun - ahead) + rise - side[0].joint1) - side[0].full * aParams.supportReach;
        const float room = UTPP_HELD_GUN_MUTATION == 18 ? 1.0f : 1.0f - hold[0] * share(aParams.supportW) * std::clamp(lack / ahead, 0.0f, 1.0f);
        aState.room = Limited(aState.room, room, aState.have, dt, kGunSeconds, kGunSeconds);
        ahead *= aState.room * Smooth(2.0f * longHeld - 1.0f) * (1.0f - stay) * Smooth(aParams.aim);
    }
    gun = std::fmax(0.0f, gun - ahead);
    for (int s = 0; s < 2; ++s)
        if (hold[s] > 1e-3f)
            more = std::fmax(more, hold[s] * WayBack(side[s].hand + back * gun + rise - side[s].joint1, side[s].limit));
    aState.more = Limited(aState.more, more / kGunMoreM, aState.have, dt, kGunSeconds, kGunSeconds);
    gun += aState.more * kGunMoreM;
#if !(defined(UTPP_CLAVANGLE_MUTATION) && UTPP_CLAVANGLE_MUTATION == 1) // mutation 1: the turn never gives way
    for (int s = 0; s < 2; ++s)
        if (hold[s] > 1e-3f)
        {
            const float lack = std::fmax(0.0f, distance(side[s], 1.0f, gun) - side[s].limit);
#if defined(UTPP_CLAVANGLE_MUTATION) && UTPP_CLAVANGLE_MUTATION == 2 // mutation 2: just as much of the turn as the arm reaches
            float t = 1.0f;
            for (int i = 0; i < 50 && lack > 0.0f && distance(side[s], t, gun * t) > side[s].limit; ++i)
                t -= 0.02f;
            side[s].turn = 1.0f - hold[s] * (1.0f - std::fmax(t, 0.0f));
#else
            side[s].turn = 1.0f - hold[s] * std::fmax(Smooth(lack / kYieldM), AimYield(aParams.pistolAim));
#endif
        }
#endif
    for (int s = 0; s < 2; ++s)
        side[s].turn = aState.turn[s] = Limited(aState.turn[s], side[s].turn, aState.have, dt, kTurnAwaySeconds, kTurnBackSeconds);
    const bool old = aState.have;
    aState.have = true;
    aOut.keep = std::fmin(side[0].turn, side[1].turn);
    gun *= aOut.keep;
    // The gun goes only as far as the arm that gives way more. The other one follows it: the shoulder of a long gun stays at the stock, and
    // no arm may get too long for a gun that stayed ahead.
    for (int s = 0; s < 2; ++s)
    {
        Side& c = side[s];
        if (!(hold[s] > 1e-3f) || !(c.turn > aOut.keep))
            continue;
        const float limit = std::fmax(c.limit, distance(c, aOut.keep, gun));
        float lo = aOut.keep, hi = c.turn;
        if (distance(c, hi, gun) > limit)
        {
            for (int i = 0; i < 12; ++i)
            {
                const float mid = 0.5f * (lo + hi);
                (distance(c, mid, gun) > limit ? hi : lo) = mid;
            }
            hi = lo;
        }
        if (s == 1)
            hi += (aOut.keep - hi) * longHeld;
        c.turn += (hi - c.turn) * hold[s];
    }
    {
        // The left hand ends on the place the gun has for it, not on the one of the clip. When that place would be out of reach the shoulder
        // gives way, not the gun: its stock is at the other shoulder.
        float give = 0.0f;
        if (hold[0] > 1e-3f && share(aParams.supportW) > 0.0f)
        {
            const float reach = side[0].full * aParams.supportReach, before = legik::Len(aParams.support - p0[aB.arm[0]]);
            const float lack = legik::Len(aParams.support + back * gun + rise - side[0].joint1) - std::clamp(before, reach, reach + kSupportSlideM);
            give = UTPP_HELD_GUN_MUTATION == 10 || UTPP_HELD_GUN_MUTATION == 20 ? 0.0f : hold[0] * share(aParams.supportW) * Smooth((lack + (UTPP_HELD_GUN_MUTATION == 19 ? 0.0f : kGiveEarlyM)) / kGiveM);
        }
        if (swing > 1e-3f && side[0].turn > 1e-3f && UTPP_HELD_GUN_MUTATION != 25 && UTPP_HELD_GUN_MUTATION != 26)
        {
            // The same for the hand that swings free: the largest part of the turn from which its arm reaches it.
            const Side& c = side[0];
            const float limit = c.full * std::fmax(kSwingRoom, c.reach);
            const auto away = [&](float aTurn) { return legik::Len(c.hand - c.root - legik::Norm(c.d0 + (c.d1 - c.d0) * aTurn) * c.length); };
            if (away(c.turn) > limit)
            {
                float lo = 0.0f, hi = c.turn;
                for (int i = 0; i < 12; ++i)
                {
                    const float mid = 0.5f * (lo + hi);
                    (away(mid) > limit ? hi : lo) = mid;
                }
                give = std::fmax(give, swing * (1.0f - lo / c.turn));
            }
        }
        aState.give = Limited(aState.give, give, old, dt, kTurnBackSeconds, UTPP_HELD_GUN_MUTATION == 19 ? kTurnAwaySeconds : kGiveSeconds);
        const float pistolPart = UTPP_HELD_GUN_MUTATION == 7 ? 0.0f : std::clamp(aOut.holdL - longGun, 0.0f, 1.0f);
        side[0].turn *= (1.0f - aState.give) * (1.0f - (1.0f - kPistolSupportTurn) * pistolPart);
    }
    side[0].turn += (side[1].turn - side[0].turn) * share(aParams.leftAsRight);
    gun *= k;
    aOut.gunBackM = gun;
    aOut.gunUpM = rise.z * k;
    aOut.stockAheadM = ahead * k;
    if (longHeld > 0.0f && UTPP_HELD_GUN_MUTATION != 2 && UTPP_HELD_GUN_MUTATION != 20)
    {
        // the stock stays beside the shoulder: its way across the barrel, on the level
        const Side& c = side[1];
        math::Vec3 level = math::QuatRotate(chest, math::Vec3{1.0f, 0.0f, 0.0f});
        level.z = 0.0f;
        level = legik::Norm(level);
        const math::Vec3 barrel = math::QuatRotate(q0[aRig.weaponRight], math::Vec3{0.0f, 1.0f, 0.0f});
        const math::Vec3 across = level - barrel * math::Dot(level, barrel);
        const float square = math::Dot(across, across); // nothing for a barrel that lies along the shoulders
        const math::Vec3 way = c.root + legik::Norm(c.d0 + (c.d1 - c.d0) * (c.turn * k)) * c.length - p0[aB.arm[1]];
        aOut.gunSide = across * (longHeld * Smooth(2.0f * square - 0.5f) * (kGunSide[body] * math::Dot(way, across) / std::fmax(square, 1e-3f) - kJointInM[body] * k));
    }

    // --- the pose
    const float armIn = ((aParams.woman ? (UTPP_HELD_GUN_MUTATION == 21 ? 3.5f : kArmInDeg) : 0.0f) - (std::isfinite(aParams.armDistanceDeg) ? aParams.armDistanceDeg : 0.0f)) * free * k;
    const math::Vec3 chestFwd = math::QuatRotate(chest, math::Vec3{0.0f, 1.0f, 0.0f});
    for (int s = 0; s < 2; ++s)
    {
        Side& c = side[s];
        c.turn *= k;
        const math::Vec3 d = c.turn > 0.0f ? legik::Norm(c.d0 + (c.d1 - c.d0) * c.turn) : c.d0;
        const Angles a = AnglesOf(math::QuatRotate(toChest, d), c.sign);
        aOut.back[s] = a.back;
        aOut.down[s] = a.down;
        aOut.taken[s] = std::fmax(c.turn, 0.0f) * part[s];
        if (c.turn > 0.0f || armIn != 0.0f)
        {
            const math::Quat clav = c.turn > 0.0f ? math::QuatNormalize(math::QuatMul(legik::FromTo(c.d0, d), q0[aB.clav[s]])) : q0[aB.clav[s]];
            const math::Quat upper = armIn != 0.0f
                                         ? math::QuatNormalize(math::QuatMul(legik::AxisAngle(chestFwd, c.sign * armIn * standing::kRad), q0[aB.arm[s]]))
                                         : q0[aB.arm[s]];
            aPose.b[aB.clav[s]].r = math::QuatNormalize(math::QuatMul(math::QuatInv(q0[aB.spine[3]]), clav));
            aPose.b[aB.arm[s]].r = math::QuatNormalize(math::QuatMul(math::QuatInv(clav), upper));
            aOut.applied = true;
        }
        if (const float w = s == 0 ? swing * Smooth(kSwingEarly * c.turn) : 0.0f; w > 1e-3f)
            SwingBack(aSk, *arm[s], c.hand, q0[arm[s]->hand], c.reach, w, aPose);
        if (hold[s] > 1e-3f && (c.turn > 0.0f || gun > 0.0f))
        {
            gik::Params params; // an arm that was straighter than the bounds before keeps its length
            params.softStart = std::fmax(kReachHigh, c.reach);
            params.maxReach = std::fmax(0.998f, c.reach);
            const math::Vec3 target = c.hand + back * gun + math::Vec3{0.0f, 0.0f, aOut.gunUpM} + aOut.gunSide;
            gik::Result r;
            gik::SolveArm(aSk, aPose, *arm[s], target, &q0[arm[s]->hand], hold[s], params, r);
            math::Quat rot;
            math::Vec3 at;
            gik::ModelOf(aSk, aPose, arm[s]->hand, rot, at);
            aOut.handErr[s] = legik::Len(at - target);
            aOut.applied = true;
        }
    }
    if (!aParams.woman)
    {
        // The upper arm goes into the chest: a shoulder further back, the hand under a gun held down. The elbow of the woman goes out where
        // she gets the lengths of her bones, for her shoulders come closer once more there.
        const float muzzle = math::Dot(math::QuatRotate(q0[aRig.weaponRight], math::Vec3{0.0f, 1.0f, 0.0f}), math::QuatRotate(chest, math::Vec3{0.0f, 0.0f, 1.0f}));
        // On its way to the gun the hand has less and less room for it: not before the gun is held.
        const bool holds = longGun > 0.999f && (aParams.settled || UTPP_HELD_GUN_MUTATION == 16);
        const float out = holds ? Smooth((kMuzzleLevel - muzzle) / (kMuzzleLevel - kMuzzleDown)) : 0.0f;
        aState.elbow = Limited(aState.elbow, out, old, dt, kElbowSeconds, kElbowSeconds);
        const float step = kElbowOutDeg * std::fmax(dt, 0.0f) / kElbowSeconds;
        aOut.elbowDeg = std::clamp(kElbowOutDeg * aState.elbow * side[0].turn, 0.0f, std::fmax(0.0f, aState.elbowDeg + (out > 0.0f ? step : -step))); // side[].turn has the weight of the pass
        if (!(aOut.elbowDeg > 0.0f))
            aState.elbowDeg = 0.0f;
    }
    return aOut.applied;
}
} // namespace utpp::mm::clavangle

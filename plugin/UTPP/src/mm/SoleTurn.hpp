#pragma once
// Soles of the drawn body flat on the ground: pure part, no memory of the game, no Windows headers (SoleTurnRuntime.hpp has the guarded call).
//
// Many shoe meshes are modelled with a raised tip: with the foot flat the sole leaves the ground in front of the ball. The shoe of the
// moment has one angle A (degrees) by which its toes have to go down so that the sole lies on the ground. ToeBase is turned about its own
// origin, nothing else moves. Per foot and drawn frame:
//
//   n    normal of the ground under the ball, d height of the ToeBase origin over it, less its height with the foot flat (cm, unscaled body)
//   p    pitch of the toe against the ground, tip up positive (0 with the foot flat), r sine of its roll
//   back = min(p, 0) + max(p - kRaisedDeg, 0) + kDegPerCm * min(d - kRollCm * r, 0)        what this pose takes back of the turn, deg
//   goal = clamp(A + min(back, 0), 0, A), less towards 0 the further the foot stands on its edge (kEdgeFrom .. kEdgeTo)
//   turn = min(goal, last + speed * dt)        taking the turn back is immediate, giving it is limited: Opening()
//
// So a toe that already points down (push-off, standing on the toes), a ball under its rest height and a foot on its edge take the turn
// back: the tip is never driven into the ground. A toe the animation holds up pays for a ball that is too low. High over the ground the
// turn hardly opens: a foot in the air shows no change it would have to take back at the landing.
//
// The ground is the one traced under the foot. Without it (nothing traced, a jump, a seat, another owner of the pose) the level of the
// capsule stands in for it. That level is a guess: it says nothing about a ball far under it, and what it takes back comes with a limit.

#include "GameIntegration.hpp"
#include "MMMath.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>

// Tests only: 1 no pitch part, 2 no height part, 3 no roll part, 4 no opening limit, 5 other sign, 6 lost ground stays as it was, 7 a raised
// toe pays for nothing, 8 the turn opens in the air as on the ground, 9 the level of the capsule counts like traced ground, 10 no edge.
#ifndef UTPP_SOLE_TURN_MUTATION
#define UTPP_SOLE_TURN_MUTATION 0
#endif

namespace utpp::mm::soleturn
{
using math::Quat;
using math::Vec3;
inline constexpr int kMutation = UTPP_SOLE_TURN_MUTATION;

inline constexpr float kDegToRad = math::kPi / 180.0f, kRadToDeg = 180.0f / math::kPi;
inline constexpr float kMaxAngleDeg = 20.0f;
inline constexpr float kOpenDegPerSecond = 150.0f;
inline constexpr float kDegPerCm = kRadToDeg / 5.75f; // the sole meets the ground 5.75 cm in front of the ball
inline constexpr float kRaisedDeg = 1.0f;           // a toe held up by less counts as flat
inline constexpr float kRollCm = 5.0f;              // from the middle of a wide sole to its edge
inline constexpr float kEdgeFrom = 0.6f, kEdgeTo = 0.85f; // sine of the roll: a foot on its edge has no sole on the ground
inline constexpr float kNearCm = 1.0f, kAirCm = 3.0f; // ball over its rest height: the turn opens at full speed / at kAirShare of it
inline constexpr float kAirShare = 0.05f;
inline constexpr float kGuessNearCm = 3.0f, kGuessFarCm = 6.0f; // ball under its rest height over the level: counts whole / not at all
inline constexpr float kGuessCloseDegPerSecond = 300.0f;
inline constexpr float kEaseSeconds = 0.2f;         // another angle (other shoes, switched off)
inline constexpr float kGroundFadeSeconds = 0.1f;   // traced ground that is lost turns into the level of the capsule
inline constexpr float kMaxStepSeconds = 0.1f;
inline constexpr double kGroundMaxAgeSeconds = 0.05;
inline constexpr double kNewViewSeconds = 0.25;     // without a pose for this long the next one starts a view

struct Body
{
    float ahead, aside; // rest forward axis of the left ToeBase in its own frame (x, y); the right foot has both negated
    float ballCm;       // height of the ToeBase origin with the foot flat on the ground
};
inline constexpr Body kBodies[2] = {{0.9954f, 0.0954f, 1.76f}, {0.9998f, 0.0202f, 2.32f}}; // woman, man

// ---- bones by name; ok = everything is there and hangs where it should
struct Bones
{
    static constexpr int32_t kMaxDepth = 16;
    uint32_t count = 0;                 // records a pose needs at least
    int32_t depth[2] = {};              // bones from the top of the skeleton to ToeBase
    int32_t chain[2][kMaxDepth] = {};   // left, right; top first, ToeBase last, Heel before it
    int32_t shadow[2] = {-1, -1};       // toe of the shadow skeleton (hangs on the shadow foot), -1 = the skeleton has none
    uint32_t ok = 0;

    int32_t Toe(int aSide) const { return chain[aSide][depth[aSide] - 1]; }
    int32_t Heel(int aSide) const { return chain[aSide][depth[aSide] - 2]; }
};

inline Bones FindBones(std::span<const uint64_t> aNameHashes, std::span<const int16_t> aParents)
{
    if (aNameHashes.empty() || aNameHashes.size() != aParents.size())
        return {};
    Bones b;
    bool ok = true;
    const auto find = [&](const char* aName, bool aOptional = false) {
        const uint64_t hash = integ::CNameHash(aName);
        int32_t at = -1;
        for (size_t i = 0; i < aNameHashes.size(); ++i)
            if (aNameHashes[i] == hash)
            {
                ok = ok && at < 0; // a name twice: not the expected skeleton
                at = static_cast<int32_t>(i);
            }
        ok = ok && (at >= 0 || aOptional);
        return at;
    };
    const auto parent = [&](int32_t aBone) { return aBone >= 0 ? int32_t(aParents[static_cast<size_t>(aBone)]) : -2; };
    constexpr const char* kNames[2][5] = {{"LeftFoot", "LeftHeel", "LeftToeBase", "shadow_LeftToeBase", "shadow_LeftFoot"},
                                          {"RightFoot", "RightHeel", "RightToeBase", "shadow_RightToeBase", "shadow_RightFoot"}};
    for (int s = 0; s < 2; ++s)
    {
        const int32_t foot = find(kNames[s][0]), heel = find(kNames[s][1]), toe = find(kNames[s][2]);
        b.shadow[s] = find(kNames[s][3], true);
        ok = ok && parent(toe) == heel && parent(heel) == foot && (b.shadow[s] < 0 || parent(b.shadow[s]) == find(kNames[s][4]));
        if (!ok)
            return {};
        int32_t up[Bones::kMaxDepth], n = 0;
        for (int32_t at = toe; at >= 0; at = parent(at))
        {
            if (n == Bones::kMaxDepth || static_cast<size_t>(at) >= aParents.size())
                return {};
            up[n++] = at;
            b.count = std::max(b.count, static_cast<uint32_t>(at) + 1);
        }
        b.depth[s] = n;
        for (int32_t i = 0; i < n; ++i)
            b.chain[s][i] = up[n - 1 - i];
        b.count = std::max(b.count, static_cast<uint32_t>(b.shadow[s] + 1));
    }
    b.ok = 1;
    return b;
}

// ---- pose records (12 floats per bone: position, rotation x y z w, scale; the drawn body keeps scale 1 at this stage)
inline Quat RotationOf(const float* aRecords, int32_t aBone)
{
    const float* r = aRecords + static_cast<size_t>(aBone) * 12 + 4;
    return {r[0], r[1], r[2], r[3]};
}
inline bool Usable(const Quat& q) { return math::IsFinite(q) && std::fabs(math::QuatDot(q, q) - 1.0f) < 0.01f; }

struct Toe
{
    Vec3 ball{}; // m, model space
    Quat rot{};  // model space
};
// The toe of one foot in model space, with aToe as its own rotation. False: a bone on the way is not finite or no rotation.
inline bool ModelToe(const float* aRecords, const Bones& aBones, int aSide, const Quat& aToe, Toe& aOut)
{
    Toe t;
    bool good = true;
    for (int32_t i = 0; i < aBones.depth[aSide]; ++i)
    {
        const int32_t bone = aBones.chain[aSide][i];
        const float* p = aRecords + static_cast<size_t>(bone) * 12;
        const Quat q = i + 1 == aBones.depth[aSide] ? aToe : RotationOf(aRecords, bone);
        good = good && Usable(q);
        t.ball = t.ball + math::QuatRotate(t.rot, Vec3{p[0], p[1], p[2]});
        t.rot = math::QuatMul(t.rot, q);
    }
    aOut = t;
    return good && math::IsFinite(t.ball) && math::IsFinite(t.rot);
}

// ---- ground
// The ground traced under a foot: height h at (x, y), unit normal. Model space of the drawn pose, metres, unscaled body.
struct Plane
{
    uint32_t known = 0; // 0 = nothing traced
    float x = 0.0f, y = 0.0f, h = 0.0f, nx = 0.0f, ny = 0.0f, nz = 1.0f;
};
struct Ground
{
    Vec3 n{0.0f, 0.0f, 1.0f};
    float height = 0.0f; // m, model z of the ground under the ball
};
inline bool Known(const Plane& f)
{
    return f.known != 0 && f.nz > 0.1f && math::IsFinite(Vec3{f.nx, f.ny, f.nz}) && math::IsFinite(Vec3{f.x, f.y, f.h});
}
// aShare: 1 = the plane, 0 = the level of the capsule, between them a mixture.
inline Ground GroundUnder(const Plane& aPlane, const Vec3& aBall, float aShare)
{
    const Plane& f = aPlane;
    Ground g;
    if (!(aShare > 0.0f) || !Known(f))
        return g;
    g.height = aShare * (f.h - (f.nx * (aBall.x - f.x) + f.ny * (aBall.y - f.y)) / f.nz);
    const Vec3 n = math::Lerp(g.n, Vec3{f.nx, f.ny, f.nz}, aShare);
    g.n = n * (1.0f / std::sqrt(math::Dot(n, n)));
    return g;
}

// ---- the law
struct Reading
{
    float pitch = 0.0f, roll = 0.0f, ballCm = 0.0f; // deg, sine, cm over the ground (along its normal)
};
inline Reading Read(int aBody, int aSide, const Toe& aToe, const Ground& aGround)
{
    const Body& b = kBodies[aBody];
    const float side = aSide == 0 ? 1.0f : -1.0f;
    const Vec3 ahead = math::QuatRotate(aToe.rot, Vec3{side * b.ahead, side * b.aside, 0.0f});
    Reading r;
    r.pitch = kRadToDeg * std::asin(std::clamp(math::Dot(ahead, aGround.n), -1.0f, 1.0f));
    r.roll = std::fabs(math::Dot(math::QuatRotate(aToe.rot, Vec3{0.0f, 0.0f, 1.0f}), aGround.n));
    r.ballCm = 100.0f * (aToe.ball.z - aGround.height) * aGround.n.z;
    return r;
}
// How far a ball under its rest height counts: whole over traced ground, over the level of the capsule only while it is near it.
inline float HeightShare(int aBody, const Reading& aReading, float aGroundShare)
{
    const float over = aReading.ballCm - kBodies[aBody].ballCm;
    const float guess = kMutation == 9 ? 1.0f : std::clamp((kGuessFarCm + over) / (kGuessFarCm - kGuessNearCm), 0.0f, 1.0f);
    return aGroundShare + (1.0f - aGroundShare) * guess;
}
inline float Goal(int aBody, const Reading& aReading, float aAngle, float aHeightShare)
{
    const float down = kMutation == 1 ? 0.0f : std::min(aReading.pitch, 0.0f);
    const float up = kMutation == 7 ? 0.0f : std::max(aReading.pitch - kRaisedDeg, 0.0f);
    const float roll = kMutation == 3 ? 0.0f : kRollCm * aReading.roll;
    const float height = kMutation == 2 ? 0.0f : std::min(aReading.ballCm - kBodies[aBody].ballCm - roll, 0.0f);
    const float edge = kMutation == 10 ? 1.0f : std::clamp((kEdgeTo - aReading.roll) / (kEdgeTo - kEdgeFrom), 0.0f, 1.0f);
    return std::clamp(aAngle + std::min(down + up + aHeightShare * kDegPerCm * height, 0.0f), 0.0f, edge * aAngle);
}
// Speed at which the turn opens, deg/s: with the ball near the ground at once, high over it hardly.
inline float Opening(int aBody, const Reading& aReading)
{
    const float over = aReading.ballCm - kBodies[aBody].ballCm;
    return kOpenDegPerSecond * (kMutation == 8 ? 1.0f : std::clamp((kAirCm - over) / (kAirCm - kNearCm), kAirShare, 1.0f));
}
inline float Step(float aLast, float aGoal, float aOpening, float aDt)
{
    return kMutation == 4 ? aGoal : std::min(aGoal, aLast + aOpening * std::clamp(aDt, 0.0f, kMaxStepSeconds));
}
// The toe turned down by aDeg about the axis across the foot.
inline Quat Turned(const Quat& aToe, float aDeg)
{
    const float half = (kMutation == 5 ? -0.5f : 0.5f) * aDeg * kDegToRad;
    return math::QuatMul(aToe, Quat{0.0f, 0.0f, -std::sin(half), std::cos(half)});
}

// ---- one drawn pose
struct Memory
{
    // what one foot held before and after the last write: a pose that comes back untouched starts again from what it held before
    struct Kept
    {
        float toeIn[4] = {}, toeOut[4] = {}, shadowIn[4] = {}, shadowOut[4] = {};
        bool any = false;
    };
    bool started = false;                        // false = the next pose starts a view: no easing, no limit
    float angle = 0.0f, target = 0.0f, rate = 0.0f; // deg, deg, deg/s: eased angle of the shoes
    Plane plane[2];                              // the last ground traced under each foot
    float groundShare[2] = {};                   // how far it counts, the rest is the level of the capsule
    float turn[2] = {};                          // deg
    Kept kept[2];
};
struct Result
{
    bool written = false, refused = false;
    Reading reading[2];
};

inline void StepAngle(Memory& aMemory, float aTarget, float aDt)
{
    Memory& m = aMemory;
    if (!m.started)
        m.angle = aTarget;
    if (aTarget != m.target)
        m.rate = std::fabs(aTarget - m.angle) / kEaseSeconds;
    m.target = aTarget;
    const float step = m.rate * aDt;
    m.angle = std::fabs(aTarget - m.angle) <= step ? aTarget : m.angle + (aTarget > m.angle ? step : -step);
}

// Turns both toes (and the toes of the shadow skeleton) of a pose. aAngle: what the shoes ask for now (0 = nothing, also when switched
// off). aPlanes: the ground traced under both feet for this moment, null when there is none. With a turn of 0 the records keep every bit.
inline Result Apply(float* aRecords, uint32_t aCount, const Bones& aBones, int aBody, float aAngle, const Plane* aPlanes, float aDt, Memory& aMemory)
{
    Memory& m = aMemory;
    Result out;
    if (!aBones.ok || !aRecords || aCount < aBones.count || aBody < 0 || aBody > 1)
    {
        out.refused = true;
        return out;
    }
    const auto rotation = [aRecords](int32_t aBone) { return aRecords + static_cast<size_t>(aBone) * 12 + 4; };
    constexpr size_t kBytes = sizeof(float) * 4;
    Toe toe[2];
    Quat own[2];
    bool again[2] = {}, good = true;
    for (int s = 0; s < 2; ++s)
    {
        own[s] = RotationOf(aRecords, aBones.Toe(s));
        again[s] = m.kept[s].any && std::memcmp(rotation(aBones.Toe(s)), m.kept[s].toeOut, kBytes) == 0;
        if (again[s])
            std::memcpy(&own[s], m.kept[s].toeIn, kBytes);
        good = ModelToe(aRecords, aBones, s, own[s], toe[s]) && good;
    }
    if (!good)
    {
        out.refused = true;
        return out;
    }

    const float dt = std::clamp(aDt, 0.0f, kMaxStepSeconds);
    StepAngle(m, aAngle, dt);
    for (int s = 0; s < 2; ++s)
    {
        const bool known = aPlanes && Known(aPlanes[s]);
        float& ground = m.groundShare[s];
        if (known)
            m.plane[s] = aPlanes[s], ground = 1.0f; // found again: at once, the foot may be landing on it
        else
            ground = !m.started ? 0.0f : kMutation == 6 ? ground : std::max(ground - dt / kGroundFadeSeconds, 0.0f);
        const Reading& now = out.reading[s] = Read(aBody, s, toe[s], GroundUnder(m.plane[s], toe[s].ball, ground));
        float goal = Goal(aBody, now, m.angle, HeightShare(aBody, now, ground));
        if (!known && kMutation != 9 && m.started) // a guess: what the height takes back comes with a limit, a toe that points down at once
            goal = std::clamp(m.turn[s] - kGuessCloseDegPerSecond * dt, goal, std::max(goal, Goal(aBody, now, m.angle, 0.0f)));
        m.turn[s] = m.started ? Step(m.turn[s], goal, Opening(aBody, now), dt) : goal;

        Memory::Kept& k = m.kept[s];
        float* const main = rotation(aBones.Toe(s));
        float* const shadow = aBones.shadow[s] >= 0 ? rotation(aBones.shadow[s]) : nullptr;
        const bool shadowAgain = again[s] && shadow && std::memcmp(shadow, k.shadowOut, kBytes) == 0;
        const auto below = [&](const Quat& aToe) { return math::QuatMul(RotationOf(aRecords, aBones.Heel(s)), aToe); }; // the shadow foot has no heel
        if (!(m.turn[s] > 0.0f))
        {
            if (again[s])
            {
                const Quat back = below(own[s]);
                std::memcpy(main, &own[s], kBytes);
                if (shadow)
                    std::memcpy(shadow, shadowAgain ? k.shadowIn : &back.x, kBytes);
                out.written = true;
            }
            k.any = false;
            continue;
        }
        const Quat turned = Turned(own[s], m.turn[s]);
        std::memcpy(k.toeIn, &own[s], kBytes);
        std::memcpy(k.toeOut, &turned, kBytes);
        std::memcpy(main, &turned, kBytes);
        if (shadow)
        {
            const Quat follow = below(turned);
            if (!shadowAgain)
                std::memcpy(k.shadowIn, shadow, kBytes);
            std::memcpy(k.shadowOut, &follow, kBytes);
            std::memcpy(shadow, &follow, kBytes);
        }
        k.any = true;
        out.written = true;
    }
    m.started = true;
    return out;
}
} // namespace utpp::mm::soleturn

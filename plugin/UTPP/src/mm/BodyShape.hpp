// Body shape of the third-person player (settings: body width, body depth, waist and body length, per cent): the last change of the local
// records before the game's forward kinematics. Header-only, no RED4ext / Windows types; the frame state and the guarded call are in
// BodyShapeRuntime.hpp.
//
// The sliders count from the base figure of both bodies (kBaseFigure, slimmer than the game's body), which belongs to the setting "Natural
// body proportions" (mm/BodyFigure.hpp g_own): total = base + slider, in per cent points of the game's body. With the setting off the base
// is 0 and the sliders count from the game's body. A total of 0 writes nothing.
//
// The kinematics multiply a bone's scale down the hierarchy, axis by axis and without shear (model scale = scale of the parent x own scale;
// position = parent + parent rotation x (parent scale x translation); rotations never see a scale). So a wanted MODEL scale per bone is
// written as wanted / wanted of the parent, multiplied into the scale the record already carries. Axes of the trunk, neck, thigh and calf:
// X along the bone, Y front to back, Z sideways. Wanted model scale for width w and depth d, g = sqrt(w d), half(x) = 1 + (x - 1) / 2:
//   Hips, Spine .. Spine3   (1, d, w); the waist acts on Spine (weight 0.8), Spine1 and Spine2 (1) and ends at Spine3
//   Neck, Neck1             (1, half d, half w)
//   clavicle                (its new length, g, g)
//   upper arm, forearm      (its new length, g, g), (its new length, half g, half g)
//   thigh, calf             (its new length, d, w), (its new length, half d, half w)
//   head, hands, feet and everything held                                                    1
//   skin helper bones       the scale of their bone turned into their own axes (BodyShapeHelpers.hpp)
// Every other bone under a scaled one (hand control chain, face, collar, cyberware parts) gets the inverse in scale and translation: it
// keeps its size and its place. A group that carries skin helpers follows its bone instead, so the helpers under it stay on the skin.
//
// Shoulder and hip joints move with the trunk by D; hands, feet and head keep their place and rotation in the model. The two segments of a
// limb share -D by their lengths (l1, l2 : l1/(l1+l2) of it on the first), each turns the shortest way and takes its new length into its X
// scale. The end point is exact by construction for any bone lengths and any reach; elbow and knee follow without a jump.
//
// Body length: the Root factor grows (BodyScale.hpp) while w and d are divided by the same number, so V gets taller, not wider.
#pragma once

#include "BodyShapeHelpers.hpp"
#include "GameIntegration.hpp" // CNameHash

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>

namespace utpp::mm::bodyshape
{
// ------------------------------------------------------------------------------------------------ settings

inline constexpr float kWaistDepthShare = 0.6f;                      // the waist changes front to back by this share of its sideways change
inline constexpr float kWaistWeight[3] = {0.8f, 1.0f, 1.0f};         // Spine, Spine1, Spine2
inline constexpr float kEaseSeconds = 0.25f;                         // a moved slider, the base figure switched on or off

// One body, per cent: the sliders, or their total with the base figure.
struct Sliders
{
    float width = 0.0f, depth = 0.0f, waist = 0.0f, length = 0.0f;
    bool operator==(const Sliders&) const = default;
    bool Neutral() const { return width == 0.0f && depth == 0.0f && waist == 0.0f && length == 0.0f; }
};
// What the sliders at 0 show, both bodies. The opposite values on the sliders are exactly the game's body.
inline constexpr Sliders kBaseFigure{-6.0f, -6.0f, -8.0f, 0.0f};

struct Range
{
    float min, max;
};
struct Ranges
{
    Range width, depth, waist, length;
};
// The totals against the game's body, one range for both bodies. At the narrow ends both still look natural in every garment: the width stops
// at the size of her head and hands against the shoulders, the waist at the cut of his closed jacket.
inline constexpr Ranges kTotals{{-10.0f, 6.0f}, {-12.0f, 6.0f}, {-12.0f, 6.0f}, {-3.0f, 3.0f}};
// The sliders: the same ends seen from the base figure.
constexpr Range FromBase(const Range& aTotal, float aBase) { return {aTotal.min - aBase, aTotal.max - aBase}; }
constexpr Ranges FromBase(const Ranges& aTotals)
{
    return {FromBase(aTotals.width, kBaseFigure.width), FromBase(aTotals.depth, kBaseFigure.depth), FromBase(aTotals.waist, kBaseFigure.waist),
            FromBase(aTotals.length, kBaseFigure.length)};
}
inline constexpr Ranges kSliderRanges = FromBase(kTotals); // width -4 .. 12, depth -6 .. 12, waist -4 .. 14, length -3 .. 3

// Common limit of combined sliders (relative change of one axis against the length of the body), narrower and wider apart: up to the inner
// value untouched, beyond it a soft knee that never passes the outer one. Every slider alone stays inside the inner value, on the base
// figure and on the game's body.
struct Limit
{
    float inner, outer;
};
struct Limits
{
    Limit narrower, wider;
};
inline constexpr Limits kTrunkLimits{{0.12f, 0.15f}, {0.06f, 0.09f}};  // width, depth
inline constexpr Limits kWaistLimits{{0.192f, 0.21f}, {0.08f, 0.13f}}; // the waist with width / depth on it

constexpr float Into(const Range& aRange, float aValue) { return std::clamp(aValue, aRange.min, aRange.max); }
constexpr Sliders Into(const Ranges& aRanges, const Sliders& aValue)
{
    return {Into(aRanges.width, aValue.width), Into(aRanges.depth, aValue.depth), Into(aRanges.waist, aValue.waist), Into(aRanges.length, aValue.length)};
}
// False = a value that is not a number; aOut is not changed then.
inline bool Clamped(const Sliders& aIn, Sliders& aOut)
{
    if (!std::isfinite(aIn.width) || !std::isfinite(aIn.depth) || !std::isfinite(aIn.waist) || !std::isfinite(aIn.length))
        return false;
    aOut = Into(kSliderRanges, aIn);
    return true;
}
// Total of one body. Without the base the upper part of a slider passes the largest total and stays there.
inline Sliders Total(const Sliders& aSliders, bool aBase)
{
    const Sliders base = aBase ? kBaseFigure : Sliders{};
    return Into(kTotals, {base.width + aSliders.width, base.depth + aSliders.depth, base.waist + aSliders.waist, base.length + aSliders.length});
}

// Factors of one frame: width and depth of the trunk (already divided by the length), the waist's own share on top of them, sideways and
// front to back, and the length for the Root bone.
struct Factors
{
    float width = 1.0f, depth = 1.0f, waistWidth = 1.0f, waistDepth = 1.0f, length = 1.0f;
    // The length counts: with width and depth of the same per cent the other four are exactly 1, and V is drawn longer only by this stage.
    bool Neutral() const { return width == 1.0f && depth == 1.0f && waistWidth == 1.0f && waistDepth == 1.0f && length == 1.0f; }
};
inline float SoftLimit(float aFactor, const Limits& aLimits)
{
    const float change = aFactor - 1.0f;
    const Limit& limit = change < 0.0f ? aLimits.narrower : aLimits.wider;
    const float over = std::fabs(change) - limit.inner;
    if (!(over > 0.0f))
        return aFactor;
    const float knee = limit.outer - limit.inner;
    return 1.0f + std::copysign(limit.inner + knee * std::tanh(over / knee), change);
}
// aTotal: Total(). aWeight: 1 = this shape, 0 = the game's (vehicles, a ragdoll).
inline Factors FactorsOf(const Sliders& aTotal, float aWeight)
{
    Factors f;
    if (aTotal.Neutral() || !(aWeight > 0.0f))
        return f;
    const float unit = 0.01f * std::min(aWeight, 1.0f);
    f.length = 1.0f + aTotal.length * unit;
    f.width = SoftLimit((1.0f + aTotal.width * unit) / f.length, kTrunkLimits);
    f.depth = SoftLimit((1.0f + aTotal.depth * unit) / f.length, kTrunkLimits);
    if (aTotal.waist != 0.0f)
    {
        const float s = 1.0f + aTotal.waist * unit;
        f.waistWidth = SoftLimit(f.width * s, kWaistLimits) / f.width;
        f.waistDepth = SoftLimit(f.depth * (1.0f + (s - 1.0f) * kWaistDepthShare), kWaistLimits) / f.depth;
    }
    return f;
}

// The total on its way: a moved slider or the switched base figure eases to the new value. Stepped on the game thread.
class Easing
{
public:
    void Reset() { *this = Easing{}; }
    // aAtOnce: the third-person view just opens (or is closed), nobody sees a change.
    const Sliders& Step(const Sliders& aTarget, float aDt, bool aAtOnce)
    {
        if (aAtOnce)
        {
            m_from = m_to = m_now = aTarget;
            m_time = kEaseSeconds;
            return m_now;
        }
        if (!(aTarget == m_to))
        {
            m_from = m_now;
            m_to = aTarget;
            m_time = 0.0f;
        }
        if (m_time < kEaseSeconds)
        {
            m_time += std::isfinite(aDt) ? std::clamp(aDt, 0.0f, 0.1f) : 0.0f;
            const float t = std::min(m_time / kEaseSeconds, 1.0f), k = t * t * (3.0f - 2.0f * t);
            if (t >= 1.0f)
                m_now = m_to;
            else
                m_now = {m_from.width + (m_to.width - m_from.width) * k, m_from.depth + (m_to.depth - m_from.depth) * k,
                         m_from.waist + (m_to.waist - m_from.waist) * k, m_from.length + (m_to.length - m_from.length) * k};
        }
        return m_now;
    }

private:
    Sliders m_from, m_to, m_now;
    float m_time = kEaseSeconds;
};

// ------------------------------------------------------------------------------------------------ rig

struct Core
{
    const char* name;
    int parent; // Segment, -1 = Root
};
inline constexpr Core kCore[kSegments] = {
    {"Hips", -1},
    {"Spine", kHips},
    {"Spine1", kSpine},
    {"Spine2", kSpine1},
    {"Spine3", kSpine2},
    {"Neck", kSpine3},
    {"Neck1", kNeck},
    {"Head", kNeck1},
    {"LeftShoulder", kSpine3},
    {"LeftArm", kLClavicle},
    {"LeftForeArm", kLUpperArm},
    {"LeftHand", kLForearm},
    {"RightShoulder", kSpine3},
    {"RightArm", kRClavicle},
    {"RightForeArm", kRUpperArm},
    {"RightHand", kRForearm},
    {"LeftUpLeg", kHips},
    {"LeftLeg", kLThigh},
    {"LeftFoot", kLCalf},
    {"RightUpLeg", kHips},
    {"RightLeg", kRThigh},
    {"RightFoot", kRCalf}};
// Head, hands and feet end at scale 1: nothing under them needs a record.
constexpr bool IsEnd(int aSegment)
{
    return aSegment == kHead || aSegment == kLHand || aSegment == kRHand || aSegment == kLFoot || aSegment == kRFoot;
}

inline constexpr int kMaxHeld = 96;
inline constexpr uint32_t kMinBones = 619; // the complete player rig; loading and preview rigs are smaller

enum class RigStatus : uint32_t
{
    Off,
    Ready,
    BadTable,      // empty tables, sizes differ, a parent that does not come before its child
    TooSmall,      // fewer bones than the player's rig
    MissingBone,   // a bone of the body or a skin helper is not there
    DoubleBone,    // one of their names is there twice
    WrongParent,   // the body's chain differs
    HelperElsewhere, // a skin helper does not hang under its bone
    TooManyBones,  // more bones to hold than the plan has room for
    Count
};
inline constexpr const char* kRigStatusNames[] = {"off",          "ready",        "bad table",        "too small",     "missing bone",
                                                  "double bone",  "wrong parent", "helper elsewhere", "too many bones"};
static_assert(sizeof(kRigStatusNames) / sizeof(kRigStatusNames[0]) == static_cast<size_t>(RigStatus::Count));

// Bone indices of one merged rig (base layout or one with cyberware / hair bones added): found by name when the rig is armed.
struct Plan
{
    RigStatus status = RigStatus::Off;
    uint32_t bones = 0; // bone count of the rig
    int32_t detail = -1; // refused: the segment (or kSegments + helper) it failed on
    int32_t held = 0;
    int16_t core[kSegments] = {};
    int16_t helper[kHelpers] = {};
    int16_t helperParent[kHelpers] = {}; // the scaled bone above it: a segment, or kSegments + an earlier helper
    int16_t heldBone[kMaxHeld] = {};
    int16_t heldParent[kMaxHeld] = {}; // Segment
};
static_assert(sizeof(Plan) % 4 == 0);

inline constexpr const char* HelperName(int aHelper)
{
    return aHelper < kAlignedCount ? kAlignedHelpers[aHelper].name : kTurnedHelpers[aHelper - kAlignedCount].name;
}
inline constexpr int HelperSegment(int aHelper)
{
    return aHelper < kAlignedCount ? kAlignedHelpers[aHelper].segment : kTurnedHelpers[aHelper - kAlignedCount].segment;
}

// Arm time only (looks every name up). Any difference to the expected skeleton refuses the whole rig: nothing is guessed.
inline Plan Resolve(std::span<const uint64_t> aNames, std::span<const int16_t> aParents)
{
    Plan p;
    const auto refuse = [&p](RigStatus aWhy, int aDetail) {
        Plan none;
        none.status = aWhy;
        none.detail = aDetail;
        return none;
    };
    const int n = static_cast<int>(aNames.size());
    if (aNames.empty() || aNames.size() != aParents.size() || aNames.size() > 32767)
        return refuse(RigStatus::BadTable, -1);
    if (aNames.size() < kMinBones)
        return refuse(RigStatus::TooSmall, -1);
    for (int i = 0; i < n; ++i)
        if (aParents[i] < -1 || aParents[i] >= i)
            return refuse(RigStatus::BadTable, -1);
    p.bones = static_cast<uint32_t>(n);
    // -2 = not there, -3 = there twice
    const auto find = [&](const char* aName) {
        const uint64_t h = integ::CNameHash(aName);
        int at = -2;
        for (int i = 0; i < n; ++i)
            if (aNames[i] == h)
            {
                if (at >= 0)
                    return -3;
                at = i;
            }
        return at;
    };
    constexpr size_t kMaxRig = 2048;
    if (aNames.size() > kMaxRig)
        return refuse(RigStatus::BadTable, -1);
    int16_t scaled[kMaxRig]; // -1 = no part of the stage, else segment or kSegments + helper
    bool follows[kMaxRig] = {}; // carries skin helpers: inherits the scale of the bone above
    std::fill_n(scaled, n, int16_t(-1));
    for (int s = 0; s < kSegments; ++s)
    {
        const int at = find(kCore[s].name);
        if (at < 0)
            return refuse(at == -3 ? RigStatus::DoubleBone : RigStatus::MissingBone, s);
        const int parent = aParents[at];
        if (kCore[s].parent >= 0 ? parent != p.core[kCore[s].parent] : (parent < 0 || aParents[parent] != -1))
            return refuse(RigStatus::WrongParent, s);
        p.core[s] = static_cast<int16_t>(at);
        scaled[at] = static_cast<int16_t>(s);
    }
    for (int h = 0; h < kHelpers; ++h)
    {
        const int at = find(HelperName(h));
        if (at < 0)
            return refuse(at == -3 ? RigStatus::DoubleBone : RigStatus::MissingBone, kSegments + h);
        p.helper[h] = static_cast<int16_t>(at);
        scaled[at] = static_cast<int16_t>(kSegments + h);
    }
    for (int h = 0; h < kHelpers; ++h)
    {
        int up = aParents[p.helper[h]];
        while (up >= 0 && scaled[up] < 0)
        {
            follows[up] = true;
            up = aParents[up];
        }
        const int above = up < 0 ? -1 : scaled[up];
        // under its own bone, directly or through a helper of the same bone that is worked out before it
        if (above < 0 || (above < kSegments ? above != HelperSegment(h) : above - kSegments >= h || HelperSegment(above - kSegments) != HelperSegment(h)))
            return refuse(RigStatus::HelperElsewhere, kSegments + h);
        p.helperParent[h] = static_cast<int16_t>(above);
    }
    for (int i = 0; i < n; ++i)
    {
        const int parent = aParents[i];
        if (scaled[i] >= 0 || follows[i] || parent < 0 || scaled[parent] < 0 || scaled[parent] >= kSegments || IsEnd(scaled[parent]))
            continue;
        if (p.held == kMaxHeld)
            return refuse(RigStatus::TooManyBones, scaled[parent]);
        p.heldBone[p.held] = static_cast<int16_t>(i);
        p.heldParent[p.held++] = scaled[parent];
    }
    p.status = RigStatus::Ready;
    return p;
}

// ------------------------------------------------------------------------------------------------ one pose

enum class Result : uint32_t
{
    Neutral,   // every factor 1: nothing read, nothing written
    Written,
    NotReady,  // no plan, no records or another bone count
    BadRecord, // a value of the pose cannot be used: nothing written
};

namespace detail
{
inline constexpr int kRecord = 12; // floats: position (4), rotation xyzw, scale (4)

struct V3
{
    float x = 0.0f, y = 0.0f, z = 0.0f;
};
struct Q4
{
    float x = 0.0f, y = 0.0f, z = 0.0f, w = 1.0f;
};
inline V3 operator+(const V3& a, const V3& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(const V3& a, const V3& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(const V3& a, float k) { return {a.x * k, a.y * k, a.z * k}; }
inline V3 operator*(const V3& a, const V3& b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }
inline V3 operator/(const V3& a, const V3& b) { return {a.x / b.x, a.y / b.y, a.z / b.z}; }
inline float Dot(const V3& a, const V3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline float Length(const V3& a) { return std::sqrt(Dot(a, a)); }
inline V3 Cross(const V3& a, const V3& b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline Q4 Conj(const Q4& q) { return {-q.x, -q.y, -q.z, q.w}; }
inline Q4 Mul(const Q4& a, const Q4& b)
{
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
inline V3 Rotate(const Q4& q, const V3& v)
{
    const V3 u{q.x, q.y, q.z}, c = Cross(u, v), t = c + c;
    return v + t * q.w + Cross(u, t);
}
// Broken input gives NaN; the check before the write finds it.
inline Q4 Normalized(const Q4& q)
{
    const float k = 1.0f / std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return {q.x * k, q.y * k, q.z * k, q.w * k};
}
// Shortest turn from a to b (lengths known).
inline Q4 Turn(const V3& a, const V3& b, float aLa, float aLb)
{
    const V3 c = Cross(a, b);
    return Normalized({c.x, c.y, c.z, aLa * aLb + Dot(a, b)});
}
inline V3 Position(const float* r) { return {r[0], r[1], r[2]}; }
inline Q4 Rotation(const float* r) { return Normalized({r[4], r[5], r[6], r[7]}); }
inline V3 Scale(const float* r) { return {r[8], r[9], r[10]}; }

// New records of the body's own bones, worked out completely before the first write.
struct Pose
{
    V3 model[kSegments]; // wanted model scale
    V3 position[kSegments];
    Q4 rotation[kSegments];
    uint32_t moved = 0, turned = 0; // segments with a new position / rotation
};

// One limb in the frame of the bone that carries it: aParent = rotation of the first bone's parent there, aShift = way of the first joint;
// the end keeps its place and rotation. aFirst / aSecond: the scales across the two bones (their X, the length, is set here).
inline void Limb(const float* const* aRec, int aA, const Q4& aParent, const V3& aShift, const V3& aFirst, const V3& aSecond, Pose& aOut)
{
    const int m = aA + 1, e = aA + 2;
    const Q4 ra = Mul(aParent, Rotation(aRec[aA])), rm = Mul(ra, Rotation(aRec[m])), re = Mul(rm, Rotation(aRec[e]));
    const V3 u = Rotate(ra, Position(aRec[m])), v = Rotate(rm, Position(aRec[e]));
    const float lu = Length(u), lv = Length(v), f = lu / (lu + lv);
    const V3 u2 = u - aShift * f, v2 = v - aShift * (1.0f - f);
    const float lu2 = Length(u2), lv2 = Length(v2);
    const Q4 ra2 = Mul(Turn(u, u2, lu, lu2), ra), rm2 = Mul(Turn(v, v2, lv, lv2), rm);
    aOut.model[aA] = {lu2 / lu, aFirst.y, aFirst.z};
    aOut.model[m] = {lv2 / lv, aSecond.y, aSecond.z};
    aOut.rotation[aA] = Mul(Conj(aParent), ra2);
    aOut.rotation[m] = Mul(Conj(ra2), rm2);
    aOut.rotation[e] = Mul(Conj(rm2), re);
    aOut.position[m] = Rotate(Conj(ra2), u2) / aOut.model[aA]; // the bone vector itself, also when it is not exactly along X
    aOut.position[e] = Rotate(Conj(rm2), v2) / aOut.model[m];
    aOut.turned |= 7u << aA;
    aOut.moved |= 6u << aA;
}
} // namespace detail

// Way of a point on an upper arm (aPoint, fixed in that bone's frame) from the pose as it is to the one that Apply draws, in the same frame:
// for a contact with the shoulder that is solved before the stage runs, while the hands and what they hold stay where they are. aArm: the
// records of the clavicle, the upper arm, the forearm and the hand. The spine bones lie along their X axis, so the chest's joint does not move.
inline detail::V3 ArmPointWay(const float* const (&aArm)[4], const detail::V3& aPoint, const Factors& aFactors)
{
    using namespace detail;
    if (aFactors.width == 1.0f && aFactors.depth == 1.0f)
        return {};
    const float g = std::sqrt(aFactors.width * aFactors.depth);
    const Q4 clavicle = Rotation(aArm[0]), before = Mul(clavicle, Rotation(aArm[1]));
    const V3 way = V3{0.0f, aFactors.depth - 1.0f, aFactors.width - 1.0f} * (Position(aArm[0]) + Rotate(clavicle, Position(aArm[1])));
    const float* rec[kSegments] = {};
    std::copy_n(aArm + 1, 3, rec + kRUpperArm);
    Pose out;
    Limb(rec, kRUpperArm, clavicle, way, {1.0f, g, g}, {1.0f, g, g}, out);
    return Rotate(Conj(before), way + Rotate(Mul(clavicle, out.rotation[kRUpperArm]), out.model[kRUpperArm] * aPoint)) - aPoint;
}

// Writes the shape into the local records of one pose (48 bytes per bone). aBody: 0 woman / 1 man (integ::KnownBody). Reads and writes only
// the bones of the plan, never Root; the fourth float of a position and of a scale is not touched. All or nothing.
inline Result Apply(float* aRecords, uint32_t aCount, const Plan& aPlan, const Factors& aFactors, int32_t aBody)
{
    using namespace detail;
    if (aFactors.Neutral())
        return Result::Neutral;
    if (!aRecords || aPlan.status != RigStatus::Ready || aCount != aPlan.bones || aBody < 0 || aBody > 1)
        return Result::NotReady;
    const float* rec[kSegments];
    for (int s = 0; s < kSegments; ++s)
    {
        rec[s] = aRecords + size_t(aPlan.core[s]) * kRecord;
        if (!IsEnd(s)) // a hidden or broken bone inside the body: the shape has no meaning
            for (int i = 8; i < 11; ++i)
                if (!(rec[s][i] >= 0.5f && rec[s][i] <= 2.0f))
                    return Result::BadRecord;
    }

    const float w = aFactors.width, d = aFactors.depth, g = std::sqrt(w * d);
    const auto half = [](float x) { return 1.0f + (x - 1.0f) * 0.5f; };
    const V3 one{1.0f, 1.0f, 1.0f}, trunk{1.0f, d, w};
    const bool limbs = w != 1.0f || d != 1.0f; // the waist alone moves no joint of a limb

    Pose out;
    for (V3& s : out.model)
        s = one;
    out.model[kHips] = out.model[kSpine3] = trunk;
    for (int i = 0; i < 3; ++i)
        out.model[kSpine + i] = {1.0f, d * (1.0f + (aFactors.waistDepth - 1.0f) * kWaistWeight[i]), w * (1.0f + (aFactors.waistWidth - 1.0f) * kWaistWeight[i])};
    out.model[kNeck] = out.model[kNeck1] = {1.0f, half(d), half(w)};

    // Way of the chest's own joint: 0 while the spine bones lie along their X axis (all known poses), kept exact for any other.
    V3 shift;
    for (int s = kSpine; s <= kSpine3; ++s)
    {
        const V3 way = shift + (out.model[s - 1] - one) * Position(rec[s]);
        shift = way.x == 0.0f && way.y == 0.0f && way.z == 0.0f ? V3{} : Rotate(Conj(Rotation(rec[s])), way);
    }
    // Neck and head keep their place.
    out.position[kNeck] = (Position(rec[kNeck]) - shift) / out.model[kSpine3];
    out.position[kNeck1] = Position(rec[kNeck1]) / out.model[kNeck];
    out.position[kHead] = Position(rec[kHead]) / out.model[kNeck1];
    out.moved |= 1u << kNeck | 1u << kNeck1 | 1u << kHead;

    if (limbs || shift.x != 0.0f || shift.y != 0.0f || shift.z != 0.0f)
    {
        const V3 arm{1.0f, g, g}, forearm{1.0f, half(g), half(g)}, calf{1.0f, half(d), half(w)};
        for (const int c : {int(kLClavicle), int(kRClavicle)})
        {
            // shoulder joint = the trunk's scale on its place in the chest; the clavicle takes the new length and direction
            const Q4 qc = Rotation(rec[c]);
            const V3 bone = Rotate(qc, Position(rec[c + 1])), bone2 = trunk * bone;
            const V3 way = (trunk - one) * (Position(rec[c]) + bone) + shift;
            out.model[c] = {Length(bone2) / Length(bone), g, g};
            out.position[c + 1] = Rotate(Conj(qc), bone2) / out.model[c];
            out.moved |= 1u << (c + 1);
            Limb(rec, c + 1, qc, way, arm, forearm, out);
        }
        for (const int t : {int(kLThigh), int(kRThigh)})
            Limb(rec, t, Q4{}, (trunk - one) * Position(rec[t]), trunk, calf, out);
    }

    // Everything is worked out before the first write; one value that is not finite refuses the pose.
    V3 inverse[kSegments], local[kSegments];
    float bad = 0.0f; // stays 0 for finite values, NaN else
    const auto check = [&bad](const V3& a) { bad += (a.x + a.y + a.z) * 0.0f; };
    for (int s = 0; s < kSegments; ++s)
    {
        inverse[s] = one / out.model[s];
        local[s] = Scale(rec[s]) * (kCore[s].parent < 0 ? out.model[s] : out.model[s] / out.model[kCore[s].parent]);
        check(local[s]);
        if (out.moved >> s & 1u)
            check(out.position[s]);
        if (out.turned >> s & 1u)
            bad += (out.rotation[s].x + out.rotation[s].y + out.rotation[s].z + out.rotation[s].w) * 0.0f;
    }
    V3 helperModel[kHelpers], helperLocal[kHelpers];
    for (int h = 0; h < kHelpers; ++h)
    {
        const V3& bone = out.model[HelperSegment(h)];
        if (h < kAlignedCount)
            helperModel[h] = bone;
        else
        {
            const float* a = kTurnedHelpers[h - kAlignedCount].share[aBody];
            const V3 c = bone - one;
            helperModel[h] = {1.0f + a[0] * c.x + a[1] * c.y + a[2] * c.z, 1.0f + a[3] * c.x + a[4] * c.y + a[5] * c.z,
                              1.0f + a[6] * c.x + a[7] * c.y + a[8] * c.z};
        }
        const int up = aPlan.helperParent[h];
        helperLocal[h] = Scale(aRecords + size_t(aPlan.helper[h]) * kRecord) * (helperModel[h] / (up < kSegments ? out.model[up] : helperModel[up - kSegments]));
        check(helperLocal[h]);
    }
    V3 heldPosition[kMaxHeld], heldScale[kMaxHeld];
    for (int i = 0; i < aPlan.held; ++i)
    {
        const float* r = aRecords + size_t(aPlan.heldBone[i]) * kRecord;
        const int up = aPlan.heldParent[i];
        const V3 p = Position(r);
        heldPosition[i] = (up == kSpine3 ? p - shift : p) * inverse[up];
        heldScale[i] = Scale(r) * inverse[up];
        check(heldPosition[i]);
        check(heldScale[i]);
    }
    if (bad != 0.0f)
        return Result::BadRecord;

    const auto put = [](float* aTo, const V3& a) { aTo[0] = a.x, aTo[1] = a.y, aTo[2] = a.z; };
    for (int s = 0; s < kSegments; ++s)
    {
        float* r = aRecords + size_t(aPlan.core[s]) * kRecord;
        if (out.moved >> s & 1u)
            put(r, out.position[s]);
        if (out.turned >> s & 1u)
        {
            const Q4 q = out.rotation[s];
            r[4] = q.x, r[5] = q.y, r[6] = q.z, r[7] = q.w;
        }
        put(r + 8, local[s]);
    }
    for (int h = 0; h < kHelpers; ++h)
        put(aRecords + size_t(aPlan.helper[h]) * kRecord + 8, helperLocal[h]);
    for (int i = 0; i < aPlan.held; ++i)
    {
        float* r = aRecords + size_t(aPlan.heldBone[i]) * kRecord;
        put(r, heldPosition[i]);
        put(r + 8, heldScale[i]);
    }
    return Result::Written;
}
} // namespace utpp::mm::bodyshape

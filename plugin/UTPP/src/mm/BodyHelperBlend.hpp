#pragma once
// Two helper programs of one wiring, blended by the bone lengths of the drawn skeleton. Pure: no I/O, no hooks, no allocation.
//
// The skin helpers of the female body exist for two sets of bone lengths: those of the player rig and those of her mesh
// (mm/BodyHelperAdmission.hpp Variant). A skeleton that has moved a share w of the way from the first to the second needs helpers in
// between. Both programs have the same nodes, operations and operands, so one evaluation of a program whose constants lie at w between
// the two is enough, and it follows w without a step; switching from one program to the other moves the skin by up to 2.5 cm in one frame.
// The share is read from the records that are being evaluated, never from a setting or a timer: it is then right for partly blended
// poses, for refused writes and for poses the game owns.
#include "BodyDeformerOffline.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>
#include <string_view>

namespace utpp::mm::helperblend
{
namespace d = deformoffline;

// ------------------------------------------------------------------------------------------------ constants of two programs

// The nodes and operations whose constants differ between two programs of the same wiring.
struct Plan
{
    uint32_t nodeCount = 0, opCount = 0;
    std::array<uint16_t, d::kMaxNodes> nodes{};
    std::array<uint16_t, d::kMaxOps> ops{};
    bool valid = false; // false: the programs can not be blended
};

inline bool SameBits(const d::Transform& a, const d::Transform& b) { return std::memcmp(&a, &b, sizeof a) == 0; }

// Bit k = parameter p[k] of the operation is a selector (a method, an axis mask, a register), not a quantity: it must be equal in both programs.
inline constexpr uint32_t SelectorParams(d::OpKind aKind)
{
    switch (aKind)
    {
    case d::OpKind::Set: return 1u;
    case d::OpKind::Limit: return 3u;
    case d::OpKind::SplineTrack: return 2u;
    default: return 0u;
    }
}

// Cold. An invalid plan when anything but a constant differs: counts, parents, kinds, operands, inputs, channels or a selector. The source
// handles only name the origin of an operation in its graph, so they are not compared.
inline Plan MakePlan(const d::Program& a, const d::Program& b)
{
    Plan p;
    if (a.nodeCount != b.nodeCount || a.opCount != b.opCount || a.nodeCount == 0 || a.nodeCount > d::kMaxNodes || a.opCount > d::kMaxOps)
        return p;
    for (uint32_t i = 0; i < a.nodeCount; ++i)
    {
        if (a.nodes[i].parent != b.nodes[i].parent || a.nodes[i].kind != b.nodes[i].kind)
            return p;
        if (!SameBits(a.nodes[i].refLocal, b.nodes[i].refLocal))
            p.nodes[p.nodeCount++] = static_cast<uint16_t>(i);
    }
    for (uint32_t i = 0; i < a.opCount; ++i)
    {
        const d::Op &x = a.ops[i], &y = b.ops[i];
        if (x.kind != y.kind || x.target != y.target || x.a != y.a || x.b != y.b || x.c != y.c || x.inputCount != y.inputCount ||
            x.channelCount != y.channelCount || x.inputCount > d::kMaxInputs || x.channelCount > d::kMaxChannels)
            return p;
        const uint32_t selectors = SelectorParams(x.kind);
        for (uint32_t k = 0; k < x.p.size(); ++k)
            if ((selectors >> k & 1u) && x.p[k] != y.p[k])
                return p;
        bool differs = std::memcmp(x.p.data(), y.p.data(), sizeof x.p) != 0 || std::memcmp(x.v.data(), y.v.data(), sizeof x.v) != 0 ||
                       !SameBits(x.x, y.x);
        for (uint32_t k = 0; k < x.inputCount; ++k)
        {
            if (x.inputs[k].node != y.inputs[k].node)
                return p;
            differs = differs || x.inputs[k].weight != y.inputs[k].weight;
        }
        for (uint32_t k = 0; k < x.channelCount; ++k)
        {
            const d::Channel &m = x.channels[k], &n = y.channels[k];
            if (m.target != n.target || m.parent != n.parent || m.kind != n.kind)
                return p;
            differs = differs || m.multiplier != n.multiplier;
        }
        if (differs)
            p.ops[p.opCount++] = static_cast<uint16_t>(i);
    }
    p.valid = true;
    return p;
}

inline float Mix(float a, float b, float w) { return a + (b - a) * w; }
inline d::Vec3 Mix(d::Vec3 a, d::Vec3 b, float w) { return {Mix(a.x, b.x, w), Mix(a.y, b.y, w), Mix(a.z, b.z, w)}; }
// Translation and scale linear; the rotation linear on the shorter way, normalised (the two are at most some degrees apart).
inline bool Mix(const d::Transform& a, const d::Transform& b, float w, d::Transform& aOut)
{
    aOut.t = Mix(a.t, b.t, w);
    aOut.s = Mix(a.s, b.s, w);
    const float s = d::detail::Dot(a.q, b.q) < 0.0f ? -1.0f : 1.0f;
    return d::detail::Normalize(d::Quat{Mix(a.q.x, b.q.x * s, w), Mix(a.q.y, b.q.y * s, w), Mix(a.q.z, b.q.z * s, w), Mix(a.q.w, b.q.w * s, w)},
                                aOut.q);
}

// aOut = the program at w between a (0) and b (1). aOut must be a copy of a, or an earlier result of the same plan: only the constants that
// differ are written. At 0 and 1 the result is not bit-equal to a and b (rotations are normalised again): use the programs themselves there.
// False on a degenerate rotation or a weight outside 0..1; aOut must then not be evaluated until a later call succeeds.
inline bool Blend(const Plan& aPlan, const d::Program& a, const d::Program& b, float w, d::Program& aOut)
{
    if (!aPlan.valid || !(w >= 0.0f && w <= 1.0f))
        return false;
    for (uint32_t i = 0; i < aPlan.nodeCount; ++i)
    {
        const uint16_t n = aPlan.nodes[i];
        if (!Mix(a.nodes[n].refLocal, b.nodes[n].refLocal, w, aOut.nodes[n].refLocal))
            return false;
    }
    for (uint32_t i = 0; i < aPlan.opCount; ++i)
    {
        const uint16_t n = aPlan.ops[i];
        const d::Op &x = a.ops[n], &y = b.ops[n];
        d::Op& o = aOut.ops[n];
        for (size_t k = 0; k < x.p.size(); ++k)
            o.p[k] = Mix(x.p[k], y.p[k], w);
        for (size_t k = 0; k < x.v.size(); ++k)
            o.v[k] = Mix(x.v[k], y.v[k], w);
        if (!Mix(x.x, y.x, w, o.x))
            return false;
        for (uint32_t k = 0; k < x.inputCount; ++k)
            o.inputs[k].weight = Mix(x.inputs[k].weight, y.inputs[k].weight, w);
        for (uint32_t k = 0; k < x.channelCount; ++k)
            o.channels[k].multiplier = Mix(x.channels[k].multiplier, y.channels[k].multiplier, w);
    }
    return true;
}

// ------------------------------------------------------------------------------------------------ weight

// The bones whose local translation length tells the share of the mesh lengths. Each has one length on every recorded frame of the female
// body, in the poses of the mod and of the game alike; the clavicle does not (the shoulder setting and the game's clips change it).
inline constexpr uint32_t kWeightBones = 4;
inline constexpr std::array<std::string_view, kWeightBones> kWeightBoneNames{"LeftForeArm", "RightForeArm", "LeftHand", "RightHand"};
inline constexpr float kMinLengthGapM = 0.005f; // m, rig and mesh length of a bone must differ by more than this to tell a share
inline constexpr float kEndBand = 1.0f / 128.0f; // a share this close to 0 or 1 is 0 or 1 (0.15 mm of a bone, about as much of the skin)
inline constexpr float kSteps = 256.0f;          // the share is rounded to this many steps (under 0.1 mm of skin each)

struct Lengths
{
    std::array<float, kWeightBones> rig{}, mesh{}; // m
    bool valid = false;
};

inline float Length(d::Vec3 a) { return std::sqrt(d::detail::Dot(a, a)); }

// Cold. The two lengths of every weight bone, from the reference pose of its core node in the two programs. aNames: name hash per node.
// aNodes receives the node of each bone. Invalid when a bone is missing or its two lengths are too close together.
template <class HashName>
inline Lengths ReadLengths(const d::Program& aRig, const d::Program& aMesh, std::span<const uint64_t> aNames, HashName aHash,
                           std::array<uint32_t, kWeightBones>& aNodes)
{
    Lengths out;
    if (aNames.size() != aRig.nodeCount || aRig.nodeCount != aMesh.nodeCount)
        return out;
    for (uint32_t k = 0; k < kWeightBones; ++k)
    {
        const uint64_t name = aHash(kWeightBoneNames[k]);
        uint32_t n = 0;
        while (n < aNames.size() && aNames[n] != name)
            ++n;
        if (n >= aNames.size() || aRig.nodes[n].kind != d::NodeKind::Core)
            return out;
        aNodes[k] = n;
        out.rig[k] = Length(aRig.nodes[n].refLocal.t);
        out.mesh[k] = Length(aMesh.nodes[n].refLocal.t);
        if (!(std::fabs(out.rig[k] - out.mesh[k]) > kMinLengthGapM))
            return out;
    }
    out.valid = true;
    return out;
}

// The share as it is used: the end bands are cut off and the rest is stretched over 0..1, so that lengths which carry float noise or a
// small deviation still give exactly 0 and exactly 1, with no step where a band begins. Then rounded to kSteps.
inline float SnapWeight(float aShare)
{
    if (!(aShare > kEndBand)) // also a share that is not a number
        return 0.0f;
    if (aShare >= 1.0f - kEndBand)
        return 1.0f;
    return std::round((aShare - kEndBand) / (1.0f - 2.0f * kEndBand) * kSteps) / kSteps;
}

// Share of the mesh lengths in four measured bone lengths (m, in the order of kWeightBoneNames). Each bone gives its own share; the lowest
// and the highest are dropped and the other two averaged. When a pose has moved all four alike this is that common share, and one bone
// that a clip or a correction stretches or squashes on its own does not change the result.
inline float WeightFromLengths(const Lengths& aLengths, const std::array<float, kWeightBones>& aMeasured)
{
    if (!aLengths.valid)
        return 0.0f;
    std::array<float, kWeightBones> share{};
    for (uint32_t k = 0; k < kWeightBones; ++k)
    {
        if (!d::detail::Finite(aMeasured[k]))
            return 0.0f;
        share[k] = std::clamp((aLengths.rig[k] - aMeasured[k]) / (aLengths.rig[k] - aLengths.mesh[k]), 0.0f, 1.0f);
    }
    std::sort(share.begin(), share.end());
    return SnapWeight(0.5f * (share[1] + share[2]));
}

// The same from local records (aStride floats per bone, translation first). aBones: record index of each weight bone. 0 when one is outside.
inline float WeightFromRecords(const Lengths& aLengths, const std::array<int32_t, kWeightBones>& aBones, std::span<const float> aRecords,
                               size_t aStride)
{
    if (!aLengths.valid)
        return 0.0f;
    std::array<float, kWeightBones> measured{};
    for (uint32_t k = 0; k < kWeightBones; ++k)
    {
        if (aBones[k] < 0 || (static_cast<size_t>(aBones[k]) + 1) * aStride > aRecords.size())
            return 0.0f;
        const float* t = aRecords.data() + static_cast<size_t>(aBones[k]) * aStride;
        measured[k] = Length({t[0], t[1], t[2]});
    }
    return WeightFromLengths(aLengths, measured);
}
} // namespace utpp::mm::helperblend

#pragma once
// Two helper programs of one wiring, blended by the bone lengths of the drawn skeleton. Pure: no I/O, no hooks, no allocation.
//
// The skin helpers of the female body exist for two sets of bone lengths: those of the player rig and those of her mesh
// (mm/BodyHelperAdmission.hpp Variant). A skeleton that has moved a share w of the way from the first to the second needs helpers in
// between. Both programs have the same nodes, operations and operands, so one evaluation of a program whose constants lie at w between
// the two is enough, and it follows w without a step; switching from one program to the other moves the skin by up to 2.5 cm in one frame.
// The share is read from the records that are being evaluated, never from a setting or a timer: it is then right for partly blended
// poses, for refused writes and for poses the game owns.
// The arms and the trunk can be apart: the game's vehicle exit clip has the player rig's clavicles, spine and neck under arms that keep
// the mesh's lengths. Each of the two parts therefore has a share, and every constant follows the part whose helpers use it. With the
// mesh's constants on the rig's clavicles the shoulder blade helpers go up to 14 cm away; with the rig's on short arms the forearm folds.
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

// Share of the mesh lengths, 0..1 each: in the arms (and everything below the trunk), and in the trunk with the clavicles.
struct Share
{
    float arms = 0.0f, trunk = 0.0f;
    bool operator==(const Share&) const = default;
};

// The nodes and operations whose constants differ between two programs of the same wiring, and which of them belong to the trunk.
struct Plan
{
    uint32_t nodeCount = 0, opCount = 0;
    std::array<uint16_t, d::kMaxNodes> nodes{};
    std::array<uint16_t, d::kMaxOps> ops{};
    std::array<bool, d::kMaxNodes> nodeOfTrunk{}; // of nodes[k]
    std::array<bool, d::kMaxOps> opOfTrunk{};     // of ops[k]
    bool valid = false; // false: the programs can not be blended
};

// Which constants of a program belong to the trunk: all that a result which reads the core node aTrunk is made of, also when the result of
// another part uses them too (the clavicle length in the start of the upper arm twist).
struct TrunkParts
{
    std::array<bool, d::kMaxNodes> nodes{}; // reference pose of the node
    std::array<bool, d::kMaxOps> ops{};
};

// Calls aNode for every node an operation reads and aTrack for the scalar register it reads.
template <class Node, class Track>
inline void ForEachRead(const d::Op& aOp, Node aNode, Track aTrack)
{
    for (const int32_t n : {aOp.a, aOp.b, aOp.c})
        if (n >= 0)
            aNode(static_cast<uint32_t>(n));
    for (uint32_t k = 0; k < aOp.inputCount; ++k)
        aNode(static_cast<uint32_t>(aOp.inputs[k].node));
    for (uint32_t k = 0; k < aOp.channelCount; ++k)
        aNode(static_cast<uint32_t>(aOp.channels[k].parent));
    if (aOp.kind == d::OpKind::SplineTrack)
        aTrack(static_cast<uint32_t>(aOp.p[1]));
}
// Calls aNode for every node an operation writes, or aTrack for its scalar register.
template <class Node, class Track>
inline void ForEachWrite(const d::Op& aOp, Node aNode, Track aTrack)
{
    if (aOp.kind == d::OpKind::TrackBounce)
        aTrack(static_cast<uint32_t>(aOp.target));
    else if (aOp.kind == d::OpKind::Bounce)
        for (uint32_t k = 0; k < aOp.channelCount; ++k)
            aNode(static_cast<uint32_t>(aOp.channels[k].target));
    else
        aNode(static_cast<uint32_t>(aOp.target));
}

// Cold; aProgram must have passed Validate. aTrunk below 0: nothing belongs to the trunk.
inline TrunkParts FindTrunkParts(const d::Program& aProgram, int32_t aTrunk)
{
    TrunkParts out;
    if (aTrunk < 0 || static_cast<uint32_t>(aTrunk) >= aProgram.nodeCount)
        return out;
    // forward: which results read the trunk
    std::array<bool, d::kMaxNodes> node{};
    std::array<bool, d::kMaxTracks> track{};
    for (uint32_t i = 0; i < aProgram.nodeCount; ++i)
    {
        const d::Node& n = aProgram.nodes[i];
        node[i] = n.kind == d::NodeKind::Core ? i == static_cast<uint32_t>(aTrunk) : n.kind == d::NodeKind::Reference && n.parent >= 0 && node[n.parent];
    }
    for (uint32_t i = 0; i < aProgram.opCount; ++i)
    {
        bool reads = false;
        ForEachRead(aProgram.ops[i], [&](uint32_t n) { reads = reads || node[n]; }, [&](uint32_t t) { reads = reads || track[t]; });
        ForEachWrite(aProgram.ops[i], [&](uint32_t n) { node[n] = node[n] || reads; }, [&](uint32_t t) { track[t] = track[t] || reads; });
    }
    // backward: everything those results are made of
    track.fill(false);
    for (uint32_t i = aProgram.opCount; i-- > 0;)
    {
        bool used = false;
        ForEachWrite(aProgram.ops[i], [&](uint32_t n) { used = used || node[n]; }, [&](uint32_t t) { used = used || track[t]; });
        if (!used)
            continue;
        out.ops[i] = true;
        ForEachRead(aProgram.ops[i], [&](uint32_t n) { node[n] = true; }, [&](uint32_t t) { track[t] = true; });
    }
    for (uint32_t i = aProgram.nodeCount; i-- > 0;)
    {
        const d::Node& n = aProgram.nodes[i];
        out.nodes[i] = node[i];
        if (node[i] && n.kind == d::NodeKind::Reference && n.parent >= 0)
            node[n.parent] = true;
    }
    return out;
}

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
// handles only name the origin of an operation in its graph, so they are not compared. aTrunk: the node of the core bone that carries the
// clavicles and the neck (below 0: every constant belongs to the arms).
inline Plan MakePlan(const d::Program& a, const d::Program& b, int32_t aTrunk = -1)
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
    const TrunkParts trunk = FindTrunkParts(a, aTrunk);
    for (uint32_t i = 0; i < p.nodeCount; ++i)
        p.nodeOfTrunk[i] = trunk.nodes[p.nodes[i]];
    for (uint32_t i = 0; i < p.opCount; ++i)
        p.opOfTrunk[i] = trunk.ops[p.ops[i]];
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

// aOut = the program at aShare between a (0) and b (1). aOut must be a copy of a, or an earlier result of the same plan: only the constants
// that differ are written. A part at 0 or 1 has the very constants of a or b.
// False on a degenerate rotation or a share outside 0..1; aOut must then not be evaluated until a later call succeeds.
inline bool Blend(const Plan& aPlan, const d::Program& a, const d::Program& b, const Share& aShare, d::Program& aOut)
{
    const auto inside = [](float w) { return w >= 0.0f && w <= 1.0f; };
    if (!aPlan.valid || !inside(aShare.arms) || !inside(aShare.trunk))
        return false;
    for (uint32_t i = 0; i < aPlan.nodeCount; ++i)
    {
        const uint16_t n = aPlan.nodes[i];
        const float w = aPlan.nodeOfTrunk[i] ? aShare.trunk : aShare.arms;
        if (w <= 0.0f || w >= 1.0f)
            aOut.nodes[n].refLocal = (w <= 0.0f ? a : b).nodes[n].refLocal;
        else if (!Mix(a.nodes[n].refLocal, b.nodes[n].refLocal, w, aOut.nodes[n].refLocal))
            return false;
    }
    for (uint32_t i = 0; i < aPlan.opCount; ++i)
    {
        const uint16_t n = aPlan.ops[i];
        const d::Op &x = a.ops[n], &y = b.ops[n];
        d::Op& o = aOut.ops[n];
        const float w = aPlan.opOfTrunk[i] ? aShare.trunk : aShare.arms;
        if (w <= 0.0f || w >= 1.0f)
        {
            o = w <= 0.0f ? x : y;
            continue;
        }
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
inline bool Blend(const Plan& aPlan, const d::Program& a, const d::Program& b, float w, d::Program& aOut)
{
    return Blend(aPlan, a, b, Share{w, w}, aOut);
}

// ------------------------------------------------------------------------------------------------ weight

// The bones whose local translation length tells the share of the mesh lengths: the first kWeightBones for the arms, the clavicles
// (translation of the upper arm) for the trunk. On the female body forearm and hand have two recorded lengths: the player rig's in the
// poses of the mod, and the mesh's in the game's outside-view vehicle clips and its own vault slide. The clavicle has the mesh's in the
// seat clips and the rig's in the clips before and after them; the shoulder settings change it as well (ShareFromRecords).
inline constexpr uint32_t kWeightBones = 4;
inline constexpr uint32_t kLengthBones = 6;
inline constexpr std::array<std::string_view, kLengthBones> kLengthBoneNames{"LeftForeArm", "RightForeArm", "LeftHand", "RightHand", "LeftArm", "RightArm"};
inline constexpr float kMinLengthGapM = 0.005f; // m, rig and mesh length of a bone must differ by more than this to tell a share
inline constexpr float kEndBand = 1.0f / 128.0f; // a share this close to 0 or 1 is 0 or 1 (0.15 mm of a bone, about as much of the skin)
inline constexpr float kSteps = 256.0f;          // the share is rounded to this many steps (under 0.1 mm of skin each)

struct Lengths
{
    std::array<float, kLengthBones> rig{}, mesh{}; // m, in the order of kLengthBoneNames
    bool valid = false;
};

inline float Length(d::Vec3 a) { return std::sqrt(d::detail::Dot(a, a)); }

// Cold. The two lengths of every length bone, from the reference pose of its core node in the two programs. aNames: name hash per node.
// aNodes receives the node of each bone. Invalid when a bone is missing or its two lengths are too close together.
template <class HashName>
inline Lengths ReadLengths(const d::Program& aRig, const d::Program& aMesh, std::span<const uint64_t> aNames, HashName aHash,
                           std::array<uint32_t, kLengthBones>& aNodes)
{
    Lengths out;
    if (aNames.size() != aRig.nodeCount || aRig.nodeCount != aMesh.nodeCount)
        return out;
    for (uint32_t k = 0; k < kLengthBones; ++k)
    {
        const uint64_t name = aHash(kLengthBoneNames[k]);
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

// Share of the mesh lengths in the four measured lengths of the arms (m, in the order of kLengthBoneNames). Each bone gives its own share;
// the lowest and the highest are dropped and the other two averaged. When a pose has moved all four alike this is that common share, and one bone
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

// What the stage that sets the lengths wants of the trunk in the same frame: its share, and what its shoulder slider adds to a clavicle at
// the full share.
struct TrunkStage
{
    float share = 0.0f, slider = 0.0f; // 0..1, m
};
// The slider is set in cm of the distance between the shoulder joints. 0.91: cosine of the clavicles against that line, as in that stage.
inline constexpr float ClavicleSlider(float aShoulderCm) { return aShoulderCm * 0.01f / 2.0f / 0.91f; }

// Share of the mesh lengths in the two measured clavicle lengths (m): the share of the longer one. While that stage is at work the way of a
// clavicle ends at the mesh's length plus the slider, also when the stage goes only a part of it (hands that would not reach their places).
inline float WeightFromClavicles(const Lengths& aLengths, const std::array<float, 2>& aMeasured, const TrunkStage& aStage)
{
    if (!aLengths.valid)
        return 0.0f;
    const float slider = aStage.share > 0.0f ? aStage.slider : 0.0f;
    float share = 1.0f;
    for (uint32_t k = 0; k < 2; ++k)
    {
        const float rig = aLengths.rig[kWeightBones + k], way = std::max(rig - aLengths.mesh[kWeightBones + k] - slider, kMinLengthGapM);
        if (!d::detail::Finite(aMeasured[k]) || !d::detail::Finite(way))
            return 0.0f;
        share = std::min(share, std::clamp((rig - aMeasured[k]) / way, 0.0f, 1.0f));
    }
    return SnapWeight(share);
}

// Both shares from local records (aStride floats per bone, translation first). aBones: record index of each length bone. 0 when one is
// outside. An older narrowing of the shoulders shortens the clavicles too, without being a share of the mesh lengths, so the trunk goes no
// further than the arms or that stage have gone.
inline Share ShareFromRecords(const Lengths& aLengths, const std::array<int32_t, kLengthBones>& aBones, std::span<const float> aRecords,
                              size_t aStride, const TrunkStage& aStage = {})
{
    if (!aLengths.valid)
        return {};
    std::array<float, kLengthBones> measured{};
    for (uint32_t k = 0; k < kLengthBones; ++k)
    {
        if (aBones[k] < 0 || (static_cast<size_t>(aBones[k]) + 1) * aStride > aRecords.size())
            return {};
        const float* t = aRecords.data() + static_cast<size_t>(aBones[k]) * aStride;
        measured[k] = Length({t[0], t[1], t[2]});
    }
    const float arms = WeightFromLengths(aLengths, {measured[0], measured[1], measured[2], measured[3]});
    const float trunk = WeightFromClavicles(aLengths, {measured[4], measured[5]}, aStage);
    return {arms, std::min(trunk, std::max(arms, SnapWeight(aStage.share)))};
}
} // namespace utpp::mm::helperblend

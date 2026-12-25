#pragma once
// Melee full pose. Header-only, no RED4ext / Windows types; unit-tested offline (tests/MeleePoseTest.cpp). Runtime glue:
// mm/MeleePose.cpp (FK detour, right after the MM blend, before the chest correction of mm/MeleeBase.hpp).
//
// While V stands and strikes, the game's graph supplies Hips, Spine and the legs from its own base pose, not from the melee clip it
// plays on the upper body. This layer recognises the playing clip frame from the key bones of the game pose (the same matcher as the
// chest correction, on a per-weapon section of a table loaded from a data file) and writes the clip's own lower body (Hips rotation and
// translation, Spine, both legs) time-synchronised with that clip:
//   * a clip clock: once locked on a clip it advances with the elapsed time at the table rate and is pulled softly toward the matched
//     time (the per-frame match time jitters by a fraction of a row; the hips must not), it re-locks (a short cross-fade) when the clip
//     changes or the match is more than kRelockRows away;
//   * a seam guard: when no row matches (the engine's one-frame reference pose at clip seams, a one-frame mismatch) the last written
//     lower pose is held for at most kHoldCalls calls, then the layer fades out;
//   * the weight is the full-body fade of the snapshot (1 - lowerScale: the existing standing gate and its 0.15 s fades, so starting
//     to move hands the legs back to locomotion on the same timeline as before) x the match gate (eases in / out) x the user switch.
// The chest correction keeps running as the fallback, scaled by (1 - the share of the playing clip this layer really writes: its weight
// x the part of a relock cross-fade already on the new time), so the two never stack and never leave a gap.
//
// Data file (little endian; tools/melee/melee_pose_table.py):
//   header 64 bytes: 'UTPPMPOS', u32 format (1), body, keyBones (13), lowerBones (8), weaponCount, clipCount, rowCount, fps, 0
//   weapons  weaponCount x { u64 anim variable CName hash, u32 firstClip, clipCount, firstRow, rowCount }
//   clips    clipCount   x { u32 firstRow, rowCount, char name[40] }
//   keys     rowCount x kRowInts int16   (meleebase row layout: 13 key locals + Spine3 model orientation)
//   lower    rowCount x kLowerInts int16 (8 local quaternions, kLowerNames order, then Hips local translation in mm, pad)
//   clipOf   rowCount x u8 (clip index inside its weapon section), padded to 4

#include <cmath>
#include <cstdint>
#include <cstring>
#include <span>
#include <string_view>
#include <vector>

#include "GameIntegration.hpp"
#include "KneeGuard.hpp"
#include "LegIk.hpp"
#include "MeleeBase.hpp"

namespace utpp::mm::meleepose
{
using aim::Xf;
using math::Quat;
using math::Vec3;
using meleebase::TableData;

inline constexpr int kLowerBones = 8;
inline constexpr int kLowerInts = kLowerBones * 4 + 4;
inline constexpr const char* kLowerNames[kLowerBones] = {"Hips", "Spine", "LeftUpLeg", "LeftLeg", "LeftFoot", "RightUpLeg", "RightLeg", "RightFoot"};
inline constexpr uint32_t kMaxWeapons = 32;
inline constexpr uint32_t kNameBytes = 40;
inline constexpr uint32_t kFormat = 1;

inline constexpr float kRowsPerSecondDefault = 30.0f;
inline constexpr float kPullHz = 12.0f;         // the clip clock follows the matched time with this rate (time constant 83 ms) ...
inline constexpr float kRateGain = 0.5f;        // ... and its rate with this share of the squared position gain
inline constexpr float kRelockBlendSeconds = 0.1f; // a relock (another clip / a jump in time) cross-fades the lower body over this time
inline constexpr float kClockToleranceDeg = 1.5f; // the locked clip at the clock's time is kept while it is at most this much worse than the best row
inline constexpr float kRelockRows = 3.0f;      // a matched time further than this from the clock re-locks it (a restart / jump inside a clip)
inline constexpr int kHoldCalls = 2;            // a lost match holds the last lower pose for at most this many calls
inline constexpr float kGateRiseSeconds = 0.12f; // match gate ease in ...
inline constexpr float kGateFallSeconds = 0.15f; // ... and out (after the hold)
inline constexpr float kMaxDt = 0.1f;
inline constexpr float kVariantToleranceDeg = 1.5f; // a fresh lock on a _hit / _deflect clip takes its base clip while that explains the pose within this
inline constexpr float kStillDegPerSec = 25.0f;     // held states: the upper body counts as still below this key speed (rms, smoothed) ...
inline constexpr float kStillSmoothSeconds = 0.08f; // ... smoothed with this time constant; while still, the clip clock stands

// ------------------------------------------------------------------------------------------------ data file

struct Weapon
{
    uint64_t hash = 0;
    uint32_t firstClip = 0, clipCount = 0, firstRow = 0, rowCount = 0;
    TableData table{};
};

// Parsed view of one body's data file. Owns the bytes; the TableData of every weapon points into them.
struct PoseTables
{
    bool ok = false;
    uint32_t body = 0;
    float rowsPerSecond = kRowsPerSecondDefault;
    uint32_t rowCount = 0;
    std::vector<uint8_t> bytes;
    std::vector<Weapon> weapons;
    std::vector<const char*> clipNames; // global clip index -> name
    std::vector<uint32_t> clipFirstRow, clipRowCount;
    std::vector<int32_t> baseOf; // global clip index -> its base clip ("x_hit" / "x_deflect" -> "x" of the same weapon), -1 = none
    const int16_t* keys = nullptr;
    const int16_t* lower = nullptr;
    const uint8_t* clipOf = nullptr;

    const Weapon* Find(uint64_t aHash) const
    {
        for (const Weapon& w : weapons)
            if (w.hash == aHash)
                return &w;
        return nullptr;
    }
};

template <class T> inline T ReadLe(const uint8_t* aP)
{
    T v;
    std::memcpy(&v, aP, sizeof(T));
    return v;
}

// Parses (and validates) a data file. Fail closed: ok = false for anything inconsistent.
inline bool ParseTables(std::vector<uint8_t> aBytes, PoseTables& aOut)
{
    aOut = PoseTables{};
    aOut.bytes = std::move(aBytes);
    const std::vector<uint8_t>& b = aOut.bytes;
    if (b.size() < 64 || std::memcmp(b.data(), "UTPPMPOS", 8) != 0)
        return false;
    const uint32_t format = ReadLe<uint32_t>(&b[8]), body = ReadLe<uint32_t>(&b[12]), nKeys = ReadLe<uint32_t>(&b[16]),
                   nLower = ReadLe<uint32_t>(&b[20]), nW = ReadLe<uint32_t>(&b[24]), nC = ReadLe<uint32_t>(&b[28]),
                   nR = ReadLe<uint32_t>(&b[32]), fps = ReadLe<uint32_t>(&b[36]);
    if (format != kFormat || body > 1 || nKeys != uint32_t(meleebase::kKeyBones) || nLower != uint32_t(kLowerBones) || nW == 0 ||
        nW > kMaxWeapons || nC == 0 || nC > 65535 || nR == 0 || nR > (1u << 22) || fps < 10 || fps > 120)
        return false;
    const size_t offW = 64, offC = offW + size_t(nW) * 24, offK = offC + size_t(nC) * (8 + kNameBytes);
    const size_t offL = offK + size_t(nR) * meleebase::kRowInts * 2, offO = offL + size_t(nR) * kLowerInts * 2, end = offO + nR;
    if (b.size() < end || (offK % 2) != 0)
        return false;
    aOut.body = body;
    aOut.rowsPerSecond = float(fps);
    aOut.rowCount = nR;
    aOut.keys = reinterpret_cast<const int16_t*>(b.data() + offK);
    aOut.lower = reinterpret_cast<const int16_t*>(b.data() + offL);
    aOut.clipOf = b.data() + offO;
    aOut.clipNames.resize(nC);
    aOut.clipFirstRow.resize(nC);
    aOut.clipRowCount.resize(nC);
    for (uint32_t c = 0; c < nC; ++c)
    {
        const uint8_t* p = b.data() + offC + size_t(c) * (8 + kNameBytes);
        aOut.clipFirstRow[c] = ReadLe<uint32_t>(p);
        aOut.clipRowCount[c] = ReadLe<uint32_t>(p + 4);
        if (p[8 + kNameBytes - 1] != 0 || aOut.clipRowCount[c] == 0 || uint64_t(aOut.clipFirstRow[c]) + aOut.clipRowCount[c] > nR)
            return false;
        aOut.clipNames[c] = reinterpret_cast<const char*>(p + 8);
    }
    uint32_t rowsSeen = 0, clipsSeen = 0;
    for (uint32_t i = 0; i < nW; ++i)
    {
        const uint8_t* p = b.data() + offW + size_t(i) * 24;
        Weapon w;
        w.hash = ReadLe<uint64_t>(p);
        w.firstClip = ReadLe<uint32_t>(p + 8);
        w.clipCount = ReadLe<uint32_t>(p + 12);
        w.firstRow = ReadLe<uint32_t>(p + 16);
        w.rowCount = ReadLe<uint32_t>(p + 20);
        // sections are consecutive, non-empty, at most 255 clips (u8 clip index), and every clip's rows lie inside its section
        if (w.hash == 0 || w.firstClip != clipsSeen || w.firstRow != rowsSeen || w.clipCount == 0 || w.clipCount > 255 || w.rowCount == 0)
            return false;
        uint32_t r = w.firstRow;
        for (uint32_t c = 0; c < w.clipCount; ++c)
        {
            const uint32_t gc = w.firstClip + c;
            if (gc >= nC || aOut.clipFirstRow[gc] != r)
                return false;
            for (uint32_t k = 0; k < aOut.clipRowCount[gc]; ++k)
                if (aOut.clipOf[r + k] != c)
                    return false;
            r += aOut.clipRowCount[gc];
        }
        if (r != w.firstRow + w.rowCount)
            return false;
        rowsSeen = r;
        clipsSeen += w.clipCount;
        aOut.weapons.push_back(w);
    }
    if (rowsSeen != nR || clipsSeen != nC)
        return false;
    aOut.baseOf.assign(nC, -1);
    for (const Weapon& w : aOut.weapons)
        for (uint32_t c = w.firstClip; c < w.firstClip + w.clipCount; ++c)
        {
            const std::string_view n(aOut.clipNames[c]);
            for (const std::string_view suffix : {std::string_view("_hit"), std::string_view("_deflect")})
            {
                if (n.size() <= suffix.size() || n.substr(n.size() - suffix.size()) != suffix)
                    continue;
                const std::string_view base = n.substr(0, n.size() - suffix.size());
                for (uint32_t bc = w.firstClip; bc < w.firstClip + w.clipCount; ++bc)
                    if (std::string_view(aOut.clipNames[bc]) == base)
                        aOut.baseOf[c] = int32_t(bc);
            }
        }
    for (Weapon& w : aOut.weapons)
        w.table = TableData{aOut.keys + size_t(w.firstRow) * meleebase::kRowInts, w.rowCount, aOut.clipOf + w.firstRow, w.clipCount,
                            aOut.clipNames.data() + w.firstClip};
    for (uint32_t r = 0; r < nR * uint32_t(kLowerInts); ++r)
        if (r % kLowerInts == kLowerBones * 4 + 3 && aOut.lower[r] != 0)
            return false; // pad
    aOut.ok = true;
    return true;
}

// ------------------------------------------------------------------------------------------------ rig

inline constexpr int kMaxHipsAncestors = 4;

struct LowerRig
{
    int32_t bone[kLowerBones];
    int32_t anc[kMaxHipsAncestors]; // ancestors of Hips, root first (their locals give the frame the Hips translation is in)
    int32_t ancCount = 0;
    uint32_t ok = 0;
    LowerRig()
    {
        for (int32_t& b : bone)
            b = -1;
        for (int32_t& a : anc)
            a = -1;
    }
};

// Resolves the lower-body bones by name (game CName hash). Fail closed: a missing name or a non-tree parent order -> ok = 0.
inline LowerRig ResolveLowerRig(std::span<const uint64_t> aHashes, std::span<const int16_t> aParents)
{
    LowerRig r;
    if (aHashes.empty() || aParents.size() != aHashes.size())
        return r;
    for (int k = 0; k < kLowerBones; ++k)
    {
        const uint64_t h = integ::CNameHash(kLowerNames[k]);
        for (size_t i = 0; i < aHashes.size(); ++i)
            if (aHashes[i] == h)
            {
                r.bone[k] = int32_t(i);
                break;
            }
        if (r.bone[k] < 0)
            return LowerRig{};
    }
    // the same parents as the clip rig: Spine, UpLegs under Hips, Leg under UpLeg, Foot under Leg
    const int32_t* b = r.bone;
    if (aParents[size_t(b[1])] != b[0] || aParents[size_t(b[2])] != b[0] || aParents[size_t(b[5])] != b[0] || aParents[size_t(b[3])] != b[2] ||
        aParents[size_t(b[4])] != b[3] || aParents[size_t(b[6])] != b[5] || aParents[size_t(b[7])] != b[6])
        return LowerRig{};
    // ancestors of Hips (at most kMaxHipsAncestors; a longer chain or an index out of range fails closed)
    int32_t chain[kMaxHipsAncestors];
    int32_t n = 0;
    for (int32_t p = aParents[size_t(b[0])]; p >= 0; p = aParents[size_t(p)])
    {
        if (n >= kMaxHipsAncestors || size_t(p) >= aParents.size())
            return LowerRig{};
        chain[n++] = p;
    }
    for (int32_t i = 0; i < n; ++i)
        r.anc[i] = chain[n - 1 - i];
    r.ancCount = n;
    r.ok = 1;
    return r;
}

// ------------------------------------------------------------------------------------------------ lower pose sample

struct LowerPose
{
    Quat q[kLowerBones];
    Vec3 hips{};
};

inline LowerPose RowPose(const PoseTables& aT, uint32_t aRow)
{
    LowerPose p;
    const int16_t* r = aT.lower + size_t(aRow) * kLowerInts;
    for (int k = 0; k < kLowerBones; ++k)
        p.q[k] = math::QuatNormalize(meleebase::DecodeQuat(r + k * 4));
    p.hips = Vec3{float(r[kLowerBones * 4]) * 0.001f, float(r[kLowerBones * 4 + 1]) * 0.001f, float(r[kLowerBones * 4 + 2]) * 0.001f};
    return p;
}

inline LowerPose LerpPose(const LowerPose& aA, const LowerPose& aB, float aT)
{
    LowerPose p;
    for (int k = 0; k < kLowerBones; ++k)
        p.q[k] = math::QuatNlerpShortest(aA.q[k], aB.q[k], aT);
    p.hips = aA.hips + (aB.hips - aA.hips) * aT;
    return p;
}

// Relock cross-fade as a decaying offset: the clip as it plays (aClip) plus aK (1 -> 0) of the difference the relock found between the pose
// written before it (aFrom) and the clip at the relock (aBase). Equal to aFrom at the relock; the clip's own motion passes through at once
// (blending toward a frozen aFrom would add the clip's motion since the relock to the catch-up).
inline LowerPose CarryOffset(const LowerPose& aFrom, const LowerPose& aBase, const LowerPose& aClip, float aK)
{
    LowerPose p;
    const Quat id{0.0f, 0.0f, 0.0f, 1.0f};
    for (int k = 0; k < kLowerBones; ++k)
    {
        const Quat d = math::QuatNormalize(math::QuatMul(aFrom.q[k], math::QuatInv(math::QuatNormalize(aBase.q[k]))));
        p.q[k] = math::QuatNormalize(math::QuatMul(math::QuatNlerpShortest(id, d, aK), aClip.q[k]));
    }
    p.hips = aClip.hips + (aFrom.hips - aBase.hips) * aK;
    return p;
}

// Pose of the clip at a fractional row (absolute row index of the file), clamped to the clip's rows.
inline LowerPose SamplePose(const PoseTables& aT, uint32_t aClip, float aRow)
{
    const float first = float(aT.clipFirstRow[aClip]), last = first + float(aT.clipRowCount[aClip] - 1);
    const float p = aRow < first ? first : (aRow > last ? last : aRow);
    const uint32_t i0 = uint32_t(p);
    const uint32_t i1 = float(i0) + 1.0f <= last ? i0 + 1 : i0;
    return LerpPose(RowPose(aT, i0), RowPose(aT, i1), p - float(i0));
}

// rms angle (deg) of the motion keys of the live pose against the clip interpolated at the matched time (between the nearest row
// and its better neighbour): the engine plays 60 fps between the 30 fps rows, so the distance to the nearest row alone reads 6..9 deg
// in a fast strike although the pose is exactly on the clip
inline float PolylineRmsDeg(const TableData& aT, const meleebase::Match& aM, const Quat* aKey)
{
    const int16_t* r0 = aT.frames + size_t(aM.frame) * meleebase::kRowInts;
    const int16_t* r1 = aM.neighbour >= 0 ? aT.frames + size_t(aM.neighbour) * meleebase::kRowInts : r0;
    float sum = 0.0f;
    for (int k = 0; k < meleebase::kMotionKeys; ++k)
    {
        const Quat q = math::QuatNlerpShortest(math::QuatNormalize(meleebase::DecodeQuat(r0 + k * 4)),
                                               math::QuatNormalize(meleebase::DecodeQuat(r1 + k * 4)), aM.t);
        const float d = std::fabs(math::QuatDot(q, math::QuatNormalize(aKey[k])));
        sum += 1.0f - (d > 1.0f ? 1.0f : d);
    }
    return std::sqrt(8.0f * sum / float(meleebase::kMotionKeys)) * meleebase::kRadToDeg;
}

// rms angle (deg) of the motion keys of the live pose against the table at a fractional row (rows of one clip, row-local index of aT)
inline float RowRmsDeg(const TableData& aT, float aRow, const Quat* aKey)
{
    const uint32_t i0 = aRow <= 0.0f ? 0u : uint32_t(aRow);
    const uint32_t i1 = (i0 + 1 < aT.frameCount && aT.clipOfFrame[i0 + 1] == aT.clipOfFrame[i0]) ? i0 + 1 : i0;
    if (i0 >= aT.frameCount)
        return 1e9f;
    meleebase::Match m;
    m.frame = int32_t(i0);
    m.neighbour = int32_t(i1);
    m.t = aim::Clampf(aRow - float(i0), 0.0f, 1.0f);
    return PolylineRmsDeg(aT, m, aKey);
}

// ------------------------------------------------------------------------------------------------ state

struct State
{
    int32_t clip = -1;     // global clip index the clock is locked on (-1 = none)
    float row = 0.0f;      // clock: absolute fractional row
    float rate = 0.0f;     // clock rate (rows per second)
    int32_t hint = -1;     // sticky row hint of the matcher (row inside the weapon section)
    uint64_t weapon = 0;   // hash of the weapon section the state belongs to
    float gate = 0.0f;
    int lost = 0;          // calls since the last match
    int weak = 0;          // consecutive calls whose match was weaker than the gate
    bool havePose = false;
    LowerPose out{};       // last pose returned (held across a lost match)
    LowerPose from{};      // pose the relock cross-fade starts from
    LowerPose fromClip{};  // the clip at the relock (the cross-fade carries from - fromClip and lets it decay)
    float xfade = 1.0f;    // relock cross-fade progress (1 = done)
    float heldTime = 0.0f; // seconds of lost calls since the last match (the clock did not advance meanwhile)
    Quat prevKey[meleebase::kMotionKeys]{}; // motion keys of the previous call (upper body speed)
    bool havePrevKey = false;
    float keySpeed = 0.0f; // smoothed rms angular speed of the motion keys (deg/s)
};

struct StepInfo
{
    bool matched = false, held = false, relocked = false;
    bool toBase = false; // a fresh lock took the base clip instead of its _hit / _deflect variant
    bool frozen = false; // held state with a still upper body: the clip clock stood
    int32_t clip = -1;
    float matchRow = 0.0f, clockRow = 0.0f, rmsDeg = 0.0f, conf = 0.0f, gate = 0.0f, weight = 0.0f;
    // share of the locked clip's own pose in the returned pose (1 - the part still crossing from the previous pose after a relock): the
    // chest correction covers the rest (weight x clipShare is what the layer really writes of the clip the upper body plays)
    float clipShare = 1.0f;
};

// Advances the state by one FK call. aKey = key bone locals of the game pose (kKeyNames order); aWeapon = the drawn weapon's section
// (null: nothing matches, the layer fades out). Returns the share (0..1) with which the clip's lower body is to be written; aPose
// receives that pose. aShare = full-body fade x user switch (0 = the layer is off: the state resets). aHoldState = the melee weapon is
// in a held state (hold, charged hold, block, targeting, deflect): while its upper body is still the clip clock stands (the legs stop with it).
// aPreferBase = a fresh lock on a _hit / _deflect clip takes its base clip while that explains the pose within kVariantToleranceDeg
// (false: the matched clip as it is).
inline float Step(State& aS, const PoseTables& aT, const Weapon* aWeapon, const Quat* aKey, float aShare, float aDt, LowerPose& aPose,
                  StepInfo* aInfo = nullptr, bool aHoldState = false, bool aPreferBase = true)
{
    StepInfo info;
    const float dt = (std::isfinite(aDt) && aDt > 0.0f) ? (aDt > kMaxDt ? kMaxDt : aDt) : 0.0f;
    const float share = std::isfinite(aShare) ? aim::Clampf(aShare, 0.0f, 1.0f) : 0.0f;
    if (!(share > 0.0f) || !aT.ok)
    {
        aS = State{};
        if (aInfo)
            *aInfo = info;
        return 0.0f;
    }
    if (!aWeapon || aWeapon->hash != aS.weapon)
    {
        // another weapon: a new section, the clock and the hint start over (the gate keeps easing)
        aS.clip = -1;
        aS.hint = -1;
        aS.weapon = aWeapon ? aWeapon->hash : 0;
    }
    // upper body speed: rms angle of the motion keys against the previous call, smoothed
    if (aKey)
    {
        if (aS.havePrevKey && dt > 0.0f)
        {
            float sum = 0.0f;
            for (int k = 0; k < meleebase::kMotionKeys; ++k)
            {
                const float d = std::fabs(math::QuatDot(math::QuatNormalize(aKey[k]), aS.prevKey[k]));
                sum += 1.0f - (d > 1.0f ? 1.0f : d);
            }
            const float v = std::sqrt(8.0f * sum / float(meleebase::kMotionKeys)) * meleebase::kRadToDeg / dt;
            aS.keySpeed += (v - aS.keySpeed) * (1.0f - std::exp(-dt / kStillSmoothSeconds));
        }
        else if (!aS.havePrevKey)
            aS.keySpeed = 1e3f; // unknown speed: not still
        for (int k = 0; k < meleebase::kMotionKeys; ++k)
            aS.prevKey[k] = math::QuatNormalize(aKey[k]);
        aS.havePrevKey = true;
    }
    else
        aS.havePrevKey = false;
    const bool frozen = aHoldState && aS.havePrevKey && aS.keySpeed < kStillDegPerSec && aS.clip >= 0;
    const float rateEff = frozen ? 0.0f : aS.rate;
    info.frozen = frozen;
    meleebase::Match m;
    float conf = 0.0f;
    float predicted = -1.0f; // >= 0: the locked clip's predicted row was kept
    int32_t hint = -1;
    if (aWeapon && aKey && meleebase::FindMatch(aWeapon->table, aKey, aS.hint, m) && m.ok)
    {
        hint = m.frame;
        info.rmsDeg = PolylineRmsDeg(aWeapon->table, m, aKey);
        // the locked clip at the clock's predicted time explains the pose as well (within kClockToleranceDeg): keep it. The upper body
        // of a strike is often still while the legs move on (recovery, held guard), and sibling clips share their first frames; the
        // nearest row alone would then jump the lower body to another time or another clip
        if (aS.clip >= 0 && dt > 0.0f && uint32_t(aS.clip) >= aWeapon->firstClip && uint32_t(aS.clip) < aWeapon->firstClip + aWeapon->clipCount)
        {
            const float first = float(aT.clipFirstRow[uint32_t(aS.clip)]), last = first + float(aT.clipRowCount[uint32_t(aS.clip)] - 1);
            const float pred = aim::Clampf(aS.row + rateEff * (dt + aS.heldTime), first, last);
            const float rmsPred = RowRmsDeg(aWeapon->table, pred - float(aWeapon->firstRow), aKey);
            if (rmsPred <= info.rmsDeg + kClockToleranceDeg && rmsPred <= meleebase::kConfFullDeg)
            {
                m.clip = uint32_t(aS.clip) - aWeapon->firstClip;
                m.frame = int32_t(pred - float(aWeapon->firstRow) + 0.5f);
                m.neighbour = -1;
                m.t = 0.0f;
                predicted = pred;
                info.rmsDeg = rmsPred;
                hint = m.frame;
            }
        }
        conf = meleebase::Confidence(info.rmsDeg);
    }
    if (conf > 0.0f)
    {
        int32_t gclip = int32_t(aWeapon->firstClip + m.clip);
        float matchRow = predicted >= 0.0f ? predicted
                                           : float(aWeapon->firstRow) + float(m.frame) + (m.neighbour >= 0 ? m.t * float(m.neighbour - m.frame) : 0.0f);
        // a _hit / _deflect variant shares the start of its base clip; it is taken only while it explains the pose clearly better (the
        // game plays the variant after a hit or a deflect, the upper body then leaves the base clip)
        const int32_t base = (aPreferBase && predicted < 0.0f && size_t(gclip) < aT.baseOf.size()) ? aT.baseOf[size_t(gclip)] : -1;
        if (base >= 0 && aS.clip != gclip)
        {
            const float bFirst = float(aT.clipFirstRow[size_t(base)]);
            const float bRow = bFirst + aim::Clampf(matchRow - float(aT.clipFirstRow[size_t(gclip)]), 0.0f, float(aT.clipRowCount[size_t(base)] - 1));
            const float rmsBase = RowRmsDeg(aWeapon->table, bRow - float(aWeapon->firstRow), aKey);
            if (rmsBase <= info.rmsDeg + kVariantToleranceDeg && rmsBase <= meleebase::kConfFullDeg)
            {
                gclip = base;
                matchRow = bRow;
                info.rmsDeg = rmsBase;
                info.toBase = true;
                conf = meleebase::Confidence(rmsBase);
                aS.hint = int32_t(bRow - float(aWeapon->firstRow) + 0.5f);
                hint = aS.hint;
            }
        }
        info.matchRow = matchRow;
        aS.hint = hint; // only a confident match steers the sticky search (a reference-pose frame must not move it)
        if (aS.clip != gclip || std::fabs(matchRow - aS.row) > kRelockRows)
        {
            // another clip or a jump in time: the difference between what was written and the new clip is carried on the playing clip
            // and decays linearly over kRelockBlendSeconds (sibling clips differ by up to 80 deg in the lower body at a switch);
            // meanwhile StepInfo::clipShare hands the not yet written part of the new clip to the chest correction
            if (aS.havePose)
            {
                aS.from = aS.out;
                aS.xfade = 0.0f;
            }
            aS.clip = gclip;
            aS.row = matchRow;
            aS.rate = aT.rowsPerSecond;
            aS.fromClip = SamplePose(aT, uint32_t(gclip), matchRow);
            info.relocked = true;
        }
        else if (dt > 0.0f)
        {
            // alpha-beta tracker of the matched time: the clock moves at the observed playback rate (the engine may play a clip slower,
            // hold its last frame or blend out), the residual pulls position and rate; no steady-state lag on a held clip end
            const float a = 1.0f - std::exp(-kPullHz * dt);
            const float pred = aS.row + rateEff * (dt + aS.heldTime);
            const float r = matchRow - pred;
            aS.row = pred + a * r;
            if (!frozen) // a standing clock keeps its rate for when the upper body moves on
                aS.rate = aim::Clampf(aS.rate + kRateGain * a * a * r / dt, 0.0f, 2.0f * aT.rowsPerSecond);
        }
        aS.xfade = aS.xfade < 1.0f ? std::fmin(1.0f, aS.xfade + (info.relocked ? 0.0f : dt / kRelockBlendSeconds)) : 1.0f;
        const LowerPose clip = SamplePose(aT, uint32_t(aS.clip), aS.row);
        const float x = aS.xfade; // linear: the relock offset decays at a constant rate (no peak speed mid-way)
        aS.out = aS.xfade < 1.0f ? CarryOffset(aS.from, aS.fromClip, clip, 1.0f - x) : clip;
        aS.havePose = true;
        aS.lost = 0;
        aS.heldTime = 0.0f;
        if (!(dt > 0.0f))
            aS.gate = conf; // first call of an episode: the share (full-body fade) eases it in
        else if (frozen && conf < aS.gate)
        {
            // held state, upper body still: the gate keeps its value (a weaker match of the held guard does not hand the legs back)
        }
        else if (conf >= aS.gate)
        {
            aS.weak = 0;
            aS.gate = std::fmin(conf, aS.gate + dt / kGateRiseSeconds);
        }
        else if (++aS.weak > kHoldCalls)
            aS.gate = std::fmax(conf, aS.gate - dt / kGateFallSeconds);
        // else: a weaker match for at most kHoldCalls calls (a frame between rows, a seam) keeps the gate, like a lost one: the lower body
        // does not dip toward the base pose for a frame (in a lunge that is a hips jump of several cm)
        info.matched = true;
    }
    else
    {
        ++aS.lost;
        if (frozen && aS.havePose)
        {
            // held state, upper body still: the pose the upper body holds may lie between the clip rows (the game layers the guard over
            // it); the legs stay where the clip clock stands instead of fading back to the engine's base pose
            info.held = true;
        }
        else if (aS.lost > kHoldCalls)
        {
            aS.gate = aS.gate - dt / kGateFallSeconds;
            aS.heldTime += dt; // the clock stands from here on: a regained match predicts across the gap
        }
        else if (aS.havePose && aS.clip >= 0 && uint32_t(aS.clip) < aT.clipFirstRow.size())
        {
            // a lost match for at most kHoldCalls calls (the engine's one-frame reference pose at clip seams): the clip keeps playing on
            // the clock instead of freezing, so the next matched frame does not catch up two frames of motion at once
            info.held = true;
            const float first = float(aT.clipFirstRow[uint32_t(aS.clip)]), last = first + float(aT.clipRowCount[uint32_t(aS.clip)] - 1);
            aS.row = aim::Clampf(aS.row + rateEff * dt, first, last);
            aS.xfade = aS.xfade < 1.0f ? std::fmin(1.0f, aS.xfade + dt / kRelockBlendSeconds) : 1.0f;
            const LowerPose clip = SamplePose(aT, uint32_t(aS.clip), aS.row);
            const float x = aS.xfade;
            aS.out = aS.xfade < 1.0f ? CarryOffset(aS.from, aS.fromClip, clip, 1.0f - x) : clip;
        }
    }
    aS.gate = aim::Clampf(aS.gate, 0.0f, 1.0f);
    info.clip = aS.clip;
    info.clockRow = aS.row;
    info.conf = conf;
    info.gate = aS.gate;
    info.clipShare = aS.xfade < 1.0f ? aS.xfade : 1.0f;
    const float w = aS.havePose ? share * aS.gate : 0.0f;
    info.weight = w;
    aPose = aS.out;
    if (aInfo)
        *aInfo = info;
    return w;
}

// ------------------------------------------------------------------------------------------------ guard idle (standing guard between strikes)
//
// Between strikes the game holds a static guard pose on the upper body (melee_idlepose); the layer then stays locked on the last row of
// the strike that ended (the clock clamps there) and the legs show one frozen pose. The weapon section's own idle loop
// (kGuardIdleClip: a boxer's bounce and weight shift on planted feet, starting and ending in the stance every strike ends in) is
// played on its own looping clock and added to the written pose as a delta from the loop's first row: identity when it starts, so
// no jump, and the stance the strike left (its own footwork included) is kept, the loop only moves around it. It eases in once the
// guard is held with a still upper body and the strike's clock stands at its clip end, and eases out over kGuardIdleOutSeconds when
// anything else starts (a strike, a block, moving).

inline constexpr const char* kGuardIdleClip = "guard_idle_loop";
inline constexpr float kGuardIdleInSeconds = 0.4f;  // ease in (smoothstep; the loop starts at its first row = no motion yet)
inline constexpr float kGuardIdleOutSeconds = 0.4f; // ease out (linear) when a strike or anything else starts: the loop's weight shift,
                                                    // up to 14 cm, returns at ~0.35 m/s; the loop clock stands meanwhile
inline constexpr float kGuardIdleEndRows = 1.0f;    // the layer's clock counts as standing within this many rows of its clip end ...

// Global clip index of aName inside the weapon section (-1 = none).
inline int32_t FindClip(const PoseTables& aT, const Weapon& aW, std::string_view aName)
{
    for (uint32_t c = aW.firstClip; c < aW.firstClip + aW.clipCount && c < aT.clipNames.size(); ++c)
        if (std::string_view(aT.clipNames[c]) == aName)
            return int32_t(c);
    return -1;
}

struct GuardIdleState
{
    uint64_t weapon = 0;
    int32_t clip = -1;  // global clip index of the loop (-1 = none in this section)
    float t = 0.0f;     // loop clock, rows from the loop's first row
    float progress = 0.0f; // ease in 0..1 (linear; the weight follows its smoothstep)
    float weight = 0.0f;   // weight shown; the ease out lowers it linearly (constant speed of the returning offset, no peak mid-way)
};

inline constexpr float kGuardIdleStandRate = 0.25f; // ... or its clock runs at most this share of the table rate (a still guard pose matched on
                                                    // the first rows of a clip that starts in the same stance)

// True when the layer's clock stands: at the end of a finished clip, on a pose clip, or nearly still on a static guard pose (the moment
// the guard idle may take over).
inline bool ClockStands(const State& aS, const PoseTables& aT)
{
    if (aS.clip < 0 || size_t(aS.clip) >= aT.clipFirstRow.size())
        return false;
    const float last = float(aT.clipFirstRow[size_t(aS.clip)] + aT.clipRowCount[size_t(aS.clip)] - 1);
    return aT.clipRowCount[size_t(aS.clip)] <= 2 || aS.row >= last - kGuardIdleEndRows || aS.rate <= kGuardIdleStandRate * aT.rowsPerSecond;
}

// One call after Step. aWant = the standing guard is held (PSM melee Idle, guard legs on, not moving); the upper body stillness and the
// clock at the clip end are checked here from aS. Changes aPose (the layer's pose of this call) by the loop delta at the eased weight;
// returns that weight (0 = aPose untouched).
inline float GuardIdleStep(GuardIdleState& aG, const State& aS, const PoseTables& aT, const Weapon* aWeapon, bool aWant, float aDt,
                           LowerPose& aPose)
{
    const float dt = (std::isfinite(aDt) && aDt > 0.0f) ? (aDt > kMaxDt ? kMaxDt : aDt) : 0.0f;
    if (!aT.ok || !aWeapon)
    {
        aG = GuardIdleState{};
        return 0.0f;
    }
    if (aWeapon->hash != aG.weapon)
    {
        aG = GuardIdleState{};
        aG.weapon = aWeapon->hash;
        aG.clip = FindClip(aT, *aWeapon, kGuardIdleClip);
    }
    if (aG.clip < 0 || aT.clipRowCount[size_t(aG.clip)] < 3)
        return 0.0f;
    const bool want = aWant && aS.havePose && aS.havePrevKey && aS.keySpeed < kStillDegPerSec && ClockStands(aS, aT);
    if (want)
    {
        aG.progress = std::fmin(1.0f, aG.progress + (dt > 0.0f ? dt / kGuardIdleInSeconds : 0.0f));
        aG.weight = std::fmax(aG.weight, aG.progress * aG.progress * (3.0f - 2.0f * aG.progress)); // smoothstep
    }
    else
    {
        aG.weight = std::fmax(0.0f, aG.weight - dt / kGuardIdleOutSeconds);
        // the ease-in progress of this weight (inverse smoothstep): a resumed ease-in continues from the shown weight without a jump
        aG.progress = 0.5f - std::sin(std::asin(1.0f - 2.0f * std::fmin(aG.weight, 1.0f)) / 3.0f);
    }
    if (!(aG.weight > 0.0f))
    {
        aG.t = 0.0f; // the next guard starts the loop from its first row (no motion at the start)
        return 0.0f;
    }
    const float span = float(aT.clipRowCount[size_t(aG.clip)] - 1); // the last row repeats the first
    if (want) // easing out, the loop stands: its offset only decays (no further sway under the strike)
        aG.t = std::fmod(aG.t + aT.rowsPerSecond * dt, span);
    const float first = float(aT.clipFirstRow[size_t(aG.clip)]);
    const LowerPose base = RowPose(aT, uint32_t(first));
    const LowerPose cur = SamplePose(aT, uint32_t(aG.clip), first + aG.t);
    const float w = aG.weight;
    const Quat id{0.0f, 0.0f, 0.0f, 1.0f};
    for (int k = 0; k < kLowerBones; ++k)
    {
        // the loop's change of this local since its first row, in the parent frame, applied to the written local
        const Quat d = math::QuatNormalize(math::QuatMul(cur.q[k], math::QuatInv(base.q[k])));
        aPose.q[k] = math::QuatNormalize(math::QuatMul(math::QuatNlerpShortest(id, d, w), aPose.q[k]));
    }
    aPose.hips = aPose.hips + (cur.hips - base.hips) * w;
    return w;
}

// The lower body of the local records as they are. False for a bad rig / record.
inline bool ReadLower(const uint8_t* aBones, uint32_t aCount, const LowerRig& aRig, LowerPose& aOut)
{
    if (!aRig.ok || !aBones)
        return false;
    for (int k = 0; k < kLowerBones; ++k)
    {
        if (aRig.bone[k] < 0 || uint32_t(aRig.bone[k]) >= aCount)
            return false;
        const Xf l = aim::ReadLocal(aBones, uint32_t(aRig.bone[k]));
        if (!math::IsFinite(l.q) || !math::IsFinite(l.p))
            return false;
        aOut.q[k] = math::QuatNormalize(l.q);
        if (k == 0)
            aOut.hips = l.p;
    }
    return true;
}

// Writes aPose into the local records with weight aW (rotations nlerp, Hips translation lerp). False (records untouched) for a bad
// rig / record.
inline bool WriteLower(uint8_t* aBones, uint32_t aCount, const LowerRig& aRig, const LowerPose& aPose, float aW)
{
    if (!aRig.ok || !aBones || !(aW > 0.0f))
        return false;
    for (int k = 0; k < kLowerBones; ++k)
        if (aRig.bone[k] < 0 || uint32_t(aRig.bone[k]) >= aCount)
            return false;
    const float w = aW > 1.0f ? 1.0f : aW;
    for (int k = 0; k < kLowerBones; ++k)
    {
        Xf l = aim::ReadLocal(aBones, uint32_t(aRig.bone[k]));
        if (!math::IsFinite(l.q) || !math::IsFinite(l.p))
            return false;
        aim::WriteLocalRot(aBones, uint32_t(aRig.bone[k]), math::QuatNlerpShortest(math::QuatNormalize(l.q), aPose.q[k], w));
        if (k == 0)
        {
            const Vec3 p = l.p + (aPose.hips - l.p) * w;
            float* r = reinterpret_cast<float*>(aBones + size_t(aRig.bone[k]) * integ::kGameBoneStride);
            r[0] = p.x;
            r[1] = p.y;
            r[2] = p.z;
        }
    }
    return true;
}

// ------------------------------------------------------------------------------------------------ borders: feet and Hips height
//
// Runs on the written lower body (after WriteLower), from the first call the layer writes until shortly after it stopped writing.
// Frame: the parent of Hips (model space of the character, z up; the capsule stands while the layer runs).
//   * Hips height: while the layer's weight is below 1 and after it stopped, the Hips height moves toward the written height at most
//     kHipsSpeed; at full weight a remaining offset decays at the same speed (the clip's own motion passes unchanged).
//   * Feet: each ankle is planted where it stood when the layer started (the pose before the first write) and held there by a two-bone
//     leg IK while the written ankle stays within kLiftHeight of the plant height. A written ankle that rises above that height is a
//     real step of the clip: the foot follows it and is planted again where it lands. A written ankle that moves more than
//     kStepDistance along the ground (a stance change without lift) gets a short step with lift toward it. When the layer stops
//     writing, a planted foot more than kSlideTolerance from the incoming pose steps there; a closer one is released over
//     kReleaseSeconds. The plants live in the character frame: while the capsule moves (an attack that carries V forward) no foot is
//     held, the written pose is shown as it is (a release fades over kReleaseSeconds) and the feet are planted again when it stands.
//   * Height of the feet: a plant may lie above the ground, a landing counts from kLiftHeight above it on and the layer may start out of
//     a run. A held foot comes down from its plant calmly (HeldHeight), to the height of a standing foot (restZ: where the first
//     full-weight pose stands, lower as soon as a full-weight plant lands lower). FootState::settled is the distance it has come down; a
//     step or a lift starts from the shown height and closes that distance at kSettleSpeed. The plant height stays the reference of
//     every step, only the shown height differs from it: no step starts, ends or moves otherwise.
//   * Return (aClipLegs): once the layer has written at full weight, the full-body fade falling again (the hand-back) or the end of
//     the writes hands the legs back. A held foot then keeps the knee plane and the foot rotation of the last full-weight write (the knee stays
//     over the toes of the planted foot while the Hips turn back), and it steps toward the incoming pose as soon as the written ankle
//     moves more than kSlideTolerance from its plant (with the fade, not after it). The knee plane and the foot rotation are handed to
//     the incoming pose along the step (by its progress) or the release (by its fade). Without it (false) the leg solve takes the
//     knee plane of the incoming pose (the locomotion knee swings the leg around the held foot).

inline constexpr float kHipsSpeed = 0.35f;       // m/s, vertical speed of the Hips height offset in the fades
inline constexpr float kLiftHeight = 0.03f;      // m, written ankle above its plant height = the foot is lifted
inline constexpr float kStepDistance = 0.10f;    // m, horizontal distance of the written ankle from the plant that starts a step
inline constexpr float kSlideTolerance = 0.03f;  // m, at the end a planted foot this close to the incoming pose is released
inline constexpr float kStepSpeed = 0.8f;        // m/s, horizontal speed of a step (no faster than the clips' own feet)
inline constexpr float kStepLiftShare = 0.25f;   // step height = this share of the step length ...
inline constexpr float kStepLiftMin = 0.045f, kStepLiftMax = 0.07f; // ... clamped (m; above kLiftHeight: a step never moves on the ground)
inline constexpr float kStepUpSeconds = 0.06f;   // a step rises to its height in place and sets down in place in this time
inline constexpr float kReleaseSeconds = 0.1f;   // a released foot reaches the written ankle in this time
inline constexpr float kExitReleaseSeconds = 0.15f; // a plant released into locomotion during the hand-back joins the incoming pose over
                                                    // this time, lifted along an arc (see BorderStep)
inline constexpr float kSettleSpeed = 0.1f;      // m/s, a held foot above the ground of the written ankle comes down no faster than this
inline constexpr float kSettleSeconds = 0.08f;   // and slower over the last centimetre: its distance to that ground in this time,
inline constexpr float kSettleSpeedMin = 0.02f;  // m/s, but no slower than this
inline constexpr float kReachRiseSpeed = 0.4f;   // m/s, a leg at the end of its reach takes its held foot up no faster than this
inline constexpr float kStandingRise = 0.01f;    // m, a first pose of the clip this much above the start of the layer has both feet off the ground
inline constexpr float kStandingSlack = 0.005f;  // m, standing heights of two poses this close are the same ground (see LowerRest)
inline constexpr float kClipKneeRate = 3.1416f;  // rad/s (180 deg/s), the return hands the knee plane back no faster than this
inline constexpr float kTailSeconds = 0.6f;      // after the last write: the borders end at the latest after this time
inline constexpr float kCapsuleMoveSpeed = 0.3f; // m/s, planar capsule speed above which no foot is held (the plants are in the character frame)
inline constexpr float kLegMaxExtension = 0.995f, kLegSoftExtension = 0.97f;

enum class FootMode : uint8_t
{
    Free,     // follows the written ankle (a release fades in over kReleaseSeconds)
    Planted,  // held at lock
    Stepping  // rises in place, moves toward the written ankle at kStepSpeed, sets down in place
};

struct FootState
{
    FootMode mode = FootMode::Free;
    Vec3 lock{}, from{};
    float lift = 0.0f, h = 0.0f; // Stepping: step height, current height above 'from'
    uint8_t phase = 0;           // Stepping: 0 rise, 1 move, 2 set down; Free: 3 a released step, 4 a released plant on the way out
    float release = 1.0f;  // Free: progress of the release from 'from' (1 = done)
    float settled = 0.0f;  // m, the ankle is shown this far under the plant, the step or the lift: what a held foot has come down (HeldHeight)
    Vec3 prevIn{};         // written ankle of the previous call
    bool havePrev = false;
    // the leg of the last full-weight write (aClipLegs): the knee's offset from the hip-ankle line in the frame of the foot's model
    // rotation and that rotation; clipK = its share in the return (1 = the clip's knee plane and foot, 0 = the incoming pose)
    bool haveClip = false;
    Vec3 clipKnee{};
    Quat clipFoot{0.0f, 0.0f, 0.0f, 1.0f};
    float clipK = 0.0f;
    float clipTh = 0.0f;   // angle between the incoming and the clip's knee plane plus foot on the last write (rad; limits the fall of clipK)
    float stepDist = 0.0f; // Stepping: largest horizontal distance of the step so far (the return hands the knee over by its progress)
};

struct BorderState
{
    bool active = false;
    bool writing = false;   // the layer wrote on the previous call
    float tail = 0.0f;      // seconds since the layer stopped writing
    float hipsOut = 0.0f;   // Hips height (local z) shown on the previous call
    float hipsOffset = 0.0f; // shown - written
    float floorZ = 0.0f;    // lowest plant height (the ground in the parent frame of Hips); lifts and landings count from it
    float restZ = 0.0f;     // ankle height of a standing foot, the ground of the shown heights (see BorderStep)
    bool sawFull = false;   // the layer wrote at full weight since the borders started
    bool returning = false; // this call hands the legs back (aClipLegs: after a full-weight write, the weight below full or no write)
    float prevFade = -1.0f; // full-body fade of the previous call (0 = no write, -1 = no call yet)
    FootState foot[2];
};

struct BorderInfo
{
    bool active = false, hipsLimited = false, stepStarted = false;
    int planted = 0; // feet held at their plant this call
    int clipSteps = 0; // steps started this call because the written clip lifts the foot (the clip's own footwork)
    int corrSteps = 0; // steps started this call to move a planted foot the clip does not lift (corrections: stance drift, the end)
    float hipsOffset = 0.0f;
    int hingeLegs = 0;        // legs solved with the knee hinge this call (SolveHingeLeg; 0 = the two-bone solve as it is)
    float offHingeDeg = 0.0f; // largest knee rotation off its flex axis of the two-bone solve this call (deg)
    float foldM = 0.0f;       // largest fold of a leg by the Hips height limit this call (m): the smaller of the incoming hip-ankle
                              // distance minus the hip-target distance and the Hips height held below the incoming one
};

// Model transforms of the lower chain from the local records: parent of Hips (root first through the ancestors), Hips, and per leg
// UpLeg, Leg, Foot. False for a bad rig / record.
struct LowerModel
{
    mm::BoneTransform parent, hips, leg[2][3];
    float hipsLocalZ = 0.0f; // Hips translation z in its parent frame (the record)
};

inline bool ComputeLowerModel(const uint8_t* aBones, uint32_t aCount, const LowerRig& aRig, LowerModel& aOut)
{
    if (!aRig.ok || !aBones)
        return false;
    for (int k = 0; k < kLowerBones; ++k)
        if (aRig.bone[k] < 0 || uint32_t(aRig.bone[k]) >= aCount)
            return false;
    mm::BoneTransform m{Vec3{}, Quat{0.0f, 0.0f, 0.0f, 1.0f}};
    for (int32_t i = 0; i < aRig.ancCount; ++i)
    {
        if (aRig.anc[i] < 0 || uint32_t(aRig.anc[i]) >= aCount)
            return false;
        const Xf l = aim::ReadLocal(aBones, uint32_t(aRig.anc[i]));
        m.p = m.p + math::QuatRotate(m.q, l.p);
        m.q = math::QuatNormalize(math::QuatMul(m.q, l.q));
    }
    aOut.parent = m;
    auto child = [&](const mm::BoneTransform& aP, int32_t aBone) {
        const Xf l = aim::ReadLocal(aBones, uint32_t(aBone));
        return mm::BoneTransform{aP.p + math::QuatRotate(aP.q, l.p), math::QuatNormalize(math::QuatMul(aP.q, l.q))};
    };
    aOut.hips = child(m, aRig.bone[0]);
    aOut.hipsLocalZ = aim::ReadLocal(aBones, uint32_t(aRig.bone[0])).p.z;
    for (int s = 0; s < 2; ++s)
    {
        aOut.leg[s][0] = child(aOut.hips, aRig.bone[2 + 3 * s]);
        aOut.leg[s][1] = child(aOut.leg[s][0], aRig.bone[3 + 3 * s]);
        aOut.leg[s][2] = child(aOut.leg[s][1], aRig.bone[4 + 3 * s]);
    }
    return math::IsFinite(aOut.hips.p) && math::IsFinite(aOut.leg[0][2].p) && math::IsFinite(aOut.leg[1][2].p);
}

inline float Smooth01(float aX)
{
    const float x = aX < 0.0f ? 0.0f : (aX > 1.0f ? 1.0f : aX);
    return x * x * (3.0f - 2.0f * x);
}

inline float MoveToward(float aFrom, float aTo, float aMaxStep)
{
    const float d = aTo - aFrom;
    return d > aMaxStep ? aFrom + aMaxStep : (d < -aMaxStep ? aFrom - aMaxStep : aTo);
}

// Ankle height of a held foot for this call. aGroundZ = the height it comes down to (the written ankle, but no lower than a standing
// foot: a strike may dip its ankles into the ground), aReachZ = the lowest height the leg reaches over the plant, aFull = the clip is
// written at full weight. It comes down at kSettleSpeed and slower over the last part (the clip sets a nearly straight leg down hard, a
// knee held bent until then would snap) and then stays down: a written ankle that rises less than a lift moves no held foot. Only a leg
// at the end of its reach takes the foot up again, at most to its plant height (it would pull it along the ground otherwise). Below full
// weight the written ankle is a mix of two poses, no height of the ground: the foot stays where it is.
inline float HeldHeight(const FootState& aF, float aGroundZ, float aReachZ, bool aFull, float aDt)
{
    const float z0 = aF.lock.z - aF.settled;
    if (!aFull)
        return z0;
#if defined(UTPP_MELEE_LEGS_MUTATION) && UTPP_MELEE_LEGS_MUTATION == 4
    aGroundZ = aF.lock.z; // mutation: a held foot keeps the height it was planted at
#endif
    const float over = std::fmax(z0 - aGroundZ, 0.0f);
    const float z = z0 - std::fmin(over, aim::Clampf(over / kSettleSeconds, kSettleSpeedMin, kSettleSpeed) * aDt);
    return std::fmax(z, std::fmin(std::fmin(aF.lock.z, aReachZ), z0 + kReachRiseSpeed * aDt));
}

// Lowest ankle height over aAt the leg reaches without the soft end of its reach (see SolveHingeLeg; the leg's own length always counts).
inline float ReachHeight(const mm::BoneTransform aLeg[3], Vec3 aAt)
{
    const Vec3 hip = aLeg[0].p;
    const float full = legik::Len(aLeg[1].p - hip) + legik::Len(aLeg[2].p - aLeg[1].p);
    const float reach = std::fmax(full * kLegSoftExtension, legik::Len(aLeg[2].p - hip));
    const float d2 = reach * reach - (aAt.x - hip.x) * (aAt.x - hip.x) - (aAt.y - hip.y) * (aAt.y - hip.y);
    return hip.z - std::sqrt(std::fmax(d2, 0.0f));
}

// Height aZ of a step or a lift less what the foot had come down before it, but not under a standing foot (aRestZ).
inline float SettledHeight(float aZ, float aSettled, float aRestZ) { return std::fmax(aZ - aSettled, std::fmin(aZ, aRestZ)); }

// A foot stands at aZ: lowers the height of a standing foot. A clip whose own standing height lies within kStandingSlack under it does not:
// the strikes of some weapons stand that much inside the ground.
inline void LowerRest(BorderState& aS, float aZ)
{
    if (aZ < aS.restZ - kStandingSlack)
        aS.restZ = aZ;
}

// Where a held foot is shown.
inline Vec3 PlantedAt(const FootState& aF) { return Vec3{aF.lock.x, aF.lock.y, aF.lock.z - aF.settled}; }

// A held foot is let go: it joins the written ankle from where it is shown.
inline void ReleasePlant(FootState& aF)
{
    aF.mode = FootMode::Free;
    aF.from = PlantedAt(aF);
    aF.settled = 0.0f;
    aF.release = 0.0f;
}

inline float Horizontal(Vec3 aA, Vec3 aB) { return std::sqrt((aA.x - aB.x) * (aA.x - aB.x) + (aA.y - aB.y) * (aA.y - aB.y)); }

// ------------------------------------------------------------------------------------------------ knee hinge of the border leg solve
//
// The border leg solve (legik::SolveTwoBone) bends the knee in the plane of the incoming knee's offset from the hip-ankle line. For an
// almost straight incoming leg that offset is small, and on a rig whose standing knee carries a sideways bend comparable to its flex
// it points well sideways (Male V standing: flex ~13 deg, sideways ~17 deg, offset ~60 deg out of the forward direction). When the Hips
// height limit holds the Hips far below the incoming pose (a crouch attack that stands up while the layer comes in: 20-30 cm), that solve
// folds the knee by ~100 deg in the sideways plane: the shin rolls by up to ~90 deg and the knee bends ~40 deg sideways.
// Where the Hips height limit folds the leg (the target more than kHingeFoldOn closer to the hip than the incoming ankle while the Hips
// are held more than kHingeFoldOn below the incoming height), the knee is solved as a hinge instead: it only flexes about the thigh's local z axis (the knee's flex axis: Leg' = Rz(d) * Leg, the rest local of the Leg being
// the identity, so its sideways bend and roll stay the incoming ones), then the thigh swings by the minimal rotation that puts the ankle
// on the target; the foot keeps its model rotation. Between kHingeFoldOn and kHingeFoldFull the two solves are blended and the thigh
// re-aimed at the target. At or below kHingeFoldOn the two-bone result is used as it is (bit for bit the previous output: the standing
// strikes and their fades stay below it).
inline constexpr float kHingeFoldOn = 0.03f;   // m (the recorded standing strikes stay below 0.5 cm)
inline constexpr float kHingeFoldFull = 0.06f; // m
inline constexpr float kKneeFlexMaxDeg = 150.0f; // the hinge solve never flexes the knee beyond this (the ankle then stays short of the target)

// Rotation of the knee by a solve, off its flex axis: the swing away from z of D = aNew * inv(aIn) (Leg locals), deg.
inline float OffHingeDeg(Quat aIn, Quat aNew)
{
    const Quat d = math::QuatNormalize(math::QuatMul(math::QuatNormalize(aNew), math::QuatInv(math::QuatNormalize(aIn))));
    const float c = std::sqrt(d.w * d.w + d.z * d.z);
    return 2.0f * std::acos(c > 1.0f ? 1.0f : c) * meleebase::kRadToDeg;
}

// Knee flex of a Leg local (deg): minus the z angle of its ZYX decomposition.
inline float KneeFlexDeg(Quat aLeg)
{
    const Quat q = math::QuatNormalize(aLeg);
    return -std::atan2(2.0f * (q.x * q.y + q.z * q.w), 1.0f - 2.0f * (q.y * q.y + q.z * q.z)) * meleebase::kRadToDeg;
}

// Thigh swing (minimal rotation about the hip) that turns the ankle direction from aAnkle - aHip onto aTarget - aHip, given the UpLeg's
// parent and the new UpLeg / Leg locals; fills aLocal (UpLeg, Leg, Foot) with the foot keeping its model rotation aFootModel.
inline bool AimThigh(const mm::BoneTransform& gp, Vec3 aHip, Quat aUpLegLocal, Quat aLegLocal, Vec3 aLegOffset, Vec3 aFootOffset, Vec3 aTarget,
                     Quat aFootModel, Quat aLocal[3])
{
    const Quat qa0 = math::QuatNormalize(math::QuatMul(gp.q, aUpLegLocal));
    const Quat qb0 = math::QuatNormalize(math::QuatMul(qa0, aLegLocal));
    const Vec3 knee = aHip + math::QuatRotate(qa0, aLegOffset);
    const Vec3 ankle = knee + math::QuatRotate(qb0, aFootOffset);
    const Quat ra = legik::FromTo(ankle - aHip, aTarget - aHip);
    const Quat qa = math::QuatNormalize(math::QuatMul(ra, qa0));
    const Quat qb = math::QuatNormalize(math::QuatMul(qa, aLegLocal));
    aLocal[0] = math::QuatNormalize(math::QuatMul(math::QuatInv(gp.q), qa));
    aLocal[1] = math::QuatNormalize(aLegLocal);
    aLocal[2] = math::QuatNormalize(math::QuatMul(math::QuatInv(qb), aFootModel));
    return math::IsFinite(aLocal[0]) && math::IsFinite(aLocal[1]) && math::IsFinite(aLocal[2]);
}

// The hinge solve (see above) on the model transforms of the UpLeg's parent, UpLeg, Leg and Foot. Reach: the soft limit of
// legik::SolveTwoBone. False (nothing written) for a degenerate leg or a non-finite result.
inline bool SolveHingeLeg(const mm::BoneTransform& gp, const mm::BoneTransform& ga, const mm::BoneTransform& gb, const mm::BoneTransform& gc,
                          Vec3 aTarget, float aMaxExtension, float aSoftExtension, Quat aLocal[3])
{
    const Vec3 a = ga.p, b = gb.p, c = gc.p;
    const Vec3 u = b - a, v = c - b;
    const float lab = legik::Len(u), lcb = legik::Len(v);
    if (!(lab > 1e-4f) || !(lcb > 1e-4f))
        return false;
    const float lac = legik::Len(c - a);
    const float reach = std::fmax((lab + lcb) * aMaxExtension, lac);
    const float softStart = std::fmin(std::fmax((lab + lcb) * aSoftExtension, lac), reach);
    float lat = std::fmax(legik::Len(aTarget - a), 1e-4f);
    if (lat > softStart && reach > softStart)
        lat = softStart + (reach - softStart) * (1.0f - std::exp(-(lat - softStart) / (reach - softStart)));
    lat = std::fmin(lat, reach);
    // knee flex d about h (the thigh's local z in model space): |u + R(h, d) v|^2 = lab^2 + lcb^2 + 2 u.R(h, d) v, with
    // u.R(h, d) v = (u.h)(v.h) + A cos d + B sin d
    const Vec3 h = legik::Norm(math::QuatRotate(ga.q, Vec3{0.0f, 0.0f, 1.0f}));
    const float uh = math::Dot(u, h), vh = math::Dot(v, h);
    const float A = math::Dot(u, v - h * vh), B = math::Dot(u, math::Cross(h, v));
    const float C = 0.5f * (lat * lat - lab * lab - lcb * lcb) - uh * vh;
    const float R = std::sqrt(A * A + B * B);
    if (!(R > 1e-6f))
        return false;
    const float k = C / R;
    const float phi = std::atan2(B, A); // the straightest knee about h
    // the root on the flexed side of the straightest knee (the other one bends the knee backwards); out of reach -> the nearest end
    float d = phi - std::acos(k > 1.0f ? 1.0f : (k < -1.0f ? -1.0f : k));
    if (d <= -math::kPi)
        d += 2.0f * math::kPi;
    else if (d > math::kPi)
        d -= 2.0f * math::kPi;
    const Quat legIn = math::QuatNormalize(math::QuatMul(math::QuatInv(ga.q), gb.q));
    Quat leg = math::QuatNormalize(math::QuatMul(legik::AxisAngle(Vec3{0.0f, 0.0f, 1.0f}, d), legIn));
    const float flex = KneeFlexDeg(leg);
    if (flex > kKneeFlexMaxDeg)
    {
        d += (flex - kKneeFlexMaxDeg) / meleebase::kRadToDeg; // flex = -z: a larger d flexes less
        leg = math::QuatNormalize(math::QuatMul(legik::AxisAngle(Vec3{0.0f, 0.0f, 1.0f}, d), legIn));
    }
    const Quat upIn = math::QuatNormalize(math::QuatMul(math::QuatInv(gp.q), ga.q));
    // bone offsets in the parent frames (the records' translations)
    const Vec3 legOff = math::QuatRotate(math::QuatInv(ga.q), u), footOff = math::QuatRotate(math::QuatInv(gb.q), v);
    return AimThigh(gp, a, upIn, leg, legOff, footOff, aTarget, gc.q, aLocal);
}

// Return of a held leg: turns thigh and shin of a solved leg (aLocal: UpLeg, Leg, Foot locals on the model transforms aM; aLegOff /
// aFootOff = the Leg / Foot record translations) about its hip-ankle axis by aK of the angle that puts the knee into the plane of the
// clip's knee (aClipKnee, in the frame of the foot rotation), with the foot at aK of the way from its incoming model rotation to aClipFoot.
// The ankle stays where the solve put it.
inline void ClipLegPlane(const LowerModel& aM, int aSide, Vec3 aLegOff, Vec3 aFootOff, Vec3 aClipKnee, Quat aClipFoot, float aK, Quat aLocal[3],
                         float* aTh = nullptr)
{
    const Quat foot = math::QuatNlerpShortest(math::QuatNormalize(aM.leg[aSide][2].q), math::QuatNormalize(aClipFoot), aK);
    const Quat qa = math::QuatNormalize(math::QuatMul(aM.hips.q, aLocal[0]));
    const Quat qb = math::QuatNormalize(math::QuatMul(qa, aLocal[1]));
    const Vec3 hip = aM.leg[aSide][0].p;
    const Vec3 knee = hip + math::QuatRotate(qa, aLegOff);
    const Vec3 ankle = knee + math::QuatRotate(qb, aFootOff);
    const Vec3 ax = ankle - hip;
    const float al = legik::Len(ax);
    Quat r{0.0f, 0.0f, 0.0f, 1.0f};
    if (al > 1e-3f)
    {
        const Vec3 n = ax * (1.0f / al);
        const Vec3 kp = (knee - hip) - n * math::Dot(knee - hip, n);
        const Vec3 want = math::QuatRotate(foot, aClipKnee);
        const Vec3 wp = want - n * math::Dot(want, n);
        if (legik::Len(kp) > 1e-4f && legik::Len(wp) > 1e-4f)
        {
            const float th = std::atan2(math::Dot(math::Cross(kp, wp), n), math::Dot(kp, wp));
            if (std::isfinite(th))
            {
                r = legik::AxisAngle(n, th * aK);
                if (aTh) // the knee plane's turn and the foot's turn toward the clip (both move the knee against the toe line)
                    *aTh = std::fabs(th) + math::QuatAngleBetween(math::QuatNormalize(aM.leg[aSide][2].q), math::QuatNormalize(aClipFoot));
            }
        }
    }
    const Quat na = math::QuatNormalize(math::QuatMul(r, qa));
    const Quat nb = math::QuatNormalize(math::QuatMul(r, qb));
    const Quat l0 = math::QuatNormalize(math::QuatMul(math::QuatInv(aM.hips.q), na));
    const Quat l2 = math::QuatNormalize(math::QuatMul(math::QuatInv(nb), foot));
    if (math::IsFinite(l0) && math::IsFinite(l2))
    {
        aLocal[0] = l0;
        aLocal[2] = l2;
    }
}

inline void StartStep(FootState& aF, Vec3 aFrom, Vec3 aTo)
{
    const float d = Horizontal(aFrom, aTo);
    aF.stepDist = d;
    aF.mode = FootMode::Stepping;
    aF.from = aFrom;
    aF.lift = aim::Clampf(d * kStepLiftShare, kStepLiftMin, kStepLiftMax);
    aF.h = 0.0f;
    aF.phase = 0;
}

// One FK call. aWriting = the layer wrote this call (weight aWeight > 0); aPre = the lower chain before the layer's write of this call
// (used when the borders start). Returns true while the borders are active (records possibly changed). The records keep their bone
// translations except the Hips height; only UpLeg / Leg / Foot rotations change for the feet.
// aKneeHinge = the knee hinge of the leg solve (SolveHingeLeg; false: the two-bone solve as it is, for comparisons).
// aClipLegs = the return of the held legs (see the header of this section; false: the incoming knee plane, for comparisons).
// aFade = the full-body fade of the call (the game handing the lower body over; < 0: aWeight stands for it): the return starts when it
// falls below full, not on a dip of the layer's own match gate in the middle of a strike.
inline bool BorderStep(BorderState& aS, uint8_t* aBones, uint32_t aCount, const LowerRig& aRig, const LowerModel* aPre, bool aWriting,
                       float aWeight, float aDt, BorderInfo* aInfo = nullptr, bool aCapsuleMoving = false, bool aKneeHinge = true,
                       bool aClipLegs = true, float aFade = -1.0f, bool aSettle = false)
{
#if defined(UTPP_MELEE_LEGS_MUTATION) && UTPP_MELEE_LEGS_MUTATION == 3
    aClipLegs = false; // mutation: the incoming knee plane in the return
#endif
    BorderInfo info;
    const float dt = (std::isfinite(aDt) && aDt > 0.0f) ? (aDt > kMaxDt ? kMaxDt : aDt) : 0.0f;
    LowerModel in;
    if ((!aWriting && !aS.active) || !ComputeLowerModel(aBones, aCount, aRig, in))
    {
        aS = BorderState{};
        if (aInfo)
            *aInfo = info;
        return false;
    }
    const float* hipsRec = reinterpret_cast<const float*>(aBones + size_t(aRig.bone[0]) * integ::kGameBoneStride);
    const float writtenZ = hipsRec[2];
    Vec3 inAnkle[2] = {in.leg[0][2].p, in.leg[1][2].p};
    if (!aS.active)
    {
        // start: the feet and the Hips height where the pose before the first write had them
        aS = BorderState{};
        aS.active = true;
        const LowerModel& p = aPre ? *aPre : in;
        for (int s = 0; s < 2; ++s)
        {
            aS.foot[s].mode = FootMode::Planted;
            aS.foot[s].lock = p.leg[s][2].p;
        }
        aS.floorZ = std::fmin(aS.foot[0].lock.z, aS.foot[1].lock.z);
        aS.restZ = aS.floorZ;
        aS.hipsOut = p.hipsLocalZ;
        aS.hipsOffset = aS.hipsOut - writtenZ;
    }
    const bool ending = !aWriting && aS.writing;
    if (!aWriting)
        aS.tail += dt;
    else
        aS.tail = 0.0f;
    // return: the leg of a full-weight write is kept (the written pose is the clip's own there)
    const bool full = aWriting && aWeight >= 0.999f;
    if (aClipLegs && full)
    {
        for (int s = 0; s < 2; ++s)
        {
            FootState& f = aS.foot[s];
            const Vec3 hip = in.leg[s][0].p, knee = in.leg[s][1].p, ankle = in.leg[s][2].p;
            const Vec3 ax = ankle - hip;
            const float al = legik::Len(ax);
            if (!(al > 1e-3f))
            {
                f.haveClip = false;
                continue;
            }
            const Vec3 n = ax * (1.0f / al);
            const Vec3 k = (knee - hip) - n * math::Dot(knee - hip, n);
            f.haveClip = legik::Len(k) > 1e-4f;
            f.clipKnee = math::QuatRotate(math::QuatInv(in.leg[s][2].q), k);
            f.clipFoot = in.leg[s][2].q;
            f.clipK = 1.0f;
            f.clipTh = 0.0f;
        }
    }
    if (full && !aS.sawFull)
    {
        // the pose the layer started from may have both ankles above their standing height (a start out of a run) or a little under it (a
        // strike that fades in): the first pose of the clip itself stands on its lower foot. Every later plant lowers the height further
        // where it lands lower
        const float z = std::fmin(inAnkle[0].z, inAnkle[1].z);
        LowerRest(aS, z);
        if (z < aS.restZ + kStandingRise)
            aS.restZ = std::fmax(aS.restZ, z);
        aS.sawFull = true;
    }
    aS.returning = aClipLegs && aS.sawFull && (!aWriting || !((aFade >= 0.0f ? aFade : aWeight) >= 0.999f));
    const float fadeNow = aFade >= 0.0f ? aFade : aWeight;
    // Hips height
    const bool fading = !aWriting || !(aWeight >= 0.999f);
    float outZ;
    if (fading)
        outZ = MoveToward(aS.hipsOut, writtenZ, kHipsSpeed * dt);
    else
        outZ = writtenZ + MoveToward(aS.hipsOffset, 0.0f, kHipsSpeed * dt);
    info.hipsLimited = std::fabs(outZ - writtenZ) > 1e-4f;
    aS.hipsOut = outZ;
    aS.hipsOffset = outZ - writtenZ;
    info.hipsOffset = aS.hipsOffset;
    {
        float* r = reinterpret_cast<float*>(aBones + size_t(aRig.bone[0]) * integ::kGameBoneStride);
        r[2] = outZ;
    }
    LowerModel cur;
    if (!ComputeLowerModel(aBones, aCount, aRig, cur))
    {
        aS = BorderState{};
        if (aInfo)
            *aInfo = info;
        return false;
    }
    bool anyCorrection = info.hipsLimited;
    for (int s = 0; s < 2; ++s)
    {
        FootState& f = aS.foot[s];
        const Vec3 w = inAnkle[s];
        const float groundZ = std::fmax(w.z, aS.restZ);
        f.prevIn = w;
        f.havePrev = true;
        if (ending && f.mode == FootMode::Planted)
        {
            if (Horizontal(w, f.lock) > kSlideTolerance || std::fabs(w.z - f.lock.z) > kSlideTolerance)
            {
                StartStep(f, f.lock, w);
                info.stepStarted = true;
                ++info.corrSteps;
            }
            else
                ReleasePlant(f);
        }
        if (aCapsuleMoving && f.mode == FootMode::Planted)
        {
            ReleasePlant(f);
            // released into locomotion while the layer hands the legs back (a run / walk start out of the guard stance): the incoming
            // pose moves on with the fade, and the guard's rear foot was the start's stance foot ~30 cm ahead (in game 2026-12-03 it
            // was dragged there along the ground in ~0.13 s at up to 4 m/s). The foot joins it over kExitReleaseSeconds along an arc
            // whose height follows the distance it has to cover (phase 4)
            if (!(aWriting && (aFade >= 0.0f ? aFade : aWeight) >= 0.999f))
            {
                f.phase = 4;
                f.h = 0.0f;
                f.lift = 0.0f;
                f.stepDist = 0.0f;
            }
        }
        // leaving into locomotion (the capsule moves, the layer no longer at full weight: the fade out of a guard stance or a strike
        // under a run start): a border step would chase the incoming foot at kStepSpeed, far slower than a start's own steps, and the
        // tail would end it with a jump (in game 2026-12-03: the rear foot of the guard kicked and crossed behind the body). The foot is
        // released from where it is shown and joins the incoming pose over kReleaseSeconds, lifted on the way (the step's height, phase 3)
        // so the catch-up is not a slide on the ground.
        // The fade, not the layer weight: a short gate dip mid-strike must not release a step (see aFade above).
        if (aCapsuleMoving && !(aWriting && (aFade >= 0.0f ? aFade : aWeight) >= 0.999f) && f.mode == FootMode::Stepping)
        {
            f.mode = FootMode::Free;
            f.phase = 3;
            f.release = 0.0f;
            f.from.z = SettledHeight(f.from.z + f.h, f.settled, aS.restZ) - f.h;
            f.settled = 0.0f;
        }
        Vec3 target = w;
        switch (f.mode)
        {
        case FootMode::Planted:
            if (w.z > f.lock.z + kLiftHeight)
            {
                // the clip lifts the foot: a real step. A foot far from its plant joins it with a step of its own.
                if (Horizontal(w, f.lock) > kSlideTolerance)
                {
                    StartStep(f, f.lock, w);
                    info.stepStarted = true;
                    ++info.clipSteps;
                }
                else
                {
                    f.mode = FootMode::Free;
                    f.from = f.lock;
                    f.release = 0.0f;
                    ++info.clipSteps; // the clip's own lift, followed as written
                }
            }
            else if (Horizontal(w, f.lock) > ((aS.returning || aSettle) ? kSlideTolerance : kStepDistance))
            {
                // (in the return the step goes with the fade: the written ankle leaves the plant toward the incoming pose; aSettle = the
                // written pose is a standing stance at full weight, the standing guard: the feet settle on it before the next strike)
                StartStep(f, f.lock, w);
                info.stepStarted = true;
                ++info.corrSteps;
            }
            else
            {
                f.settled = f.lock.z - HeldHeight(f, groundZ, ReachHeight(cur.leg[s], f.lock), full, dt);
                target = PlantedAt(f);
                ++info.planted;
            }
            break;
        case FootMode::Free:
            if (aWriting && !aCapsuleMoving && f.release >= 1.0f && w.z <= aS.floorZ + kLiftHeight)
            {
                f.mode = FootMode::Planted;
                f.lock = w;
                aS.floorZ = std::fmin(aS.floorZ, w.z);
                if (full)
                    LowerRest(aS, w.z);
                f.settled = w.z - SettledHeight(w.z, f.settled, aS.restZ);
                target = PlantedAt(f);
                ++info.planted;
            }
            break;
        case FootMode::Stepping:
            break;
        }
        if (f.mode == FootMode::Stepping)
        {
            // rise in place, move the ground point toward the written ankle at step speed (it may move on meanwhile), set down in place.
            // The foot moves no faster than kStepSpeed in 3D: the rise, the move along the ground and the height change share that speed
            const float maxStep = kStepSpeed * dt, maxRise = std::fmin(f.lift / kStepUpSeconds, kStepSpeed) * dt;
            float used = 0.0f;
            if (f.phase == 0)
            {
                const float h0 = f.h;
                f.h = std::fmin(f.lift, f.h + maxRise);
                used = f.h - h0;
                if (f.h >= f.lift)
                    f.phase = 1;
            }
            else if (f.phase == 1)
            {
                const float rem0 = Horizontal(w, f.from), dz = w.z - f.from.z;
                const float total = std::sqrt(rem0 * rem0 + dz * dz);
                const float k = total > maxStep ? maxStep / total : 1.0f;
                f.from.x += (w.x - f.from.x) * k;
                f.from.y += (w.y - f.from.y) * k;
                f.from.z += dz * k;
                used = maxStep;
                if (Horizontal(w, f.from) < 1e-3f)
                    f.phase = 2;
            }
            else
            {
                const float h0 = f.h;
                f.h = std::fmax(0.0f, f.h - maxRise);
                used = h0 - f.h;
            }
            if (f.phase != 1)
            {
                const float rest = maxStep * maxStep - used * used;
                f.from.z = MoveToward(f.from.z, w.z, rest > 0.0f ? std::sqrt(rest) : 0.0f);
            }
            // what the foot had come down closes calmly on the way to the written ankle
            f.settled = MoveToward(f.settled, std::fmax(f.from.z - groundZ, 0.0f), kSettleSpeed * dt);
            target = Vec3{f.from.x, f.from.y, SettledHeight(f.from.z + f.h, f.settled, aS.restZ)};
            if (f.phase == 2 && f.h <= 0.0f)
            {
                // set down: planted where it landed (while the layer writes), else released toward the incoming pose
                if (aWriting)
                {
                    f.mode = FootMode::Planted;
                    f.lock = f.from;
                    f.settled = f.from.z - target.z;
                    if (full)
                        LowerRest(aS, f.lock.z);
                }
                else
                {
                    f.mode = FootMode::Free;
                    f.from = target;
                    f.settled = 0.0f;
                    f.release = 0.0f;
                }
            }
        }
        else if (f.mode == FootMode::Free && f.release < 1.0f)
        {
            f.release = std::fmin(1.0f, f.release + (dt > 0.0f ? dt / (f.phase == 4 ? kExitReleaseSeconds : kReleaseSeconds) : 1.0f));
            const float s = Smooth01(f.release);
            target = f.from + (w - f.from) * s;
            if (f.phase == 4)
            {
                // the arc's height grows with the largest distance to the incoming ankle seen so far (no lift for a foot that is already
                // there), and the foot does not sink below its plant on the way
                f.stepDist = std::fmax(f.stepDist, Horizontal(w, f.from));
                f.lift = std::fmax(f.lift, std::fmin(f.stepDist * kStepLiftShare, kStepLiftMax));
                target.z = std::fmax(target.z, std::fmin(f.from.z, w.z)) + f.lift * std::sin(3.14159265f * f.release);
                if (f.release >= 1.0f)
                    f.phase = 0;
            }
            else if (f.phase == 3)
            {
                // a released step: from its current height, over an arc of its lift, down on the incoming ankle
                target.z += std::fmax(f.h * (1.0f - s), f.lift * std::sin(3.14159265f * f.release));
                if (f.release >= 1.0f)
                {
                    f.phase = 0;
                    f.h = 0.0f;
                }
            }
        }
        if (f.mode == FootMode::Free && f.settled > 0.0f)
        {
            // lifted by the clip: what the foot had come down closes on the way
            f.settled = std::fmax(0.0f, f.settled - kSettleSpeed * dt);
            target.z = SettledHeight(target.z, f.settled, aS.restZ);
        }
        // return: the share of the clip's leg only falls, along the step (its progress) or the release (its fade)
        const bool clipLeg = aS.returning && f.haveClip;
        if (clipLeg)
        {
            float k = 0.0f;
            if (f.mode == FootMode::Planted)
                k = 1.0f;
            else if (f.mode == FootMode::Stepping)
            {
                // progress along the step: the remaining distance against the largest one of the step (the written ankle may move on
                // during the fade, the step then follows it)
                const float rem = Horizontal(w, f.from);
                f.stepDist = std::fmax(f.stepDist, rem);
                k = f.phase == 2 ? 0.0f : 1.0f - Smooth01(f.stepDist > 1e-3f ? 1.0f - rem / f.stepDist : 1.0f);
            }
            else if (f.release < 1.0f)
                k = 1.0f - Smooth01(f.release);
            // the share falls no faster than the knee plane may turn (kClipKneeRate over the last angle between the two planes): a
            // release fades the foot in kReleaseSeconds, which turned a 20 deg knee plane at ~350 deg/s on a recorded hand-back
            if (f.clipTh > 1e-3f && dt > 0.0f)
                k = std::fmax(k, f.clipK - kClipKneeRate * dt / f.clipTh);
            // the fade rises again (the next strike starts during the hand-back): the kept leg of the last strike leaves with the rest of
            // the fade, so nothing of it is left to drop on the call that reaches the full weight
            if (aWriting && aS.prevFade >= 0.0f && fadeNow > aS.prevFade)
                k = std::fmin(k, f.clipK * (1.0f - fadeNow) / std::fmax(1.0f - aS.prevFade, 1e-3f));
            f.clipK = std::fmin(f.clipK, k);
        }
        // IK whenever the shown ankle is not on the target (also a free foot under a Hips height offset) or the return keeps the clip's leg
        const Vec3 c = cur.leg[s][2].p;
        const Vec3 d = target - c;
        if (math::Dot(d, d) > 1e-8f || (clipLeg && f.clipK > 0.0f))
        {
            const legik::TwoBoneSolution sol = legik::SolveTwoBone(cur.hips, cur.leg[s][0], cur.leg[s][1], cur.leg[s][2], target,
                                                                    cur.leg[s][2].p + math::QuatRotate(cur.leg[s][2].q, Vec3{0.0f, 0.1f, 0.0f}),
                                                                    kLegMaxExtension, kLegSoftExtension, true, true);
            if (sol.status == legik::TwoBoneStatus::kOk)
            {
                Quat local[3] = {sol.local[0], sol.local[1], sol.local[2]};
                // the knee stays a hinge (see SolveHingeLeg) where the Hips height limit folds the leg: the target closer to the hip than
                // the incoming ankle, and the Hips held below the incoming height, both by more than kHingeFoldOn
                const Quat legIn = math::QuatNormalize(math::QuatMul(math::QuatInv(cur.leg[s][0].q), cur.leg[s][1].q));
                info.offHingeDeg = std::fmax(info.offHingeDeg, OffHingeDeg(legIn, sol.local[1]));
                const float fold = std::fmin(legik::Len(c - cur.leg[s][0].p) - legik::Len(target - cur.leg[s][0].p), -aS.hipsOffset);
                info.foldM = std::fmax(info.foldM, fold);
#if defined(UTPP_MELEE_LEGS_MUTATION) && UTPP_MELEE_LEGS_MUTATION == 1
                aKneeHinge = false; // mutation: the two-bone solve as it is
#endif
                Quat hinge[3];
                if (aKneeHinge && fold > kHingeFoldOn &&
                    SolveHingeLeg(cur.hips, cur.leg[s][0], cur.leg[s][1], cur.leg[s][2], target, kLegMaxExtension, kLegSoftExtension, hinge))
                {
                    const float k = Smooth01((fold - kHingeFoldOn) / (kHingeFoldFull - kHingeFoldOn));
                    if (k >= 1.0f)
                        for (int j = 0; j < 3; ++j)
                            local[j] = hinge[j];
                    else
                    {
                        // blend of the two solves, the thigh re-aimed so the ankle stays on the target
                        const Vec3 legOff = math::QuatRotate(math::QuatInv(cur.leg[s][0].q), cur.leg[s][1].p - cur.leg[s][0].p);
                        const Vec3 footOff = math::QuatRotate(math::QuatInv(cur.leg[s][1].q), cur.leg[s][2].p - cur.leg[s][1].p);
                        Quat blend[3];
                        if (AimThigh(cur.hips, cur.leg[s][0].p, math::QuatNlerpShortest(sol.local[0], hinge[0], k),
                                     math::QuatNlerpShortest(sol.local[1], hinge[1], k), legOff, footOff, target, cur.leg[s][2].q, blend))
                            for (int j = 0; j < 3; ++j)
                                local[j] = blend[j];
                    }
                    ++info.hingeLegs;
                }
                if (clipLeg && f.clipK > 0.0f)
                    ClipLegPlane(cur, s, aim::ReadLocal(aBones, uint32_t(aRig.bone[3 + 3 * s])).p, aim::ReadLocal(aBones, uint32_t(aRig.bone[4 + 3 * s])).p,
                                 f.clipKnee, f.clipFoot, f.clipK, local, &f.clipTh);
                for (int j = 0; j < 3; ++j)
                    aim::WriteLocalRot(aBones, uint32_t(aRig.bone[2 + j + 3 * s]), local[j]);
                anyCorrection = true;
            }
        }
        if (f.mode != FootMode::Free || f.release < 1.0f)
            anyCorrection = true;
    }
    aS.writing = aWriting;
    aS.prevFade = fadeNow;
    info.active = true;
    if (!aWriting && (!anyCorrection || aS.tail >= kTailSeconds))
        aS = BorderState{}; // done: the next call shows the incoming pose unchanged
    if (aInfo)
        *aInfo = info;
    return true;
}

// ------------------------------------------------------------------------------------------------ knee guard of the borders
//
// After BorderStep (setting body.kneeGuard, the same limits as the knee guard of the locomotion legs, mm/KneeGuard.hpp): the knee
// rotation the border leg solve adds about the hip-ankle axis against the written pose of the call (measured against the pelvis forward
// of each pose, kneeguard::MeasureLeg) is held within aMax, and the change of that added rotation within aMaxRate per second. The
// correction turns thigh and shin about the hip-ankle axis: the ankle and the foot rotation stay where the borders put them. A leg the
// return hands back (BorderState::returning with the clip's leg kept) is left to the return, whose knee plane is the clip's, not the
// written one. Trusted only where kneeguard trusts the measure of both poses. State per leg: the added rotation shown last; reset
// while the borders are inactive.

struct BorderKneeGuardState
{
    bool have[2] = {false, false};
    float added[2] = {0.0f, 0.0f}; // rad
};

struct BorderKneeGuardInfo
{
    int clamped = 0;   // legs turned back by the limit this call
    int rateLimited = 0; // legs held by the rate limit this call
    float corrDeg = 0.0f; // largest correction this call (deg)
};

// Turns UpLeg and Leg of one leg of the records about its hip-ankle axis by aAngle (rad); the foot keeps its model rotation.
inline bool RotateLegRecords(uint8_t* aBones, const LowerRig& aRig, const LowerModel& aM, int aSide, float aAngle)
{
    const Vec3 ax = aM.leg[aSide][2].p - aM.leg[aSide][0].p;
    const float al = legik::Len(ax);
    if (!(al > 1e-3f) || !std::isfinite(aAngle))
        return false;
    const Quat r = legik::AxisAngle(ax * (1.0f / al), aAngle);
    const Quat qa = math::QuatNormalize(math::QuatMul(r, aM.leg[aSide][0].q));
    const Quat qb = math::QuatNormalize(math::QuatMul(r, aM.leg[aSide][1].q));
    const Quat la = math::QuatNormalize(math::QuatMul(math::QuatInv(aM.hips.q), qa));
    const Quat lc = math::QuatNormalize(math::QuatMul(math::QuatInv(qb), aM.leg[aSide][2].q));
    if (!math::IsFinite(la) || !math::IsFinite(lc))
        return false;
    aim::WriteLocalRot(aBones, uint32_t(aRig.bone[2 + 3 * aSide]), la);
    aim::WriteLocalRot(aBones, uint32_t(aRig.bone[4 + 3 * aSide]), lc);
    return true;
}

// One call after BorderStep. aRef = the lower body before BorderStep of this call (ComputeLowerModel after the write); aBorder = the
// state BorderStep left. Returns true when a leg was turned.
inline bool BorderKneeGuard(BorderKneeGuardState& aG, const BorderState& aBorder, uint8_t* aBones, uint32_t aCount, const LowerRig& aRig,
                            const LowerModel& aRef, float aDt, float aMax, float aMaxRate, BorderKneeGuardInfo* aInfo = nullptr)
{
    BorderKneeGuardInfo info;
    LowerModel cur;
    Vec3 fwdRef{}, fwdCur{};
    if (!aBorder.active || !ComputeLowerModel(aBones, aCount, aRig, cur) ||
        !kneeguard::PelvisForward(aRef.leg[0][0].p, aRef.leg[1][0].p, fwdRef) || !kneeguard::PelvisForward(cur.leg[0][0].p, cur.leg[1][0].p, fwdCur))
    {
        aG = BorderKneeGuardState{};
        if (aInfo)
            *aInfo = info;
        return false;
    }
    const float dt = (std::isfinite(aDt) && aDt > 0.0f) ? (aDt > kMaxDt ? kMaxDt : aDt) : 0.0f;
    bool any = false;
    for (int s = 0; s < 2; ++s)
    {
        const kneeguard::LegKnee before = kneeguard::MeasureLeg(fwdRef, aRef.leg[s][0].p, aRef.leg[s][1].p, aRef.leg[s][2].p);
        const kneeguard::LegKnee after = kneeguard::MeasureLeg(fwdCur, cur.leg[s][0].p, cur.leg[s][1].p, cur.leg[s][2].p);
        // a leg the return hands back (the clip's knee plane toward the incoming one) is owned by the return
        const bool own = aBorder.returning && aBorder.foot[s].haveClip;
        const float w = (before.ok && after.ok && !own) ? std::fmin(before.trust, after.trust) : 0.0f;
        if (!(w > 0.0f))
        {
            aG.have[s] = false;
            continue;
        }
        float corr = 0.0f;
        const float d = kneeguard::detail::Wrap(after.angle - before.angle);
        if (std::fabs(d) > aMax)
        {
            corr = (std::copysign(aMax, d) - d) * w;
            ++info.clamped;
        }
        const float added = kneeguard::detail::Wrap(d + corr);
        float shown = added;
        if (aG.have[s] && dt > 0.0f && aMaxRate > 0.0f)
        {
            const float step = aMaxRate * dt;
            const float dv = kneeguard::detail::Wrap(added - aG.added[s]);
            if (std::fabs(dv) > step)
            {
                const float lim = (std::copysign(step, dv) - dv) * w;
                corr += lim;
                shown = kneeguard::detail::Wrap(added + lim);
                ++info.rateLimited;
            }
        }
        aG.added[s] = shown;
        aG.have[s] = true;
        if (corr != 0.0f && RotateLegRecords(aBones, aRig, cur, s, corr))
        {
            any = true;
            info.corrDeg = std::fmax(info.corrDeg, std::fabs(corr) / kneeguard::kDegToRad);
        }
    }
    if (aInfo)
        *aInfo = info;
    return any;
}

// ------------------------------------------------------------------------------------------------ switch blend (option, default off)
//
// The game switches melee clips with a hard cut in places (a combo that wraps to its first strike, a click late in a strike): the arms
// and the spine above the layer's bones jump by up to 180 deg in one frame. When the layer relocks on another clip or time and some of
// these bones turn by at least kSwitchMinDeg in that frame, the switch blend cross-fades them from the pose this layer left on the
// previous call into the playing clip over kSwitchBlendSeconds (per bone by angle). A switch during a running blend starts it again
// from the pose shown on the previous call.

inline constexpr int kUpperBones = 11;
inline constexpr const char* kUpperNames[kUpperBones] = {"Spine1",       "Spine2",      "Spine3",        "LeftShoulder",
                                                          "LeftArm",      "LeftForeArm", "LeftHand",      "RightShoulder",
                                                          "RightArm",     "RightForeArm", "RightHand"};
inline constexpr float kSwitchBlendSeconds = 0.1f;
inline constexpr float kSwitchMinDeg = 30.0f; // a relock is a cut when some upper bone turns at least this much in its one frame

struct UpperRig
{
    int32_t bone[kUpperBones];
    uint32_t ok = 0;
    UpperRig()
    {
        for (int32_t& b : bone)
            b = -1;
    }
};

// Resolves the upper bones by name (game CName hash). Fail closed: a missing name -> ok = 0.
inline UpperRig ResolveUpperRig(std::span<const uint64_t> aHashes)
{
    UpperRig r;
    for (int k = 0; k < kUpperBones; ++k)
    {
        const uint64_t h = integ::CNameHash(kUpperNames[k]);
        for (size_t i = 0; i < aHashes.size(); ++i)
            if (aHashes[i] == h)
            {
                r.bone[k] = int32_t(i);
                break;
            }
        if (r.bone[k] < 0)
            return UpperRig{};
    }
    r.ok = 1;
    return r;
}

struct SwitchBlendState
{
    bool have = false;            // last holds the upper pose of the previous call
    float progress = 1.0f;        // 1 = no blend running
    Quat last[kUpperBones]{};     // upper locals this layer left on the previous call
    Quat from[kUpperBones]{};     // the pose the running cross-fade starts from
};

// One call. aSwitch = the layer relocked on another clip or time this call (StepInfo::relocked with a clock already running). Returns
// true when the records were changed. Fail closed (state reset, records untouched) for a bad rig / record.
inline bool SwitchBlendStep(SwitchBlendState& aS, uint8_t* aBones, uint32_t aCount, const UpperRig& aRig, bool aSwitch, float aDt,
                            float aSeconds = kSwitchBlendSeconds)
{
    if (!aRig.ok || !aBones)
    {
        aS = SwitchBlendState{};
        return false;
    }
    Quat cur[kUpperBones];
    for (int k = 0; k < kUpperBones; ++k)
    {
        if (aRig.bone[k] < 0 || uint32_t(aRig.bone[k]) >= aCount)
        {
            aS = SwitchBlendState{};
            return false;
        }
        cur[k] = aim::ReadLocal(aBones, uint32_t(aRig.bone[k])).q;
        if (!math::IsFinite(cur[k]))
        {
            aS = SwitchBlendState{};
            return false;
        }
        cur[k] = math::QuatNormalize(cur[k]);
    }
    const float dt = (std::isfinite(aDt) && aDt > 0.0f) ? (aDt > kMaxDt ? kMaxDt : aDt) : 0.0f;
    const float step = aSeconds > 0.0f ? dt / aSeconds : 1.0f;
    bool started = false;
    if (aSwitch && aS.have)
    {
        // a cut: some bone turns by at least kSwitchMinDeg in this one frame (a relock inside a smooth motion is left alone); a switch
        // during a running blend always re-bases it on the pose shown last (no jump)
        float maxDeg = 0.0f;
        for (int k = 0; k < kUpperBones; ++k)
        {
            const float d = std::fabs(math::QuatDot(aS.last[k], cur[k]));
            maxDeg = std::fmax(maxDeg, 2.0f * std::acos(d > 1.0f ? 1.0f : d) * meleebase::kRadToDeg);
        }
        if (aS.progress < 1.0f || maxDeg >= kSwitchMinDeg)
        {
            for (int k = 0; k < kUpperBones; ++k)
                aS.from[k] = aS.last[k];
            aS.progress = std::fmin(1.0f, step); // the switch frame already takes its share of the way
            started = true;
        }
    }
    if (!started && aS.progress < 1.0f)
        aS.progress = std::fmin(1.0f, aS.progress + step);
    bool wrote = false;
    if (aS.progress < 1.0f)
    {
        // from the start pose toward the clip by the angle between them (an nlerp turns faster mid-way on the large angles of a cut)
        for (int b = 0; b < kUpperBones; ++b)
        {
            const Quat d = math::QuatAbs(math::QuatNormalize(math::QuatMul(cur[b], math::QuatInv(aS.from[b]))));
            cur[b] = math::QuatNormalize(math::QuatMul(math::QuatFromScaledAngleAxis(math::QuatToScaledAngleAxis(d) * aS.progress), aS.from[b]));
            aim::WriteLocalRot(aBones, uint32_t(aRig.bone[b]), cur[b]);
        }
        wrote = true;
    }
    for (int k = 0; k < kUpperBones; ++k)
        aS.last[k] = cur[k];
    aS.have = true;
    return wrote;
}
} // namespace utpp::mm::meleepose

// Melee full pose (mm/MeleePose.hpp): data file parsing and synthetic replays per weapon. The clip's upper body (key bones, played at
// 60 fps between the 30 fps rows) runs on a foreign lower body; the layer must write the clip's own lower body time-synchronised with
// the clip, continuously at entry, between strikes and at the hand-back, and hold over a one-frame reference pose.
// Reference pose guard (mm/MeleePoseGuard.hpp): synthetic rigs and the recorded engine poses of <dir>/melee_pose_guard_female.bin.
// usage: utpp_melee_pose_test <dir with utpp_melee_pose_female.bin / utpp_melee_pose_male.bin / melee_pose_guard_female.bin> [<fixture> ...]
// (further fixtures by their magic: "MPG1" reference pose guard, "MPB1" borders and clip choice on recorded frames)
#define _CRT_SECURE_NO_WARNINGS
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "../src/mm/MeleePose.hpp"
#include "../src/mm/MeleePoseGuard.hpp"

using namespace utpp::mm;
using meleepose::LowerPose;
using meleepose::PoseTables;

namespace
{
int g_fail = 0;
void Check(bool aOk, const char* aWhat, double aValue = 0.0)
{
    if (!aOk)
    {
        ++g_fail;
        std::printf("FAIL %s (%.3f)\n", aWhat, aValue);
    }
}

std::vector<uint8_t> ReadFile(const std::string& aPath)
{
    std::ifstream f(aPath, std::ios::binary);
    return std::vector<uint8_t>((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

float AngleDeg(const math::Quat& aA, const math::Quat& aB)
{
    float d = std::fabs(math::QuatDot(math::QuatNormalize(aA), math::QuatNormalize(aB)));
    d = d > 1.0f ? 1.0f : d;
    return 2.0f * std::acos(d) * 57.2957795f;
}

// key locals of the clip at a fractional absolute row (nlerp between rows, clamped to the clip)
void ClipKeys(const PoseTables& aT, uint32_t aClip, float aRow, math::Quat* aKey)
{
    const float first = float(aT.clipFirstRow[aClip]), last = first + float(aT.clipRowCount[aClip] - 1);
    const float p = aRow < first ? first : (aRow > last ? last : aRow);
    const uint32_t i0 = uint32_t(p), i1 = float(i0) + 1.0f <= last ? i0 + 1 : i0;
    for (int k = 0; k < meleebase::kKeyBones; ++k)
    {
        const math::Quat a = meleebase::DecodeQuat(aT.keys + size_t(i0) * meleebase::kRowInts + k * 4);
        const math::Quat b = meleebase::DecodeQuat(aT.keys + size_t(i1) * meleebase::kRowInts + k * 4);
        aKey[k] = math::QuatNlerpShortest(math::QuatNormalize(a), math::QuatNormalize(b), p - float(i0));
    }
}

struct Records
{
    std::vector<uint8_t> bytes = std::vector<uint8_t>(size_t(meleepose::kLowerBones) * integ::kGameBoneStride, 0);
    void Set(const LowerPose& aP)
    {
        for (int k = 0; k < meleepose::kLowerBones; ++k)
        {
            float* r = reinterpret_cast<float*>(bytes.data() + size_t(k) * integ::kGameBoneStride);
            if (k == 0)
            {
                r[0] = aP.hips.x;
                r[1] = aP.hips.y;
                r[2] = aP.hips.z;
            }
            float* q = r + integ::kGameRotOffsetFloats;
            q[0] = aP.q[k].x;
            q[1] = aP.q[k].y;
            q[2] = aP.q[k].z;
            q[3] = aP.q[k].w;
        }
    }
    LowerPose Get() const
    {
        LowerPose p;
        for (int k = 0; k < meleepose::kLowerBones; ++k)
        {
            const aim::Xf l = aim::ReadLocal(bytes.data(), uint32_t(k));
            p.q[k] = l.q;
            if (k == 0)
                p.hips = l.p;
        }
        return p;
    }
};

struct Diff
{
    float rotDeg = 0.0f, hipsM = 0.0f;
};
Diff PoseDiff(const LowerPose& aA, const LowerPose& aB)
{
    Diff d;
    for (int k = 0; k < meleepose::kLowerBones; ++k)
        d.rotDeg = std::fmax(d.rotDeg, AngleDeg(aA.q[k], aB.q[k]));
    d.hipsM = aim::Length(aA.hips - aB.hips);
    return d;
}

bool IsStandingStrike(const char* aName)
{
    const std::string n(aName);
    return (n.find("attack") != std::string::npos) && n.find("deflect") == std::string::npos && n.find("hit") == std::string::npos &&
        n.find("finisher") == std::string::npos;
}

// the engine's lower body: the first row of the table (a standing guard pose) leaning back 8 deg with the hips 3 cm higher - a standing
// base that is not the clip's (set per table in main)
LowerPose g_foreign;
LowerPose ForeignLower() { return g_foreign; }
void SetForeign(const PoseTables& aT)
{
    g_foreign = meleepose::RowPose(aT, 0);
    g_foreign.q[0] = math::QuatNormalize(math::QuatMul(aim::AxisAngle(math::Vec3{1.0f, 0.0f, 0.0f}, 8.0f * aim::kDegF), g_foreign.q[0]));
    g_foreign.hips.z += 0.03f;
}

struct Totals
{
    int strikes = 0;
    float worstRot = 0.0f, worstHips = 0.0f;
};

// limits of the synthetic replay (measured: vs clip <= 7.4 deg / 17.8 mm, entry <= 15.4 deg, between strikes <= 18.2 deg, with
// reference-pose frames the same steps as without; the engine-base run without the layer: 66..127 deg off)
constexpr float kVsClipDeg = 8.0f;
constexpr float kVsClipHipsM = 0.02f;
constexpr float kEaseStepDeg = 16.0f;
constexpr float kBetweenStepDeg = 20.0f;

struct Run
{
    float sameRot = 0.0f, sameHips = 0.0f;   // matched the played clip: written lower body vs the clip at the played time
    float twinRot = 0.0f, twinHips = 0.0f;   // matched another clip with the same upper body (reported, not judged)
    int sameFrames = 0, twinFrames = 0;
    float stepWithin = 0.0f, ownStep = 0.0f;  // largest single-frame step inside strikes / the clip's own largest step there
    float stepBetween = 0.0f, stepEntry = 0.0f, stepExit = 0.0f, stepHipsWithin = 0.0f, ownStepHips = 0.0f;
    int heldFrames = 0, relocks = 0, strikes = 0;
};

// Plays the strikes of one weapon back to back at 60 fps, each from a start offset of 0..2 rows; the upper body crosses from one strike
// to the next over kCross frames (the game's transition blend); the full-body share eases in over 0.15 s at the start and out over
// 0.15 s at the end. aSeamEvery > 0: every aSeamEvery-th frame inside a strike is replaced by the reference pose (identity keys).
Run ReplayWeapon(const PoseTables& aT, const meleepose::Weapon& aW, int aSeamEvery = 0, bool aWrite = true)
{
    constexpr int kCross = 6;
    const float dt = 1.0f / 60.0f;
    meleepose::LowerRig rig;
    for (int k = 0; k < meleepose::kLowerBones; ++k)
        rig.bone[k] = k;
    rig.ok = 1;
    meleepose::State st;
    Records rec;
    Run run;
    LowerPose prevOut = ForeignLower();
    bool havePrev = false;
    std::vector<uint32_t> strikes;
    for (uint32_t c = 0; c < aW.clipCount; ++c)
        if (IsStandingStrike(aT.clipNames[aW.firstClip + c]))
            strikes.push_back(aW.firstClip + c);
    struct Frame
    {
        uint32_t clip;
        float row;
        int inStrike; // frames since the strike started
        bool crossing;
    };
    std::vector<Frame> frames;
    for (size_t s = 0; s < strikes.size(); ++s)
    {
        const uint32_t clip = strikes[s];
        const float first = float(aT.clipFirstRow[clip]), len = float(aT.clipRowCount[clip] - 1), start = float(s % 3);
        const int n = int((len - start) / aT.rowsPerSecond / dt);
        for (int f = 0; f <= n; ++f)
            frames.push_back(Frame{clip, first + start + float(f) * dt * aT.rowsPerSecond, f, s > 0 && f < kCross});
    }
    const int total = int(frames.size()), ease = 9;
    run.strikes = int(strikes.size());
    math::Quat prevKey[meleebase::kKeyBones];
    int sinceRelock = 1000;
    for (int i = 0; i < total; ++i)
    {
        const Frame& fr = frames[size_t(i)];
        math::Quat key[meleebase::kKeyBones];
        ClipKeys(aT, fr.clip, fr.row, key);
        if (fr.crossing)
        {
            // previous strike's last pose -> this strike over kCross frames
            const Frame& last = frames[size_t(i - fr.inStrike - 1)];
            math::Quat from[meleebase::kKeyBones];
            ClipKeys(aT, last.clip, last.row, from);
            for (int k = 0; k < meleebase::kKeyBones; ++k)
                key[k] = math::QuatNlerpShortest(from[k], key[k], float(fr.inStrike + 1) / float(kCross + 1));
        }
        const bool seam = aSeamEvery > 0 && !fr.crossing && fr.inStrike > 8 && (fr.inStrike % aSeamEvery) == 0;
        if (seam)
            for (auto& q : key)
                q = math::Quat{};
        for (int k = 0; k < meleebase::kKeyBones; ++k)
            prevKey[k] = key[k];
        const float share = std::fmin(1.0f, float(i) / float(ease)) * std::fmin(1.0f, float(total - 1 - i) / float(ease));
        rec.Set(ForeignLower());
        LowerPose pose;
        meleepose::StepInfo si;
        const float w = meleepose::Step(st, aT, &aW, key, share, havePrev ? dt : 0.0f, pose, &si);
        if (w > 0.0f && aWrite)
            meleepose::WriteLower(rec.bytes.data(), uint32_t(meleepose::kLowerBones), rig, pose, w);
        const LowerPose out = rec.Get();
        if (si.held)
            ++run.heldFrames;
        sinceRelock = si.relocked ? 0 : sinceRelock + 1;
        const bool settled = sinceRelock > int(meleepose::kRelockBlendSeconds / dt + 0.5f); // the relock cross-fade is over
        if (si.relocked && havePrev && i > ease)
            ++run.relocks;
        if (havePrev)
        {
            const Diff step = PoseDiff(out, prevOut);
            if (i <= ease)
                run.stepEntry = std::fmax(run.stepEntry, step.rotDeg);
            else if (i >= total - 1 - ease)
                run.stepExit = std::fmax(run.stepExit, step.rotDeg);
            else if (fr.crossing || fr.inStrike < kCross + 4 || !settled)
                run.stepBetween = std::fmax(run.stepBetween, step.rotDeg);
            else
            {
                run.stepWithin = std::fmax(run.stepWithin, step.rotDeg);
                run.stepHipsWithin = std::fmax(run.stepHipsWithin, step.hipsM);
                const Diff own = PoseDiff(meleepose::SamplePose(aT, fr.clip, fr.row), meleepose::SamplePose(aT, fr.clip, fr.row - dt * aT.rowsPerSecond));
                run.ownStep = std::fmax(run.ownStep, own.rotDeg);
                run.ownStepHips = std::fmax(run.ownStepHips, own.hipsM);
            }
        }
        prevOut = out;
        havePrev = true;
        // against the clip at the played time: full share, past the crossing, the matcher on a clip
        if (share >= 1.0f && !fr.crossing && fr.inStrike >= kCross + 4 && si.matched && settled)
        {
            const Diff d = PoseDiff(out, meleepose::SamplePose(aT, fr.clip, fr.row));
            const bool same = si.clip == int32_t(fr.clip);
            if (same)
            {
                ++run.sameFrames;
                run.sameRot = std::fmax(run.sameRot, d.rotDeg);
                run.sameHips = std::fmax(run.sameHips, d.hipsM);
            }
            else
            {
                ++run.twinFrames;
                run.twinRot = std::fmax(run.twinRot, d.rotDeg);
                run.twinHips = std::fmax(run.twinHips, d.hipsM);
            }
        }
    }
    return run;
}

void JudgeWeapon(const PoseTables& aT, const meleepose::Weapon& aW, const char* aBody, const char* aWeapon, Totals& aTot)
{
    const Run r = ReplayWeapon(aT, aW);
    std::printf("%-6s %-22s same clip: %4d fr rot %4.1f deg hips %5.1f mm | twin: %4d fr rot %4.1f hips %5.1f mm | step within %4.1f (clip own %4.1f) "
                "hips %4.1f (own %4.1f) mm, between strikes / relock %4.1f, entry %4.1f, exit %4.1f deg, relocks %d (strikes %d)\n",
                aBody, aWeapon, r.sameFrames, r.sameRot, r.sameHips * 1000.0f, r.twinFrames, r.twinRot, r.twinHips * 1000.0f, r.stepWithin, r.ownStep,
                r.stepHipsWithin * 1000.0f, r.ownStepHips * 1000.0f, r.stepBetween, r.stepEntry, r.stepExit, r.relocks, r.strikes);
    aTot.strikes += 1;
    aTot.worstRot = std::fmax(aTot.worstRot, r.sameRot);
    aTot.worstHips = std::fmax(aTot.worstHips, r.sameHips);
    // most frames are matched on the played clip (the rest: sibling clips whose upper body is the same, see the report)
    Check(r.sameFrames > 5 * r.twinFrames && r.sameFrames > 300, "frames matched on the played clip", r.sameFrames);
    // the lower body follows the played clip at the played time (clock tracking error; the cross-fades after a relock are judged as steps)
    Check(r.sameRot < kVsClipDeg, "lower body rotation vs the played clip (deg)", r.sameRot);
    Check(r.sameHips < kVsClipHipsM, "hips position vs the played clip (m)", r.sameHips);
    // the old behaviour (nothing written: the engine's standing base) is far off the clip
    const Run old = ReplayWeapon(aT, aW, 0, false);
    Check(old.sameRot > 2.0f * kVsClipDeg, "without the layer the lower body is off the clip (deg)", old.sameRot);
    // inside a strike the written lower body moves no faster than the clip itself (+ margin for the clock tracking)
    Check(r.stepWithin <= r.ownStep + 3.0f, "step inside strikes vs the clip's own step (deg)", r.stepWithin - r.ownStep);
    Check(r.stepHipsWithin <= r.ownStepHips + 0.02f, "hips step inside strikes vs the clip's own step (m)", r.stepHipsWithin - r.ownStepHips);
    // entry / exit / between strikes: eased (share fade over 9 frames, relock cross-fade over 0.1 s)
    Check(r.stepEntry < kEaseStepDeg, "entry step (deg)", r.stepEntry);
    Check(r.stepExit < kEaseStepDeg, "exit step (deg)", r.stepExit);
    Check(r.stepBetween < kBetweenStepDeg, "step between strikes / at a relock (deg)", r.stepBetween);
    // a one-frame reference pose every 12th frame: held (no dip to the engine base), steps stay in the range of the between-strike ones
    const Run s = ReplayWeapon(aT, aW, 12);
    Check(s.heldFrames > 0, "seam frames held", s.heldFrames);
    Check(s.stepWithin < kBetweenStepDeg, "seam: step inside strikes with reference-pose frames (deg)", s.stepWithin);
    std::printf("       old (no layer): vs played clip rot %.1f deg hips %.1f mm | with seams: step within %.1f deg, held %d\n", old.sameRot,
                old.sameHips * 1000.0f, s.stepWithin, s.heldFrames);
}

void TestParse(const PoseTables& aT)
{
    Check(aT.ok, "parse");
    for (const char* v : {"w_melee_fists", "w_melee_knife", "w_melee_katana", "w_melee_one_hand_blunt", "w_melee_baton"})
        Check(aT.Find(integ::CNameHash(v)) != nullptr, v);
    Check(aT.Find(integ::CNameHash("w_melee_unknown")) == nullptr, "unknown weapon");
    // a truncated / corrupted file fails closed
    std::vector<uint8_t> b = aT.bytes;
    b.resize(b.size() / 2);
    PoseTables bad;
    Check(!meleepose::ParseTables(b, bad) && !bad.ok, "truncated file rejected");
    b = aT.bytes;
    b[0] = 'X';
    Check(!meleepose::ParseTables(b, bad) && !bad.ok, "bad magic rejected");
}

// share 0 (switch off / standing gate closed): nothing is written and the state resets
void TestOff(const PoseTables& aT, const meleepose::Weapon& aW)
{
    meleepose::State st;
    math::Quat key[meleebase::kKeyBones];
    ClipKeys(aT, aW.firstClip, float(aT.clipFirstRow[aW.firstClip]), key);
    LowerPose pose;
    Check(meleepose::Step(st, aT, &aW, key, 0.0f, 0.016f, pose) == 0.0f, "share 0 writes nothing");
    Check(meleepose::Step(st, aT, nullptr, key, 1.0f, 0.016f, pose) == 0.0f, "no weapon section writes nothing");
}

// ------------------------------------------------------------------------------------------------ reference pose guard

void SetRec(std::vector<uint8_t>& aB, uint32_t aBone, const math::Vec3& aP, const math::Quat& aQ)
{
    float* r = reinterpret_cast<float*>(aB.data() + size_t(aBone) * integ::kGameBoneStride);
    r[0] = aP.x;
    r[1] = aP.y;
    r[2] = aP.z;
    r[3] = 1.0f;
    r[4] = aQ.x;
    r[5] = aQ.y;
    r[6] = aQ.z;
    r[7] = aQ.w;
    r[8] = r[9] = r[10] = 1.0f;
    r[11] = 0.0f;
}

math::Quat AxisAngle(float aX, float aY, float aZ, float aDeg)
{
    const float h = aDeg * 0.5f / 57.2957795f, s = std::sin(h), n = std::sqrt(aX * aX + aY * aY + aZ * aZ);
    return math::Quat{aX / n * s, aY / n * s, aZ / n * s, std::cos(h)};
}

// synthetic rig: Root, Hips, Spine, LeftArm, RightArm (under Spine), LeftUpLeg (under Hips), Head (under Spine)
void TestGuardSynthetic()
{
    const char* names[] = {"Root", "Hips", "Spine", "LeftArm", "RightArm", "LeftUpLeg", "Head"};
    const int16_t parents[] = {-1, 0, 1, 2, 2, 1, 2};
    std::vector<uint64_t> h;
    for (const char* n : names)
        h.push_back(integ::CNameHash(n));
    const meleepose::GuardRig rig = meleepose::ResolveGuardRig(h, parents);
    Check(rig.ok == 1 && rig.count == 4, "guard rig = Spine subtree (Spine, both arms, Head)", rig.count);
    // fail closed: no Spine / a cycle
    std::vector<uint64_t> h2 = h;
    h2[2] = integ::CNameHash("Spine9");
    Check(meleepose::ResolveGuardRig(h2, parents).ok == 0, "guard rig without Spine rejected");
    const int16_t cyc[] = {-1, 6, 1, 2, 2, 1, 1};
    Check(meleepose::ResolveGuardRig(h, cyc).ok == 0, "guard rig with a parent cycle rejected");

    const uint32_t nb = 7;
    auto pose = [&](float aLeftDeg, float aRightDeg, float aLegDeg) {
        std::vector<uint8_t> b(size_t(nb) * integ::kGameBoneStride, 0);
        for (uint32_t k = 0; k < nb; ++k)
            SetRec(b, k, math::Vec3{0.0f, 0.1f * float(k), 0.0f}, math::Quat{0, 0, 0, 1});
        SetRec(b, 3, math::Vec3{0.17f, 0, 0}, AxisAngle(0, 0, 1, aLeftDeg));
        SetRec(b, 4, math::Vec3{0.17f, 0, 0}, AxisAngle(0, 1, 1, aRightDeg));
        SetRec(b, 5, math::Vec3{0, 0, 0}, AxisAngle(1, 0, 0, aLegDeg));
        return b;
    };
    // reference frame: both arms the same local (here: identity), the leg elsewhere
    auto refPose = [&](float aLegDeg) {
        std::vector<uint8_t> b = pose(0.0f, 0.0f, aLegDeg);
        SetRec(b, 3, math::Vec3{0.17f, 0, 0}, AxisAngle(0, 0, 1, -22.6f));
        SetRec(b, 4, math::Vec3{0.17f, 0, 0}, AxisAngle(0, 0, 1, -22.6f));
        SetRec(b, 6, math::Vec3{0, 0.3f, 0}, math::Quat{0, 0, 0, 1});
        return b;
    };
    meleepose::GuardState st;
    std::vector<uint8_t> good = pose(40.0f, 30.0f, 5.0f);
    Check(meleepose::GuardStep(st, rig, good.data(), nb, true, 0, 0.0f) == meleepose::GuardResult::Stored, "normal frame stored");
    std::vector<uint8_t> ref = refPose(7.0f);
    Check(meleepose::GuardStep(st, rig, ref.data(), nb, true, 16, 0.016f) == meleepose::GuardResult::Held, "reference frame held");
    bool same = true;
    for (uint32_t k : {2u, 3u, 4u, 6u})
        same = same && std::memcmp(ref.data() + k * integ::kGameBoneStride, good.data() + k * integ::kGameBoneStride, integ::kGameBoneStride) == 0;
    Check(same, "held frame = last good pose of the Spine subtree");
    Check(AngleDeg(meleepose::GuardRot(ref.data(), 5), AxisAngle(1, 0, 0, 7.0f)) < 1e-3f, "legs of the held frame untouched");
    std::vector<uint8_t> ref2 = refPose(7.0f);
    Check(meleepose::GuardStep(st, rig, ref2.data(), nb, true, 33, 0.033f) == meleepose::GuardResult::Held, "second reference frame held");
    std::vector<uint8_t> ref3 = refPose(7.0f);
    Check(meleepose::GuardStep(st, rig, ref3.data(), nb, true, 50, 0.050f) == meleepose::GuardResult::Passed, "third reference frame passes (cap)");
    Check(meleepose::GuardRot(ref3.data(), 3).w != meleepose::GuardRot(good.data(), 3).w, "passed frame unchanged");
    // a normal frame resets the cap; a stale stored pose is never used
    std::vector<uint8_t> good2 = pose(41.0f, 31.0f, 5.0f);
    Check(meleepose::GuardStep(st, rig, good2.data(), nb, true, 66, 0.1f) == meleepose::GuardResult::Stored, "normal frame after the cap stored");
    std::vector<uint8_t> refStale = refPose(7.0f);
    Check(meleepose::GuardStep(st, rig, refStale.data(), nb, true, 200, 0.134f) == meleepose::GuardResult::Passed, "stale stored pose not used");
    // a pose that really rests on the signature without a step (both arms already equal in the stored pose) is left alone
    meleepose::GuardState st2;
    std::vector<uint8_t> sym = refPose(0.0f);
    Check(meleepose::GuardStep(st2, rig, sym.data(), nb, true, 0, 0.0f) == meleepose::GuardResult::Passed, "signature without stored pose passes");
    std::vector<uint8_t> symGood = pose(-22.0f, 30.0f, 0.0f);
    meleepose::GuardStep(st2, rig, symGood.data(), nb, true, 0, 0.0f);
    std::vector<uint8_t> sym2 = refPose(0.0f);
    SetRec(sym2, 4, math::Vec3{0.17f, 0, 0}, AxisAngle(0, 0, 1, -22.4f)); // within the signature, but neither arm moved 20 deg
    SetRec(symGood, 4, math::Vec3{0.17f, 0, 0}, AxisAngle(0, 0, 1, -10.0f));
    meleepose::GuardStep(st2, rig, symGood.data(), nb, true, 16, 0.016f);
    const meleepose::GuardResult rSym = meleepose::GuardStep(st2, rig, sym2.data(), nb, true, 33, 0.016f);
    Check(rSym == meleepose::GuardResult::Passed, "signature without a 20 deg step passes", double(int(rSym)));
    // inactive: nothing stored, the state is cleared
    std::vector<uint8_t> ref4 = refPose(7.0f);
    Check(meleepose::GuardStep(st, rig, ref4.data(), nb, false, 300, 0.0f) == meleepose::GuardResult::Off && !st.have, "inactive clears");

    // GuardEngineWeight: the guard runs with the melee aim tilt fade OR the upper-body mask of the melee state / fists guard
    Check(meleepose::GuardEngineWeight(0.0f, 0.0f) == 0.0f, "engine weight: no melee, no guard -> 0");
    Check(meleepose::GuardEngineWeight(0.0f, 1.0f) == 1.0f, "engine weight: guard stance (tilt 0, mask 1) -> 1");
    Check(meleepose::GuardEngineWeight(0.07f, 1.0f) == 1.0f, "engine weight: first strike (tilt 0.07, mask 1) -> 1");
    Check(meleepose::GuardEngineWeight(0.4f, 0.0f) == 0.4f, "engine weight: tilt alone keeps its value");
    Check(meleepose::GuardEngineWeight(0.0f, 0.3f) == 0.3f, "engine weight: mask fading in -> its weight");
    Check(meleepose::GuardEngineWeight(std::nanf(""), std::numeric_limits<float>::infinity()) == 0.0f, "engine weight: non-finite -> 0");
    Check(meleepose::GuardEngineWeight(-1.0f, 2.0f) == 1.0f, "engine weight: clamped to [0, 1]");
    // Recorded case (first strike out of the fists guard while running): the guard stance shows the game's upper body at mask weight 1
    // with the tilt weight 0; the strike's first frame is the reference pose. With the engine weight the stance frames are stored and the
    // reference frame is replaced. With the tilt weight alone (the old input) the guard was off through the stance and the frame passed.
    {
        meleepose::GuardState now, old;
        bool stanceStored = true, oldOff = true;
        for (int f = 0; f < 6; ++f)
        {
            std::vector<uint8_t> stance = pose(38.0f + float(f), 29.0f, 4.0f), stanceOld = stance;
            stanceStored = stanceStored && meleepose::GuardStep(now, rig, stance.data(), nb, meleepose::GuardEngineWeight(0.0f, 1.0f) > 0.0f,
                                                                int64_t(f) * 16, 0.016f) == meleepose::GuardResult::Stored;
            oldOff = oldOff && meleepose::GuardStep(old, rig, stanceOld.data(), nb, 0.0f > 0.0f, int64_t(f) * 16, 0.016f) ==
                                   meleepose::GuardResult::Off;
        }
        Check(stanceStored, "guard stance (tilt 0, mask 1): every frame stored");
        Check(oldOff, "guard stance with the tilt weight alone: guard off (the defect)");
        std::vector<uint8_t> strike = refPose(4.0f), strikeOld = refPose(4.0f);
        const std::vector<uint8_t> lastStance = pose(43.0f, 29.0f, 4.0f);
        // first strike: tilt fade starts (0.07), mask 1
        Check(meleepose::GuardStep(now, rig, strike.data(), nb, meleepose::GuardEngineWeight(0.07f, 1.0f) > 0.0f, 96, 0.016f) ==
                  meleepose::GuardResult::Held,
              "first strike reference frame after the guard stance: held");
        bool sameAsStance = true;
        for (uint32_t k : {2u, 3u, 4u, 6u})
            sameAsStance = sameAsStance && std::memcmp(strike.data() + k * integ::kGameBoneStride, lastStance.data() + k * integ::kGameBoneStride,
                                                       integ::kGameBoneStride) == 0;
        Check(sameAsStance, "held frame = last guard stance frame");
        Check(meleepose::GuardStep(old, rig, strikeOld.data(), nb, 0.07f > 0.0f, 96, 0.016f) == meleepose::GuardResult::Passed,
              "same frame with the tilt weight alone: passes (no stored pose)");
    }
}

// Recorded engine poses ("MPG1", tools/melee/melee_pose_guard_fixture.py): windows around every reference-pose frame of a melee run plus
// windows around hard cuts and fast strikes (negative controls). Every replaceable reference frame is held, no other frame changes,
// no reference frame reaches the output, and the single-frame hand turns above 100 deg drop to the cuts between two clips.
struct GuardFixtureResult
{
    int frames = 0, signatureIn = 0, held = 0, passed = 0, signatureOut = 0, changedOther = 0, popsIn = 0, popsOut = 0;
    int girdleSig = 0; // frames with the first-person girdle signature (MeleePoseGuard.hpp GirdleSignature) in the recorded engine pose
    bool girdleRig = false;
};

GuardFixtureResult RunGuardFixture(const std::string& aPath, bool aVerbose)
{
    GuardFixtureResult res;
    const std::vector<uint8_t> in = ReadFile(aPath);
    if (in.size() < 12 || std::memcmp(in.data(), "MPG1", 4) != 0)
    {
        Check(false, ("guard fixture missing or bad: " + aPath).c_str());
        return res;
    }
    size_t o = 4;
    auto rd = [&](void* aDst, size_t aN) {
        if (o + aN > in.size())
            throw 1;
        std::memcpy(aDst, in.data() + o, aN);
        o += aN;
    };
    try
    {
        int32_t nb = 0;
        rd(&nb, 4);
        std::vector<int16_t> par(static_cast<size_t>(nb));
        std::vector<std::string> names(static_cast<size_t>(nb));
        std::vector<uint64_t> hashes(static_cast<size_t>(nb));
        for (int32_t i = 0; i < nb; ++i)
        {
            char s[33] = {};
            rd(&par[size_t(i)], 2);
            rd(s, 32);
            names[size_t(i)] = s;
            hashes[size_t(i)] = integ::CNameHash(names[size_t(i)]);
        }
        int32_t body = 0, nwin = 0;
        rd(&body, 4);
        rd(&nwin, 4);
        const meleepose::GuardRig rig = meleepose::ResolveGuardRig(hashes, par);
        Check(rig.ok == 1, "guard rig of the recorded catalogue");
        res.girdleRig = rig.girdleOk != 0;
        int32_t hand[2] = {-1, -1};
        for (int32_t i = 0; i < nb; ++i)
        {
            if (names[size_t(i)] == "LeftHand")
                hand[0] = i;
            if (names[size_t(i)] == "RightHand")
                hand[1] = i;
        }
        // model rotation of a bone (chain through the catalogue parents)
        auto modelRot = [&](const std::vector<uint8_t>& aB, int32_t aBone) {
            math::Quat q{0, 0, 0, 1};
            for (int32_t k = aBone, n = 0; k >= 0 && n < 64; k = par[size_t(k)], ++n)
                q = math::QuatMul(math::QuatNormalize(meleepose::GuardRot(aB.data(), uint32_t(k))), q);
            return q;
        };
        std::vector<int16_t> P(size_t(nb) * 3), Q(size_t(nb) * 4);
        for (int32_t w = 0; w < nwin; ++w)
        {
            char label[33] = {};
            int32_t nf = 0;
            rd(label, 32);
            rd(&nf, 4);
            meleepose::GuardState st;
            double t = 0.0;
            std::vector<uint8_t> prevIn, prevOut;
            int winHeld = 0, winPopsIn = 0, winPopsOut = 0;
            for (int32_t f = 0; f < nf; ++f)
            {
                float dt = 0.0f;
                rd(&dt, 4);
                rd(P.data(), P.size() * 2);
                rd(Q.data(), Q.size() * 2);
                t += double(dt);
                std::vector<uint8_t> b(size_t(nb) * integ::kGameBoneStride, 0);
                for (int32_t i = 0; i < nb; ++i)
                    SetRec(b, uint32_t(i),
                           math::Vec3{P[size_t(i) * 3] * 1e-4f, P[size_t(i) * 3 + 1] * 1e-4f, P[size_t(i) * 3 + 2] * 1e-4f},
                           math::Quat{Q[size_t(i) * 4] / 32767.0f, Q[size_t(i) * 4 + 1] / 32767.0f, Q[size_t(i) * 4 + 2] / 32767.0f,
                                      Q[size_t(i) * 4 + 3] / 32767.0f});
                const std::vector<uint8_t> before = b;
                const bool sig = meleepose::GuardSignature(b.data(), rig);
                res.girdleSig += meleepose::GirdleSignature(b.data(), rig) ? 1 : 0;
                const int64_t now = int64_t(t * 1e6);
                const float age = st.have ? float(double(now - st.ticks) * 1e-6) : 1e9f;
                const meleepose::GuardResult r = meleepose::GuardStep(st, rig, b.data(), uint32_t(nb), true, now, age);
                ++res.frames;
                res.signatureIn += sig ? 1 : 0;
                res.held += r == meleepose::GuardResult::Held ? 1 : 0;
                winHeld += r == meleepose::GuardResult::Held ? 1 : 0;
                res.passed += (sig && r != meleepose::GuardResult::Held) ? 1 : 0;
                res.signatureOut += meleepose::GuardSignature(b.data(), rig) ? 1 : 0;
                if (!sig && std::memcmp(before.data(), b.data(), b.size()) != 0)
                    ++res.changedOther;
                if (!prevIn.empty() && hand[0] >= 0 && hand[1] >= 0)
                {
                    float stepIn = 0.0f, stepOut = 0.0f;
                    for (int s = 0; s < 2; ++s)
                    {
                        stepIn = std::fmax(stepIn, AngleDeg(modelRot(before, hand[s]), modelRot(prevIn, hand[s])));
                        stepOut = std::fmax(stepOut, AngleDeg(modelRot(b, hand[s]), modelRot(prevOut, hand[s])));
                    }
                    winPopsIn += stepIn > 100.0f ? 1 : 0;
                    winPopsOut += stepOut > 100.0f ? 1 : 0;
                }
                prevIn = before;
                prevOut = b;
            }
            res.popsIn += winPopsIn;
            res.popsOut += winPopsOut;
            if (aVerbose)
                std::printf("  guard window %-22s frames %3d held %d  hand steps >100 deg: %d -> %d\n", label, nf, winHeld, winPopsIn, winPopsOut);
        }
    }
    catch (int)
    {
        Check(false, ("guard fixture truncated: " + aPath).c_str());
    }
    std::printf("guard %s: frames %d, reference frames in %d, held %d, passed %d, reference frames out %d, other frames changed %d, "
                "hand steps >100 deg %d -> %d\n",
                aPath.c_str(), res.frames, res.signatureIn, res.held, res.passed, res.signatureOut, res.changedOther, res.popsIn, res.popsOut);
    std::printf("girdle %s: girdle rig %d, frames with the first-person girdle signature %d\n", aPath.c_str(), res.girdleRig ? 1 : 0,
                res.girdleSig);
    return res;
}

void TestGuardRecorded(const std::string& aPath)
{
    const GuardFixtureResult r = RunGuardFixture(aPath, true);
    Check(r.signatureIn >= 29, "recorded reference frames present", r.signatureIn);
    Check(r.held == r.signatureIn && r.passed == 0 && r.signatureOut == 0, "every recorded reference frame held", r.held);
    Check(r.changedOther == 0, "no other recorded frame changed", r.changedOther);
    // what stays: the cuts between two clips whose poses differ (no reference frame) and the jump from the held pose to the next clip
    Check(r.popsOut * 2 < r.popsIn, "hand steps above 100 deg at least halved", r.popsOut);
    // first-person girdle hold: the clavicles of the recorded catalogue resolve (the signature count is reported above: the engine poses
    // of these windows include the game's own first-person clips on one side of the handover)
    Check(r.girdleRig, "girdle rig (both clavicles, one parent) in the recorded catalogue");
}

// ------------------------------------------------------------------------------------------------ first-person girdle hold
// Clavicle local translations recorded in game (Male V, knife strikes while walking, 05:44:45.479 .. 45.580 of an in-game recording
// of 2026-11-15): the third-person strike (rest translation, mirrored), the graph's 5-frame blend toward a first-person pose, then the next
// third-person strike. Synthetic rig: Root, Hips, Spine, Spine3, both clavicles, both upper arms, Head.
void TestGirdleHold()
{
    const char* names[] = {"Root", "Hips", "Spine", "Spine3", "LeftShoulder", "RightShoulder", "LeftArm", "RightArm", "Head"};
    const int16_t parents[] = {-1, 0, 1, 2, 3, 3, 4, 5, 3};
    std::vector<uint64_t> h;
    for (const char* n : names)
        h.push_back(integ::CNameHash(n));
    const meleepose::GuardRig rig = meleepose::ResolveGuardRig(h, parents);
    Check(rig.ok == 1 && rig.girdleOk == 1 && rig.leftClav == 4 && rig.rightClav == 5, "GH-0 girdle rig resolved", rig.girdleOk);
    {
        const int16_t other[] = {-1, 0, 1, 2, 3, 2, 4, 5, 3}; // RightShoulder under Spine: not one parent -> the hold stays off
        Check(meleepose::ResolveGuardRig(h, other).girdleOk == 0 && meleepose::ResolveGuardRig(h, other).ok == 1,
              "GH-0b clavicles with different parents: girdle hold off, reference guard unchanged");
    }
    struct Clav
    {
        float l[3], r[3];
    };
    const Clav restC = {{0.1412f, -0.0891f, -0.0199f}, {0.1412f, -0.0891f, 0.0199f}};
    const Clav fpp[] = {{{0.099f, -0.059f, 0.006f}, {0.114f, -0.049f, -0.034f}}, {{0.068f, -0.038f, 0.025f}, {0.095f, -0.020f, -0.072f}},
                        {{0.050f, -0.024f, 0.037f}, {0.083f, -0.002f, -0.096f}}, {{0.040f, -0.018f, 0.042f}, {0.077f, 0.007f, -0.108f}},
                        {{0.037f, -0.016f, 0.044f}, {0.075f, 0.010f, -0.111f}}};
    const uint32_t nb = 9;
    auto frame = [&](const Clav& aC, float aArmDeg, float aLegDeg) {
        std::vector<uint8_t> b(size_t(nb) * integ::kGameBoneStride, 0);
        for (uint32_t k = 0; k < nb; ++k)
            SetRec(b, k, math::Vec3{0.0f, 0.1f, 0.0f}, math::Quat{0, 0, 0, 1});
        SetRec(b, 4, math::Vec3{aC.l[0], aC.l[1], aC.l[2]}, AxisAngle(0, 0, 1, 10.0f + 0.2f * aArmDeg));
        SetRec(b, 5, math::Vec3{aC.r[0], aC.r[1], aC.r[2]}, AxisAngle(0, 0, 1, -10.0f - 0.2f * aArmDeg));
        SetRec(b, 6, math::Vec3{0.12f, 0, 0}, AxisAngle(0, 1, 0, aArmDeg));
        SetRec(b, 7, math::Vec3{0.12f, 0, 0}, AxisAngle(1, 1, 0, -aArmDeg));
        SetRec(b, 3, math::Vec3{0.1f, 0, 0}, AxisAngle(0, 0, 1, 0.5f * aArmDeg));
        SetRec(b, 1, math::Vec3{0, 0.95f, 0}, AxisAngle(1, 0, 0, aLegDeg));
        return b;
    };
    // the window: 3 third-person frames, the 5 first-person frames, 3 third-person frames; 1/60 s apart
    std::vector<std::vector<uint8_t>> in;
    std::vector<bool> isFpp;
    for (int f = 0; f < 3; ++f, isFpp.push_back(false))
        in.push_back(frame(restC, 20.0f + 3.0f * float(f), 1.0f));
    for (const Clav& c : fpp)
        in.push_back(frame(c, -35.0f, 1.0f)), isFpp.push_back(true);
    for (int f = 0; f < 3; ++f, isFpp.push_back(false))
        in.push_back(frame(restC, 32.0f + 3.0f * float(f), 1.0f));
    auto run = [&](bool aAllowed, std::vector<std::vector<uint8_t>>& aOut, int& aHeld, int& aPassed) {
        meleepose::GuardState st;
        aOut = in;
        aHeld = aPassed = 0;
        for (size_t f = 0; f < aOut.size(); ++f)
        {
            const int64_t now = int64_t(f) * 16667;
            const float age = st.have ? float(double(now - st.ticks) * 1e-6) : 1e9f;
            const meleepose::GuardResult r = meleepose::GirdleStep(st, rig, aOut[f].data(), nb, true, aAllowed, now, age);
            aHeld += r == meleepose::GuardResult::Held ? 1 : 0;
            aPassed += r == meleepose::GuardResult::Passed ? 1 : 0;
        }
    };
    std::vector<std::vector<uint8_t>> out;
    int held = 0, passed = 0;
    run(true, out, held, passed);
    int sigIn = 0, sigOut = 0, otherChanged = 0;
    bool heldIsLast = true;
    for (size_t f = 0; f < in.size(); ++f)
    {
        sigIn += meleepose::GirdleSignature(in[f].data(), rig) ? 1 : 0;
        sigOut += meleepose::GirdleSignature(out[f].data(), rig) ? 1 : 0;
        if (!isFpp[f] && in[f] != out[f])
            ++otherChanged;
        if (isFpp[f])
            for (uint32_t k = 2; k < nb; ++k) // the Spine subtree = the last third-person frame (index 2); Hips (1) stays the frame's own
                heldIsLast = heldIsLast && std::memcmp(out[f].data() + k * integ::kGameBoneStride, in[2].data() + k * integ::kGameBoneStride,
                                                       integ::kGameBoneStride) == 0;
        if (isFpp[f])
            heldIsLast = heldIsLast && std::memcmp(out[f].data() + integ::kGameBoneStride, in[f].data() + integ::kGameBoneStride,
                                                   integ::kGameBoneStride) == 0;
    }
    Check(sigIn == 5, "GH-1a the recorded first-person frames show the signature (5 of 5), the third-person ones do not", sigIn);
    if (!(held == 5 && sigOut == 0))
        std::printf("FAIL GH-1 first-person girdle reaches the output (held %d, signature frames out %d)\n", held, sigOut), ++g_fail;
    Check(heldIsLast, "GH-1b held frames = the last third-person frame for the Spine subtree, Hips untouched");
    Check(otherChanged == 0, "GH-2 third-person frames unchanged bit for bit", otherChanged);
    // not allowed (uncovered weapon / a state left to the game): every frame passes unchanged
    {
        std::vector<std::vector<uint8_t>> o;
        int hh = 0, pp = 0;
        run(false, o, hh, pp);
        Check(o == in && hh == 0 && pp == 5, "GH-3 not allowed: every frame unchanged, the 5 first-person frames pass", hh);
    }
    // a first-person stretch longer than kGirdleHoldSeconds: held while the stored frame is fresh, then passed unchanged
    {
        meleepose::GuardState st;
        int hh = 0, pp = 0;
        for (int f = 0; f < 30; ++f)
        {
            std::vector<uint8_t> b = f < 2 ? frame(restC, 20.0f, 1.0f) : frame(fpp[4], -35.0f, 1.0f);
            const int64_t now = int64_t(f) * 16667;
            const float age = st.have ? float(double(now - st.ticks) * 1e-6) : 1e9f;
            const meleepose::GuardResult r = meleepose::GirdleStep(st, rig, b.data(), nb, true, true, now, age);
            hh += r == meleepose::GuardResult::Held ? 1 : 0;
            pp += r == meleepose::GuardResult::Passed ? 1 : 0;
        }
        // stored at frame 1 (t = 16.7 ms); fresh up to 0.2 s -> frames 2..12 held (age 16.7 .. 183 ms), 13.. passed
        Check(hh == 11 && pp == 17, "GH-4 hold capped at kGirdleHoldSeconds of the last third-person frame", hh);
        meleepose::GuardState st2;
        std::vector<uint8_t> b = frame(fpp[0], -35.0f, 1.0f);
        Check(meleepose::GirdleStep(st2, rig, b.data(), nb, true, true, 0, 1e9f) == meleepose::GuardResult::Passed,
              "GH-5 a first-person frame without a stored third-person frame passes");
        Check(meleepose::GirdleStep(st, rig, b.data(), nb, false, true, 0, 0.0f) == meleepose::GuardResult::Off && !st.have,
              "GH-6 inactive clears");
    }
}
// ------------------------------------------------------------------------------------------------ knee hinge of the border leg solve
//
// Synthetic legs (thigh and shin 0.45 m along their local x, knee flex = minus the rotation about the thigh's local z, rest local of the
// Leg = identity as on both V rigs). The incoming pose rises from a crouch (Hips 0.50 m, knee flex 118 deg) to a standing pose whose knee
// carries a sideways bend comparable to its flex (flex 13 deg, sideways 17 deg: the standing legs of Male V); the borders start at the
// crouch with a short low-weight write and then hold the Hips height (kHipsSpeed) while the incoming pose stands, as in a crouch attack.
// KH-1 the knees stay hinges (roll <= 9.3 deg, sideways <= 23.2 deg: the Male bands of the shape measure); KH-2 the ankles land where the
// two-bone solve puts them (no extra slide); KH-3 a standing correction of 2 cm stays bit for bit the two-bone solve; KH-4 the setup shows
// the fault without the hinge (the check is meaningful).
namespace kneehinge
{
constexpr int kBones = 9; // Root, Hips, Spine, LeftUpLeg, LeftLeg, LeftFoot, RightUpLeg, RightLeg, RightFoot
const char* const kNames[kBones] = {"Root", "Hips", "Spine", "LeftUpLeg", "LeftLeg", "LeftFoot", "RightUpLeg", "RightLeg", "RightFoot"};
const int16_t kParents[kBones] = {-1, 0, 1, 1, 3, 4, 1, 6, 7};

struct LegPose
{
    float hipsZ, thighDeg, flexDeg, devDeg;
};

// the thigh frame maps local x down, y forward, z right (Ry 90 deg in the Hips frame); thighDeg swings it forward about its local z
std::vector<uint8_t> MakePose(const LegPose& aP)
{
    std::vector<uint8_t> b(size_t(kBones) * integ::kGameBoneStride, 0);
    const math::Quat id{0.0f, 0.0f, 0.0f, 1.0f};
    SetRec(b, 0, math::Vec3{}, id);
    SetRec(b, 1, math::Vec3{0.0f, 0.0f, aP.hipsZ}, id);
    SetRec(b, 2, math::Vec3{0.0f, 0.0f, 0.1f}, id);
    for (int s = 0; s < 2; ++s)
    {
        const uint32_t up = s == 0 ? 3u : 6u;
        const math::Quat thigh = math::QuatNormalize(math::QuatMul(AxisAngle(0, 1, 0, 90.0f), AxisAngle(0, 0, 1, aP.thighDeg)));
        SetRec(b, up, math::Vec3{s == 0 ? -0.1f : 0.1f, 0.0f, 0.0f}, thigh);
        const float dev = s == 0 ? -aP.devDeg : aP.devDeg;
        SetRec(b, up + 1, math::Vec3{0.45f, 0.0f, 0.0f}, math::QuatNormalize(math::QuatMul(AxisAngle(0, 0, 1, -aP.flexDeg), AxisAngle(0, 1, 0, dev))));
        SetRec(b, up + 2, math::Vec3{0.45f, 0.0f, 0.0f}, math::QuatNormalize(math::QuatInv(math::QuatMul(thigh, AxisAngle(0, 0, 1, aP.thighDeg - aP.flexDeg)))));
    }
    return b;
}

std::vector<uint8_t> Lerp(const std::vector<uint8_t>& aA, const std::vector<uint8_t>& aB, float aT)
{
    std::vector<uint8_t> o = aA;
    for (uint32_t i = 0; i < uint32_t(kBones); ++i)
    {
        const aim::Xf a = aim::ReadLocal(aA.data(), i), b = aim::ReadLocal(aB.data(), i);
        SetRec(o, i, a.p + (b.p - a.p) * aT, math::QuatNlerpShortest(a.q, b.q, aT));
    }
    return o;
}

struct KneeDeg
{
    float flex, dev, roll;
};
// ZYX of the Leg local (rest local = identity): flex = -z, sideways = |y|, roll = |x|
KneeDeg KneeOf(math::Quat aQ)
{
    const math::Quat q = math::QuatNormalize(aQ);
    const float r00 = 1 - 2 * (q.y * q.y + q.z * q.z), r10 = 2 * (q.x * q.y + q.z * q.w), r20 = 2 * (q.x * q.z - q.y * q.w);
    const float r21 = 2 * (q.y * q.z + q.x * q.w), r22 = 1 - 2 * (q.x * q.x + q.y * q.y);
    return KneeDeg{-std::atan2(r10, r00) * 57.29578f, std::fabs(std::asin(std::fmax(-1.0f, std::fmin(1.0f, -r20)))) * 57.29578f,
                   std::fabs(std::atan2(r21, r22)) * 57.29578f};
}

struct RunResult
{
    float roll = 0.0f, dev = 0.0f, flex = 0.0f, step = 0.0f, hipsSpeed = 0.0f;
    int hingeFrames = 0;
    std::vector<std::vector<uint8_t>> out;
};

// aStand: a standing incoming pose with the borders' plants 2 cm off (a small correction); otherwise the crouch attack entry
RunResult Run(bool aHinge, bool aStand)
{
    std::vector<uint64_t> hashes(kBones);
    for (int i = 0; i < kBones; ++i)
        hashes[size_t(i)] = integ::CNameHash(kNames[i]);
    const meleepose::LowerRig rig = meleepose::ResolveLowerRig(hashes, std::span<const int16_t>(kParents, kBones));
    RunResult r;
    if (!rig.ok)
        return r;
    const std::vector<uint8_t> crouch = MakePose(LegPose{0.50f, 59.0f, 118.0f, 0.0f});
    const std::vector<uint8_t> stand = MakePose(LegPose{0.92f, 6.5f, 13.0f, 17.0f});
    const float dt = 1.0f / 60.0f;
    meleepose::BorderState bs;
    math::Vec3 prev[2]{};
    float prevHips = 0.0f;
    for (int f = 0; f < 36; ++f)
    {
        std::vector<uint8_t> b = aStand ? stand : Lerp(crouch, stand, std::fmin(1.0f, float(f) / 12.0f));
        meleepose::LowerModel pre;
        bool havePre = false;
        if (f == 0)
        {
            // the plants: the crouch (entry) or the standing pose with both ankles 2 cm forward (standing correction)
            std::vector<uint8_t> p = aStand ? MakePose(LegPose{0.92f, 7.5f, 13.0f, 17.0f}) : crouch;
            havePre = meleepose::ComputeLowerModel(p.data(), uint32_t(kBones), rig, pre);
        }
        const bool writing = aStand || f < 3;
        meleepose::BorderInfo bi;
        meleepose::BorderStep(bs, b.data(), uint32_t(kBones), rig, havePre ? &pre : nullptr, writing, writing ? (aStand ? 1.0f : 0.01f) : 0.0f, dt, &bi,
                              false, aHinge);
        if (bi.hingeLegs > 0)
            ++r.hingeFrames;
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), uint32_t(kBones), rig, m);
        for (int s = 0; s < 2; ++s)
        {
            const KneeDeg k = KneeOf(aim::ReadLocal(b.data(), uint32_t(rig.bone[3 + 3 * s])).q);
            r.roll = std::fmax(r.roll, k.roll);
            r.dev = std::fmax(r.dev, k.dev);
            r.flex = std::fmax(r.flex, k.flex);
            if (f > 0)
            {
                const math::Vec3 d = m.leg[s][2].p - prev[s];
                r.step = std::fmax(r.step, std::sqrt(math::Dot(d, d)));
            }
            prev[s] = m.leg[s][2].p;
        }
        if (f > 0)
            r.hipsSpeed = std::fmax(r.hipsSpeed, std::fabs(m.hipsLocalZ - prevHips) / dt);
        prevHips = m.hipsLocalZ;
        r.out.push_back(std::move(b));
    }
    return r;
}
} // namespace kneehinge

void TestKneeHingeSynthetic()
{
    const kneehinge::RunResult on = kneehinge::Run(true, false), off = kneehinge::Run(false, false);
    std::printf("knee hinge, crouch attack entry: two-bone roll %.1f sideways %.1f flex %.1f -> hinge roll %.1f sideways %.1f flex %.1f deg, "
                "%d hinge frames; ankle step max %.2f -> %.2f cm, Hips speed %.2f -> %.2f m/s\n",
                off.roll, off.dev, off.flex, on.roll, on.dev, on.flex, on.hingeFrames, off.step * 100.0f, on.step * 100.0f, off.hipsSpeed, on.hipsSpeed);
    Check(off.roll > 30.0f, "KH-4 the setup shows the shin roll of the two-bone solve", off.roll);
    Check(on.roll <= 9.3f && on.dev <= 23.2f, "KH-1 crouch attack entry: the knees stay hinges (roll <= 9.3, sideways <= 23.2 deg)", on.roll);
    Check(on.flex <= meleepose::kKneeFlexMaxDeg + 0.1f, "KH-1b knee flex within the hinge solve's limit", on.flex);
    float ankleDiff = 0.0f;
    {
        std::vector<uint64_t> hashes(kneehinge::kBones);
        for (int i = 0; i < kneehinge::kBones; ++i)
            hashes[size_t(i)] = integ::CNameHash(kneehinge::kNames[i]);
        const meleepose::LowerRig rig = meleepose::ResolveLowerRig(hashes, std::span<const int16_t>(kneehinge::kParents, kneehinge::kBones));
        for (size_t f = 0; f < on.out.size() && f < off.out.size(); ++f)
        {
            meleepose::LowerModel a, b;
            meleepose::ComputeLowerModel(on.out[f].data(), uint32_t(kneehinge::kBones), rig, a);
            meleepose::ComputeLowerModel(off.out[f].data(), uint32_t(kneehinge::kBones), rig, b);
            for (int s = 0; s < 2; ++s)
            {
                const math::Vec3 d = a.leg[s][2].p - b.leg[s][2].p;
                ankleDiff = std::fmax(ankleDiff, std::sqrt(math::Dot(d, d)));
            }
        }
    }
    std::printf("knee hinge: largest ankle distance hinge vs two-bone %.2f mm\n", ankleDiff * 1000.0f);
    Check(ankleDiff <= 0.002f, "KH-2 the ankles land where the two-bone solve puts them (m)", ankleDiff);
    const kneehinge::RunResult sOn = kneehinge::Run(true, true), sOff = kneehinge::Run(false, true);
    int changed = 0;
    for (size_t f = 0; f < sOn.out.size(); ++f)
        changed += sOn.out[f] != sOff.out[f] ? 1 : 0;
    std::printf("knee hinge, standing 2 cm correction: %d hinge frames, %d frames changed\n", sOn.hingeFrames, changed);
    Check(sOn.hingeFrames == 0 && changed == 0, "KH-3 standing correction bit for bit the two-bone solve", changed);
}

// The next strike starts while the legs are still handed back from the last one: the fade falls from full for 0.2 s and rises again within
// 0.15 s. Both strikes stand on the same ankles with the feet turned apart. The kept foot of the first strike leaves along the rising fade;
// it must not be held until the fade is full and then drop in one call.
void TestStrikeInHandBackSynthetic()
{
    using namespace kneehinge;
    std::vector<uint64_t> hashes(kBones);
    for (int i = 0; i < kBones; ++i)
        hashes[size_t(i)] = integ::CNameHash(kNames[i]);
    const meleepose::LowerRig rig = meleepose::ResolveLowerRig(hashes, std::span<const int16_t>(kParents, kBones));
    const std::vector<uint8_t> base = MakePose(LegPose{0.92f, 6.5f, 13.0f, 0.0f});
    const auto turned = [&](float aDeg) {
        std::vector<uint8_t> b = base;
        for (const uint32_t foot : {5u, 8u})
        {
            const aim::Xf l = aim::ReadLocal(b.data(), foot);
            SetRec(b, foot, l.p, math::QuatNormalize(math::QuatMul(l.q, AxisAngle(0, 0, 1, aDeg))));
        }
        return b;
    };
    const std::vector<uint8_t> first = turned(40.0f), second = turned(-15.0f);
    const float dt = 1.0f / 60.0f;
    meleepose::BorderState bs;
    meleepose::LowerModel pre;
    const bool havePre = meleepose::ComputeLowerModel(base.data(), uint32_t(kBones), rig, pre);
    math::Quat prev[2]{};
    float progress = 1.0f, worst = 0.0f, atFull = 0.0f, ankle = 0.0f;
    bool wasFull = true, handedBack = false;
    for (int f = 0; f < 40; ++f)
    {
        const bool falling = f >= 10 && f < 22;
        if (falling)
            progress -= dt / 0.35f;
        else if (f >= 22)
            progress = std::fmin(1.0f, progress + dt / 0.15f);
        const float w = progress * progress * (3.0f - 2.0f * progress);
        std::vector<uint8_t> b = Lerp(base, f < 22 ? first : second, w);
        meleepose::BorderStep(bs, b.data(), uint32_t(kBones), rig, havePre ? &pre : nullptr, true, w, dt, nullptr, false, true, true, w);
        handedBack = handedBack || bs.returning;
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), uint32_t(kBones), rig, m);
        const bool full = w >= 0.999f;
        for (int s = 0; s < 2; ++s)
        {
            const float turn = f > 0 ? math::QuatAngleBetween(prev[s], m.leg[s][2].q) * 57.29578f : 0.0f;
            worst = std::fmax(worst, turn);
            if (full && !wasFull)
                atFull = std::fmax(atFull, turn);
            const math::Vec3 d = m.leg[s][2].p - pre.leg[s][2].p;
            ankle = std::fmax(ankle, std::sqrt(math::Dot(d, d)));
            prev[s] = m.leg[s][2].q;
        }
        wasFull = full;
    }
    std::printf("strike in the hand-back: largest foot turn per call %.1f deg, on the call that reaches the full weight %.1f deg, ankles off %.2f mm\n",
                worst, atFull, ankle * 1000.0f);
    Check(handedBack, "strike in the hand-back: the setup hands the legs back between the strikes");
    Check(atFull <= 6.0f, "strike in the hand-back: the kept foot does not drop when the next strike reaches the full weight (deg)", atFull);
    Check(worst <= 25.0f, "strike in the hand-back: the feet turn over with the rising fade (deg per call)", worst);
    Check(ankle <= 0.002f, "strike in the hand-back: the ankles stay on their plants (m)", ankle);
}

// ------------------------------------------------------------------------------------------------ height of a held foot (synthetic)
//
// BorderStep on the two-leg rig of the knee hinge tests, clip at full weight, both knees bent, at 25 / 60 / 144 calls per second. The left
// foot of the written pose rises 8 cm, lands in 0.3 s, rests for a second and rises again fast. A landing foot is planted on its way down, up to
// kLiftHeight above the ground. SF-1 it comes to rest where the written foot rests; SF-2 calmly; SF-3 it does not slide; SF-4 the next lift
// counts from the plant height as before. SF-5 a strike that dips its ankles under the ground does not pull the held feet under it. SF-6
// Hips that leave the reach of a held leg take the foot up with them, not along the ground.
namespace heldfoot
{
using namespace kneehinge;

// moves the ankle of leg aSide of the records by aBy (model space); the foot keeps its rotation
void MoveAnkle(std::vector<uint8_t>& aB, const meleepose::LowerRig& aRig, int aSide, math::Vec3 aBy)
{
    meleepose::LowerModel m;
    meleepose::ComputeLowerModel(aB.data(), uint32_t(kBones), aRig, m);
    const auto& l = m.leg[aSide];
    const legik::TwoBoneSolution s = legik::SolveTwoBone(m.hips, l[0], l[1], l[2], l[2].p + aBy, l[2].p + math::Vec3{0.0f, 0.1f, 0.0f}, 0.9999f,
                                                         0.9998f, true, true);
    Check(s.status == legik::TwoBoneStatus::kOk, "held foot: the written pose of the setup");
    for (int j = 0; j < 3; ++j)
        aim::WriteLocalRot(aB.data(), uint32_t(aRig.bone[2 + j + 3 * aSide]), s.local[j]);
}
// one call of a played setup: how far the written ankles stand off the ground pose, the lift of the Hips and what the layer does
struct Call
{
    math::Vec3 by[2]{};
    float hipsUp = 0.0f, weight = 1.0f;
    bool writing = true, capsule = false;
};

struct Track
{
    float dt = 0.0f;
    std::vector<math::Vec3> ankle[2]; // shown, off the ground pose
    std::vector<meleepose::FootMode> mode[2];

    size_t At(float aT) const { return std::min(size_t(aT / dt + 0.5f), mode[0].size() - 1); }
    // largest height (up) of a foot and its largest height change per call from aT0 to aT1
    float Top(int aSide, float aT0, float aT1) const
    {
        float r = -1.0f;
        for (size_t i = At(aT0); i <= At(aT1); ++i)
            r = std::fmax(r, ankle[aSide][i].z);
        return r;
    }
    float Change(int aSide, float aT0, float aT1) const
    {
        float r = 0.0f;
        for (size_t i = At(aT0) + 1; i <= At(aT1); ++i)
            r = std::fmax(r, std::fabs(ankle[aSide][i].z - ankle[aSide][i - 1].z));
        return r;
    }
};

// plays aSeconds of BorderStep on the ground pose; aPre = how far the ankles stand off it before the first call
template <typename F>
Track Play(const std::vector<uint8_t>& aBase, const meleepose::LowerRig& aRig, math::Vec3 aPreL, math::Vec3 aPreR, float aDt, float aSeconds, F&& aCallAt)
{
    meleepose::LowerModel ground, pre;
    meleepose::ComputeLowerModel(aBase.data(), uint32_t(kBones), aRig, ground);
    std::vector<uint8_t> p = aBase;
    MoveAnkle(p, aRig, 0, aPreL);
    MoveAnkle(p, aRig, 1, aPreR);
    meleepose::ComputeLowerModel(p.data(), uint32_t(kBones), aRig, pre);
    meleepose::BorderState bs;
    Track o;
    o.dt = aDt;
    for (int f = 0; float(f) * aDt < aSeconds; ++f)
    {
        const Call c = aCallAt(float(f) * aDt);
        std::vector<uint8_t> b = aBase;
        const aim::Xf h = aim::ReadLocal(b.data(), 1);
        SetRec(b, 1, h.p + math::Vec3{0.0f, 0.0f, c.hipsUp}, h.q);
        for (int s = 0; s < 2; ++s)
            MoveAnkle(b, aRig, s, c.by[s] - math::Vec3{0.0f, 0.0f, c.hipsUp});
        meleepose::BorderStep(bs, b.data(), uint32_t(kBones), aRig, f == 0 ? &pre : nullptr, c.writing, c.writing ? c.weight : 0.0f, aDt, nullptr, c.capsule);
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), uint32_t(kBones), aRig, m);
        for (int s = 0; s < 2; ++s)
        {
            o.ankle[s].push_back(m.leg[s][2].p - ground.leg[s][2].p);
            o.mode[s].push_back(bs.foot[s].mode);
        }
    }
    return o;
}
} // namespace heldfoot

void TestHeldFootHeightSynthetic()
{
    using namespace heldfoot;
    std::vector<uint64_t> hashes(kBones);
    for (int i = 0; i < kBones; ++i)
        hashes[size_t(i)] = integ::CNameHash(kNames[i]);
    const meleepose::LowerRig rig = meleepose::ResolveLowerRig(hashes, std::span<const int16_t>(kParents, kBones));
    const std::vector<uint8_t> base = MakePose(LegPose{0.88f, 20.0f, 40.0f, 0.0f});
    meleepose::LowerModel ground;
    Check(meleepose::ComputeLowerModel(base.data(), uint32_t(kBones), rig, ground), "held foot: setup");
    const float rest = ground.leg[0][2].p.z;
    const auto flat = [](math::Vec3 aA, math::Vec3 aB) { return std::sqrt((aA.x - aB.x) * (aA.x - aB.x) + (aA.y - aB.y) * (aA.y - aB.y)); };
    for (const float hz : {25.0f, 60.0f, 144.0f})
    {
        const float dt = 1.0f / hz;
        // the landing
        {
            meleepose::BorderState bs;
            float plant = 0.0f, landed = -1.0f, late = 0.0f, speed = 0.0f, slide = 0.0f;
            bool lifted = false, planted = false, relift = false, asBefore = true;
            math::Vec3 prev{};
            for (int f = 0; float(f) * dt < 2.0f; ++f)
            {
                const float t = float(f) * dt;
                const float up = 0.08f * (t < 0.2f ? 0.0f
                                                   : (t < 0.35f ? (t - 0.2f) / 0.15f
                                                                : (t < 0.65f ? (0.65f - t) / 0.3f : (t < 1.65f ? 0.0f : std::fmin((t - 1.65f) / 0.05f, 1.0f)))));
                std::vector<uint8_t> b = base;
                MoveAnkle(b, rig, 0, math::Vec3{0.0f, 0.0f, up});
                meleepose::BorderStep(bs, b.data(), uint32_t(kBones), rig, f == 0 ? &ground : nullptr, true, 1.0f, dt);
                meleepose::LowerModel m;
                meleepose::ComputeLowerModel(b.data(), uint32_t(kBones), rig, m);
                const math::Vec3 a = m.leg[0][2].p;
                const bool held = bs.foot[0].mode == meleepose::FootMode::Planted;
                lifted = lifted || !held;
                if (lifted && held && !planted)
                {
                    planted = true;
                    landed = t;
                    plant = bs.foot[0].lock.z;
                }
                else if (planted && !relift)
                {
                    const bool over = rest + up > plant + meleepose::kLiftHeight;
                    asBefore = asBefore && held == !over && (!held || bs.foot[0].lock.z == plant);
                    relift = !held;
                    if (held)
                    {
                        speed = std::fmax(speed, (prev.z - a.z) / dt);
                        slide = std::fmax(slide, flat(a, prev));
                        if (t >= landed + 0.5f && t < 1.65f)
                            late = std::fmax(late, a.z - rest);
                    }
                }
                prev = a;
            }
            std::printf("held foot, %3.0f calls per second: planted %.2f cm over the ground, %.2f cm from 0.5 s after it on, down at %.3f m/s, slides "
                        "%.2f mm per call\n",
                        hz, (plant - rest) * 100.0f, late * 100.0f, speed, slide * 1000.0f);
            Check(planted && plant - rest > 0.01f, "held foot: the setup plants the landing foot above the ground (m)", plant - rest);
            Check(late <= 0.003f, "SF-1 held foot comes to rest on the ground (m)", late);
            Check(speed <= meleepose::kSettleSpeed + 0.002f, "SF-2 held foot comes down calmly (m/s)", speed);
            Check(slide <= 0.0005f, "SF-3 held foot does not slide (m per call)", slide);
            Check(relift && asBefore, "SF-4 the next lift counts from the plant height");
        }
        // both written ankles dip 2 cm under the ground for half a second
        {
            meleepose::BorderState bs;
            float low = 0.0f, written = 0.0f;
            for (int f = 0; float(f) * dt < 1.0f; ++f)
            {
                const float t = float(f) * dt;
                std::vector<uint8_t> b = base;
                for (int s = 0; s < 2; ++s)
                    MoveAnkle(b, rig, s, math::Vec3{0.0f, 0.0f, t < 0.2f || t > 0.7f ? 0.0f : -0.02f});
                meleepose::LowerModel m;
                meleepose::ComputeLowerModel(b.data(), uint32_t(kBones), rig, m);
                written = std::fmin(written, m.leg[0][2].p.z - rest);
                meleepose::BorderStep(bs, b.data(), uint32_t(kBones), rig, f == 0 ? &ground : nullptr, true, 1.0f, dt);
                meleepose::ComputeLowerModel(b.data(), uint32_t(kBones), rig, m);
                for (int s = 0; s < 2; ++s)
                    low = std::fmin(low, m.leg[s][2].p.z - rest);
            }
            Check(written < -0.015f, "held foot: the setup dips the written ankles (m)", written);
            Check(low >= -0.0005f, "SF-5 held feet stay on the ground when the written ankles dip under it (m)", low);
        }
        // the left foot planted 2.5 cm over the ground, then the Hips 25 cm forward and 3 cm up, the written feet 9 cm forward on the ground
        {
            meleepose::BorderState bs;
            std::vector<uint8_t> first = base;
            MoveAnkle(first, rig, 0, math::Vec3{0.0f, 0.0f, 0.025f});
            meleepose::LowerModel pre;
            meleepose::ComputeLowerModel(first.data(), uint32_t(kBones), rig, pre);
            float slide = 0.0f, reach = 0.0f;
            bool held = true;
            for (int f = 0; float(f) * dt < 1.2f; ++f)
            {
                const float k = std::fmin(float(f) * dt / 0.4f, 1.0f);
                std::vector<uint8_t> b = first;
                const aim::Xf h = aim::ReadLocal(b.data(), 1);
                SetRec(b, 1, h.p + math::Vec3{0.0f, 0.25f * k, 0.03f * k}, h.q);
                for (int s = 0; s < 2; ++s)
                    MoveAnkle(b, rig, s, math::Vec3{0.0f, -0.16f * k, (s == 0 ? -0.055f : -0.03f) * k});
                meleepose::BorderStep(bs, b.data(), uint32_t(kBones), rig, f == 0 ? &pre : nullptr, true, 1.0f, dt);
                meleepose::LowerModel m;
                meleepose::ComputeLowerModel(b.data(), uint32_t(kBones), rig, m);
                held = held && bs.foot[0].mode == meleepose::FootMode::Planted;
                slide = std::fmax(slide, flat(m.leg[0][2].p, pre.leg[0][2].p));
                const math::Vec3 l = math::Vec3{pre.leg[0][2].p.x, pre.leg[0][2].p.y, rest} - m.leg[0][0].p;
                reach = std::fmax(reach, std::sqrt(math::Dot(l, l)) / 0.9f);
            }
            std::printf("held foot out of reach: the ground under it at %.3f of the leg's length, slides %.2f mm\n", reach, slide * 1000.0f);
            Check(held && reach > 1.0f, "held foot: the setup takes the ground out of the reach of the held leg", reach);
            Check(slide <= 0.001f, "SF-6 a held foot at the reach of its leg is not pulled along the ground (m)", slide);
        }
    }
}

// The height of a foot between its states, at 25 / 60 / 144 calls per second. The left foot is planted 2.5 cm over the ground and has come down
// to it. SF-7 a written ankle that rises less than a lift leaves it there; SF-8 a layer that starts with both feet above the ground sets them
// on the ground of its clip, at the start and with the next step; SF-9 a leg at the end of its reach takes its foot up over several calls;
// SF-10 a step, a lift, a moving capsule and the end of the writes change the height no faster than they move the foot; SF-11 below full weight a
// held foot keeps its height; SF-12 a first pose off the ground is no ground, SF-13 one
// a little over the start of the layer is.
void TestHeldFootMotionSynthetic()
{
    using namespace heldfoot;
    using meleepose::FootMode;
    std::vector<uint64_t> hashes(kBones);
    for (int i = 0; i < kBones; ++i)
        hashes[size_t(i)] = integ::CNameHash(kNames[i]);
    const meleepose::LowerRig rig = meleepose::ResolveLowerRig(hashes, std::span<const int16_t>(kParents, kBones));
    const std::vector<uint8_t> base = MakePose(LegPose{0.88f, 20.0f, 40.0f, 0.0f});
    const math::Vec3 none{}, plant{0.0f, 0.0f, 0.025f}, high{0.0f, 0.0f, 0.015f};
    const auto ramp = [](float aT, float aT0, float aT1) { return aim::Clampf((aT - aT0) / (aT1 - aT0), 0.0f, 1.0f); };
    for (const float hz : {25.0f, 60.0f, 144.0f})
    {
        const float dt = 1.0f / hz;
        // the written ankle rises 5 cm for half a second, 5.5 cm would be a lift
        {
            const Track t = Play(base, rig, plant, none, dt, 2.2f, [&](float aT) {
                Call c;
                c.by[0].z = 0.05f * (ramp(aT, 1.0f, 1.2f) - ramp(aT, 1.7f, 1.9f));
                return c;
            });
            bool held = true;
            for (const FootMode m : t.mode[0])
                held = held && m == FootMode::Planted;
            const float up = t.Top(0, 1.0f, 2.1f);
            std::printf("held foot, %3.0f calls per second: written ankle up 5 cm, the foot %.2f mm over the ground\n", hz, up * 1000.0f);
            Check(held, "held foot: the setup keeps the written ankle under the height of a lift");
            Check(up <= 0.0005f, "SF-7 a held foot does not rise with the written ankle (m)", up);
        }
        // both feet 1.5 cm over the ground of the clip before the first call, the clip at full weight at once or after 0.13 s
        for (const float fade : {0.0f, 0.13f})
        {
            const Track t = Play(base, rig, high, high, dt, 1.2f, [&](float aT) {
                Call c;
                c.weight = fade > 0.0f ? ramp(aT, 0.0f, fade) : 1.0f;
                c.by[0].z = c.by[1].z = 0.015f * (1.0f - c.weight);
                return c;
            });
            const float up = std::fmax(t.Top(0, 0.7f, 1.1f), t.Top(1, 0.7f, 1.1f));
            Check(up <= 0.003f, "SF-8 feet that start above the ground of the clip come down to it (m)", up);
        }
        // the first pose of the clip stands 1.5 cm over the ground as well: the first step onto the ground takes the other foot along
        {
            const Track t = Play(base, rig, high, high, dt, 2.0f, [&](float aT) {
                Call c;
                c.by[0].z = c.by[1].z = 0.015f * (1.0f - ramp(aT, 0.2f, 0.3f));
                c.by[0].y = 0.2f * ramp(aT, 0.4f, 0.6f);
                return c;
            });
            const float before = t.Top(1, 0.35f, 0.45f), up = std::fmax(t.Top(0, 1.6f, 1.9f), t.Top(1, 1.6f, 1.9f));
            Check(before > 0.01f, "held foot: the setup starts above the ground (m)", before);
            Check(up <= 0.003f, "SF-8b a step onto the ground lowers the standing height of both feet (m)", up);
        }
        // the Hips rise 3.8 cm in one call: the ground under the held foot leaves the soft reach of its leg
        {
            const Track t = Play(base, rig, plant, none, dt, 1.4f, [&](float aT) {
                Call c;
                c.hipsUp = aT < 0.9f ? 0.0f : 0.038f;
                c.by[0].z = c.by[1].z = c.hipsUp;
                return c;
            });
            const float speed = t.Change(0, 0.8f, 1.3f) / dt, up = t.Top(0, 1.2f, 1.3f);
            std::printf("held foot, %3.0f calls per second: the Hips take it %.2f cm up at %.2f m/s\n", hz, up * 100.0f, speed);
            Check(up > 0.008f, "held foot: the setup takes the ground out of the soft reach of the leg (m)", up);
            // (the soft end of the leg solve adds a little to the height the layer asks for)
            Check(speed <= meleepose::kReachRiseSpeed * 1.5f, "SF-9 a leg at the end of its reach takes its foot up calmly (m/s)", speed);
        }
        // what may happen to a foot that has come down 2.5 cm from its plant, from 0.8 s on
        struct Event
        {
            const char* name;
            float speed; // m/s, the height speed of the movement itself (0 = the foot stands where the written ankle stands)
        };
        const float step = meleepose::kStepSpeed;
        const float arc = 0.05f * 3.14159265f / meleepose::kReleaseSeconds; // a released step: over an arc of its lift
        const Event events[] = {{"a step along the ground", step},
                                {"the capsule moves", 0.0f},
                                {"the capsule moves during a step", arc},
                                {"the writes end", 0.0f},
                                {"the writes end beside the foot", step},
                                {"a lift of the clip", step + 0.4f},                 // joins a written ankle that rises at 0.4 m/s
                                {"a step to a foot in the air", step * 1.41421356f}, // the rise and the way to the height of the written ankle
                                {"a short step to a foot in the air", step * 1.41421356f}};
        for (int e = 0; e < int(std::size(events)); ++e)
        {
            const Track t = Play(base, rig, plant, none, dt, 2.2f, [&](float aT) {
                Call c;
                const bool on = aT >= 0.8f - 0.25f * dt;
                if (!on)
                    return c;
                if (e == 0 || e == 2 || e == 6)
                    c.by[0].y = 0.2f;
                if (e == 1 || (e == 2 && aT >= 0.9f))
                    c.capsule = true;
                if (e == 2 && aT >= 0.9f)
                    c.weight = 0.5f;
                if (e == 3 || e == 4)
                    c.writing = false;
                if (e == 4)
                    c.by[0].y = 0.15f;
                if (e == 5)
                    c.by[0].z = 0.08f * (ramp(aT, 0.8f, 1.0f) - ramp(aT, 1.3f, 1.5f));
                if (e == 7)
                    c.by[0].y = 0.04f;
                if (e == 6 || e == 7)
                    c.by[0].z = 0.06f * (1.0f - ramp(aT, 1.1f, 1.2f));
                return c;
            });
            const size_t at = t.At(0.8f);
            const float before = t.ankle[0][at - 1].z, change = t.Change(0, 0.7f, 2.1f), end = t.Top(0, 2.05f, 2.1f);
            const float limit = events[e].speed > 0.0f ? (events[e].speed + meleepose::kSettleSpeed) * dt + 0.0003f : 0.0005f;
            std::printf("held foot, %3.0f calls per second, %s: height changes at most %.2f cm per call (%.2f), %.2f cm at the end\n", hz, events[e].name,
                        change * 100.0f, limit * 100.0f, end * 100.0f);
            Check(before <= 0.0005f, "held foot: the setup has the foot on the ground (m)", before);
            Check(change <= limit, "SF-10 the height of a foot does not jump between its states (m per call)", change);
            Check(end <= 0.003f, "SF-10b the foot stands on the ground again (m)", end);
            if (e == 5)
                Check(t.Top(0, 1.2f, 1.3f) >= 0.078f, "SF-10c a lifted foot reaches the height of the written ankle (m)", t.Top(0, 1.2f, 1.3f));
        }
        // a short lift: the foot lands before the distance it had come down is closed; it does not go up again on its way down
        {
            const Track t = Play(base, rig, plant, none, dt, 1.4f, [&](float aT) {
                Call c;
                c.by[0].z = 0.08f * (ramp(aT, 0.8f, 0.9f) - ramp(aT, 0.95f, 1.05f));
                return c;
            });
            float rise = 0.0f;
            for (size_t i = t.At(0.98f) + 1; i <= t.At(1.3f); ++i)
                rise = std::fmax(rise, t.ankle[0][i].z - t.ankle[0][i - 1].z);
            Check(t.Top(0, 0.8f, 1.0f) > 0.04f, "held foot: the setup lifts the foot shortly (m)", t.Top(0, 0.8f, 1.0f));
            Check(rise <= 0.0005f, "SF-10d a landing foot does not go up again (m per call)", rise);
        }
        // half way down the weight falls to 0.6 for 0.3 s
        {
            const Track t = Play(base, rig, plant, none, dt, 1.4f, [&](float aT) {
                Call c;
                c.weight = aT >= 0.15f && aT < 0.45f ? 0.6f : 1.0f;
                return c;
            });
            const float kept = t.Change(0, 0.2f, 0.4f), again = t.Change(0, 0.4f, 0.6f), from = t.Top(0, 0.3f, 0.3f), end = t.Top(0, 1.2f, 1.3f);
            Check(from > 0.005f, "held foot: the setup lowers the weight half way down (m)", from);
            Check(kept <= 0.0001f, "SF-11 below full weight a held foot keeps its height (m per call)", kept);
            Check(again <= (meleepose::kSettleSpeed + 0.01f) * dt && end <= 0.003f, "SF-11b it goes on coming down at full weight (m per call)", again);
        }
        // the clip starts 5 cm in the air and lands
        {
            const Track t = Play(base, rig, none, none, dt, 1.6f, [&](float aT) {
                Call c;
                c.by[0].z = c.by[1].z = 0.05f * (1.0f - ramp(aT, 0.2f, 0.4f));
                return c;
            });
            const float up = std::fmax(t.Top(0, 1.2f, 1.5f), t.Top(1, 1.2f, 1.5f));
            Check(up <= 0.003f, "SF-12 a first pose off the ground is not taken for the ground (m)", up);
        }
        // the first call finds both feet 0.8 cm under the ground of the clip; the left one steps, then both written ankles dip 2 cm
        {
            const math::Vec3 under{0.0f, 0.0f, -0.008f};
            const Track t = Play(base, rig, under, under, dt, 1.8f, [&](float aT) {
                Call c;
                c.by[0].y = 0.2f * ramp(aT, 0.2f, 0.3f);
                c.by[0].z = c.by[1].z = aT >= 1.0f && aT < 1.5f ? -0.02f : 0.0f;
                return c;
            });
            float low = 0.0f;
            for (size_t i = t.At(0.95f); i <= t.At(1.7f); ++i)
                low = std::fmin(low, t.ankle[0][i].z);
            Check(low >= -0.0005f, "SF-13 a foot that stepped onto the ground of the clip stays on it when the written ankle dips (m)", low);
        }
    }
}

// ------------------------------------------------------------------------------------------------ knee guard of the borders (synthetic)
//
// BorderKneeGuard on the two-leg rig of the knee hinge tests: the right leg of the written pose turned about its hip-ankle axis (what a
// border leg solve may add). KG-1 the added turn is held at the limit, the ankle and the foot rotation stay; KG-2 a turn within the limit
// passes bit for bit; KG-3 the rate limit; KG-4 a leg the return owns is left alone; KG-5 inactive borders change nothing.
void TestBorderKneeGuardSynthetic()
{
    using namespace kneehinge;
    std::vector<uint64_t> hashes(kBones);
    for (int i = 0; i < kBones; ++i)
        hashes[size_t(i)] = integ::CNameHash(kNames[i]);
    const meleepose::LowerRig rig = meleepose::ResolveLowerRig(hashes, std::span<const int16_t>(kParents, kBones));
    Check(rig.ok == 1, "KG-0 rig");
    if (!rig.ok)
        return;
    const std::vector<uint8_t> ref = MakePose(LegPose{0.85f, 20.0f, 40.0f, 0.0f});
    meleepose::LowerModel refM;
    meleepose::ComputeLowerModel(ref.data(), uint32_t(kBones), rig, refM);
    auto turned = [&](float aDeg) {
        std::vector<uint8_t> b = ref;
        meleepose::RotateLegRecords(b.data(), rig, refM, 1, aDeg / 57.2957795f);
        return b;
    };
    auto added = [&](const std::vector<uint8_t>& aB) {
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(aB.data(), uint32_t(kBones), rig, m);
        math::Vec3 f0{}, f1{};
        kneeguard::PelvisForward(refM.leg[0][0].p, refM.leg[1][0].p, f0);
        kneeguard::PelvisForward(m.leg[0][0].p, m.leg[1][0].p, f1);
        const kneeguard::LegKnee a = kneeguard::MeasureLeg(f0, refM.leg[1][0].p, refM.leg[1][1].p, refM.leg[1][2].p);
        const kneeguard::LegKnee b = kneeguard::MeasureLeg(f1, m.leg[1][0].p, m.leg[1][1].p, m.leg[1][2].p);
        return kneeguard::detail::Wrap(b.angle - a.angle) * 57.2957795f;
    };
    const float maxA = 12.0f / 57.2957795f, maxR = 240.0f / 57.2957795f, dt = 1.0f / 60.0f;
    meleepose::BorderState border;
    border.active = true;
    {
        // KG-1
        meleepose::BorderKneeGuardState g;
        std::vector<uint8_t> b = turned(30.0f);
        meleepose::LowerModel before;
        meleepose::ComputeLowerModel(b.data(), uint32_t(kBones), rig, before);
        const bool did = meleepose::BorderKneeGuard(g, border, b.data(), uint32_t(kBones), rig, refM, dt, maxA, maxR);
        meleepose::LowerModel after;
        meleepose::ComputeLowerModel(b.data(), uint32_t(kBones), rig, after);
        const math::Vec3 d = after.leg[1][2].p - before.leg[1][2].p;
        const float footDeg = AngleDeg(after.leg[1][2].q, before.leg[1][2].q);
        std::printf("border knee guard: 30 deg added -> %.2f deg, ankle moved %.3f mm, foot turned %.3f deg\n", added(b), std::sqrt(math::Dot(d, d)) * 1000.0f,
                    footDeg);
        Check(did && std::fabs(added(b) - 12.0f) <= 0.5f, "KG-1 border knee guard: the added knee turn held at the limit (deg)", added(b));
        Check(std::sqrt(math::Dot(d, d)) <= 1e-4f && footDeg <= 0.05f, "KG-1b border knee guard: ankle and foot rotation unchanged", footDeg);
        Check(aim::ReadLocal(b.data(), 3).q.w == aim::ReadLocal(ref.data(), 3).q.w, "KG-1c border knee guard: the other leg unchanged");
    }
    {
        // KG-2
        meleepose::BorderKneeGuardState g;
        std::vector<uint8_t> b = turned(8.0f);
        const std::vector<uint8_t> in = b;
        meleepose::BorderKneeGuard(g, border, b.data(), uint32_t(kBones), rig, refM, dt, maxA, maxR);
        Check(b == in, "KG-2 border knee guard: a turn within the limit passes bit for bit");
    }
    {
        // KG-3: the guard holds the added turn at 0, then the solve adds 10 deg in one frame: at most 240 deg/s x dt = 4 deg
        meleepose::BorderKneeGuardState g;
        std::vector<uint8_t> b0 = ref;
        meleepose::BorderKneeGuard(g, border, b0.data(), uint32_t(kBones), rig, refM, dt, maxA, maxR);
        std::vector<uint8_t> b = turned(10.0f);
        meleepose::BorderKneeGuard(g, border, b.data(), uint32_t(kBones), rig, refM, dt, maxA, maxR);
        std::printf("border knee guard: 10 deg added in one frame -> %.2f deg\n", added(b));
        Check(std::fabs(added(b) - 4.0f) <= 0.3f, "KG-3 border knee guard: rate of the added turn limited (deg per frame)", added(b));
    }
    {
        // KG-4
        meleepose::BorderState ret = border;
        ret.returning = true;
        ret.foot[1].haveClip = true;
        meleepose::BorderKneeGuardState g;
        std::vector<uint8_t> b = turned(30.0f);
        const std::vector<uint8_t> in = b;
        meleepose::BorderKneeGuard(g, ret, b.data(), uint32_t(kBones), rig, refM, dt, maxA, maxR);
        Check(b == in, "KG-4 border knee guard: a leg the return hands back is left to it");
    }
    {
        // KG-5
        meleepose::BorderState idle;
        meleepose::BorderKneeGuardState g;
        g.have[0] = g.have[1] = true;
        std::vector<uint8_t> b = turned(30.0f);
        const std::vector<uint8_t> in = b;
        const bool did = meleepose::BorderKneeGuard(g, idle, b.data(), uint32_t(kBones), rig, refM, dt, maxA, maxR);
        Check(!did && b == in && !g.have[0] && !g.have[1], "KG-5 border knee guard: inactive borders change nothing and reset the state");
    }
}

// ------------------------------------------------------------------------------------------------ borders and clip choice on recorded frames
//
// "MPB1" (tools/melee/melee_pose_border_fixture.py): full-body episodes of a melee run, both recorded stages (stage 0 = the engine pose,
// stage 1 = the pose shown, with the layer as it ran in that session) and the layer's fade per frame.
//   * borders: BorderStep runs on the shown lower body as the written pose. Per foot the ground travel (horizontal path while the ankle is
//     within kLiftHeight of its lowest height in the window) is measured in the entry (0.35 s from the start), at full weight and in the
//     hand-back (from the end on), and the vertical Hips speed in the entry and the hand-back; recorded (as shown) against after the
//     borders. Judged on the windows where the capsule stands.
//   * clip choice: Step runs on the engine keys of stage 0 with the window's weapon section, without the held state and the base
//     preference (free clock) and with them (held clock); reported per window: clip changes, frames on _hit / _deflect clips, and the ground
//     travel of the clip's own feet at full weight.

// ------------------------------------------------------------------------------------------------ model of the runtime call
//
// One call of the runtime (mm/MeleePose.cpp Apply) on plain data: the clip clock and match (Step) on the key bones of the game pose, the write (WriteLower, weight x the full-body fade) and the borders (BorderStep) on the records.
// With the fade closed the state starts over and only the borders' tail runs (BorderStep without a write).

namespace layermodel
{
using namespace meleepose;
struct LayerState
{
    State step;
    BorderState border;
    BorderKneeGuardState knee;
    GuardIdleState idle;
    bool live = false; // the clip clock ran on the previous call (false: the next call is the first of an episode, dt = 0)
};

// switches of the border fixes (all on = the runtime)
struct LayerOptions
{
    bool returnFix = true; // BorderStep aClipLegs: the held leg keeps the clip's knee plane and foot, released with the fade
    bool kneeGuard = true; // KneeGuardStep after the borders
    bool guardHold = false; // standing guard legs (melee.guardFullBody) and the melee state Idle this call: the borders take the fade
    bool guardIdle = true;  // GuardIdleStep while guardHold (false: the frozen guard before it, for comparisons)
};

struct LayerCallInfo
{
    StepInfo step;
    BorderInfo border;
    BorderKneeGuardInfo knee;
    LowerPose pose{};
    float weight = 0.0f;    // Step's weight (before the fade)
    float idle = 0.0f;      // GuardIdleStep's weight
    float written = 0.0f;   // weight written into the records (0 = nothing written)
    bool border0 = false;   // the borders ran this call
};

// aFade = 1 - lowerScale (0 = the standing gate is closed); aDt = seconds since the previous call; aKey may be null (no key bones).
inline void LayerCall(LayerState& aS, const PoseTables& aT, const Weapon* aWeapon, const Quat* aKey, float aFade, float aDt, bool aHoldState,
                      bool aCapsuleMoving, uint8_t* aBones, uint32_t aCount, const LowerRig& aRig, LayerCallInfo* aInfo = nullptr,
                      const LayerOptions* aOpt = nullptr)
{
    const LayerOptions opt = aOpt ? *aOpt : LayerOptions{};
    LayerCallInfo info;
    const float fade = std::isfinite(aFade) ? aim::Clampf(aFade, 0.0f, 1.0f) : 0.0f;
    if (!(fade > 0.0f))
    {
        aS.step = State{};
        aS.idle = GuardIdleState{};
        aS.live = false;
        if (aS.border.active)
        {
            LowerModel ref;
            const bool haveRef = ComputeLowerModel(aBones, aCount, aRig, ref);
            info.border0 = BorderStep(aS.border, aBones, aCount, aRig, nullptr, false, 0.0f, aDt, &info.border, aCapsuleMoving, true, opt.returnFix);
            if (opt.kneeGuard && haveRef)
                BorderKneeGuard(aS.knee, aS.border, aBones, aCount, aRig, ref, aDt, kneeguard::Config{}.maxAfterSwivel, kneeguard::Config{}.maxRate,
                                &info.knee);
        }
        if (!aS.border.active)
            aS.knee = BorderKneeGuardState{};
        if (aInfo)
            *aInfo = info;
        return;
    }
    const float dt = aS.live ? aDt : 0.0f;
    aS.live = true;
    info.weight = Step(aS.step, aT, aWeapon, aKey, 1.0f, dt, info.pose, &info.step, aHoldState);
    if (opt.guardIdle)
        info.idle = GuardIdleStep(aS.idle, aS.step, aT, aWeapon, opt.guardHold && !aCapsuleMoving, dt, info.pose);
    const float wEff = info.weight * fade;
    LowerModel pre;
    const bool havePre = (wEff > 0.0f || opt.guardHold) && !aS.border.active && ComputeLowerModel(aBones, aCount, aRig, pre);
    bool wrote = false;
    if (wEff > 0.0f && WriteLower(aBones, aCount, aRig, info.pose, wEff))
    {
        wrote = true;
        info.written = wEff;
    }
    const bool hold = opt.guardHold;
    LowerModel ref;
    const bool haveRef = (wrote || hold || aS.border.active) && ComputeLowerModel(aBones, aCount, aRig, ref);
    info.border0 = BorderStep(aS.border, aBones, aCount, aRig, havePre ? &pre : nullptr, wrote || hold, hold ? std::fmax(fade, wEff) : wEff, aDt, &info.border,
                              aCapsuleMoving, true, opt.returnFix, fade, hold && fade >= 0.999f);
    if (opt.kneeGuard && haveRef && aS.border.active)
        BorderKneeGuard(aS.knee, aS.border, aBones, aCount, aRig, ref, aDt, kneeguard::Config{}.maxAfterSwivel, kneeguard::Config{}.maxRate,
                        &info.knee);
    else
        aS.knee = BorderKneeGuardState{};
    if (aInfo)
        *aInfo = info;
}
} // namespace layermodel

// ------------------------------------------------------------------------------------------------ switch blend (synthetic)

// Upper bones 0..10 in kUpperNames order; RightArm (8) cuts by aCutDeg at frame 10 of 30 at 60 fps. Returns the largest single-frame
// RightArm step and the frames the blend wrote.
struct SwitchSynth
{
    float maxStep = 0.0f;
    int written = 0, changedAfter = 0;
};

SwitchSynth RunSwitchSynth(float aCutDeg, float aSeconds, bool aSwitchFlag = true)
{
    std::vector<uint64_t> hashes;
    for (const char* n : meleepose::kUpperNames)
        hashes.push_back(integ::CNameHash(n));
    const meleepose::UpperRig rig = meleepose::ResolveUpperRig(hashes);
    meleepose::SwitchBlendState st;
    SwitchSynth r;
    math::Quat prev{0.0f, 0.0f, 0.0f, 1.0f};
    const float dt = 1.0f / 60.0f;
    for (int f = 0; f < 30; ++f)
    {
        std::vector<uint8_t> b(size_t(meleepose::kUpperBones) * integ::kGameBoneStride, 0);
        // the clip turns the arm slowly (1 deg per frame), the cut adds aCutDeg from frame 10 on
        const math::Quat in = AxisAngle(0, 0, 1, float(f) + (f >= 10 ? aCutDeg : 0.0f));
        for (uint32_t k = 0; k < uint32_t(meleepose::kUpperBones); ++k)
            SetRec(b, k, math::Vec3{}, k == 8 ? in : math::Quat{0.0f, 0.0f, 0.0f, 1.0f});
        const std::vector<uint8_t> before = b;
        const bool wrote = meleepose::SwitchBlendStep(st, b.data(), uint32_t(meleepose::kUpperBones), rig, aSwitchFlag && f == 10, dt, aSeconds);
        r.written += wrote ? 1 : 0;
        if (!wrote && b != before)
            ++r.changedAfter;
        const math::Quat out = aim::ReadLocal(b.data(), 8).q;
        if (f > 0)
        {
            const float d = std::fabs(math::QuatDot(math::QuatNormalize(prev), math::QuatNormalize(out)));
            r.maxStep = std::fmax(r.maxStep, 2.0f * std::acos(d > 1.0f ? 1.0f : d) * 57.2957795f);
        }
        prev = out;
    }
    return r;
}

void TestSwitchBlendSynthetic()
{
    const SwitchSynth cut = RunSwitchSynth(150.0f, meleepose::kSwitchBlendSeconds);
    std::printf("switch blend synthetic: 150 deg cut -> largest step %.1f deg, %d frames written\n", cut.maxStep, cut.written);
    // 0.1 s at 60 fps: the cut spread over 6 frames (150 / 6 = 25 deg) plus the clip's own 1 deg per frame
    Check(cut.maxStep <= 150.0f / 6.0f + 2.0f, "switch blend: a 150 deg cut spread over 0.1 s (deg)", cut.maxStep);
    Check(cut.written >= 5 && cut.written <= 6, "switch blend: written on the frames of 0.1 s only", cut.written);
    Check(cut.changedAfter == 0, "switch blend: records untouched outside the blend", cut.changedAfter);
    const SwitchSynth small = RunSwitchSynth(20.0f, meleepose::kSwitchBlendSeconds);
    Check(small.written == 0, "switch blend: a relock below kSwitchMinDeg is left alone", small.written);
    const SwitchSynth noFlag = RunSwitchSynth(150.0f, meleepose::kSwitchBlendSeconds, false);
    Check(noFlag.written == 0 && noFlag.maxStep >= 150.0f, "switch blend: no relock, no blend (the cut stays)", noFlag.maxStep);
    // mutation: a blend that never runs leaves the cut, the first check catches it
    const SwitchSynth mut = RunSwitchSynth(150.0f, 0.0f);
    Check(mut.maxStep > 150.0f / 6.0f + 2.0f, "switch blend: the step check catches a blend that never runs", mut.maxStep);
    // fail closed: no rig
    meleepose::SwitchBlendState st;
    std::vector<uint8_t> b(size_t(meleepose::kUpperBones) * integ::kGameBoneStride, 0);
    Check(!meleepose::SwitchBlendStep(st, b.data(), uint32_t(meleepose::kUpperBones), meleepose::UpperRig{}, true, 0.016f) && !st.have,
          "switch blend: bad rig writes nothing");
}

// Clip switches of the upper body in one window (report, appended to aPath): the clip the layer's matcher follows on the engine keys of
// stage 0 (free clock); at every frame its clip changes, the single-frame step of both hands (orientation and position in the Spine frame)
// and of the Hips (position and orientation in the model frame), before the mod writes (stage 0) and as shown (stage 1).
utpp::mm::BoneTransform ModelOf(const std::vector<uint8_t>& aRec, const std::vector<int16_t>& aPar, int32_t aBone)
{
    int32_t chain[64];
    int n = 0;
    for (int32_t b = aBone; b >= 0 && n < 64; b = aPar[size_t(b)])
        chain[n++] = b;
    utpp::mm::BoneTransform m{math::Vec3{}, math::Quat{0.0f, 0.0f, 0.0f, 1.0f}};
    for (int i = n - 1; i >= 0; --i)
    {
        const aim::Xf l = aim::ReadLocal(aRec.data(), uint32_t(chain[i]));
        m.p = m.p + math::QuatRotate(m.q, l.p);
        m.q = math::QuatNormalize(math::QuatMul(m.q, l.q));
    }
    return m;
}

float AngleBetweenDeg(const math::Quat& aA, const math::Quat& aB)
{
    float d = std::fabs(math::QuatDot(math::QuatNormalize(aA), math::QuatNormalize(aB)));
    d = d > 1.0f ? 1.0f : d;
    return 2.0f * std::acos(d) * 57.2957795f;
}

struct SwitchPose
{
    utpp::mm::BoneTransform hand[2]; // in the Spine frame
    utpp::mm::BoneTransform hips;    // model frame
};

SwitchPose SwitchPoseOf(const std::vector<uint8_t>& aRec, const std::vector<int16_t>& aPar, const int32_t* aBones)
{
    SwitchPose p;
    const utpp::mm::BoneTransform spine = ModelOf(aRec, aPar, aBones[0]);
    const math::Quat inv = math::QuatInv(spine.q);
    for (int s = 0; s < 2; ++s)
    {
        const utpp::mm::BoneTransform h = ModelOf(aRec, aPar, aBones[1 + s]);
        p.hand[s] = utpp::mm::BoneTransform{math::QuatRotate(inv, h.p - spine.p), math::QuatNormalize(math::QuatMul(inv, h.q))};
    }
    p.hips = ModelOf(aRec, aPar, aBones[3]);
    return p;
}

void SwitchTable(const char* aPath, const char* aLabel, const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<uint64_t>& aHashes,
                 const std::vector<int16_t>& aPar, const meleebase::Rig& aKeyRig, const std::vector<std::vector<uint8_t>>& aS0,
                 const std::vector<std::vector<uint8_t>>& aS1, const std::vector<float>& aDt, const std::vector<float>& aFade, bool aHold)
{
    int32_t bones[4] = {-1, -1, -1, -1};
    const char* names[4] = {"Spine", "LeftHand", "RightHand", "Hips"};
    for (int k = 0; k < 4; ++k)
        for (size_t i = 0; i < aHashes.size(); ++i)
            if (aHashes[i] == integ::CNameHash(names[k]))
                bones[k] = int32_t(i);
    if (bones[0] < 0 || bones[1] < 0 || bones[2] < 0 || bones[3] < 0)
        return;
    FILE* f = std::fopen(aPath, "a");
    if (!f)
        return;
    const uint32_t nb = uint32_t(aHashes.size());
    meleepose::State st;
    int32_t lastClip = -1;
    float lastRow = 0.0f, tm = 0.0f;
    for (size_t i = 0; i < aS0.size(); ++i)
    {
        tm += i > 0 ? aDt[i] : 0.0f;
        math::Quat key[meleebase::kKeyBones];
        const bool haveKeys = meleebase::ReadKeys(aS0[i].data(), nb, aKeyRig, key);
        LowerPose pose;
        meleepose::StepInfo si;
        meleepose::Step(st, aT, &aW, haveKeys ? key : nullptr, 1.0f, i > 0 ? aDt[i] : 0.0f, pose, &si, aHold, true);
        if (si.matched && si.clip >= 0 && lastClip >= 0 && si.clip != lastClip && i > 0)
        {
            float step[2][2][2] = {}; // stage, hand, (deg, cm)
            float hips[2][2] = {};    // stage, (cm, deg)
            for (int s = 0; s < 2; ++s)
            {
                const std::vector<std::vector<uint8_t>>& st2 = s == 0 ? aS0 : aS1;
                const SwitchPose a = SwitchPoseOf(st2[i - 1], aPar, bones), b = SwitchPoseOf(st2[i], aPar, bones);
                for (int h = 0; h < 2; ++h)
                {
                    step[s][h][0] = AngleBetweenDeg(a.hand[h].q, b.hand[h].q);
                    const math::Vec3 d = b.hand[h].p - a.hand[h].p;
                    step[s][h][1] = std::sqrt(math::Dot(d, d)) * 100.0f;
                }
                const math::Vec3 dh = b.hips.p - a.hips.p;
                hips[s][0] = std::sqrt(math::Dot(dh, dh)) * 100.0f;
                hips[s][1] = AngleBetweenDeg(a.hips.q, b.hips.q);
            }
            std::fprintf(f, "%-22s t %5.2f s fade %.2f | %-28s fr %5.1f -> %-28s fr %5.1f | hands L/R deg cm s0 %5.1f %4.1f / %5.1f %4.1f  s1 %5.1f %4.1f / "
                            "%5.1f %4.1f | hips cm deg s0 %4.1f %5.1f  s1 %4.1f %5.1f\n",
                         aLabel, tm, aFade[i], aT.clipNames[size_t(lastClip)], lastRow - float(aT.clipFirstRow[size_t(lastClip)]),
                         aT.clipNames[size_t(si.clip)], si.clockRow - float(aT.clipFirstRow[size_t(si.clip)]), step[0][0][0], step[0][0][1],
                         step[0][1][0], step[0][1][1], step[1][0][0], step[1][0][1], step[1][1][0], step[1][1][1], hips[0][0], hips[0][1], hips[1][0],
                         hips[1][1]);
        }
        if (si.clip >= 0)
        {
            lastClip = si.clip;
            lastRow = si.clockRow;
        }
    }
    std::fclose(f);
}

// Switch blend on a recorded window: the layer model on stage 0 with the blend off and on (aSeconds; 0 = a blend that never runs, the
// mutation of the check). Per clip switch: the largest single-frame step of the hands (orientation in the Spine frame, deg) on the switch
// frame with the blend off, and over the blend frames with it on; the frames outside the blends must be byte-identical.
struct SwitchBlendReplay
{
    int switches = 0, bigCuts = 0, bigCutsHalved = 0, blendFrames = 0, changedOutside = 0;
    float worstOff = 0.0f, worstOn = 0.0f;
    float worstRise = 0.0f; // largest increase of the hand step by a blend on a switch below 90 deg (deg)
};

SwitchBlendReplay ReplaySwitchBlend(const char* aLabel, const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<uint64_t>& aHashes,
                                    const std::vector<int16_t>& aPar, const meleebase::Rig& aKeyRig, const meleepose::LowerRig& aLower,
                                    const std::vector<std::vector<uint8_t>>& aS0, const std::vector<float>& aDt, const std::vector<float>& aFade,
                                    bool aHold, float aSeconds, bool aPrint)
{
    SwitchBlendReplay r;
    int32_t bones[4] = {-1, -1, -1, -1};
    const char* names[4] = {"Spine", "LeftHand", "RightHand", "Hips"};
    for (int k = 0; k < 4; ++k)
        for (size_t i = 0; i < aHashes.size(); ++i)
            if (aHashes[i] == integ::CNameHash(names[k]))
                bones[k] = int32_t(i);
    const meleepose::UpperRig upper = meleepose::ResolveUpperRig(aHashes);
    if (bones[0] < 0 || bones[1] < 0 || bones[2] < 0 || bones[3] < 0 || !upper.ok)
        return r;
    const uint32_t nb = uint32_t(aHashes.size());
    const size_t n = aS0.size();
    std::vector<std::vector<uint8_t>> out[2];
    std::vector<int32_t> switchAt, switchFrom, switchTo;
    std::vector<uint8_t> blending(n, 0);
    // the runtime's first melee step: the reference pose guard on the engine pose (the melee mask is on through the window)
    const meleepose::GuardRig grig = meleepose::ResolveGuardRig(aHashes, aPar);
    std::vector<double> tm(n, 0.0);
    for (size_t f = 1; f < n; ++f)
        tm[f] = tm[f - 1] + double(aDt[f]);
    for (int v = 0; v < 2; ++v)
    {
        layermodel::LayerState ls;
        meleepose::SwitchBlendState sb;
        const std::unique_ptr<meleepose::GuardState> gs = std::make_unique<meleepose::GuardState>();
        for (size_t f = 0; f < n; ++f)
        {
            std::vector<uint8_t> b = aS0[f];
            const float age = gs->have ? float(tm[f] - tm[size_t(gs->ticks)]) : 1e9f;
            meleepose::GuardStep(*gs, grig, b.data(), nb, true, int64_t(f), age);
            math::Quat key[meleebase::kKeyBones];
            const bool haveKeys = meleebase::ReadKeys(b.data(), nb, aKeyRig, key);
            const int32_t clipBefore = ls.step.clip;
            layermodel::LayerCallInfo li;
            layermodel::LayerCall(ls, aT, &aW, haveKeys ? key : nullptr, aFade[f], aDt[f], aHold, false, b.data(), nb, aLower, &li);
            const bool sw = li.step.relocked && clipBefore >= 0 && aFade[f] > 0.0f;
            if (v == 0 && sw)
            {
                switchAt.push_back(int32_t(f));
                switchFrom.push_back(clipBefore);
                switchTo.push_back(li.step.clip);
            }
            if (v == 1)
            {
                if (aFade[f] > 0.0f)
                    blending[f] = meleepose::SwitchBlendStep(sb, b.data(), nb, upper, sw, f > 0 ? aDt[f] : 0.0f, aSeconds) ? 1 : 0;
                else
                    sb = meleepose::SwitchBlendState{}; // the runtime resets with the layer
            }
            out[v].push_back(std::move(b));
        }
    }
    auto handStep = [&](int aV, size_t aF) {
        const SwitchPose a = SwitchPoseOf(out[aV][aF - 1], aPar, bones), b = SwitchPoseOf(out[aV][aF], aPar, bones);
        return std::fmax(AngleBetweenDeg(a.hand[0].q, b.hand[0].q), AngleBetweenDeg(a.hand[1].q, b.hand[1].q));
    };
    if (const char* tr = std::getenv("UTPP_SWITCH_TRACE"); tr && aPrint && std::strcmp(tr, aLabel) == 0)
        for (size_t f = 1; f < n; ++f)
            std::printf("    sb f%3zu blend %d hand step off %6.1f on %6.1f\n", f, blending[f], handStep(0, f), handStep(1, f));
    for (size_t f = 0; f < n; ++f)
    {
        if (blending[f])
            ++r.blendFrames;
        else if (out[0][f] != out[1][f])
            ++r.changedOutside;
    }
    for (size_t i = 0; i < switchAt.size(); ++i)
    {
        const int32_t s = switchAt[i];
        if (s <= 0)
            continue;
        ++r.switches;
        // the switch frame and the blend frames after it, in both runs (the clip's own motion counts on both sides)
        float off = handStep(0, size_t(s)), on = handStep(1, size_t(s));
        int frames = 0;
        for (size_t f = size_t(s); f < n && blending[f]; ++f, ++frames)
            if (f + 1 < n)
            {
                off = std::fmax(off, handStep(0, f + 1));
                on = std::fmax(on, handStep(1, f + 1));
            }
        r.worstOff = std::fmax(r.worstOff, off);
        r.worstOn = std::fmax(r.worstOn, on);
        if (off <= 90.0f && frames > 0)
            r.worstRise = std::fmax(r.worstRise, on - off);
        if (off > 90.0f)
        {
            ++r.bigCuts;
            if (on <= 0.5f * off)
                ++r.bigCutsHalved;
        }
        if (aPrint)
            std::printf("  switch blend %-20s frame %3d %-26s -> %-26s hand step %5.1f -> %5.1f deg over %d blend frames\n", aLabel, s,
                        aT.clipNames[size_t(switchFrom[i])], aT.clipNames[size_t(switchTo[i])], off, on, frames);
    }
    return r;
}

struct TravelMetrics
{
    float entry = 0.0f, full = 0.0f, handback = 0.0f, hipsSpeed = 0.0f;
};

// aPhase per frame: 0 none, 1 entry, 2 full weight, 3 hand-back; aFade per frame: 1 = the layer's fade is below full (the Hips speed
// is judged there; at full weight the clip's own Hips motion passes)
TravelMetrics MeasureTravel(const std::vector<math::Vec3>& aL, const std::vector<math::Vec3>& aR, const std::vector<float>& aHipsZ,
                            const std::vector<float>& aDt, const std::vector<uint8_t>& aPhase, const std::vector<uint8_t>& aFade)
{
    TravelMetrics m;
    const size_t n = aL.size();
    for (int s = 0; s < 2; ++s)
    {
        const std::vector<math::Vec3>& a = s == 0 ? aL : aR;
        float lowest = 1e9f;
        for (const math::Vec3& p : a)
            lowest = std::fmin(lowest, p.z);
        float seg = 0.0f;
        for (size_t i = 1; i < n; ++i)
        {
            const bool ground = a[i].z <= lowest + meleepose::kLiftHeight && a[i - 1].z <= lowest + meleepose::kLiftHeight;
            if (!ground || aPhase[i] == 0 || aPhase[i] != aPhase[i - 1])
            {
                seg = 0.0f;
                continue;
            }
            seg += meleepose::Horizontal(a[i], a[i - 1]);
            float& slot = aPhase[i] == 1 ? m.entry : (aPhase[i] == 2 ? m.full : m.handback);
            slot = std::fmax(slot, seg);
        }
    }
    for (size_t i = 1; i < n; ++i)
        if (aFade[i] && aFade[i - 1] && aDt[i] > 0.0f)
            m.hipsSpeed = std::fmax(m.hipsSpeed, std::fabs(aHipsZ[i] - aHipsZ[i - 1]) / aDt[i]);
    return m;
}

bool IsVariant(const char* aName)
{
    const std::string n(aName);
    auto ends = [&](const char* aSuf) {
        const size_t k = std::strlen(aSuf);
        return n.size() > k && n.compare(n.size() - k, k, aSuf) == 0;
    };
    return ends("_hit") || ends("_deflect");
}

struct ChoiceMetrics
{
    int changes = 0, variantFrames = 0, fullFrames = 0;
    int lowFrames = 0; // frames the full-body fade is full but the layer's own weight is below 0.5 (the legs go back to the engine pose)
    float footTravel = 0.0f;
};

// ------------------------------------------------------------------------------------------------ knee return on a recorded strike
//
// Windows labelled "kneeret..." (a standing strike cut with the toe bones, melee_pose_border_fixture.py --extra LeftToeBase
// RightToeBase): the incoming pose of every frame is the standing locomotion pose of the window's first frame (the layer not writing yet;
// the lower body of a standing idle barely moves) with the recorded upper body of that frame, and the layer runs on it as in the game
// (LayerCall: match, write, borders) with the window's fade. Measured per leg on the output: the knee against the toe line (the angle
// of the knee about the hip-ankle axis from the toe direction, both perpendicular to that axis), the ground travel of the ankles (slides)
// and the border steps.

struct KneeReturnMetrics
{
    float kvtRef[2] = {0.0f, 0.0f};    // knee against the toe line on the incoming pose (deg)
    float kvtMax[2] = {0.0f, 0.0f};    // largest |knee against the toe line| over the hand-back (deg)
    float kvtClip[2] = {0.0f, 0.0f};   // ... on the last full-weight frame (the clip's own leg)
    float kvtHi[2] = {-1e9f, -1e9f}, kvtLo[2] = {1e9f, 1e9f}; // range over the hand-back (deg)
    float kvtEntry[2] = {0.0f, 0.0f};  // ... over the entry
    float kvtRate[2] = {0.0f, 0.0f};   // fastest change of the knee against the toe line (deg/s), whole window
    float slide = 0.0f;                // largest ground travel of an ankle (entry, full, hand-back; m)
    float lastSlide = 0.0f;            // largest horizontal ankle move in one frame while low (m)
    int steps = 0;                     // border steps started
    int frames = 0;
    float feetEndErr = 0.0f;           // ankles on the last frame against the incoming pose (m)
};

// knee against the toe line (deg) of one leg on model positions
float KneeVsToeDeg(math::Vec3 aHip, math::Vec3 aKnee, math::Vec3 aAnkle, math::Vec3 aToe)
{
    const math::Vec3 ax = aAnkle - aHip;
    const float al = std::sqrt(math::Dot(ax, ax));
    if (!(al > 1e-4f))
        return 0.0f;
    const math::Vec3 n = ax * (1.0f / al);
    const math::Vec3 k = (aKnee - aHip) - n * math::Dot(aKnee - aHip, n);
    const math::Vec3 f = (aToe - aAnkle) - n * math::Dot(aToe - aAnkle, n);
    return std::atan2(math::Dot(math::Cross(f, k), n), math::Dot(f, k)) * 57.2957795f;
}

std::vector<math::Vec3> ModelPositions(const std::vector<uint8_t>& aB, const std::vector<int16_t>& aPar)
{
    std::vector<aim::Xf> m(aPar.size());
    std::vector<math::Vec3> p(aPar.size());
    for (size_t i = 0; i < aPar.size(); ++i)
    {
        const aim::Xf l = aim::ReadLocal(aB.data(), uint32_t(i));
        m[i] = aPar[i] >= 0 ? aim::Mul(m[size_t(aPar[i])], l) : l;
        p[i] = m[i].p;
    }
    return p;
}

KneeReturnMetrics RunKneeReturn(const char* aLabel, const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<uint64_t>& aHashes,
                                const std::vector<int16_t>& aPar, const meleebase::Rig& aKeyRig, const meleepose::LowerRig& aLower,
                                const std::vector<std::vector<uint8_t>>& aS1, const std::vector<std::vector<uint8_t>>& aS0,
                                const std::vector<float>& aDt, const std::vector<float>& aWeight, const std::vector<uint8_t>& aPhase, bool aHold,
                                const layermodel::LayerOptions& aOpt, std::vector<std::vector<uint8_t>>* aOut = nullptr)
{
    KneeReturnMetrics r;
    auto find = [&](const char* aName) {
        const uint64_t h = integ::CNameHash(aName);
        for (size_t i = 0; i < aHashes.size(); ++i)
            if (aHashes[i] == h)
                return int32_t(i);
        return int32_t(-1);
    };
    const int32_t toe[2] = {find("LeftToeBase"), find("RightToeBase")};
    if (toe[0] < 0 || toe[1] < 0 || aS1.empty())
        return r;
    // the bones of the incoming lower body: Hips, its ancestors, the legs and the toes (everything that is not above Spine)
    std::vector<uint8_t> lowerMask(aPar.size(), 0);
    for (int32_t b = aLower.bone[0]; b >= 0; b = aPar[size_t(b)])
        lowerMask[size_t(b)] = 1;
    for (int k = 1; k < meleepose::kLowerBones; ++k)
        lowerMask[size_t(aLower.bone[k])] = 1;
    lowerMask[size_t(toe[0])] = lowerMask[size_t(toe[1])] = 1;
    const std::vector<uint8_t>& base = aS1[0];
    layermodel::LayerState ls;
    std::vector<math::Vec3> la, ra;
    std::vector<float> hz;
    std::vector<uint8_t> fade(aS1.size(), 0);
    float prev[2] = {0.0f, 0.0f};
    const char* trace = std::getenv("UTPP_KNEERET_TRACE");
    const meleepose::LowerModel in0 = [&] {
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(base.data(), uint32_t(aPar.size()), aLower, m);
        return m;
    }();
    float lowest[2] = {in0.leg[0][2].p.z, in0.leg[1][2].p.z};
    std::vector<math::Vec3> prevAnkle(2);
    LowerPose engine{};
    bool haveEngine = false;
    for (size_t f = 0; f < aS1.size(); ++f)
    {
        std::vector<uint8_t> b = aS0[f];
        for (size_t i = 0; i < aPar.size(); ++i)
            if (lowerMask[i])
                std::memcpy(b.data() + i * integ::kGameBoneStride, base.data() + i * integ::kGameBoneStride, integ::kGameBoneStride);
        // the game's own lower body under the full-body fade (the blend writes MM with lowerScale = 1 - fade over it): the graph plays
        // the same melee clip, so the clip pose the layer played last stands in for it
        if (haveEngine && aWeight[f] > 0.0f)
            meleepose::WriteLower(b.data(), uint32_t(aPar.size()), aLower, engine, aWeight[f]);
        math::Quat key[meleebase::kKeyBones];
        const bool haveKeys = meleebase::ReadKeys(b.data(), uint32_t(aPar.size()), aKeyRig, key);
        layermodel::LayerCallInfo li;
        layermodel::LayerCall(ls, aT, &aW, haveKeys ? key : nullptr, aWeight[f], aDt[f], aHold, false, b.data(), uint32_t(aPar.size()), aLower, &li,
                              &aOpt);
        r.steps += li.border.stepStarted ? 1 : 0;
        if (li.weight > 0.0f)
        {
            engine = li.pose;
            haveEngine = true;
        }
        const std::vector<math::Vec3> p = ModelPositions(b, aPar);
        for (int s = 0; s < 2; ++s)
        {
            const float k = KneeVsToeDeg(p[size_t(aLower.bone[2 + 3 * s])], p[size_t(aLower.bone[3 + 3 * s])], p[size_t(aLower.bone[4 + 3 * s])],
                                         p[size_t(toe[s])]);
            if (f == 0)
                r.kvtRef[s] = k;
            if (aPhase[f] == 2)
                r.kvtClip[s] = k;
            if (aPhase[f] == 3)
            {
                r.kvtMax[s] = std::fmax(r.kvtMax[s], std::fabs(k));
                r.kvtHi[s] = std::fmax(r.kvtHi[s], k);
                r.kvtLo[s] = std::fmin(r.kvtLo[s], k);
            }
            if (aPhase[f] == 1)
                r.kvtEntry[s] = std::fmax(r.kvtEntry[s], std::fabs(k));
            if (f > 0 && aDt[f] > 0.0f)
                r.kvtRate[s] = std::fmax(r.kvtRate[s], std::fabs(k - prev[s]) / aDt[f]);
            prev[s] = k;
            const math::Vec3 a = p[size_t(aLower.bone[4 + 3 * s])];
            if (f > 0 && a.z <= lowest[s] + meleepose::kLiftHeight && prevAnkle[size_t(s)].z <= lowest[s] + meleepose::kLiftHeight)
                r.lastSlide = std::fmax(r.lastSlide, meleepose::Horizontal(a, prevAnkle[size_t(s)]));
            prevAnkle[size_t(s)] = a;
        }
        if (trace && std::strcmp(trace, aLabel) == 0)
        {
            const math::Vec3 L = p[size_t(aLower.bone[4])], R = p[size_t(aLower.bone[7])];
            std::printf("    f%3zu ph%d fade %.2f w %.2f st%d feet %d%d hipsOff %5.1f fold %5.1f k %.2f %.2f | kvt L %6.1f R %6.1f | L %6.3f %6.3f %6.3f "
                        "R %6.3f %6.3f %6.3f\n",
                        f, aPhase[f], aWeight[f], li.written, li.border.stepStarted ? 1 : 0, int(ls.border.foot[0].mode), int(ls.border.foot[1].mode),
                        li.border.hipsOffset * 100.0f, li.border.foldM * 100.0f, ls.border.foot[0].clipK, ls.border.foot[1].clipK,
                        KneeVsToeDeg(p[size_t(aLower.bone[2])], p[size_t(aLower.bone[3])], L, p[size_t(toe[0])]),
                        KneeVsToeDeg(p[size_t(aLower.bone[5])], p[size_t(aLower.bone[6])], R, p[size_t(toe[1])]), L.x, L.y, L.z, R.x, R.y, R.z);
        }
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), uint32_t(aPar.size()), aLower, m);
        la.push_back(m.leg[0][2].p);
        ra.push_back(m.leg[1][2].p);
        hz.push_back(m.hipsLocalZ);
        fade[f] = (aPhase[f] == 1 || aPhase[f] == 3) && li.written < 0.999f ? 1 : 0;
        if (f + 1 == aS1.size())
            for (int s = 0; s < 2; ++s)
            {
                const math::Vec3 d = m.leg[s][2].p - in0.leg[s][2].p;
                r.feetEndErr = std::fmax(r.feetEndErr, std::sqrt(math::Dot(d, d)));
            }
        if (aOut)
            aOut->push_back(std::move(b));
        ++r.frames;
    }
    const TravelMetrics tmx = MeasureTravel(la, ra, hz, aDt, aPhase, fade);
    r.slide = std::fmax(tmx.entry, std::fmax(tmx.full, tmx.handback));
    return r;
}

// Standing guard stance (melee.guardFullBody) on a recorded standing strike: a modelled sequence of the locomotion idle (the window's
// first frame), the full-body fade into the guard stance (the clip's own end pose: every fists clip ends in the guard), the guard,
// the recorded strike at full fade, the guard again and the fade back to the idle. Per frame the input is the idle lower body with
// the guard stance written over it at the fade (the game's blend); the layer runs on it with and without the option.
struct GuardStanceMetrics
{
    int stepsEntry = 0, stepsStrike = 0, stepsExit = 0;
    float slide = 0.0f;      // largest ground travel of an ankle between two frames while low (m)
    float feetEndErr = 0.0f; // feet against the idle at the end (m)
    int frames = 0;
    int guardWrites = 0;     // frames outside the strike where the layer wrote a clip pose (Step locked on the guard keys)
};

GuardStanceMetrics RunGuardStance(const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<int16_t>& aPar, const meleebase::Rig& aKeyRig,
                                  const meleepose::LowerRig& aLower, const std::vector<std::vector<uint8_t>>& aS0,
                                  const std::vector<std::vector<uint8_t>>& aS1, const std::vector<float>& aWeight, const std::vector<uint8_t>& aPhase,
                                  bool aHold, bool aOption, bool aCapsuleMovingExit, std::vector<std::vector<uint8_t>>* aOut = nullptr)
{
    GuardStanceMetrics r;
    const uint32_t nb = uint32_t(aPar.size());
    // the guard stance: the clip pose the layer plays on the last written frame of the window
    LowerPose guard{};
    bool haveGuard = false;
    int guardSrc = -1; // the window frame of that pose: its key bones (the guard of the upper body) drive the clock in the guard stages
    {
        layermodel::LayerState ls;
        for (size_t f = 0; f < aS1.size(); ++f)
        {
            std::vector<uint8_t> b = aS0[f];
            math::Quat key[meleebase::kKeyBones];
            const bool haveKeys = meleebase::ReadKeys(b.data(), nb, aKeyRig, key);
            layermodel::LayerCallInfo li;
            layermodel::LayerCall(ls, aT, &aW, haveKeys ? key : nullptr, 1.0f, 1.0f / 60.0f, aHold, false, b.data(), nb, aLower, &li);
            if (li.weight > 0.0f && aPhase[f] >= 1 && aPhase[f] <= 3)
            {
                guard = li.pose;
                haveGuard = true;
                guardSrc = int(f);
            }
        }
    }
    if (!haveGuard)
        return r;
    const std::vector<uint8_t>& idle = aS1[0];
    struct Frame
    {
        int stage;   // 0 idle, 1 entry, 2 guard, 3 strike, 4 guard, 5 exit, 6 idle
        float fade;
        int src;     // strike: the window frame whose key bones drive the clip clock
    };
    std::vector<Frame> seq;
    const int kRamp = 12; // 0.2 s at 60 Hz, the full-body fade
    for (int i = 0; i < 10; ++i)
        seq.push_back({0, 0.0f, -1});
    for (int i = 1; i <= kRamp; ++i)
        seq.push_back({1, meleepose::Smooth01(float(i) / float(kRamp)), -1});
    for (int i = 0; i < 20; ++i)
        seq.push_back({2, 1.0f, -1});
    for (size_t f = 0; f < aS1.size(); ++f)
        if (aWeight[f] > 0.0f)
            seq.push_back({3, 1.0f, int(f)});
    for (int i = 0; i < 20; ++i)
        seq.push_back({4, 1.0f, -1});
    for (int i = 1; i <= kRamp; ++i)
        seq.push_back({5, 1.0f - meleepose::Smooth01(float(i) / float(kRamp)), -1});
    for (int i = 0; i < 40; ++i)
        seq.push_back({6, 0.0f, -1});
    layermodel::LayerState ls;
    layermodel::LayerOptions opt;
    std::vector<math::Vec3> ank[2];
    int inStrike = 0, afterStrike = 0;
    for (const Frame& fr : seq)
    {
        // the option off: the full-body fade opens with the strike and closes after it (0.2 s each way; the guard keeps the locomotion
        // legs)
        const bool guardStage = fr.stage >= 1 && fr.stage <= 5;
        inStrike = fr.stage == 3 ? inStrike + 1 : inStrike;
        afterStrike = fr.stage > 3 ? afterStrike + 1 : 0;
        const float fade = aOption ? fr.fade
                         : fr.stage == 3 ? meleepose::Smooth01(float(inStrike) / float(kRamp))
                         : fr.stage > 3  ? 1.0f - meleepose::Smooth01(float(afterStrike) / float(kRamp))
                                         : 0.0f;
        std::vector<uint8_t> b = fr.src >= 0 ? aS0[size_t(fr.src)] : idle;
        // incoming lower body: the idle legs with the guard stance blended in by the game at the fade
        {
            std::vector<uint8_t> lower = idle;
            if (fade > 0.0f)
                meleepose::WriteLower(lower.data(), nb, aLower, guard, fade);
            for (int k = 0; k < meleepose::kLowerBones; ++k)
                std::memcpy(b.data() + size_t(aLower.bone[k]) * integ::kGameBoneStride, lower.data() + size_t(aLower.bone[k]) * integ::kGameBoneStride,
                            integ::kGameBoneStride);
        }
        // the key bones: the strike's own, elsewhere the guard frame's (the upper body holds the guard while the legs fade)
        math::Quat key[meleebase::kKeyBones];
        const bool haveKeys = meleebase::ReadKeys(aS0[size_t(fr.src >= 0 ? fr.src : guardSrc)].data(), nb, aKeyRig, key);
        opt.guardHold = aOption && guardStage && fr.stage != 3;
        layermodel::LayerCallInfo li;
        layermodel::LayerCall(ls, aT, &aW, haveKeys ? key : nullptr, fade, 1.0f / 60.0f, aHold, aCapsuleMovingExit && fr.stage >= 5, b.data(), nb,
                              aLower, &li, &opt);
        if (li.border.stepStarted)
            (fr.stage <= 2 ? r.stepsEntry : fr.stage == 3 ? r.stepsStrike : r.stepsExit) += 1;
        if (fr.stage != 3 && li.written > 0.0f)
            ++r.guardWrites;
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), nb, aLower, m);
        for (int s = 0; s < 2; ++s)
            ank[s].push_back(m.leg[s][2].p);
        if (aOut)
            aOut->push_back(b);
        ++r.frames;
    }
    for (int s = 0; s < 2; ++s)
    {
        float lowest = 1e9f;
        for (const math::Vec3& a : ank[s])
            lowest = std::fmin(lowest, a.z);
        for (size_t f = 1; f < ank[s].size(); ++f)
            if (ank[s][f].z <= lowest + meleepose::kLiftHeight && ank[s][f - 1].z <= lowest + meleepose::kLiftHeight)
                r.slide = std::fmax(r.slide, meleepose::Horizontal(ank[s][f], ank[s][f - 1]));
    }
    meleepose::LowerModel i0;
    if (meleepose::ComputeLowerModel(idle.data(), nb, aLower, i0))
        for (int s = 0; s < 2; ++s)
        {
            const math::Vec3 d = ank[s].back() - i0.leg[s][2].p;
            r.feetEndErr = std::fmax(r.feetEndErr, std::sqrt(math::Dot(d, d)));
        }
    return r;
}

// Run start out of the standing guard stance (in game 2026-12-03, 25 % film: the rear foot of the bladed stance kicked up and crossed
// behind the body for a few frames before the run cycle settled). Modelled sequence: the idle, the fade into the guard stance, the guard,
// then the stick goes forward: the full-body fade closes over 0.2 s (why=speed) while the incoming legs play a start (a synthetic run
// cycle on the idle legs whose amplitude rises over 0.3 s, the capsule moving from 0.1 s on). The guard stays wanted (the moving guard),
// so the borders keep the guard hold. Judged from the first exit frame on, per foot, against the incoming pose (the game's blend of the
// guard stance over the start at the fade, what V shows without the borders): the largest horizontal distance of the shown ankle from
// it, the fastest shown ankle against the fastest incoming one, the frames whose feet cross sideways where the incoming ones do not,
// and the frames until both ankles are back within 1 cm.
struct GuardStartMetrics
{
    float dev[2] = {0.0f, 0.0f};   // m
    float speedShown = 0.0f, speedIn = 0.0f; // m/s, fastest ankle
    int crossed = 0;
    int settle = -1;               // frames from the exit start until the ankles stay within 1 cm (-1: never)
    float slideExtra = 0.0f;       // m/s, largest shown ankle speed above the incoming one on frames the shown ankle is low (ground slide)
    int steps = 0;
    int frames = 0;
};

GuardStartMetrics RunGuardStartExit(const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<int16_t>& aPar, const meleebase::Rig& aKeyRig,
                                    const meleepose::LowerRig& aLower, const std::vector<std::vector<uint8_t>>& aS0,
                                    const std::vector<std::vector<uint8_t>>& aS1, const std::vector<uint8_t>& aPhase, bool aHold, float aCadenceHz)
{
    GuardStartMetrics r;
    const uint32_t nb = uint32_t(aPar.size());
    LowerPose guard{};
    bool haveGuard = false;
    int guardSrc = -1;
    {
        layermodel::LayerState ls;
        for (size_t f = 0; f < aS1.size(); ++f)
        {
            std::vector<uint8_t> b = aS0[f];
            math::Quat key[meleebase::kKeyBones];
            const bool haveKeys = meleebase::ReadKeys(b.data(), nb, aKeyRig, key);
            layermodel::LayerCallInfo li;
            layermodel::LayerCall(ls, aT, &aW, haveKeys ? key : nullptr, 1.0f, 1.0f / 60.0f, aHold, false, b.data(), nb, aLower, &li);
            if (li.weight > 0.0f && aPhase[f] >= 1 && aPhase[f] <= 3)
            {
                guard = li.pose;
                haveGuard = true;
                guardSrc = int(f);
            }
        }
    }
    if (!haveGuard)
        return r;
    const std::vector<uint8_t>& idle = aS1[0];
    meleepose::LowerModel i0;
    if (!meleepose::ComputeLowerModel(idle.data(), nb, aLower, i0))
        return r;
    // directions in the model frame: the knee flex (the Leg local about -z) moves the ankle back
    auto ankleAfter = [&](int aSide, int aJoint, math::Vec3 aAxis, float aRad) {
        std::vector<uint8_t> b = idle;
        const uint32_t bone = uint32_t(aLower.bone[2 + aJoint + 3 * aSide]);
        const math::Quat l = aim::ReadLocal(b.data(), bone).q;
        aim::WriteLocalRot(b.data(), bone, math::QuatNormalize(math::QuatMul(l, aim::AxisAngle(aAxis, aRad))));
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), nb, aLower, m);
        return m.leg[aSide][2].p;
    };
    math::Vec3 back = ankleAfter(0, 1, math::Vec3{0.0f, 0.0f, 1.0f}, -0.6f) - i0.leg[0][2].p;
    back.z = 0.0f;
    const float bl = std::sqrt(math::Dot(back, back));
    if (!(bl > 1e-3f))
        return r;
    const math::Vec3 fwd = back * (-1.0f / bl);
    const math::Vec3 lat{fwd.y, -fwd.x, 0.0f};
    // the thigh axis (per side) whose positive turn moves the ankle forward the most
    math::Vec3 thighAxis[2];
    for (int s = 0; s < 2; ++s)
    {
        float best = 0.0f;
        for (int a = 0; a < 3; ++a)
        {
            math::Vec3 e{a == 0 ? 1.0f : 0.0f, a == 1 ? 1.0f : 0.0f, a == 2 ? 1.0f : 0.0f};
            const float d = math::Dot(ankleAfter(s, 0, e, 0.3f) - i0.leg[s][2].p, fwd);
            if (std::fabs(d) > std::fabs(best))
            {
                best = d;
                thighAxis[s] = d > 0.0f ? e : e * -1.0f;
            }
        }
    }
    const float kPi = 3.14159265f;
    auto startPose = [&](float aT) {
        std::vector<uint8_t> b = idle;
        const float amp = meleepose::Smooth01(aT / 0.3f);
        for (int s = 0; s < 2; ++s)
        {
            const float ph = 2.0f * kPi * aCadenceHz * aT + (s == 0 ? 0.0f : kPi); // the left leg swings forward first
            const float thigh = amp * 30.0f / 57.29578f * std::sin(ph);
            const float knee = amp * 60.0f / 57.29578f * std::fmax(0.0f, std::cos(ph)); // the knee folds while the leg swings forward
            const uint32_t up = uint32_t(aLower.bone[2 + 3 * s]), leg = uint32_t(aLower.bone[3 + 3 * s]);
            aim::WriteLocalRot(b.data(), up, math::QuatNormalize(math::QuatMul(aim::ReadLocal(b.data(), up).q, aim::AxisAngle(thighAxis[s], thigh))));
            aim::WriteLocalRot(b.data(), leg, math::QuatNormalize(math::QuatMul(aim::ReadLocal(b.data(), leg).q, aim::AxisAngle(math::Vec3{0.0f, 0.0f, 1.0f}, -knee))));
        }
        return b;
    };
    const int kRamp = 12;
    struct Frame
    {
        int stage; // 0 idle, 1 entry, 2 guard, 5 exit (the start)
        float fade;
        int k;     // exit frame
    };
    std::vector<Frame> seq;
    for (int i = 0; i < 10; ++i)
        seq.push_back({0, 0.0f, -1});
    for (int i = 1; i <= kRamp; ++i)
        seq.push_back({1, meleepose::Smooth01(float(i) / float(kRamp)), -1});
    for (int i = 0; i < 30; ++i)
        seq.push_back({2, 1.0f, -1});
    for (int i = 0; i < 60; ++i)
        seq.push_back({5, i < kRamp ? 1.0f - meleepose::Smooth01(float(i + 1) / float(kRamp)) : 0.0f, i});
    layermodel::LayerState ls;
    layermodel::LayerOptions opt;
    opt.guardHold = true;
    math::Vec3 prevShown[2], prevIn[2];
    bool havePrev = false;
    const float sideRef = math::Dot(i0.leg[1][2].p - i0.leg[0][2].p, lat);
    int lastBad = -1;
    for (const Frame& fr : seq)
    {
        std::vector<uint8_t> b = idle;
        {
            std::vector<uint8_t> lower = fr.stage == 5 ? startPose(float(fr.k) / 60.0f) : idle;
            if (fr.fade > 0.0f)
                meleepose::WriteLower(lower.data(), nb, aLower, guard, fr.fade);
            for (int k = 0; k < meleepose::kLowerBones; ++k)
                std::memcpy(b.data() + size_t(aLower.bone[k]) * integ::kGameBoneStride, lower.data() + size_t(aLower.bone[k]) * integ::kGameBoneStride,
                            integ::kGameBoneStride);
        }
        meleepose::LowerModel in;
        meleepose::ComputeLowerModel(b.data(), nb, aLower, in);
        math::Quat key[meleebase::kKeyBones];
        const bool haveKeys = meleebase::ReadKeys(aS0[size_t(guardSrc)].data(), nb, aKeyRig, key);
        layermodel::LayerCallInfo li;
        layermodel::LayerCall(ls, aT, &aW, haveKeys ? key : nullptr, fr.fade, 1.0f / 60.0f, aHold, fr.stage == 5 && fr.k >= 6, b.data(), nb, aLower, &li,
                              &opt);
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), nb, aLower, m);
        if (fr.stage != 5)
            continue;
        ++r.frames;
        r.steps += li.border.stepStarted ? 1 : 0;
        bool bad = false;
        for (int s = 0; s < 2; ++s)
        {
            const float d = meleepose::Horizontal(m.leg[s][2].p, in.leg[s][2].p);
            r.dev[s] = std::fmax(r.dev[s], d);
            bad = bad || d > 0.01f;
            if (havePrev)
            {
                const float vs = meleepose::Horizontal(m.leg[s][2].p, prevShown[s]) * 60.0f, vi = meleepose::Horizontal(in.leg[s][2].p, prevIn[s]) * 60.0f;
                r.speedShown = std::fmax(r.speedShown, vs);
                r.speedIn = std::fmax(r.speedIn, vi);
                if (m.leg[s][2].p.z <= i0.leg[s][2].p.z + meleepose::kLiftHeight && prevShown[s].z <= i0.leg[s][2].p.z + meleepose::kLiftHeight)
                    r.slideExtra = std::fmax(r.slideExtra, vs - vi);
            }
            prevShown[s] = m.leg[s][2].p;
            prevIn[s] = in.leg[s][2].p;
        }
        havePrev = true;
        const float sideShown = math::Dot(m.leg[1][2].p - m.leg[0][2].p, lat), sideIn = math::Dot(in.leg[1][2].p - in.leg[0][2].p, lat);
        if ((sideShown > 0.0f) != (sideRef > 0.0f) && (sideIn > 0.0f) == (sideRef > 0.0f))
            ++r.crossed;
        if (bad)
            lastBad = fr.k;
        if (std::getenv("UTPP_GUARDSTART_TRACE"))
            std::printf("    k=%2d fade=%.2f L dev %5.1f R dev %5.1f cm | side shown %6.1f in %6.1f | steps %d modes %d %d clipK %.2f %.2f hips %.1f cm\n", fr.k,
                        fr.fade, meleepose::Horizontal(m.leg[0][2].p, in.leg[0][2].p) * 100.0f, meleepose::Horizontal(m.leg[1][2].p, in.leg[1][2].p) * 100.0f,
                        sideShown * 100.0f, sideIn * 100.0f, li.border.stepStarted ? 1 : 0, int(ls.border.foot[0].mode), int(ls.border.foot[1].mode),
                        ls.border.foot[0].clipK, ls.border.foot[1].clipK, ls.border.hipsOffset * 100.0f);
    }
    r.settle = lastBad + 1 < r.frames ? lastBad + 1 : -1;
    return r;
}

// Guard idle between strikes (in game 2026-12-03: the standing guard legs were one frozen pose, the layer clamped on the strike's last
// row while the game holds a static guard on the upper body). Modelled: the idle, the fade into the guard (the upper body keys hold the
// last row of combo_attack_01, the game's guard), 8 s of guard, combo_attack_01 played on the keys (an attack state: no guard hold), 3 s
// of guard again. The incoming lower body is the idle with the strike's end stance blended in at the fade. Per phase: the Hips and knee
// motion (is it frozen), the border steps split into the clip's own footwork and corrections, how far a planted ankle drifts and slides,
// the fastest knee flex change, and the fastest Hips / ankle in the first 0.25 s of the strike (the hand-over from the loop).
struct GuardIdleMetrics
{
    float hipsRange = 0.0f, kneeRange = 0.0f; // guard (after its first second): largest Hips position range (m) / knee flex range (deg)
    float hipsRangeAfter = 0.0f;              // the guard after the strike (m)
    int corrGuard = 0, clipGuard = 0, corrStrike = 0, clipStrike = 0;
    float drift = 0.0f;     // m, largest horizontal distance of a low ankle from where it stood after the guard's first second
    float slide = 0.0f;     // m, largest per-frame horizontal travel of a low ankle in the guard (after its first second)
    float kneeRate = 0.0f;  // deg/s, fastest knee flex change in the guard and the strike
    float strikeHips = 0.0f, strikeAnkle = 0.0f; // m/s, fastest Hips / ankle in the first 0.25 s of the strike
    float idleMax = 0.0f;   // largest guard idle weight
    int frames = 0;
};

GuardIdleMetrics RunGuardIdle(const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<int16_t>& aPar, const meleepose::LowerRig& aLower,
                              const std::vector<std::vector<uint8_t>>& aS1, bool aIdle, bool aLoopKeys = false)
{
    GuardIdleMetrics r;
    const uint32_t nb = uint32_t(aPar.size());
    const int32_t strike = meleepose::FindClip(aT, aW, "combo_attack_01");
    if (strike < 0 || aS1.empty())
        return r;
    const float first = float(aT.clipFirstRow[size_t(strike)]), last = first + float(aT.clipRowCount[size_t(strike)] - 1);
    const int32_t loop = meleepose::FindClip(aT, aW, meleepose::kGuardIdleClip);
    if (aLoopKeys && loop < 0)
        return r;
    // aLoopKeys: the guard keys are the loop's first row (the same stance; the layer may lock on the loop or a strike start there)
    const LowerPose stance = meleepose::RowPose(aT, aLoopKeys ? aT.clipFirstRow[size_t(loop)] : uint32_t(last));
    const std::vector<uint8_t>& idle = aS1[0];
    struct Frame
    {
        int stage; // 0 idle, 1 entry, 2 guard, 3 strike, 4 guard
        float fade, row;
    };
    std::vector<Frame> seq;
    const int kRamp = 12;
    for (int i = 0; i < 10; ++i)
        seq.push_back({0, 0.0f, last});
    for (int i = 1; i <= kRamp; ++i)
        seq.push_back({1, meleepose::Smooth01(float(i) / float(kRamp)), last});
    for (int i = 0; i < 620; ++i) // ~10 s: the strike starts near the loop's widest weight shift (row ~70 of 120)
        seq.push_back({2, 1.0f, last});
    for (float row = first; row <= last; row += aT.rowsPerSecond / 60.0f)
        seq.push_back({3, 1.0f, row});
    for (int i = 0; i < 180; ++i)
        seq.push_back({4, 1.0f, last});
    layermodel::LayerState ls;
    layermodel::LayerOptions opt;
    opt.guardIdle = aIdle;
    meleepose::LowerModel prev{};
    float prevKnee[2] = {0.0f, 0.0f};
    bool havePrev = false;
    math::Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f}, lo4 = lo, hi4 = hi;
    float kLo[2] = {1e9f, 1e9f}, kHi[2] = {-1e9f, -1e9f};
    math::Vec3 anchor[2];
    float floorZ[2] = {0.0f, 0.0f};
    int guardFrames = 0, strikeFrames = 0;
    const float dt = 1.0f / 60.0f;
    for (const Frame& fr : seq)
    {
        std::vector<uint8_t> b = idle;
        if (fr.fade > 0.0f)
            meleepose::WriteLower(b.data(), nb, aLower, stance, fr.fade);
        math::Quat key[meleebase::kKeyBones];
        if (aLoopKeys && fr.stage != 3)
            ClipKeys(aT, uint32_t(loop), float(aT.clipFirstRow[size_t(loop)]), key);
        else
            ClipKeys(aT, uint32_t(strike), fr.row, key);
        opt.guardHold = fr.stage != 0 && fr.stage != 3;
        layermodel::LayerCallInfo li;
        layermodel::LayerCall(ls, aT, &aW, key, fr.fade, dt, false, false, b.data(), nb, aLower, &li, &opt);
        r.idleMax = std::fmax(r.idleMax, li.idle);
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), nb, aLower, m);
        float knee[2];
        for (int s = 0; s < 2; ++s)
        {
            const math::Vec3 a = m.leg[s][1].p - m.leg[s][0].p, c = m.leg[s][2].p - m.leg[s][1].p;
            const float cs = math::Dot(a, c) / std::sqrt(math::Dot(a, a) * math::Dot(c, c));
            knee[s] = std::acos(cs > 1.0f ? 1.0f : (cs < -1.0f ? -1.0f : cs)) * 57.2957795f;
        }
        if (fr.stage == 2)
            ++guardFrames;
        if (fr.stage == 3)
            ++strikeFrames;
        if (fr.stage == 2 && guardFrames == 61) // after the first second (the entry's own steps into the stance end before it)
            for (int s = 0; s < 2; ++s)
            {
                anchor[s] = m.leg[s][2].p;
                floorZ[s] = m.leg[s][2].p.z;
            }
        (fr.stage == 3 ? r.corrStrike : r.corrGuard) += (fr.stage >= 2) ? li.border.corrSteps : 0;
        (fr.stage == 3 ? r.clipStrike : r.clipGuard) += (fr.stage >= 2) ? li.border.clipSteps : 0;
        if (fr.stage == 2 && guardFrames > 60)
        {
            lo = math::Vec3{std::fmin(lo.x, m.hips.p.x), std::fmin(lo.y, m.hips.p.y), std::fmin(lo.z, m.hips.p.z)};
            hi = math::Vec3{std::fmax(hi.x, m.hips.p.x), std::fmax(hi.y, m.hips.p.y), std::fmax(hi.z, m.hips.p.z)};
            for (int s = 0; s < 2; ++s)
            {
                kLo[s] = std::fmin(kLo[s], knee[s]);
                kHi[s] = std::fmax(kHi[s], knee[s]);
            }
        }
        if (fr.stage == 4)
        {
            lo4 = math::Vec3{std::fmin(lo4.x, m.hips.p.x), std::fmin(lo4.y, m.hips.p.y), std::fmin(lo4.z, m.hips.p.z)};
            hi4 = math::Vec3{std::fmax(hi4.x, m.hips.p.x), std::fmax(hi4.y, m.hips.p.y), std::fmax(hi4.z, m.hips.p.z)};
        }
        if (havePrev && fr.stage >= 2)
            for (int s = 0; s < 2; ++s)
            {
                const bool low = m.leg[s][2].p.z <= floorZ[s] + meleepose::kLiftHeight && prev.leg[s][2].p.z <= floorZ[s] + meleepose::kLiftHeight;
                if (fr.stage == 2 && guardFrames > 61 && low)
                {
                    r.drift = std::fmax(r.drift, meleepose::Horizontal(m.leg[s][2].p, anchor[s]));
                    r.slide = std::fmax(r.slide, meleepose::Horizontal(m.leg[s][2].p, prev.leg[s][2].p));
                }
                r.kneeRate = std::fmax(r.kneeRate, std::fabs(knee[s] - prevKnee[s]) / dt);
                if (fr.stage == 3 && strikeFrames <= 15)
                {
                    const math::Vec3 d = m.leg[s][2].p - prev.leg[s][2].p, h = m.hips.p - prev.hips.p;
                    r.strikeAnkle = std::fmax(r.strikeAnkle, std::sqrt(math::Dot(d, d)) / dt);
                    r.strikeHips = std::fmax(r.strikeHips, std::sqrt(math::Dot(h, h)) / dt);
                }
            }
        prev = m;
        prevKnee[0] = knee[0];
        prevKnee[1] = knee[1];
        havePrev = true;
        ++r.frames;
        if (std::getenv("UTPP_GUARDIDLE_TRACE") && (r.frames % 6) == 0)
            std::printf("    f%4d st%d idle %.2f w %.2f clip %d row %.1f hips %.1f %.1f %.1f cm knee %.1f %.1f feet %d %d corr %d clip %d\n", r.frames, fr.stage, li.idle,
                        li.written, li.step.clip, li.step.clockRow, m.hips.p.x * 100.0f, m.hips.p.y * 100.0f, m.hips.p.z * 100.0f, knee[0], knee[1],
                        int(ls.border.foot[0].mode), int(ls.border.foot[1].mode), li.border.corrSteps, li.border.clipSteps);
    }
    auto range = [](math::Vec3 aLo, math::Vec3 aHi) { return aHi.x < aLo.x ? 0.0f : std::fmax(aHi.x - aLo.x, std::fmax(aHi.y - aLo.y, aHi.z - aLo.z)); };
    r.hipsRange = range(lo, hi);
    r.hipsRangeAfter = range(lo4, hi4);
    r.kneeRange = std::fmax(kHi[0] - kLo[0], kHi[1] - kLo[1]);
    return r;
}

// Run / walk start out of the standing guard (in game 2026-12-03, Female, run 20261203-194002 at 19:41:43.10: the motion matcher picked
// a start whose first step is the guard's FRONT foot; the rear foot, ~30 cm behind, is the start's stance foot under the hip: it moved
// ~30 cm forward along the ground in ~0.13 s at up to 4 m/s and 3 cm below its plant while the layer handed the legs back).
// Modelled: the clip's guard stance (the last row of combo_attack_01, keys held on it) planted for 1 s, then the stick: the full-body
// fade closes over 0.2 s (smoothstep), the guard hold ends, the capsule moves from aMoveFrame on, and the incoming legs play a start on
// the idle legs whose front-foot side swings first (amplitude over 0.3 s, aCadenceHz). Judged per foot from the exit on: the fastest
// horizontal motion of an ankle that stays low (within kLiftHeight of its plant: a drag on the ground), the deepest dip below the plant,
// the highest lift, the fastest shown ankle against the fastest incoming one, the largest distance from the incoming ankle, and the
// frames until both feet are within 1 cm of the incoming pose.
struct GuardRunStartMetrics
{
    float lowSpeed = 0.0f;   // m/s, fastest horizontal speed of the rear ankle while low (ground drag), first 0.3 s of the exit
    float lowTravel = 0.0f;  // m, largest horizontal travel of the rear ankle while low, summed over consecutive low frames (same span)
    float dip = 0.0f;        // m, deepest ankle below its plant height (same span)
    float lift = 0.0f;       // m, highest rear ankle above its plant height (same span)
    float speedShown = 0.0f, speedIn = 0.0f; // m/s, fastest ankle (3D)
    float dev = 0.0f;        // m, largest horizontal distance of a shown ankle from the incoming one
    int settle = -1;         // frames from the exit start until both ankles stay within 1 cm of the incoming pose
    int rear = -1;           // side of the rear foot of the stance
    int corr = 0, clip = 0;  // border steps by trigger in the exit
    int frames = 0;
};

GuardRunStartMetrics RunGuardRunStart(const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<int16_t>& aPar,
                                      const meleepose::LowerRig& aLower, const std::vector<std::vector<uint8_t>>& aS1, float aCadenceHz,
                                      int aMoveFrame = 3)
{
    GuardRunStartMetrics r;
    const uint32_t nb = uint32_t(aPar.size());
    const int32_t strike = meleepose::FindClip(aT, aW, "combo_attack_01");
    if (strike < 0 || aS1.empty())
        return r;
    const float last = float(aT.clipFirstRow[size_t(strike)] + aT.clipRowCount[size_t(strike)] - 1);
    const LowerPose stance = meleepose::RowPose(aT, uint32_t(last));
    const std::vector<uint8_t>& idle = aS1[0];
    meleepose::LowerModel i0, s0;
    std::vector<uint8_t> sb = idle;
    meleepose::WriteLower(sb.data(), nb, aLower, stance, 1.0f);
    if (!meleepose::ComputeLowerModel(idle.data(), nb, aLower, i0) || !meleepose::ComputeLowerModel(sb.data(), nb, aLower, s0))
        return r;
    auto ankleAfter = [&](int aSide, int aJoint, math::Vec3 aAxis, float aRad) {
        std::vector<uint8_t> b = idle;
        const uint32_t bone = uint32_t(aLower.bone[2 + aJoint + 3 * aSide]);
        aim::WriteLocalRot(b.data(), bone, math::QuatNormalize(math::QuatMul(aim::ReadLocal(b.data(), bone).q, aim::AxisAngle(aAxis, aRad))));
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), nb, aLower, m);
        return m.leg[aSide][2].p;
    };
    math::Vec3 back = ankleAfter(0, 1, math::Vec3{0.0f, 0.0f, 1.0f}, -0.6f) - i0.leg[0][2].p;
    back.z = 0.0f;
    const float bl = std::sqrt(math::Dot(back, back));
    if (!(bl > 1e-3f))
        return r;
    const math::Vec3 fwd = back * (-1.0f / bl);
    math::Vec3 thighAxis[2];
    for (int s = 0; s < 2; ++s)
    {
        float best = 0.0f;
        for (int a = 0; a < 3; ++a)
        {
            const math::Vec3 e{a == 0 ? 1.0f : 0.0f, a == 1 ? 1.0f : 0.0f, a == 2 ? 1.0f : 0.0f};
            const float d = math::Dot(ankleAfter(s, 0, e, 0.3f) - i0.leg[s][2].p, fwd);
            if (std::fabs(d) > std::fabs(best))
            {
                best = d;
                thighAxis[s] = d > 0.0f ? e : e * -1.0f;
            }
        }
    }
    r.rear = math::Dot(s0.leg[0][2].p - s0.leg[1][2].p, fwd) < 0.0f ? 0 : 1;
    if (std::getenv("UTPP_GUARDRUN_TRACE"))
        for (int s = 0; s < 2; ++s)
            std::printf("    side %d stance ankle vs idle: forward %+.1f cm, total %.1f cm\n", s, math::Dot(s0.leg[s][2].p - i0.leg[s][2].p, fwd) * 100.0f,
                        meleepose::Horizontal(s0.leg[s][2].p, i0.leg[s][2].p) * 100.0f);
    const int front = 1 - r.rear;
    // the start's stance foot stands kRearGap ahead of the guard's rear foot (in game ~30 cm: the stance foot of a start sits under the
    // hip): the rear thigh of the idle turned forward until its ankle is there
    const float kRearGap = 0.28f;
    float rearThigh = 0.0f;
    for (float a = -0.8f; a <= 0.8f; a += 0.01f)
        if (std::fabs(math::Dot(ankleAfter(r.rear, 0, thighAxis[r.rear], a) - s0.leg[r.rear][2].p, fwd) - kRearGap) <
            std::fabs(math::Dot(ankleAfter(r.rear, 0, thighAxis[r.rear], rearThigh) - s0.leg[r.rear][2].p, fwd) - kRearGap))
            rearThigh = a;
    const float kPi = 3.14159265f;
    auto startPose = [&](float aTime) {
        std::vector<uint8_t> b = idle;
        for (int s = 0; s < 2; ++s)
        {
            // the front foot swings forward first; the rear foot is the start's stance foot under the hip (as the idle) until its own
            // swing half a cycle later
            const float t = s == front ? aTime : aTime - 0.5f / aCadenceHz;
            const float amp = t > 0.0f ? meleepose::Smooth01(t / 0.3f) : 0.0f;
            const float ph = 2.0f * kPi * aCadenceHz * t;
            const float thigh = amp * 30.0f / 57.29578f * std::sin(ph) + (s == r.rear ? rearThigh : 0.0f);
            const float knee = amp * 60.0f / 57.29578f * std::fmax(0.0f, std::cos(ph));
            const uint32_t up = uint32_t(aLower.bone[2 + 3 * s]), leg = uint32_t(aLower.bone[3 + 3 * s]);
            aim::WriteLocalRot(b.data(), up, math::QuatNormalize(math::QuatMul(aim::ReadLocal(b.data(), up).q, aim::AxisAngle(thighAxis[s], thigh))));
            aim::WriteLocalRot(b.data(), leg, math::QuatNormalize(math::QuatMul(aim::ReadLocal(b.data(), leg).q, aim::AxisAngle(math::Vec3{0.0f, 0.0f, 1.0f}, -knee))));
        }
        return b;
    };
    const int kRamp = 12;
    struct Frame
    {
        int stage; // 0 idle, 1 entry, 2 guard, 5 exit
        float fade;
        int k;
    };
    std::vector<Frame> seq;
    for (int i = 0; i < 10; ++i)
        seq.push_back({0, 0.0f, -1});
    for (int i = 1; i <= kRamp; ++i)
        seq.push_back({1, meleepose::Smooth01(float(i) / float(kRamp)), -1});
    for (int i = 0; i < 60; ++i)
        seq.push_back({2, 1.0f, -1});
    for (int i = 0; i < 45; ++i)
        seq.push_back({5, i < kRamp ? 1.0f - meleepose::Smooth01(float(i + 1) / float(kRamp)) : 0.0f, i});
    layermodel::LayerState ls;
    layermodel::LayerOptions opt;
    math::Vec3 prevShown[2], prevIn[2];
    float plantZ[2] = {0.0f, 0.0f}, travel[2] = {0.0f, 0.0f};
    bool havePrev = false;
    int lastBad = -1;
    math::Quat key[meleebase::kKeyBones];
    ClipKeys(aT, uint32_t(strike), last, key);
    const char* trace = std::getenv("UTPP_GUARDRUN_TRACE");
    const int kHandOver = 18; // the rear foot's drag / dip / lift are judged over the hand-back (0.3 s: the fade and the release after it)
    for (const Frame& fr : seq)
    {
        std::vector<uint8_t> b = fr.stage == 5 ? startPose(float(fr.k) / 60.0f) : idle;
        if (fr.fade > 0.0f) // the game's blend of the guard stance over the incoming legs at the fade
            meleepose::WriteLower(b.data(), nb, aLower, stance, fr.fade);
        meleepose::LowerModel in;
        meleepose::ComputeLowerModel(b.data(), nb, aLower, in);
        opt.guardHold = fr.stage == 1 || fr.stage == 2;
        layermodel::LayerCallInfo li;
        layermodel::LayerCall(ls, aT, &aW, key, fr.fade, 1.0f / 60.0f, false, fr.stage == 5 && fr.k >= aMoveFrame, b.data(), nb, aLower, &li, &opt);
        meleepose::LowerModel m;
        meleepose::ComputeLowerModel(b.data(), nb, aLower, m);
        if (fr.stage == 2)
            for (int s = 0; s < 2; ++s)
                plantZ[s] = m.leg[s][2].p.z;
        if (fr.stage != 5)
            continue;
        ++r.frames;
        r.corr += li.border.corrSteps;
        r.clip += li.border.clipSteps;
        bool bad = false;
        for (int s = 0; s < 2; ++s)
        {
            const float d = meleepose::Horizontal(m.leg[s][2].p, in.leg[s][2].p);
            r.dev = std::fmax(r.dev, d);
            bad = bad || d > 0.01f;
            if (fr.k < kHandOver)
                r.dip = std::fmax(r.dip, plantZ[s] - m.leg[s][2].p.z);
            if (s == r.rear && fr.k < kHandOver)
                r.lift = std::fmax(r.lift, m.leg[s][2].p.z - plantZ[s]);
            if (havePrev)
            {
                const math::Vec3 ds = m.leg[s][2].p - prevShown[s], di = in.leg[s][2].p - prevIn[s];
                r.speedShown = std::fmax(r.speedShown, std::sqrt(math::Dot(ds, ds)) * 60.0f);
                r.speedIn = std::fmax(r.speedIn, std::sqrt(math::Dot(di, di)) * 60.0f);
                const bool low = m.leg[s][2].p.z <= plantZ[s] + meleepose::kLiftHeight && prevShown[s].z <= plantZ[s] + meleepose::kLiftHeight;
                const float h = meleepose::Horizontal(m.leg[s][2].p, prevShown[s]);
                if (low && s == r.rear && fr.k < kHandOver)
                {
                    r.lowSpeed = std::fmax(r.lowSpeed, h * 60.0f);
                    travel[s] += h;
                    r.lowTravel = std::fmax(r.lowTravel, travel[s]);
                }
                else
                    travel[s] = 0.0f;
            }
            prevShown[s] = m.leg[s][2].p;
            prevIn[s] = in.leg[s][2].p;
        }
        havePrev = true;
        if (bad)
            lastBad = fr.k;
        if (trace)
            std::printf("    k=%2d fade %.2f rear dev %5.1f cm z %+5.1f cm | front dev %5.1f z %+5.1f | modes %d %d phase %d %d\n", fr.k, fr.fade,
                        meleepose::Horizontal(m.leg[r.rear][2].p, in.leg[r.rear][2].p) * 100.0f, (m.leg[r.rear][2].p.z - plantZ[r.rear]) * 100.0f,
                        meleepose::Horizontal(m.leg[front][2].p, in.leg[front][2].p) * 100.0f, (m.leg[front][2].p.z - plantZ[front]) * 100.0f,
                        int(ls.border.foot[0].mode), int(ls.border.foot[1].mode), int(ls.border.foot[0].phase), int(ls.border.foot[1].phase));
    }
    r.settle = lastBad + 1 < r.frames ? lastBad + 1 : -1;
    return r;
}

void RunGuardRunStartWindow(const char* aLabel, const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<int16_t>& aPar,
                            const meleepose::LowerRig& aLower, const std::vector<std::vector<uint8_t>>& aS1)
{
    for (const float hz : {1.2f, 1.6f}) // walk-like and run-like cadence of the start's first steps
    {
        const GuardRunStartMetrics g = RunGuardRunStart(aT, aW, aPar, aLower, aS1, hz);
        if (g.frames == 0)
            return;
        std::printf("  %-16s guard -> start, front foot first (%.1f Hz): rear foot %s, low ankle fastest %.2f m/s, low travel %.1f cm, dip %.1f cm, "
                    "rear lift %.1f cm | fastest ankle shown %.2f / incoming %.2f m/s, off the incoming %.1f cm, settled after %d frames | steps clip %d / "
                    "correction %d\n",
                    aLabel, hz, g.rear == 0 ? "L" : "R", g.lowSpeed, g.lowTravel * 100.0f, g.dip * 100.0f, g.lift * 100.0f, g.speedShown, g.speedIn,
                    g.dev * 100.0f, g.settle, g.clip, g.corr);
        // before the exit arc (kExitReleaseSeconds, phase 4): the rear foot dragged 28-33 cm along the ground at 4.4-5.1 m/s, 1.7 cm below
        // its plant (Female), as recorded in game 2026-12-03 (~30 cm, up to 4 m/s, 3 cm)
        Check(g.lowSpeed <= 2.0f, "guard -> start: the rear foot is not dragged along the ground (fastest low ankle, m/s)", g.lowSpeed);
        Check(g.lowTravel <= 0.08f, "guard -> start: the rear foot travels at most 8 cm on the ground (m)", g.lowTravel);
        Check(g.dip <= 0.005f, "guard -> start: no foot sinks below its plant in the hand-back (m)", g.dip);
        Check(g.corr == 0, "guard -> start: no correction step", g.corr);
        Check(g.settle >= 0 && g.settle <= 15, "guard -> start: the feet on the start's own pose within 0.25 s (frames)", double(g.settle));
        Check(g.speedShown <= g.speedIn * 1.15f + 0.1f, "guard -> start: no ankle much faster than the incoming start's (no kick) (m/s)", g.speedShown);
    }
}

void RunGuardIdleWindow(const char* aLabel,const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<int16_t>& aPar,
                        const meleepose::LowerRig& aLower, const std::vector<std::vector<uint8_t>>& aS1)
{
    const GuardIdleMetrics off = RunGuardIdle(aT, aW, aPar, aLower, aS1, false);
    const GuardIdleMetrics on = RunGuardIdle(aT, aW, aPar, aLower, aS1, true);
    const GuardIdleMetrics onLoop = RunGuardIdle(aT, aW, aPar, aLower, aS1, true, true);
    for (const auto& [name, m] :
         {std::pair<const char*, const GuardIdleMetrics&>{"frozen", off}, {"guard idle", on}, {"idle, loop keys", onLoop}})
        std::printf("  %-16s %-10s guard: Hips range %.1f cm (after the strike %.1f), knee flex range %.1f deg, idle weight %.2f | steps guard clip %d / "
                    "correction %d, strike clip %d / correction %d | low ankle drift %.1f cm, slide %.2f cm/frame, knee rate %.0f deg/s | strike start "
                    "Hips %.2f ankle %.2f m/s (%d frames)\n",
                    aLabel, name, m.hipsRange * 100.0f, m.hipsRangeAfter * 100.0f, m.kneeRange, m.idleMax, m.clipGuard, m.corrGuard, m.clipStrike,
                    m.corrStrike, m.drift * 100.0f, m.slide * 100.0f, m.kneeRate, m.strikeHips, m.strikeAnkle, m.frames);
    if (off.frames == 0)
        return; // the section has no combo_attack_01
    Check(on.idleMax >= 0.999f, "guard idle: the loop takes the standing guard", on.idleMax);
    Check(onLoop.idleMax >= 0.999f && onLoop.hipsRange >= 0.02f, "guard idle: also on a guard pose matched on the first rows of a clip (Hips range, m)",
          onLoop.hipsRange);
    Check(onLoop.corrGuard <= off.corrGuard && onLoop.drift <= 0.01f, "guard idle (loop keys): no correction step, planted ankles within 1 cm (m)",
          onLoop.drift);
    Check(on.hipsRange >= 0.02f && on.hipsRange >= off.hipsRange + 0.015f, "guard idle: the guard legs move (Hips range, m)", on.hipsRange);
    Check(on.hipsRangeAfter >= 0.015f, "guard idle: the guard after a strike moves again (Hips range, m)", on.hipsRangeAfter);
    Check(on.corrGuard <= off.corrGuard, "guard idle: no correction step more than the frozen guard", on.corrGuard);
    Check(on.drift <= 0.01f, "guard idle: a planted ankle stays within 1 cm (m)", on.drift);
    Check(on.slide <= 0.002f, "guard idle: no low ankle slides above 2 mm per frame (m)", on.slide);
    Check(on.kneeRate <= std::fmax(off.kneeRate, 360.0f), "guard idle: knee flex no faster than the frozen guard's strike (or 360 deg/s)", on.kneeRate);
    Check(on.strikeHips <= std::fmax(off.strikeHips * 1.25f, 0.6f), "guard idle: the strike takes over from the loop without a Hips jump (m/s)", on.strikeHips);
    Check(on.strikeAnkle <= std::fmax(off.strikeAnkle * 1.25f, 0.3f), "guard idle: the strike takes over from the loop without an ankle jump (m/s)", on.strikeAnkle);

    // a short gap (the upper body moves for a few frames) resumes the loop from the shown weight, without a one-call jump
    const int32_t strike = meleepose::FindClip(aT, aW, "combo_attack_01");
    meleepose::State st{};
    st.clip = strike;
    st.row = float(aT.clipFirstRow[size_t(strike)] + aT.clipRowCount[size_t(strike)] - 1);
    st.havePose = st.havePrevKey = true;
    meleepose::GuardIdleState gs{};
    float shown = 0.0f, maxStep = 0.0f;
    for (int i = 0; i < 90; ++i)
    {
        meleepose::LowerPose pose = meleepose::RowPose(aT, uint32_t(st.row));
        const float w = meleepose::GuardIdleStep(gs, st, aT, &aW, i < 40 || i >= 45, 1.0f / 60.0f, pose);
        maxStep = std::fmax(maxStep, std::fabs(w - shown));
        shown = w;
    }
    Check(maxStep <= 0.07f && shown >= 0.999f, "guard idle: resuming during the ease out moves the weight without a jump (largest step)", maxStep);
}

void RunGuardStanceWindow(const char* aLabel,const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<int16_t>& aPar,
                          const meleebase::Rig& aKeyRig, const meleepose::LowerRig& aLower, const std::vector<std::vector<uint8_t>>& aS0,
                          const std::vector<std::vector<uint8_t>>& aS1, const std::vector<float>& aWeight, const std::vector<uint8_t>& aPhase, bool aHold)
{
    RunGuardIdleWindow(aLabel, aT, aW, aPar, aLower, aS1);
    RunGuardRunStartWindow(aLabel, aT, aW, aPar, aLower, aS1);
    const GuardStanceMetrics off = RunGuardStance(aT, aW, aPar, aKeyRig, aLower, aS0, aS1, aWeight, aPhase, aHold, false, false);
    const GuardStanceMetrics on = RunGuardStance(aT, aW, aPar, aKeyRig, aLower, aS0, aS1, aWeight, aPhase, aHold, true, false);
    const GuardStanceMetrics walk = RunGuardStance(aT, aW, aPar, aKeyRig, aLower, aS0, aS1, aWeight, aPhase, aHold, true, true);
    for (const auto& [name, m] : {std::pair<const char*, const GuardStanceMetrics&>{"off", off}, {"on", on}, {"on, walk-off", walk}})
        std::printf("  %-16s guard stance %-12s border steps entry %d / strike %d / exit %d, largest ground slide %.1f cm, feet at the end %.1f cm, "
                    "clip writes outside the strike %d (%d frames)\n",
                    aLabel, name, m.stepsEntry, m.stepsStrike, m.stepsExit, m.slide * 100.0f, m.feetEndErr * 100.0f, m.guardWrites, m.frames);
    Check(on.frames > 0, "guard stance: the window gives a guard pose and a strike", on.frames);
    Check(on.stepsStrike == 0, "guard stance: a strike from the standing guard starts and ends without a border step", on.stepsStrike);
    Check(on.slide <= 0.02f, "guard stance: entering and leaving the guard stance slides no foot above 2 cm (m)", on.slide);
    Check(on.feetEndErr <= 0.005f, "guard stance: the feet back on the idle after the guard (m)", on.feetEndErr);
    for (const float hz : {1.2f, 1.6f})
    {
        const GuardStartMetrics g = RunGuardStartExit(aT, aW, aPar, aKeyRig, aLower, aS0, aS1, aPhase, aHold, hz);
        std::printf("  %-16s guard stance -> run start (%.1f Hz): shown ankle off the incoming L %.1f R %.1f cm, fastest ankle shown %.2f / incoming %.2f m/s, "
                    "low ankle faster than the incoming by %.2f m/s, feet crossed %d frames, settled after %d frames, border steps %d (%d frames)\n",
                    aLabel, hz, g.dev[0] * 100.0f, g.dev[1] * 100.0f, g.speedShown, g.speedIn, g.slideExtra, g.crossed, g.settle, g.steps, g.frames);
        // before the fix (border steps chasing the start at kStepSpeed, ended by the tail): 57 cm off, a 26.7 m/s jump, settled after 47 frames
        Check(g.frames > 0, "guard stance -> run start: the window gives a guard pose", g.frames);
        Check(g.speedShown <= g.speedIn * 1.1f + 0.1f, "guard stance -> run start: no ankle faster than the incoming start's (no kick) (m/s)", g.speedShown);
        Check(g.settle >= 0 && g.settle <= 15, "guard stance -> run start: the feet on the start's own steps within 0.25 s (frames)", double(g.settle));
        Check(g.dev[0] <= 0.2f && g.dev[1] <= 0.2f, "guard stance -> run start: no ankle held more than 20 cm off the start (m)", std::fmax(g.dev[0], g.dev[1]));
        Check(g.crossed == 0, "guard stance -> run start: the feet do not cross where the start's do not (frames)", double(g.crossed));
        // (the planted foot's release when the capsule starts moving, unchanged by the fix, gives up to 0.32 m/s; a released border step
        // that caught up on the ground gave 1.24)
        Check(g.slideExtra <= 0.4f, "guard stance -> run start: no low ankle faster than the start's by more than 0.4 m/s (ground slide)", g.slideExtra);
    }
}

// Knee return on a recorded standing strike ("kneeret..." windows):
//   (1) the borders on the recorded shown pose (stage 1) as the written pose, without and with the return fix and the knee guard: per
//       leg the knee against the toe line in the hand-back, recorded -> without -> with. The in-game swing (a held foot whose knee turns
//       with the incoming pose) is in the recording itself; the full-weight frames are the clip's own leg.
//   (2) the layer on a modelled incoming pose (RunKneeReturn): frames before the layer writes unchanged, the steps with the fade, no
//       slide, the feet back on the incoming pose, no fast knee motion.
void RunKneeReturnWindow(const char* aLabel, const PoseTables& aT, const meleepose::Weapon& aW, const std::vector<uint64_t>& aHashes,
                         const std::vector<int16_t>& aPar, const meleebase::Rig& aKeyRig, const meleepose::LowerRig& aLower,
                         const std::vector<std::vector<uint8_t>>& aS0, const std::vector<std::vector<uint8_t>>& aS1, const std::vector<float>& aDt,
                         const std::vector<float>& aWeight, const std::vector<int32_t>& aWriting, const std::vector<uint8_t>& aPhase, bool aHold)
{
    auto find = [&](const char* aName) {
        const uint64_t h = integ::CNameHash(aName);
        for (size_t i = 0; i < aHashes.size(); ++i)
            if (aHashes[i] == h)
                return int32_t(i);
        return int32_t(-1);
    };
    const int32_t toe[2] = {find("LeftToeBase"), find("RightToeBase")};
    Check(toe[0] >= 0 && toe[1] >= 0 && !aS1.empty(), "knee return: the window carries the toe bones");
    if (toe[0] < 0 || toe[1] < 0 || aS1.empty())
        return;
    const uint32_t nb = uint32_t(aPar.size());
    auto kvt = [&](const std::vector<uint8_t>& aB, float aOut[2]) {
        const std::vector<math::Vec3> p = ModelPositions(aB, aPar);
        for (int s = 0; s < 2; ++s)
            aOut[s] = KneeVsToeDeg(p[size_t(aLower.bone[2 + 3 * s])], p[size_t(aLower.bone[3 + 3 * s])], p[size_t(aLower.bone[4 + 3 * s])],
                                   p[size_t(toe[s])]);
    };
    // (1) recorded frames
    meleepose::BorderState off, fix;
    meleepose::BorderKneeGuardState kg;
    // judged in the fade (the layer still writes): after it the replay's incoming pose is the recorded one, whose knee the recorded
    // session's borders already turned. heldMax: the frames the borders hold the leg without the fix (planted); lo / hi: the frames the
    // fix holds it
    float fadeMax[3][2] = {}, heldMax[3][2] = {}, rate[3][2] = {}, prev[3][2] = {}, lo[2] = {1e9f, 1e9f}, hi[2] = {-1e9f, -1e9f}, clip[2] = {},
          incoming[2] = {};
    int steps[2] = {0, 0};
    const char* trace = std::getenv("UTPP_KNEERET_TRACE");
    for (size_t f = 0; f < aS1.size(); ++f)
    {
        meleepose::LowerModel pre;
        const bool havePre = f > 0 && meleepose::ComputeLowerModel(aS1[f - 1].data(), nb, aLower, pre);
        std::vector<uint8_t> bOff = aS1[f], bFix = aS1[f];
        meleepose::BorderInfo bi;
        meleepose::BorderStep(off, bOff.data(), nb, aLower, havePre ? &pre : nullptr, aWriting[f] != 0, aWeight[f], aDt[f], &bi, false, true, false);
        steps[0] += bi.stepStarted ? 1 : 0;
        meleepose::LowerModel ref;
        const bool haveRef = meleepose::ComputeLowerModel(bFix.data(), nb, aLower, ref);
        meleepose::BorderStep(fix, bFix.data(), nb, aLower, havePre ? &pre : nullptr, aWriting[f] != 0, aWeight[f], aDt[f], &bi, false, true, true);
        steps[1] += bi.stepStarted ? 1 : 0;
        if (fix.active && haveRef)
            meleepose::BorderKneeGuard(kg, fix, bFix.data(), nb, aLower, ref, aDt[f], kneeguard::Config{}.maxAfterSwivel, kneeguard::Config{}.maxRate);
        else
            kg = meleepose::BorderKneeGuardState{};
        float k[3][2];
        kvt(aS1[f], k[0]);
        kvt(bOff, k[1]);
        kvt(bFix, k[2]);
        const bool inFade = aPhase[f] == 3 && aWriting[f] != 0;
        for (int s = 0; s < 2; ++s)
        {
            const bool held = inFade && fix.returning && fix.foot[s].mode == meleepose::FootMode::Planted;
            const bool heldOff = inFade && off.foot[s].mode == meleepose::FootMode::Planted; // held by the borders without the fix
            for (int v = 0; v < 3; ++v)
            {
                if (inFade)
                    fadeMax[v][s] = std::fmax(fadeMax[v][s], std::fabs(k[v][s]));
                if (heldOff)
                    heldMax[v][s] = std::fmax(heldMax[v][s], std::fabs(k[v][s]));
                if (f > 0 && aDt[f] > 0.0f && aWriting[f] != 0)
                    rate[v][s] = std::fmax(rate[v][s], std::fabs(k[v][s] - prev[v][s]) / aDt[f]);
                prev[v][s] = k[v][s];
            }
            if (aPhase[f] == 2)
                clip[s] = k[0][s];
            if (held)
            {
                lo[s] = std::fmin(lo[s], k[2][s]);
                hi[s] = std::fmax(hi[s], k[2][s]);
            }
            incoming[s] = k[0][s]; // the last frame: the locomotion pose after the hand-back
        }
        if (trace && std::strcmp(trace, aLabel) == 0)
            std::printf("    rec f%3zu dt %.4f ph%d w %.2f wr%d | kvt L %6.1f %6.1f %6.1f  R %6.1f %6.1f %6.1f (recorded / without / with) feet %d%d k %.2f %.2f\n", f,
                        aDt[f], aPhase[f], aWeight[f], aWriting[f], k[0][0], k[1][0], k[2][0], k[0][1], k[1][1], k[2][1], int(fix.foot[0].mode),
                        int(fix.foot[1].mode), fix.foot[0].clipK, fix.foot[1].clipK);
    }
    std::printf("  %-16s knee return on the recorded frames, knee vs toe L/R (deg) in the fade, largest: recorded %5.1f %5.1f -> without the fix "
                "%5.1f %5.1f -> with %5.1f %5.1f; held legs %5.1f %5.1f -> %5.1f %5.1f -> %5.1f %5.1f (clip %5.1f %5.1f, incoming %5.1f %5.1f); "
                "fastest in the writes deg/s %4.0f %4.0f -> %4.0f %4.0f -> %4.0f %4.0f; border steps %d -> %d\n",
                aLabel, fadeMax[0][0], fadeMax[0][1], fadeMax[1][0], fadeMax[1][1], fadeMax[2][0], fadeMax[2][1], heldMax[0][0], heldMax[0][1],
                heldMax[1][0], heldMax[1][1], heldMax[2][0], heldMax[2][1], clip[0], clip[1], incoming[0], incoming[1], rate[0][0], rate[0][1],
                rate[1][0], rate[1][1], rate[2][0], rate[2][1], steps[0], steps[1]);
    float over = -1e9f;
    for (int s = 0; s < 2; ++s)
        if (hi[s] >= lo[s])
            over = std::fmax(over, std::fmax(std::fmin(clip[s], incoming[s]) - 3.0f - lo[s], hi[s] - std::fmax(clip[s], incoming[s]) - 3.0f));
    Check(over <= 0.0f, "knee return (recorded): held knees between the clip's and the incoming knee against the toe line (+3 deg)", over);
    // a leg the borders hold in the fade (planted without the fix): within 15 deg of the toe line, or no further than the clip's own knee (+1 deg)
    float fadeOver = -1e9f;
    for (int s = 0; s < 2; ++s)
        fadeOver = std::fmax(fadeOver, heldMax[2][s] - std::fmax(15.0f, std::fabs(clip[s]) + 1.0f));
    Check(fadeOver <= 0.0f, "knee return (recorded): knees within 15 deg of the toe line in the fade (or the clip's own)", fadeOver);
    Check(fadeMax[0][1] > 20.0f, "knee return (recorded): the recording shows the right knee swing of the hand-back", fadeMax[0][1]);
    // the hand-back turns no knee faster than the recording / the borders without the fix, or the knee guard's rate (+15 deg/s)
    float rateOver = -1e9f;
    for (int s = 0; s < 2; ++s)
        rateOver = std::fmax(rateOver, rate[2][s] - std::fmax(std::fmax(rate[0][s], rate[1][s]), kneeguard::Config{}.maxRate / kneeguard::kDegToRad) - 15.0f);
    Check(rateOver <= 0.0f, "knee return (recorded): knee speed within the recording or the knee guard rate", rateOver);
    // (2) modelled incoming pose
    layermodel::LayerOptions offOpt, onOpt;
    offOpt.returnFix = offOpt.kneeGuard = false;
    std::vector<std::vector<uint8_t>> outOff, outOn;
    const KneeReturnMetrics a = RunKneeReturn(aLabel, aT, aW, aHashes, aPar, aKeyRig, aLower, aS1, aS0, aDt, aWeight, aPhase, aHold, offOpt, &outOff);
    const KneeReturnMetrics b = RunKneeReturn(aLabel, aT, aW, aHashes, aPar, aKeyRig, aLower, aS1, aS0, aDt, aWeight, aPhase, aHold, onOpt, &outOn);
    for (const auto& [name, m] : {std::pair<const char*, const KneeReturnMetrics&>{"without", a}, {"with", b}})
        std::printf("  %-16s knee return on the modelled incoming pose, %-7s the fix: knee vs toe L/R incoming %5.1f %5.1f, clip %5.1f %5.1f, hand-back "
                    "%5.1f..%5.1f %5.1f..%5.1f deg, fastest %4.0f %4.0f deg/s | ground travel %.1f cm, steps %d, feet at the end %.1f cm\n",
                    aLabel, name, m.kvtRef[0], m.kvtRef[1], m.kvtClip[0], m.kvtClip[1], m.kvtLo[0], m.kvtHi[0], m.kvtLo[1], m.kvtHi[1], m.kvtRate[0],
                    m.kvtRate[1], m.slide * 100.0f, m.steps, m.feetEndErr * 100.0f);
    int diffIdle = 0;
    for (size_t f = 0; f < outOff.size() && f < outOn.size(); ++f)
        if (aWeight[f] <= 0.0f && aPhase[f] == 0 && outOff[f] != outOn[f])
            ++diffIdle;
    Check(diffIdle == 0, "knee return (modelled): frames before the layer writes unchanged by the return fix and the guard", diffIdle);
    Check(b.slide <= 0.02f, "knee return (modelled): no ground travel of a foot above 2 cm (m)", b.slide);
    Check(b.feetEndErr <= 0.005f, "knee return (modelled): the feet back on the incoming pose at the end of the window (m)", b.feetEndErr);
    Check(b.kvtRate[0] <= std::fmax(a.kvtRate[0], 360.0f) && b.kvtRate[1] <= std::fmax(a.kvtRate[1], 360.0f),
          "knee return (modelled): knee against the toe line no faster than without the fix (or 360 deg/s)", std::fmax(b.kvtRate[0], b.kvtRate[1]));
    RunGuardStanceWindow(aLabel, aT, aW, aPar, aKeyRig, aLower, aS0, aS1, aWeight, aPhase, aHold);
}

void RunBorderFixture(const std::string& aPath, const PoseTables* aTables)
{
    const std::vector<uint8_t> in = ReadFile(aPath);
    if (in.size() < 12 || std::memcmp(in.data(), "MPB1", 4) != 0)
    {
        Check(false, ("border fixture missing or bad: " + aPath).c_str());
        return;
    }
    size_t o = 4;
    auto rd = [&](void* aDst, size_t aN) {
        if (o + aN > in.size())
            throw 1;
        std::memcpy(aDst, in.data() + o, aN);
        o += aN;
    };
    try
    {
        int32_t nb = 0;
        rd(&nb, 4);
        std::vector<int16_t> par(static_cast<size_t>(nb));
        std::vector<uint64_t> hashes(static_cast<size_t>(nb));
        for (int32_t i = 0; i < nb; ++i)
        {
            char s[33] = {};
            rd(&par[size_t(i)], 2);
            rd(s, 32);
            hashes[size_t(i)] = integ::CNameHash(s);
        }
        int32_t body = 0, nwin = 0;
        rd(&body, 4);
        rd(&nwin, 4);
        const PoseTables& t = aTables[body == 1 ? 1 : 0];
        bool guardIdleDone = false;
        const meleepose::LowerRig lower = meleepose::ResolveLowerRig(hashes, par);
        const meleebase::Rig keyRig = meleebase::ResolveRig(hashes, par);
        Check(lower.ok == 1 && keyRig.ok == 1, "border fixture: lower and key rig of the recorded catalogue");
        if (!lower.ok || !keyRig.ok)
            return;
        std::vector<int16_t> P(size_t(nb) * 3), Q(size_t(nb) * 4);
        auto fill = [&](std::vector<uint8_t>& aB) {
            for (int32_t i = 0; i < nb; ++i)
                SetRec(aB, uint32_t(i), math::Vec3{P[size_t(i) * 3] * 1e-4f, P[size_t(i) * 3 + 1] * 1e-4f, P[size_t(i) * 3 + 2] * 1e-4f},
                       math::QuatNormalize(math::Quat{Q[size_t(i) * 4] / 32767.0f, Q[size_t(i) * 4 + 1] / 32767.0f,
                                                      Q[size_t(i) * 4 + 2] / 32767.0f, Q[size_t(i) * 4 + 3] / 32767.0f}));
        };
        int judged = 0, beforeOver = 0;
        SwitchBlendReplay sbTot, sbMut;
        float worstAfter = 0.0f, worstHipsAfter = 0.0f;
        std::printf("border fixture %s (body %d)\n", aPath.c_str(), body);
        std::printf("  window             capsule | ground travel cm entry / full / hand-back, Hips speed m/s: recorded -> borders | "
                    "clip choice changes / variant frames / frames below half weight / clip feet travel cm: free clock -> held clock\n");
        for (int32_t w = 0; w < nwin; ++w)
        {
            char label[33] = {}, weapon[33] = {};
            int32_t hold = 0, nf = 0;
            float cap = 0.0f, on = 0.0f, off = 0.0f;
            rd(label, 32);
            rd(weapon, 32);
            rd(&hold, 4);
            rd(&cap, 4);
            rd(&on, 4);
            rd(&off, 4);
            rd(&nf, 4);
            const meleepose::Weapon* wp = t.Find(integ::CNameHash(weapon));
            const size_t frames = static_cast<size_t>(nf);
            std::vector<std::vector<uint8_t>> s0(frames), s1(frames);
            std::vector<float> dt(frames), weight(frames);
            std::vector<int32_t> writing(frames);
            std::vector<uint8_t> phase(size_t(nf), 0);
            double tm = 0.0;
            for (int32_t f = 0; f < nf; ++f)
            {
                rd(&dt[size_t(f)], 4);
                rd(&weight[size_t(f)], 4);
                rd(&writing[size_t(f)], 4);
                tm += f > 0 ? double(dt[size_t(f)]) : 0.0;
                phase[size_t(f)] = tm < on ? 0 : (tm < on + 0.35 ? 1 : (tm < off ? 2 : 3));
                for (std::vector<uint8_t>* st : {&s0[size_t(f)], &s1[size_t(f)]})
                {
                    rd(P.data(), P.size() * 2);
                    rd(Q.data(), Q.size() * 2);
                    st->assign(size_t(nb) * integ::kGameBoneStride, 0);
                    fill(*st);
                }
            }
            // guard idle between strikes on this body's rig with the fists section (Male V: once per file, the first window's frames as the
            // idle; Female: the knee return windows)
            const meleepose::Weapon* fists = t.Find(integ::CNameHash("w_melee_fists"));
            if (body == 1 && !guardIdleDone && fists && lower.ok && !s1.empty())
            {
                guardIdleDone = true;
                RunGuardIdleWindow("male fists", t, *fists, par, lower, s1);
                RunGuardRunStartWindow("male fists", t, *fists, par, lower, s1);
            }
            // borders: recorded (stage 1) against after the borders on the same written pose
            std::vector<math::Vec3> l0, r0, l1, r1;
            std::vector<float> h0, h1;
            meleepose::BorderState bs, bsTwoBone;
            int hingeEngaged = 0, hingeChanged = 0, hingeChangedOutside = 0;
            float hingeOffMax = 0.0f; // largest off-hinge knee rotation of the two-bone solve on frames the hinge did not engage
            float hingeOnMax = 0.0f;  // ... and on the frames it engaged
            float foldMax = 0.0f, foldEngagedMin = 1e9f; // largest leg fold of the window; smallest fold on an engaged frame (m)
            float hipsOffMax = 0.0f;                     // largest Hips height offset of the borders (m)
            for (int32_t f = 0; f < nf; ++f)
            {
                meleepose::LowerModel m;
                meleepose::ComputeLowerModel(s1[size_t(f)].data(), uint32_t(nb), lower, m);
                l0.push_back(m.leg[0][2].p);
                r0.push_back(m.leg[1][2].p);
                h0.push_back(m.hipsLocalZ);
                std::vector<uint8_t> b = s1[size_t(f)];
                meleepose::LowerModel pre;
                const bool havePre = f > 0 && meleepose::ComputeLowerModel(s1[size_t(f) - 1].data(), uint32_t(nb), lower, pre);
                meleepose::BorderInfo kbi;
                meleepose::BorderStep(bs, b.data(), uint32_t(nb), lower, havePre ? &pre : nullptr, writing[size_t(f)] != 0, weight[size_t(f)],
                                      dt[size_t(f)], &kbi);
                // the knee hinge: the same step with the two-bone solve as it is; a frame may differ only where the hinge solve engaged
                std::vector<uint8_t> b2 = s1[size_t(f)];
                meleepose::BorderStep(bsTwoBone, b2.data(), uint32_t(nb), lower, havePre ? &pre : nullptr, writing[size_t(f)] != 0, weight[size_t(f)],
                                      dt[size_t(f)], nullptr, false, false);
                hingeEngaged += kbi.hingeLegs > 0 ? 1 : 0;
                hingeOffMax = std::fmax(hingeOffMax, kbi.hingeLegs > 0 ? 0.0f : kbi.offHingeDeg);
                hingeOnMax = std::fmax(hingeOnMax, kbi.hingeLegs > 0 ? kbi.offHingeDeg : 0.0f);
                foldMax = std::fmax(foldMax, kbi.foldM);
                hipsOffMax = std::fmax(hipsOffMax, std::fabs(kbi.hipsOffset));
                if (kbi.hingeLegs > 0)
                    foldEngagedMin = std::fmin(foldEngagedMin, kbi.foldM);
                if (b != b2)
                {
                    ++hingeChanged;
                    if (kbi.hingeLegs == 0)
                        ++hingeChangedOutside;
                }
                meleepose::ComputeLowerModel(b.data(), uint32_t(nb), lower, m);
                l1.push_back(m.leg[0][2].p);
                r1.push_back(m.leg[1][2].p);
                h1.push_back(m.hipsLocalZ);
            }
            std::vector<uint8_t> fadeMask(frames, 0);
            for (size_t f = 0; f < frames; ++f)
                fadeMask[f] = (phase[f] == 1 || phase[f] == 3) && weight[f] < 0.999f ? 1 : 0;
            std::printf("  %-16s knee hinge: %d of %d frames engaged, %d frames differ from the two-bone solve (%d outside), largest "
                        "off-hinge rotation left to the two-bone solve %.2f deg, on the engaged frames %.2f deg, largest leg fold %.1f cm, Hips offset %.1f cm\n",
                        label, hingeEngaged, nf, hingeChanged, hingeChangedOutside, hingeOffMax, hingeOnMax, foldMax * 100.0f, hipsOffMax * 100.0f);
            Check(hingeChangedOutside == 0, "knee hinge: recorded frames differ from the two-bone solve only where the hinge engaged", hingeChangedOutside);
            const TravelMetrics before = MeasureTravel(l0, r0, h0, dt, phase, fadeMask), after = MeasureTravel(l1, r1, h1, dt, phase, fadeMask);
            // the layer as the game runs it (LayerCall: match on the engine keys, write, borders) on the engine pose of stage 0 with the
            // modelled fade; the state is carried across the windows of one fixture only through the window's own frames
            std::vector<math::Vec3> lm, rm;
            std::vector<float> hm, gm;
            std::vector<uint8_t> modelMask(frames, 0);
            if (wp)
            {
                layermodel::LayerState ls;
                const char* trace = std::getenv("UTPP_BORDER_TRACE");
                const bool tr = trace && std::strcmp(trace, label) == 0;
                for (int32_t f = 0; f < nf; ++f)
                {
                    std::vector<uint8_t> b = s0[size_t(f)];
                    math::Quat key[meleebase::kKeyBones];
                    const bool haveKeys = meleebase::ReadKeys(b.data(), uint32_t(nb), keyRig, key);
                    layermodel::LayerCallInfo li;
                    layermodel::LayerCall(ls, t, wp, haveKeys ? key : nullptr, weight[size_t(f)], dt[size_t(f)], hold != 0, false, b.data(),
                                         uint32_t(nb), lower, &li);
                    meleepose::LowerModel m;
                    meleepose::ComputeLowerModel(b.data(), uint32_t(nb), lower, m);
                    lm.push_back(m.leg[0][2].p);
                    rm.push_back(m.leg[1][2].p);
                    hm.push_back(m.hipsLocalZ);
                    gm.push_back(li.written);
                    modelMask[size_t(f)] = (phase[size_t(f)] == 1 || phase[size_t(f)] == 3) && li.written < 0.999f ? 1 : 0;
                    if (tr)
                    {
                        meleepose::LowerModel m0;
                        meleepose::ComputeLowerModel(s0[size_t(f)].data(), uint32_t(nb), lower, m0);
                        std::printf("    f%3d dt %.4f ph%d fade %.2f gate %.2f w %.2f rl%d m%d bact%d pl%d feet %d%d rel %.2f %.2f floor %.3f | hipsZ s0 %.3f s1 %.3f model %.3f | L s0 %6.3f %6.3f %6.3f "
                                    "s1 %6.3f %6.3f %6.3f model %6.3f %6.3f %6.3f | R s0 %6.3f %6.3f %6.3f s1 %6.3f %6.3f %6.3f model %6.3f %6.3f %6.3f\n",
                                    f, dt[size_t(f)], phase[size_t(f)], weight[size_t(f)], li.step.gate, li.written, li.step.relocked ? 1 : 0, li.step.matched ? 1 : 0,
                                    ls.border.active ? 1 : 0, li.border.planted, int(ls.border.foot[0].mode), int(ls.border.foot[1].mode),
                                    ls.border.foot[0].release, ls.border.foot[1].release, ls.border.floorZ, m0.hipsLocalZ, h0[size_t(f)], m.hipsLocalZ, m0.leg[0][2].p.x,
                                    m0.leg[0][2].p.y, m0.leg[0][2].p.z, l0[size_t(f)].x, l0[size_t(f)].y, l0[size_t(f)].z, m.leg[0][2].p.x,
                                    m.leg[0][2].p.y, m.leg[0][2].p.z, m0.leg[1][2].p.x, m0.leg[1][2].p.y, m0.leg[1][2].p.z, r0[size_t(f)].x,
                                    r0[size_t(f)].y, r0[size_t(f)].z, m.leg[1][2].p.x, m.leg[1][2].p.y, m.leg[1][2].p.z);
                    }
                }
            }
            if (wp && std::strncmp(label, "kneeret", 7) == 0)
                RunKneeReturnWindow(label, t, *wp, hashes, par, keyRig, lower, s0, s1, dt, weight, writing, phase, hold != 0);
            if (wp)
            {
                const SwitchBlendReplay a = ReplaySwitchBlend(label, t, *wp, hashes, par, keyRig, lower, s0, dt, weight, hold != 0,
                                                              meleepose::kSwitchBlendSeconds, true);
                const SwitchBlendReplay m = ReplaySwitchBlend(label, t, *wp, hashes, par, keyRig, lower, s0, dt, weight, hold != 0, 0.0f, false);
                for (int v = 0; v < 2; ++v)
                {
                    SwitchBlendReplay& d = v == 0 ? sbTot : sbMut;
                    const SwitchBlendReplay& s = v == 0 ? a : m;
                    d.switches += s.switches;
                    d.bigCuts += s.bigCuts;
                    d.bigCutsHalved += s.bigCutsHalved;
                    d.blendFrames += s.blendFrames;
                    d.changedOutside += s.changedOutside;
                    d.worstOff = std::fmax(d.worstOff, s.worstOff);
                    d.worstOn = std::fmax(d.worstOn, s.worstOn);
                    d.worstRise = std::fmax(d.worstRise, s.worstRise);
                }
            }
            if (const char* sw = std::getenv("UTPP_SWITCH_TABLE"); sw && wp)
                SwitchTable(sw, label, t, *wp, hashes, par, keyRig, s0, s1, dt, weight, hold != 0);
            const TravelMetrics model = wp ? MeasureTravel(lm, rm, hm, dt, phase, modelMask) : TravelMetrics{};
            std::printf("  %-16s model of the game on stage 0: %5.1f %5.1f %5.1f %4.2f\n", label, model.entry * 100.0f, model.full * 100.0f,
                        model.handback * 100.0f, model.hipsSpeed);
            // clip choice: free clock (no held state, variants taken as matched) and held clock
            ChoiceMetrics cm[2];
            for (int v = 0; v < 2 && wp; ++v)
            {
                meleepose::State st;
                int32_t lastClip = -1;
                std::vector<math::Vec3> cl, cr;
                std::vector<float> ch, cdt;
                std::vector<uint8_t> cph;
                for (int32_t f = 0; f < nf; ++f)
                {
                    math::Quat key[meleebase::kKeyBones];
                    const bool haveKeys = meleebase::ReadKeys(s0[size_t(f)].data(), uint32_t(nb), keyRig, key);
                    LowerPose pose;
                    meleepose::StepInfo si;
                    const float wgt = meleepose::Step(st, t, wp, haveKeys ? key : nullptr, writing[size_t(f)] ? 1.0f : 0.0f, dt[size_t(f)], pose,
                                                      &si, v == 1 && hold != 0, v == 1);
                    if (weight[size_t(f)] >= 0.999f && wgt < 0.5f)
                        ++cm[v].lowFrames;
                    if (!(wgt > 0.99f) || weight[size_t(f)] < 0.999f || si.clip < 0)
                        continue;
                    ++cm[v].fullFrames;
                    if (lastClip >= 0 && si.clip != lastClip)
                        ++cm[v].changes;
                    lastClip = si.clip;
                    if (IsVariant(t.clipNames[size_t(si.clip)]))
                        ++cm[v].variantFrames;
                    std::vector<uint8_t> b = s0[size_t(f)];
                    meleepose::WriteLower(b.data(), uint32_t(nb), lower, pose, 1.0f);
                    meleepose::LowerModel m;
                    meleepose::ComputeLowerModel(b.data(), uint32_t(nb), lower, m);
                    cl.push_back(m.leg[0][2].p);
                    cr.push_back(m.leg[1][2].p);
                    ch.push_back(m.hipsLocalZ);
                    cdt.push_back(dt[size_t(f)]);
                    cph.push_back(2);
                }
                if (!cl.empty())
                    cm[v].footTravel = MeasureTravel(cl, cr, ch, cdt, cph, std::vector<uint8_t>(cph.size(), 0)).full;
            }
            const bool stands = cap < 0.05f;
            std::printf("  %-16s %5.2f m%s | %5.1f %5.1f %5.1f %4.2f -> %5.1f %5.1f %5.1f %4.2f | %d %d %d %5.1f -> %d %d %d %5.1f%s\n", label, cap,
                        stands ? " " : "*", before.entry * 100.0f, before.full * 100.0f, before.handback * 100.0f, before.hipsSpeed,
                        after.entry * 100.0f, after.full * 100.0f, after.handback * 100.0f, after.hipsSpeed, cm[0].changes, cm[0].variantFrames, cm[0].lowFrames,
                        cm[0].footTravel * 100.0f, cm[1].changes, cm[1].variantFrames, cm[1].lowFrames, cm[1].footTravel * 100.0f, hold ? " (held state)" : "");
            if (!stands)
                continue; // the plants live in the character frame: judged where the capsule stands
            ++judged;
            if (std::fmax(before.entry, std::fmax(before.full, before.handback)) > 0.03f || before.hipsSpeed > meleepose::kHipsSpeed + 0.02f)
                ++beforeOver;
            worstAfter = std::fmax(worstAfter, std::fmax(after.entry, std::fmax(after.full, after.handback)));
            worstHipsAfter = std::fmax(worstHipsAfter, after.hipsSpeed);
            if (wp)
            {
                Check(cm[1].variantFrames <= cm[0].variantFrames, "clip choice: no more _hit / _deflect frames than the free clock", cm[1].variantFrames);
                if (hold)
                {
                    Check(cm[1].footTravel <= cm[0].footTravel + 0.005f, "clip choice: held state, clip feet travel not above the free clock (m)",
                          cm[1].footTravel);
                    Check(cm[1].lowFrames <= cm[0].lowFrames, "clip choice: held state, frames below half weight not above the free clock",
                          cm[1].lowFrames);
                }
            }
        }
        std::printf("  (* capsule moved: reported only)\n");
        std::printf("  switch blend: %d switches, %d cuts above 90 deg, %d halved, worst hand step %.1f -> %.1f deg, %d blend frames, %d other "
                    "frames changed; blend that never runs: %d of %d halved\n",
                    sbTot.switches, sbTot.bigCuts, sbTot.bigCutsHalved, sbTot.worstOff, sbTot.worstOn, sbTot.blendFrames, sbTot.changedOutside,
                    sbMut.bigCutsHalved, sbMut.bigCuts);
        Check(sbTot.changedOutside == 0, "switch blend: frames outside the blends unchanged", sbTot.changedOutside);
        // a strike moves the hands by up to about 15 deg per frame: a blend on a smaller switch may shift that motion by less than this
        Check(sbTot.worstRise <= 10.0f, "switch blend: switches below 90 deg, hand step raised by at most 10 deg", sbTot.worstRise);
        if (sbTot.bigCuts > 0)
        {
            Check(sbTot.bigCutsHalved == sbTot.bigCuts, "switch blend: every hand cut above 90 deg at least halved", sbTot.bigCuts - sbTot.bigCutsHalved);
            Check(sbMut.bigCutsHalved < sbMut.bigCuts, "switch blend: the check catches a blend that never runs", sbMut.bigCutsHalved);
        }
        Check(judged > 0, "border fixture: windows with a standing capsule", judged);
        Check(beforeOver > 0, "border fixture: the recording shows the slides / Hips speed the borders remove", beforeOver);
        Check(worstAfter <= 0.03f, "borders: foot ground travel at entry, full weight and hand-back <= 3 cm (m)", worstAfter);
        Check(worstHipsAfter <= meleepose::kHipsSpeed + 0.02f, "borders: Hips vertical speed in entry and hand-back (m/s)", worstHipsAfter);
    }
    catch (int)
    {
        Check(false, ("border fixture truncated: " + aPath).c_str());
    }
}

} // namespace

int main(int aArgc, char** aArgv)
{
    if (aArgc < 2)
    {
        std::printf("usage: utpp_melee_pose_test <data dir>\n");
        return 2;
    }
    const std::string dir = aArgv[1];
    Totals tot;
    for (const char* body : {"female", "male"})
    {
        PoseTables t;
        const bool ok = meleepose::ParseTables(ReadFile(dir + "/utpp_melee_pose_" + body + ".bin"), t);
        Check(ok, "load");
        if (!ok)
            continue;
        TestParse(t);
        SetForeign(t);
        const char* names[] = {"w_melee_fists", "w_melee_knife", "w_melee_katana", "w_melee_one_hand_blunt", "w_melee_baton"};
        for (const char* n : names)
        {
            const meleepose::Weapon* w = t.Find(integ::CNameHash(n));
            if (!w)
                continue;
            JudgeWeapon(t, *w, body, n, tot);
            TestOff(t, *w);
        }
    }
    std::printf("weapon runs %d  worst vs the played clip: rot %.2f deg hips %.2f mm\n", tot.strikes, tot.worstRot, tot.worstHips * 1000.0f);
    // the lower body follows the clip (the old behaviour leaves the engine's base: tens of degrees, hips several cm off)
    Check(tot.strikes == 10, "weapon runs (5 weapons x 2 bodies)", tot.strikes);
    TestGuardSynthetic();
    TestGirdleHold();
    TestSwitchBlendSynthetic();
    TestKneeHingeSynthetic();
    TestStrikeInHandBackSynthetic();
    TestHeldFootHeightSynthetic();
    TestHeldFootMotionSynthetic();
    TestBorderKneeGuardSynthetic();
    TestGuardRecorded(dir + "/melee_pose_guard_female.bin");
    // further recordings by magic: guard fixtures (e.g. a whole run cut with --all; reported, judged only for frames that must not change)
    // and border / clip choice fixtures
    PoseTables both[2];
    meleepose::ParseTables(ReadFile(dir + "/utpp_melee_pose_female.bin"), both[0]);
    meleepose::ParseTables(ReadFile(dir + "/utpp_melee_pose_male.bin"), both[1]);
    for (int i = 2; i < aArgc; ++i)
    {
        const std::vector<uint8_t> head = ReadFile(aArgv[i]);
        if (head.size() >= 4 && std::memcmp(head.data(), "MPB1", 4) == 0)
        {
            RunBorderFixture(aArgv[i], both);
            continue;
        }
        const GuardFixtureResult r = RunGuardFixture(aArgv[i], true);
        std::printf("extra guard fixture %s: frames %d, reference frames in %d, replaced %d, passed %d, out %d, other frames changed %d, "
                    "hand steps >100 deg %d -> %d\n",
                    aArgv[i], r.frames, r.signatureIn, r.held, r.passed, r.signatureOut, r.changedOther, r.popsIn, r.popsOut);
        Check(r.changedOther == 0 && r.signatureOut <= r.passed, "extra guard fixture: only reference frames change", r.changedOther);
    }
    std::printf(g_fail ? "FAILED %d\n" : "OK\n", g_fail);
    return g_fail ? 1 : 0;
}

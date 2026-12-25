// Rig length guard (src/mm/RigLengthGuard.hpp): band, rig resolution, learning (fail closed), limiter (direction kept, rotations and
// in-band bones bit for bit), the FK-stage runtime pass (armed rig only, perspective, fade, re-arm) and a released slide recorded on
// female V (local Spine1 / Spine2 / Spine3 records of the motion matching pose and of the game's slide at its peak), and learning only
// from driver poses of the reported body (never from host poses of the base database; a body change forgets the learned lengths).

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string_view>
#include <vector>

#include "../src/mm/RigLengthGuard.hpp"

using namespace utpp::mm;
namespace rl = utpp::mm::riglength;

namespace
{
int g_fail = 0;
void Check(bool aOk, const char* aWhat, double aValue = 0.0)
{
    if (!aOk)
    {
        ++g_fail;
        std::printf("FAIL %s (%g)\n", aWhat, aValue);
    }
    else
        std::printf("ok   %s\n", aWhat);
}

// rig: Root, Hips, then the 18 guarded bones, then Neck and LeftArm (not guarded)
std::vector<std::string_view> RigNames()
{
    std::vector<std::string_view> n = {"Root", "Hips"};
    for (const auto& b : rl::kBoneNames)
        n.push_back(b);
    n.push_back("Neck");
    n.push_back("LeftArm");
    return n;
}
std::vector<uint64_t> RigHashes()
{
    std::vector<uint64_t> h;
    for (const auto& n : RigNames())
        h.push_back(integ::CNameHash(n));
    return h;
}
constexpr uint32_t kCount = 2 + rl::kBones + 2;
constexpr uint32_t kHost = integ::kPoseSourceHost, kDriver = integ::kPoseSourceDriver;
constexpr int32_t kLiveBody = 0; // the recorded poses below are female V's
inline uint32_t Slot(int aListIndex) { return 2u + uint32_t(aListIndex); }

float* Rec(std::vector<uint8_t>& aB, uint32_t aIndex) { return reinterpret_cast<float*>(aB.data() + size_t(aIndex) * integ::kGameBoneStride); }
void SetRec(std::vector<uint8_t>& aB, uint32_t aIndex, const float (&aT)[3], const float (&aQ)[4])
{
    float* r = Rec(aB, aIndex);
    r[0] = aT[0]; r[1] = aT[1]; r[2] = aT[2]; r[3] = 1.0f;
    r[4] = aQ[0]; r[5] = aQ[1]; r[6] = aQ[2]; r[7] = aQ[3];
    r[8] = r[9] = r[10] = r[11] = 1.0f;
}
float Len(std::vector<uint8_t>& aB, uint32_t aIndex)
{
    const float* t = Rec(aB, aIndex);
    return std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
}

// Reference lengths of the synthetic body (female V's measured lengths for the bones the capture names, others plausible)
constexpr float kRef[rl::kBones] = {0.0860f, 0.0595f, 0.0781f, 0.1029f, 0.0633f, 0.0730f, 0.0767f, 0.0767f, 0.4311f,
                                    0.4311f, 0.4690f, 0.4690f, 0.1717f, 0.1717f, 0.2904f, 0.2904f, 0.2753f, 0.2753f};

// A pose: every guarded bone along a slightly tilted axis with length kRef * aScale[k]; rotations vary per bone.
std::vector<uint8_t> Pose(const float* aScale = nullptr)
{
    std::vector<uint8_t> b(size_t(kCount) * integ::kGameBoneStride, 0);
    for (uint32_t i = 0; i < kCount; ++i)
        SetRec(b, i, {0.0f, 0.0f, 0.1f}, {0.0f, 0.0f, 0.0f, 1.0f});
    for (int k = 0; k < rl::kBones; ++k)
    {
        const float s = aScale ? aScale[k] : 1.0f;
        const float d[3] = {0.96f, 0.2f, -0.195959f}; // unit length
        const float L = kRef[k] * s;
        const float a = 0.05f * float(k);
        SetRec(b, Slot(k), {d[0] * L, d[1] * L, d[2] * L}, {0.0f, std::sin(a), 0.0f, std::cos(a)});
    }
    return b;
}

void TestBand()
{
    const float inner = 1.0f + rl::kInnerBand, hard = 1.0f + rl::kHardBand;
    bool identity = true;
    for (float r = 0.94f; r <= inner; r += 0.001f)
        identity = identity && rl::LimitRatio(r) == r;
    Check(identity, "band: ratio up to the inner band unchanged");
    // authored lengths outside the game's releases (capture: melee Spine1-3 up to x1.094) stay inside the inner band
    Check(rl::LimitRatio(1.094f) == 1.094f && rl::LimitRatio(1.087f) == 1.087f, "band: authored melee lengthening (+9.4 %) unchanged");
    bool squash = true;
    for (float r = 0.3f; r <= 1.0f; r += 0.0005f)
        squash = squash && rl::LimitRatio(r) == r;
    Check(squash, "band: every shortening unchanged (landing squash, fists guard, release dip)");
    float prev = rl::LimitRatio(inner), maxOut = 0.0f;
    bool mono = true;
    for (float r = inner + 0.0001f; r <= 3.0f; r += 0.0005f)
    {
        const float v = rl::LimitRatio(r);
        mono = mono && v >= prev;
        prev = v;
        maxOut = v > maxOut ? v : maxOut;
    }
    Check(mono, "band: monotone above the inner band");
    Check(maxOut <= hard && maxOut > hard - 0.001f, "band: x3 stretch limited to the hard band (never beyond)", maxOut);
    const float justOut = rl::LimitRatio(inner + 0.0001f);
    Check(std::fabs(justOut - (inner + 0.0001f)) < 1e-5f, "band: continuous with slope 1 at the inner edge", justOut);
    Check(std::isnan(rl::LimitRatio(std::nanf(""))) && rl::LimitRatio(-1.0f) == -1.0f, "band: non-finite / negative passed through");
}

void TestRig()
{
    const rl::Rig r = rl::ResolveRig(RigHashes());
    Check(r.ok == 1, "rig: every guarded bone resolved");
    bool idx = true;
    for (int k = 0; k < rl::kBones; ++k)
        idx = idx && r.idx[k] == int32_t(Slot(k));
    Check(idx, "rig: indices by name");
    std::vector<uint64_t> h = RigHashes();
    h[Slot(3)] = integ::CNameHash("Spine9");
    Check(rl::ResolveRig(h).ok == 0, "rig: a missing bone fails closed");
    Check(rl::ResolveRig({}).ok == 0, "rig: empty fails closed");
}

void TestLearn()
{
    const rl::Rig rig = rl::ResolveRig(RigHashes());
    rl::Learner L;
    // fail closed before learning: a stretched pose is left alone
    {
        float s[rl::kBones];
        for (float& v : s) v = 1.7f;
        std::vector<uint8_t> b = Pose(s), copy = b;
        const rl::Result r = rl::Apply(b.data(), kCount, rig, L, 1.0f);
        Check(r.written == 0 && b == copy, "learn: nothing learned -> nothing written");
    }
    // 80 % at the reference, 20 % stretched / squashed (game clips while motion weight is still above 0)
    for (uint32_t i = 0; i < rl::kLearnMinSamples - 1; ++i)
    {
        float s[rl::kBones];
        for (float& v : s) v = (i % 5 == 0) ? 1.1f + 0.1f * float(i % 7) : 1.0f; // every fifth sample stretched by 10 .. 70 %
        std::vector<uint8_t> b = Pose(s);
        rl::Learn(L, b.data(), kCount, rig);
    }
    Check(L.readyCount == 0, "learn: below the minimum sample count nothing is ready", L.readyCount);
    {
        std::vector<uint8_t> b = Pose();
        rl::Learn(L, b.data(), kCount, rig);
    }
    Check(L.readyCount == uint32_t(rl::kBones), "learn: every bone ready after the minimum samples", L.readyCount);
    float worst = 0.0f;
    for (int k = 0; k < rl::kBones; ++k)
        worst = std::fmax(worst, std::fabs(L.bone[k].ref - kRef[k]));
    Check(worst < 1e-5f, "learn: reference = the mode (outliers ignored)", worst);
    // three equal modes: no cluster holds half of the samples -> not ready
    rl::BoneLearn tri;
    for (uint32_t i = 0; i < 3 * rl::kLearnMinSamples; ++i)
        rl::LearnSample(tri, 0.1f + 0.01f * float(i % 3));
    Check(!tri.ready, "learn: a length with three equal values is never learned (fail closed)");
    // motion matching landing clips squash Spine1 .. Spine3 by about 25 % for about 0.3 s: 20 % of the samples in landing bursts of
    // 20 calls (lengths varying within the burst) still learn the true length
    {
        rl::BoneLearn land;
        const float kTrue = 0.0595f;
        for (uint32_t i = 0; i < 5 * rl::kLearnMinSamples && !land.ready; ++i)
        {
            const uint32_t ph = i % 100;
            rl::LearnSample(land, ph < 20 ? kTrue * (0.75f + 0.004f * float(ph % 7)) : kTrue);
        }
        Check(land.ready && std::fabs(land.ref - kTrue) < 1e-6f, "learn: 20 % landing squash at -25 % -> the true length", land.ref);
    }
    // learning gate: only the full motion matching pose of the early mapping stage is learned from
    Check(rl::FullMotionPose(0, kDriver, kLiveBody, kLiveBody, 1.0f, 1.0f, 1.0f), "gate: mapping owner, full weight, no mask -> learned from");
    Check(!rl::FullMotionPose(1, kDriver, kLiveBody, kLiveBody, 1.0f, 1.0f, 1.0f), "gate: FK owner (game pose before the blend) -> not learned from");
    Check(!rl::FullMotionPose(0, kDriver, kLiveBody, kLiveBody, 1.0f, 0.0f, 1.0f), "gate: upper-body game mask (melee / fists guard) -> not learned from");
    Check(!rl::FullMotionPose(0, kDriver, kLiveBody, kLiveBody, 1.0f, 1.0f, 0.5f), "gate: melee full body hand-back -> not learned from");
    Check(!rl::FullMotionPose(0, kDriver, kLiveBody, kLiveBody, 0.6f, 1.0f, 1.0f), "gate: partial weight blend -> not learned from");
    Check(!rl::FullMotionPose(0, kDriver, kLiveBody, kLiveBody, std::nanf(""), 1.0f, 1.0f), "gate: non-finite weight -> not learned from");
    Check(!rl::FullMotionPose(0, kHost, kLiveBody, kLiveBody, 1.0f, 1.0f, 1.0f), "gate: host pose (shared base database) -> not learned from");
    Check(!rl::FullMotionPose(0, kDriver, 0, 1, 1.0f, 1.0f, 1.0f), "gate: driver pose of another body than the live one -> not learned from");
    Check(!rl::FullMotionPose(0, kDriver, -1, -1, 1.0f, 1.0f, 1.0f), "gate: live body not reported -> not learned from");
    Check(rl::FullMotionPose(0, kDriver, 1, 1, 1.0f, 1.0f, 1.0f), "gate: driver pose of the live male body -> learned from");
}

rl::Learner Learned()
{
    const rl::Rig rig = rl::ResolveRig(RigHashes());
    rl::Learner L;
    for (uint32_t i = 0; i < rl::kLearnMinSamples; ++i)
    {
        std::vector<uint8_t> b = Pose();
        rl::Learn(L, b.data(), kCount, rig);
    }
    return L;
}

void TestApply()
{
    const rl::Rig rig = rl::ResolveRig(RigHashes());
    const rl::Learner L = Learned();
    // in band: bit for bit
    {
        float s[rl::kBones];
        for (int k = 0; k < rl::kBones; ++k) s[k] = 0.95f + 0.16f * float(k) / float(rl::kBones);
        std::vector<uint8_t> b = Pose(s), copy = b;
        const rl::Result r = rl::Apply(b.data(), kCount, rig, L, 1.0f);
        Check(r.written == 0 && r.outOfBand == 0 && b == copy, "apply: every bone within -5 .. +11 % -> records unchanged bit for bit");
    }
    // stretched x1.7 (limited) and squashed x0.72 (authored landing squash: untouched); direction, rotation, scale and the other bones
    // untouched
    {
        float s[rl::kBones];
        for (int k = 0; k < rl::kBones; ++k) s[k] = (k % 2) ? 1.7f : 0.72f;
        std::vector<uint8_t> b = Pose(s), copy = b;
        const rl::Result r = rl::Apply(b.data(), kCount, rig, L, 1.0f);
        Check(r.written == rl::kBones / 2, "apply: only the stretched bones written", r.written);
        float worstHi = 0.0f, worstLo = 2.0f, worstDir = 0.0f;
        bool rotSame = true, othersSame = true;
        for (int k = 0; k < rl::kBones; ++k)
        {
            const float ratio = Len(b, Slot(k)) / kRef[k];
            if (k % 2) worstHi = std::fmax(worstHi, ratio); else worstLo = std::fmin(worstLo, ratio);
            const float* t0 = Rec(copy, Slot(k));
            const float* t1 = Rec(b, Slot(k));
            const float l0 = std::sqrt(t0[0] * t0[0] + t0[1] * t0[1] + t0[2] * t0[2]), l1 = Len(b, Slot(k));
            const float cx = t0[1] * t1[2] - t0[2] * t1[1], cy = t0[2] * t1[0] - t0[0] * t1[2], cz = t0[0] * t1[1] - t0[1] * t1[0];
            worstDir = std::fmax(worstDir, std::sqrt(cx * cx + cy * cy + cz * cz) / (l0 * l1));
            rotSame = rotSame && std::memcmp(t0 + 3, t1 + 3, 9 * sizeof(float)) == 0;
        }
        for (uint32_t i : {0u, 1u, kCount - 2, kCount - 1})
            othersSame = othersSame && std::memcmp(Rec(copy, i), Rec(b, i), integ::kGameBoneStride) == 0;
        Check(worstHi <= 1.0f + rl::kHardBand + 1e-5f && worstHi > 1.0f + rl::kHardBand - 0.01f, "apply: x1.7 limited to the hard band", worstHi);
        Check(std::fabs(worstLo - 0.72f) < 1e-5f, "apply: x0.72 squash untouched", worstLo);
        Check(worstDir < 1e-5f, "apply: translation direction kept", worstDir);
        Check(rotSame, "apply: rotation, w and scale words untouched");
        Check(othersSame, "apply: Root, Hips, Neck and LeftArm untouched");
    }
    // weight: half the correction
    {
        float s[rl::kBones];
        for (float& v : s) v = 1.7f;
        std::vector<uint8_t> b = Pose(s);
        rl::Apply(b.data(), kCount, rig, L, 0.5f);
        const float want = 0.5f * (1.7f + rl::LimitRatio(1.7f));
        Check(std::fabs(Len(b, Slot(1)) / kRef[1] - want) < 1e-4f, "apply: weight 0.5 = half the correction");
        std::vector<uint8_t> b0 = Pose(s), c0 = b0;
        const rl::Result r0 = rl::Apply(b0.data(), kCount, rig, L, 0.0f);
        Check(r0.written == 0 && r0.outOfBand == rl::kBones && b0 == c0, "apply: weight 0 writes nothing (out of band still reported)");
    }
}

// Released slide recorded on female V (2026-12-02, local records of Spine1 / Spine2 / Spine3 after the FK stage): motion matching pose
// (11:58:08.4) and the game's feet-first slide at its peak (11:58:09.8). Translation xyz, rotation xyzw.
struct Recorded
{
    float t[3], q[4];
};
constexpr Recorded kMmSpine[3] = {
    {{0.059516903f, 5.6404037e-08f, 5.80630051e-08f}, {-0.00993052684f, -0.00633619539f, -0.00852284767f, 0.999894381f}},
    {{0.0780567154f, -5.51297958e-08f, -3.58078989e-09f}, {-0.00814524014f, -0.00504671317f, -0.0122987973f, 0.999878466f}},
    {{0.102907345f, 1.56779848e-07f, -1.06342277e-07f}, {-0.0235321242f, -0.00944658928f, -0.0610942207f, 0.997810066f}}};
constexpr Recorded kSlideSpine[3] = {
    {{0.0949718058f, -0.000492456369f, -0.000215351203f}, {-0.0073487116f, 0.00247426331f, 0.0293115117f, 0.999540329f}},
    {{0.12888898f, -0.00326519692f, -0.00190347969f}, {-0.00531827519f, 0.0178370699f, 0.0106261959f, 0.999770224f}},
    {{0.176212683f, 0.00340061681f, -0.00202541007f}, {0.00434750831f, 0.0106565896f, -0.0752015561f, 0.997101843f}}};

std::vector<uint8_t> RecordedPose(const Recorded (&aSpine)[3])
{
    std::vector<uint8_t> b = Pose();
    for (int k = 0; k < 3; ++k)
        SetRec(b, Slot(1 + k), {aSpine[k].t[0], aSpine[k].t[1], aSpine[k].t[2]}, {aSpine[k].q[0], aSpine[k].q[1], aSpine[k].q[2], aSpine[k].q[3]});
    return b;
}

void TestRuntime()
{
    namespace rt = rl::rt;
    constexpr int64_t kTps = 10000000;
    constexpr int64_t kFrame = kTps / 60;
    int64_t now = 1000 * kTps;
    int dummyRig = 0, otherRig = 0;
    void* rig = &dummyRig;
    const std::vector<uint64_t> hashes = RigHashes();
    Check(rt::Enabled(), "runtime: DLL default on");
    rt::SetEnabled(false);
    rt::OnArmed(rig, hashes);
    // off: inactive, nothing written, nothing learned
    {
        std::vector<uint8_t> b = RecordedPose(kMmSpine);
        Check(!rt::Active() && !rt::FkPass(b.data(), kCount, rig, now, kTps, true, true, true, 0, kLiveBody), "runtime: setting off -> inactive");
    }
    rt::SetEnabled(true);
    Check(rt::Active(), "runtime: setting on + armed rig -> active");
    // the slide before anything is learned: fail closed
    {
        std::vector<uint8_t> b = RecordedPose(kSlideSpine), copy = b;
        now += kFrame;
        Check(!rt::FkPass(b.data(), kCount, rig, now, kTps, true, false, false, 0, kLiveBody) && b == copy, "runtime: nothing learned -> slide left alone");
    }
    // another rig (not the armed player rig) is never learned from or written
    for (uint32_t i = 0; i < 2 * rl::kLearnMinSamples; ++i)
    {
        std::vector<uint8_t> b = RecordedPose(kMmSpine);
        now += kFrame;
        rt::FkPass(b.data(), kCount, &otherRig, now, kTps, true, true, true, 0, kLiveBody);
    }
    Check(rt::g_state.learn.readyCount == 0, "runtime: a foreign rig is not learned from", rt::g_state.learn.readyCount);
    // first person (perspective denied): not learned, not written
    for (uint32_t i = 0; i < 2 * rl::kLearnMinSamples; ++i)
    {
        std::vector<uint8_t> b = RecordedPose(kMmSpine);
        now += kFrame;
        rt::FkPass(b.data(), kCount, rig, now, kTps, false, true, true, 0, kLiveBody);
    }
    Check(rt::g_state.learn.readyCount == 0, "runtime: first person is not learned from");
    // game-owned frames (motion weight 0) are not learned from
    for (uint32_t i = 0; i < 2 * rl::kLearnMinSamples; ++i)
    {
        std::vector<uint8_t> b = RecordedPose(kMmSpine);
        now += kFrame;
        rt::FkPass(b.data(), kCount, rig, now, kTps, true, false, false, 0, kLiveBody);
    }
    Check(rt::g_state.learn.readyCount == 0, "runtime: game-owned frames are not learned from");
    // motion weight 1 under the upper-body game mask (fists guard / melee): the game melee graph's Spine1-3 at +8 % for 2.5 x the
    // minimum sample count must not freeze a reference
    {
        float s8[rl::kBones];
        for (int k = 0; k < rl::kBones; ++k) s8[k] = (k >= 1 && k <= 3) ? 1.08f : 1.0f;
        const bool masked = rl::FullMotionPose(0, kDriver, kLiveBody, kLiveBody, 1.0f, 0.0f, 1.0f);
        for (uint32_t i = 0; i < 5 * rl::kLearnMinSamples / 2; ++i)
        {
            std::vector<uint8_t> b = Pose(s8);
            now += kFrame;
            rt::FkPass(b.data(), kCount, rig, now, kTps, true, true, masked, 0, kLiveBody);
        }
        Check(rt::g_state.learn.readyCount == 0 && !rt::g_learned.load(), "runtime: masked +8 % frames freeze no reference",
              rt::g_state.learn.readyCount);
        Check(!rl::rt::WindowWanted(now, kTps, false), "runtime: no skin helper window on the game's pose before learning");
    }
    // a bone that is learned later (Spine1 with three equal lengths first): no fade, no write, no window until every bone is learned
    {
        float s3[rl::kBones];
        for (int k = 0; k < rl::kBones; ++k) s3[k] = 1.0f;
        for (uint32_t i = 0; i < rl::kLearnMinSamples + 10; ++i)
        {
            s3[1] = 0.97f + 0.03f * float(i % 3);
            std::vector<uint8_t> b = Pose(s3);
            now += kFrame;
            rt::FkPass(b.data(), kCount, rig, now, kTps, true, true, true, 0, kLiveBody);
        }
        Check(rt::g_state.learn.readyCount == uint32_t(rl::kBones) - 1 && rt::g_state.fade == 0.0f && !rt::g_learned.load(),
              "runtime: one bone not learned -> fade stays 0", rt::g_state.fade);
        std::vector<uint8_t> b = RecordedPose(kSlideSpine), copy = b;
        now += kFrame;
        Check(!rt::FkPass(b.data(), kCount, rig, now, kTps, true, false, false, 0, kLiveBody) && b == copy, "runtime: partly learned -> slide left alone");
        Check(!rl::rt::WindowWanted(now, kTps, false), "runtime: partly learned -> no skin helper window on the game's pose");
        // keep learning until Spine1 is ready: the fade starts on that call, at most one step
        bool stepOk = true;
        for (uint32_t i = 0; i < 20 * rl::kLearnMinSamples && rt::g_state.learn.readyCount < uint32_t(rl::kBones); ++i)
        {
            std::vector<uint8_t> bm = Pose();
            now += kFrame;
            rt::FkPass(bm.data(), kCount, rig, now, kTps, true, true, true, 0, kLiveBody);
            if (rt::g_state.learn.readyCount == uint32_t(rl::kBones))
                stepOk = rt::g_state.fade <= (float(kFrame) / float(kTps)) / rl::kFadeSeconds + 1e-5f;
        }
        Check(rt::g_state.learn.readyCount == uint32_t(rl::kBones) && rt::g_learned.load(), "runtime: last bone learned -> learned flag set");
        Check(stepOk, "runtime: the fade starts at the last learned bone (one step, no switch-on)", rt::g_state.fade);
        // back to a clean generation for the recorded checks below
        rt::OnArmed(rig, hashes);
        Check(!rt::g_learned.load(), "runtime: re-arm resets the learned flag");
    }
    // motion matching frames of the armed rig: learned; they stay bit for bit
    bool mmSame = true;
    for (uint32_t i = 0; i < rl::kLearnMinSamples + 30; ++i)
    {
        std::vector<uint8_t> b = RecordedPose(kMmSpine), copy = b;
        now += kFrame;
        rt::FkPass(b.data(), kCount, rig, now, kTps, true, true, true, 0, kLiveBody);
        mmSame = mmSame && b == copy;
    }
    Check(rt::g_state.learn.readyCount == uint32_t(rl::kBones), "runtime: learned from the motion matching pose", rt::g_state.learn.readyCount);
    Check(std::fabs(rt::g_state.learn.bone[1].ref - 0.0595169f) < 1e-6f && std::fabs(rt::g_state.learn.bone[3].ref - 0.1029073f) < 1e-6f,
          "runtime: Spine1 / Spine3 reference = the recorded motion matching length");
    Check(mmSame, "runtime: motion matching frames unchanged bit for bit");
    Check(rt::g_state.fade == 1.0f, "runtime: fade complete after learning", rt::g_state.fade);
    // authored poses once learned: the fists guard (Spine3 x0.81, in-game episode with motion weight 1 for 13 s) and the melee clips
    // (Spine1-3 x1.08) stay bit for bit, also on a game-owned call
    {
        float sg[rl::kBones], sm[rl::kBones];
        for (int k = 0; k < rl::kBones; ++k)
        {
            sg[k] = k == 3 ? 0.81f : 1.0f;
            sm[k] = (k >= 1 && k <= 3) ? 1.08f : 1.0f;
        }
        bool same = true;
        for (int f = 0; f < 30; ++f)
        {
            std::vector<uint8_t> bg = Pose(sg), cg = bg, bm = Pose(sm), cm = bm;
            now += kFrame;
            same = same && !rt::FkPass(bg.data(), kCount, rig, now, kTps, true, true, true, 0, kLiveBody) && bg == cg;
            now += kFrame;
            same = same && !rt::FkPass(bm.data(), kCount, rig, now, kTps, true, f % 2 == 0, false, 0, kLiveBody) && bm == cm;
        }
        Check(same, "runtime: fists guard x0.81 and melee x1.08 left bit for bit");
    }
    const uint32_t episodeSeqBefore = rt::g_episodeSeq; // the partly learned slide above ended one episode already
    // the released slide: Spine1-3 at x1.60 / x1.65 / x1.71 limited to the band, rotations unchanged
    {
        std::vector<uint8_t> b = RecordedPose(kSlideSpine), copy = b;
        now += kFrame;
        Check(rt::FkPass(b.data(), kCount, rig, now, kTps, true, false, false, 0, kLiveBody), "runtime: slide frame written");
        float worst = 0.0f;
        bool rot = true;
        for (int k = 1; k <= 3; ++k)
        {
            worst = std::fmax(worst, Len(b, Slot(k)) / rt::g_state.learn.bone[k].ref);
            rot = rot && std::memcmp(Rec(b, Slot(k)) + 3, Rec(copy, Slot(k)) + 3, 9 * sizeof(float)) == 0;
        }
        Check(worst <= 1.0f + rl::kHardBand + 1e-5f, "runtime: slide Spine1-3 ratio <= the hard band after the guard", worst);
        Check(rot, "runtime: slide rotations unchanged");
        Check(rl::rt::WindowWanted(now, kTps, true), "runtime: skin helper window open after a write");
        Check(rl::rt::WindowWanted(now, kTps, false), "runtime: skin helper window open on the game's pose while on");
    }
    // the next motion matching frame ends the episode: one log message
    {
        std::vector<uint8_t> b = RecordedPose(kMmSpine);
        now += kFrame;
        rt::FkPass(b.data(), kCount, rig, now, kTps, true, true, true, 0, kLiveBody);
        rt::EpisodeMsg e;
        Check(rt::g_episodeMsg.Read(e) && e.seq == episodeSeqBefore + 1 && e.bone == 3 && e.ratioMax > 1.70f && e.calls == 1 && e.gameOwned == 1,
              "runtime: one episode message (worst bone Spine3)", e.ratioMax);
        Check(!rl::rt::WindowWanted(now + kTps, kTps, true), "runtime: window closed after the tail on the motion pose");
    }
    // fade after a gap: a stretch already in progress ramps in, never more than one fade step per call
    {
        now += kTps; // 1 s gap
        float prevLen = 0.0f;
        bool ramp = true;
        for (int f = 0; f < 10; ++f)
        {
            std::vector<uint8_t> b = RecordedPose(kSlideSpine);
            now += kFrame;
            rt::FkPass(b.data(), kCount, rig, now, kTps, true, false, false, 0, kLiveBody);
            const float len = Len(b, Slot(3));
            const float raw = std::sqrt(kSlideSpine[2].t[0] * kSlideSpine[2].t[0] + kSlideSpine[2].t[1] * kSlideSpine[2].t[1] +
                                        kSlideSpine[2].t[2] * kSlideSpine[2].t[2]);
            const float target = rt::g_state.learn.bone[3].ref * rl::LimitRatio(raw / rt::g_state.learn.bone[3].ref);
            const float maxStep = (raw - target) * (float(kFrame) / float(kTps)) / rl::kFadeSeconds * 1.001f + 1e-6f;
            if (f == 0)
                ramp = ramp && std::fabs(len - raw) < 1e-6f; // first call after the gap: fade 0
            else
                ramp = ramp && (prevLen - len) <= maxStep && len <= prevLen + 1e-7f;
            prevLen = len;
        }
        Check(ramp, "runtime: correction ramps in over the fade after a gap");
    }
    // switched off: fades out, then inactive
    {
        rt::SetEnabled(false);
        for (int f = 0; f < 10; ++f)
        {
            std::vector<uint8_t> b = RecordedPose(kSlideSpine);
            now += kFrame;
            rt::FkPass(b.data(), kCount, rig, now, kTps, true, false, false, 0, kLiveBody);
        }
        std::vector<uint8_t> b = RecordedPose(kSlideSpine), copy = b;
        now += kFrame;
        Check(!rt::Active() && !rt::FkPass(b.data(), kCount, rig, now, kTps, true, false, false, 0, kLiveBody) && b == copy,
              "runtime: switched off -> faded out and inactive");
        rt::SetEnabled(true);
    }
    // re-arm (the other body may come with it): learned lengths forgotten, fail closed again
    {
        rt::OnArmed(rig, hashes);
        std::vector<uint8_t> b = RecordedPose(kSlideSpine), copy = b;
        now += kFrame;
        Check(!rt::FkPass(b.data(), kCount, rig, now, kTps, true, false, false, 0, kLiveBody) && b == copy && rt::g_state.learn.readyCount == 0,
              "runtime: re-arm forgets the learned lengths");
    }
    rt::OnDisarmed();
    Check(!rt::Active(), "runtime: disarmed -> inactive");
    rt::SetEnabled(false);
}

// Lengths of the shared base database pose (constant on every frame; every bone) and of male V's rig (spine, neck, head and legs measured,
// forearms and hands plausible). Before the source gate male V learned the base lengths from the host's boot / loading poses and then
// limited his own spine and Neck1 to 1.15 x those.
constexpr float kBaseLen[rl::kBones] = {0.0860f, 0.0595f, 0.0781f, 0.1029f, 0.0538f, 0.0621f, 0.0767f, 0.0767f, 0.4311f,
                                        0.4311f, 0.4690f, 0.4690f, 0.1717f, 0.1717f, 0.2904f, 0.2904f, 0.2753f, 0.2753f};
constexpr float kMaleLen[rl::kBones] = {0.1025f, 0.0745f, 0.0940f, 0.1199f, 0.0790f, 0.0691f, 0.0830f, 0.0830f, 0.4429f,
                                        0.4429f, 0.4251f, 0.4251f, 0.1984f, 0.1984f, 0.3049f, 0.3049f, 0.2891f, 0.2891f};

// A pose with the given absolute lengths (aT = 0 -> aA, 1 -> aB).
std::vector<uint8_t> PoseLen(const float (&aA)[rl::kBones], const float (&aB)[rl::kBones], float aT)
{
    float s[rl::kBones];
    for (int k = 0; k < rl::kBones; ++k)
        s[k] = (aA[k] + aT * (aB[k] - aA[k])) / kRef[k];
    return Pose(s);
}

void TestSourceAndBody()
{
    namespace rt = rl::rt;
    constexpr int64_t kTps = 10000000;
    constexpr int64_t kFrame = kTps / 60;
    constexpr int32_t kMale = 1, kFemale = 0;
    int64_t now = 2000 * kTps;
    int dummyRig = 0;
    void* rig = &dummyRig;
    rt::SetEnabled(true);
    rt::OnArmed(rig, RigHashes());
    // one FK call as the detour makes it: the learning flag from the published pose's source and body
    auto call = [&](std::vector<uint8_t>& aB, uint32_t aSource, int32_t aPoseBody, int32_t aLiveBody) {
        now += kFrame;
        const bool full = rl::FullMotionPose(0, aSource, aPoseBody, aLiveBody, 1.0f, 1.0f, 1.0f);
        return rt::FkPass(aB.data(), kCount, rig, now, kTps, true, true, full, 0, aLiveBody);
    };
    // (a) host phase (boot pose, then the base path while the male database loads) at full weight for twice the minimum sample count:
    // never learned from, nothing written
    bool hostSame = true;
    for (uint32_t i = 0; i < 2 * rl::kLearnMinSamples; ++i)
    {
        std::vector<uint8_t> b = PoseLen(kBaseLen, kBaseLen, 0.0f), copy = b;
        hostSame = !call(b, kHost, kMale, kMale) && b == copy && hostSame;
    }
    Check(rt::g_state.learn.readyCount == 0 && !rt::g_learned.load(), "source: host poses of the base database are never learned from",
          rt::g_state.learn.readyCount);
    Check(hostSame, "source: host poses left bit for bit");
    // (b) the driver's hand-in from the last host pose (8 blended frames, driver source), then the male driver pose: the references end at
    // the male lengths
    for (int f = 1; f <= 8; ++f)
    {
        std::vector<uint8_t> b = PoseLen(kBaseLen, kMaleLen, float(f) / 9.0f);
        call(b, kDriver, kMale, kMale);
    }
    for (uint32_t i = 0; i < rl::kLearnMinSamples + 10 && !rt::g_learned.load(); ++i)
    {
        std::vector<uint8_t> b = PoseLen(kMaleLen, kMaleLen, 0.0f);
        call(b, kDriver, kMale, kMale);
    }
    float worst = 0.0f;
    for (int k = 0; k < rl::kBones; ++k)
        worst = std::fmax(worst, std::fabs(rt::g_state.learn.bone[k].ref - kMaleLen[k]));
    Check(rt::g_learned.load() && worst < 1e-5f, "source: host, blended hand-in, driver -> references = the male lengths", worst);
    {
        rt::LearnedMsg lm;
        Check(rt::g_learnedMsg.Read(lm) && lm.body == kMale && std::fabs(lm.ref[4] - 0.0790f) < 1e-5f, "source: learned message names the male body");
    }
    // the male pose itself is never shortened (Neck1 0.0790 against a base reference of 0.0538 was limited to 0.0619)
    {
        for (int f = 0; f < 10; ++f) // fade complete
        {
            std::vector<uint8_t> b = PoseLen(kMaleLen, kMaleLen, 0.0f);
            call(b, kDriver, kMale, kMale);
        }
        std::vector<uint8_t> b = PoseLen(kMaleLen, kMaleLen, 0.0f), copy = b;
        Check(!call(b, kDriver, kMale, kMale) && b == copy && rt::g_state.fade == 1.0f, "source: male pose bit for bit once learned");
        // a host pose after learning (another boot pose) is not learned from and does not change the references
        std::vector<uint8_t> h = PoseLen(kBaseLen, kBaseLen, 0.0f);
        call(h, kHost, kMale, kMale);
        Check(std::fabs(rt::g_state.learn.bone[4].ref - 0.0790f) < 1e-6f, "source: a later host pose keeps the male references");
    }
    // (c) body change (character customisation to the female body, same rig): the male lengths are forgotten at once, fail closed
    {
        float st[rl::kBones];
        for (float& v : st) v = 1.7f;
        std::vector<uint8_t> b = Pose(st), copy = b;
        Check(!call(b, kDriver, kMale, kFemale) && b == copy && rt::g_state.learn.readyCount == 0 && !rt::g_learned.load() &&
                  rt::g_state.fade == 0.0f,
              "body: a body change forgets the learned lengths (stretch left alone)");
        // the male bundle's poses still published while the female one loads: not the live body, not learned from
        for (uint32_t i = 0; i < 2 * rl::kLearnMinSamples; ++i)
        {
            std::vector<uint8_t> m = PoseLen(kMaleLen, kMaleLen, 0.0f);
            call(m, kDriver, kMale, kFemale);
        }
        Check(rt::g_state.learn.readyCount == 0, "body: driver poses of the previous body are not learned from", rt::g_state.learn.readyCount);
        for (uint32_t i = 0; i < rl::kLearnMinSamples + 10 && !rt::g_learned.load(); ++i)
        {
            std::vector<uint8_t> f = Pose();
            call(f, kDriver, kFemale, kFemale);
        }
        float worstF = 0.0f;
        for (int k = 0; k < rl::kBones; ++k)
            worstF = std::fmax(worstF, std::fabs(rt::g_state.learn.bone[k].ref - kRef[k]));
        Check(rt::g_learned.load() && worstF < 1e-5f, "body: relearned from the new body's driver poses", worstF);
        // a detach reports no body: forgotten again, and nothing is learned until a body is reported
        std::vector<uint8_t> u = Pose();
        call(u, kDriver, kFemale, -1);
        for (uint32_t i = 0; i < 2 * rl::kLearnMinSamples; ++i)
        {
            std::vector<uint8_t> f = Pose();
            call(f, kDriver, -1, -1);
        }
        Check(rt::g_state.learn.readyCount == 0 && !rt::g_learned.load(), "body: unknown body -> forgotten, nothing learned");
    }
    rt::OnDisarmed();
    rt::SetEnabled(false);
}

// Bone lengths changed on purpose (rt::SetReferenceScale): the spine of the mesh is not a stretch, a real stretch still is.
void TestReferenceScale()
{
    namespace rt = rl::rt;
    constexpr int64_t kTps = 10000000;
    int64_t now = 4000 * kTps;
    int dummyRig = 0;
    void* rig = &dummyRig;
    float mesh[rl::kBones]; // share of the rig length: Spine shorter, Spine1 .. Spine3 longer, forearms and hands shorter
    for (float& v : mesh) v = 1.0f;
    mesh[0] = 0.0707f / 0.0860f; mesh[1] = 0.0788f / 0.0595f; mesh[2] = 0.0868f / 0.0781f; mesh[3] = 0.1210f / 0.1029f;
    mesh[14] = mesh[15] = 0.2707f / 0.2904f; mesh[16] = mesh[17] = 0.2568f / 0.2753f;
    auto call = [&](std::vector<uint8_t>& aB, bool aFull, int32_t aBody = kLiveBody) {
        now += kTps / 60;
        return rt::FkPass(aB.data(), kCount, rig, now, kTps, true, aFull, aFull, 0, aBody);
    };
    auto learn = [&](const float* aPose) {
        for (uint32_t i = 0; i < rl::kLearnMinSamples + 20; ++i) { std::vector<uint8_t> b = Pose(aPose); call(b, true); }
    };
    auto refError = [&] {
        float e = 0.0f;
        for (int k = 0; k < rl::kBones; ++k) e = std::fmax(e, std::fabs(rt::g_state.learn.bone[k].ref - kRef[k]));
        return e;
    };
    rt::ClearReferenceScale();
    rt::SetEnabled(true);
    rt::OnArmed(rig, RigHashes());
    learn(nullptr);
    Check(rt::g_learned.load() && refError() < 1e-5f, "scale: setup, V's own lengths learned", refError());
    // without the scale the guard takes the longer Spine1 and Spine3 for a stretch (the reason for the scale)
    {
        std::vector<uint8_t> b = Pose(mesh);
        Check(call(b, true) && Len(b, Slot(1)) < 0.0700f, "scale: without it the longer Spine1 is cut", Len(b, Slot(1)));
    }
    Check(rt::SetReferenceScale(mesh, kLiveBody), "scale: accepted");
    {
        std::vector<uint8_t> b = Pose(mesh), copy = b;
        Check(!call(b, true) && b == copy, "scale: the lengths it names are left bit for bit");
        // the game's vault release on top of it is limited against the lengths in force
        float stretched[rl::kBones];
        for (int k = 0; k < rl::kBones; ++k) stretched[k] = mesh[k] * (k == 1 ? 1.8f : 1.0f);
        b = Pose(stretched);
        const float want = kRef[1] * mesh[1] * rl::LimitRatio(1.8f);
        Check(call(b, false) && std::fabs(Len(b, Slot(1)) - want) < 1e-5f, "scale: a stretch is limited against the changed length", Len(b, Slot(1)));
    }
    // it belongs to one body and one arm; another live body learns without it
    {
        Check(rt::SetReferenceScale(mesh, 1), "scale: set for the other body");
        std::vector<uint8_t> b = Pose(mesh);
        Check(call(b, true), "scale: a scale for the other body is ignored (cut as without it)");
    }
    rt::SetReferenceScale(mesh, kLiveBody);
    rt::OnArmed(rig, RigHashes());
    learn(nullptr);
    Check(rt::g_learned.load() && refError() < 1e-5f, "scale: an arm ends it (learned as measured)", refError());
    // learning while the lengths are changed ends at V's own lengths, so ClearReferenceScale needs no new learning
    rt::OnArmed(rig, RigHashes());
    rt::SetReferenceScale(mesh, kLiveBody);
    learn(mesh);
    Check(rt::g_learned.load() && refError() < 1e-5f, "scale: learning under it gives V's own lengths", refError());
    rt::ClearReferenceScale();
    {
        std::vector<uint8_t> b = Pose(), copy = b;
        Check(!call(b, true) && b == copy, "scale: cleared, V's own lengths bit for bit");
    }
    // a value that is no length refuses the whole scale and leaves none in force
    rt::SetReferenceScale(mesh, kLiveBody);
    float bad[rl::kBones];
    for (int k = 0; k < rl::kBones; ++k) bad[k] = mesh[k];
    bad[7] = 0.0f;
    Check(!rt::SetReferenceScale(bad, kLiveBody) && !rt::g_scaled.load(), "scale: a zero is refused");
    bad[7] = std::nanf("");
    Check(!rt::SetReferenceScale(bad, kLiveBody) && !rt::g_scaled.load(), "scale: a value that is not a number is refused");
    bad[7] = INFINITY;
    Check(!rt::SetReferenceScale(bad, kLiveBody) && !rt::g_scaled.load(), "scale: an infinite value is refused");
    rt::OnDisarmed();
    rt::SetEnabled(false);
}
} // namespace

int main()
{
    TestBand();
    TestRig();
    TestLearn();
    TestApply();
    TestRuntime();
    TestSourceAndBody();
    TestReferenceScale();
    if (g_fail)
    {
        std::printf("RigLengthGuardTest: %d FAIL\n", g_fail);
        return 1;
    }
    std::printf("RigLengthGuardTest: all passed\n");
    return 0;
}

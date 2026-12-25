#pragma once
// Rig length guard (setting body.rigLengthGuard, "Keep V's body proportions"; DLL default on). Header-only, no RED4ext / Windows types;
// unit-tested offline (tests/RigLengthGuardTest.cpp).
//
// Some of the game's own animations move joints away from their parents through translation tracks: a released vault / slide pulls
// Spine1 / Spine2 / Spine3 out to x1.6 .. x2.4 of their length (up to +28 cm of torso). In the third-person view V's waist then
// stretches. The guard keeps the local translation DIRECTION of every bone on a fixed list and limits only its LENGTHENING beyond V's own
// length:
//   - ratio <= 1 + kInnerBand: untouched (bit for bit). Every shortening is untouched as well: authored clips compress the spine on purpose
//     (landings Spine1 .. Spine3 about -25 %, the fists guard Spine3 0.81 .. 0.93), so a squash is left alone here. The host pose, whose
//     database has shorter bones, gets V's lengths where it is made (mm/HostBodyLengths.hpp);
//   - above it a soft knee (tanh) whose asymptote is kHardBand: ratio 1 + inner + (hard - inner) tanh((r - 1 - inner) / (hard - inner)),
//     continuous with slope 1 at the inner edge, never beyond the hard band.
// Band choice (the capture below): outside the game's vault / slide releases no listed bone is ever longer than x1.094 (melee clips
// Spine1 .. Spine3 +3 .. +9 %, Neck1 / Head never above x1.0); the releases reach x1.6 .. x2.4. kInnerBand 12 % keeps a clear margin above
// every authored length, so only real rig stretch is limited, on any pose owner.
// Rotations, scales and every bone off the list are never touched.
//
// Bone list (measured on a 4-minute female V capture of local translation lengths, 11532 frames): bones whose length is one value in
// 94 .. 100 % of all frames and moves only under the game's own release / landing / melee graph clips. Bones whose length has two or more
// authored values (Neck 0.154 / 0.174 m, LeftArm / RightArm 0.159 m +- 6 .. 13 %, LeftShoulder / RightShoulder) are NOT on the list.
//
// Reference lengths are learned per armed rig instance and per body as the mode of the lengths over calls whose records are the full
// motion matching pose of the motion driver for the live body (FullMotionPose: early mapping owner, driver source, the pose's body equal
// to the reported body, published weight and upper / lower body scales >= kLearnMinScale, so no upper-body game mask, no partial blend
// and no FK-owner game pose before the blend). Host poses are never learned from: the host publishes the shared base database (boot pose,
// the pose while the body's database loads), whose bone lengths are not those of either body. A change of the reported body (another body
// after character customisation, or none after a detach) forgets the learned lengths and learning starts again; each driver bundle belongs
// to one body, so its lengths are the body's lengths.
// The mode also ignores the short squash of the motion matching landing clips (Spine1 .. Spine3 about -25 % for about 0.3 s). Until a
// bone has kLearnMinSamples samples and one cluster holds at least kLearnMinShare of them, that bone is left alone; the correction fades
// in only once every bone of the list is learned (fail closed). A rig other than the armed player rig is never learned from or written.
//
// Runtime glue at the end of this file (namespace rt). FK detour (FkHook.cpp ApplyMotionMatching, right after the seated neck cut, every
// write owner, third person only): rt::FkPass on the local records the FK pass receives. All work stays on that animation thread; the
// game-thread feed only drains the episode log line (rt::DrainLog, trace on).

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <span>
#include <string_view>
#include <vector>

#include "GameIntegration.hpp"

namespace utpp::mm::riglength
{
inline constexpr float kInnerBand = 0.12f;       // ratio - 1 up to this (and any shortening): no change
inline constexpr float kHardBand = 0.15f;        // asymptote of the soft knee: the corrected ratio never exceeds 1 + this
inline constexpr float kFadeSeconds = 0.10f;     // the correction fades in / out over this (switch, first learned frame, a new episode)
inline constexpr float kMaxStepSeconds = 0.10f;  // dt of one call is clamped to this
inline constexpr float kGapSeconds = 0.25f;      // calls further apart than this start from fade 0 again
inline constexpr float kWindowTailSeconds = 0.30f; // the skin helper recompute window stays open this long after the last write
inline constexpr uint32_t kLearnMinSamples = 120; // about 2 s of motion matching at 60 fps
inline constexpr float kLearnMinShare = 0.5f;    // the winning cluster's share of the samples (the capture shows 94 .. 100 %)
inline constexpr float kClusterTolM = 0.0004f;   // m, a length within this of a cluster's mean joins it
inline constexpr float kMinRefLengthM = 0.01f;   // m, a learned length below this is not guarded (no direction to keep)
inline constexpr float kMinLengthM = 1e-5f;      // m, a translation shorter than this has no direction: left alone
inline constexpr float kLearnMinScale = 0.99f;   // published weight and upper / lower body scales of a learning call (full motion pose)
inline constexpr int kClusters = 6;

inline constexpr int kBones = 18;
inline constexpr std::string_view kBoneNames[kBones] = {
    "Spine",     "Spine1",   "Spine2",       "Spine3",        "Neck1",       "Head",         "LeftUpLeg", "RightUpLeg", "LeftLeg",
    "RightLeg",  "LeftFoot", "RightFoot",    "LeftToeBase",   "RightToeBase", "LeftForeArm", "RightForeArm", "LeftHand", "RightHand"};

// ------------------------------------------------------------------------------------------------ band

// Ratio after the band (see the header): only lengthening beyond 1 + kInnerBand changes. Non-finite or non-positive input is returned
// unchanged (the caller skips the bone).
inline float LimitRatio(float aRatio)
{
    if (!std::isfinite(aRatio) || !(aRatio > 0.0f))
        return aRatio;
    const float d = aRatio - 1.0f;
    if (d <= kInnerBand)
        return aRatio;
    const float knee = kHardBand - kInnerBand;
    return 1.0f + kInnerBand + knee * std::tanh((d - kInnerBand) / knee);
}

// ------------------------------------------------------------------------------------------------ rig

struct Rig
{
    int32_t idx[kBones] = {};
    uint32_t ok = 0; // 1 = every bone of the list was found (fail closed: 0 -> never applied)
};
static_assert(sizeof(Rig) % 4 == 0);

inline Rig ResolveRig(std::span<const uint64_t> aHashes)
{
    Rig r;
    if (aHashes.empty())
        return r;
    for (int k = 0; k < kBones; ++k)
    {
        r.idx[k] = -1;
        const uint64_t h = integ::CNameHash(kBoneNames[k]);
        for (size_t i = 0; i < aHashes.size(); ++i)
            if (aHashes[i] == h)
            {
                r.idx[k] = static_cast<int32_t>(i);
                break;
            }
        if (r.idx[k] < 0)
            return Rig{};
    }
    r.ok = 1;
    return r;
}

// ------------------------------------------------------------------------------------------------ learning

// True when the records the FK pass receives are the full motion matching pose of the live body: the early mapping stage wrote it (aOwner
// 0; the FK owner runs this guard before its own blend, so it sees the game pose), the motion driver supplied it (aSource
// integ::kPoseSourceDriver; a host pose comes from the shared base database), the pose's body (aPoseBody, snapshot bodyType) is the
// reported live body (aLiveBody, 0 woman / 1 man; unknown never matches), at full published weight, with no upper-body game mask and no
// melee full-body hand-back. Only such calls are learned from. Non-finite input is false.
inline bool FullMotionPose(uint32_t aOwner, uint32_t aSource, int32_t aPoseBody, int32_t aLiveBody, float aWeight, float aUpperScale,
                           float aLowerScale)
{
    return aOwner == 0 && aSource == integ::kPoseSourceDriver && aLiveBody >= 0 && aPoseBody == aLiveBody && aWeight >= kLearnMinScale &&
           aUpperScale >= kLearnMinScale && aLowerScale >= kLearnMinScale;
}

struct Cluster
{
    float mean = 0.0f;
    uint32_t n = 0;
};
struct BoneLearn
{
    Cluster c[kClusters] = {};
    uint32_t total = 0;
    float ref = 0.0f;  // learned reference length (m), valid when ready
    bool ready = false;
};
struct Learner
{
    BoneLearn bone[kBones] = {};
    uint32_t readyCount = 0;
};

// One sample of a bone. Heavy-hitter clustering (Misra-Gries over kClusters slots): a value that holds more than 1 / (kClusters + 1) of
// the samples always keeps a slot; its count is a lower bound of its real share. Freezes the reference once the winning cluster holds
// kLearnMinShare of kLearnMinSamples or more samples. Returns true when the bone became ready on this sample.
inline bool LearnSample(BoneLearn& aB, float aLen)
{
    if (aB.ready || !std::isfinite(aLen) || !(aLen > 0.0f))
        return false;
    ++aB.total;
    int hit = -1, empty = -1;
    for (int k = 0; k < kClusters; ++k)
    {
        if (aB.c[k].n == 0)
        {
            if (empty < 0)
                empty = k;
        }
        else if (std::fabs(aB.c[k].mean - aLen) <= kClusterTolM && hit < 0)
            hit = k;
    }
    if (hit >= 0)
    {
        Cluster& c = aB.c[hit];
        ++c.n;
        c.mean += (aLen - c.mean) / static_cast<float>(c.n);
    }
    else if (empty >= 0)
    {
        aB.c[empty].mean = aLen;
        aB.c[empty].n = 1;
    }
    else
    {
        for (Cluster& c : aB.c)
            --c.n; // every slot is occupied (n >= 1): one of each is dropped together with the sample
    }
    if (aB.total < kLearnMinSamples)
        return false;
    int best = -1;
    for (int k = 0; k < kClusters; ++k)
        if (aB.c[k].n > 0 && (best < 0 || aB.c[k].n > aB.c[best].n))
            best = k;
    if (best < 0 || static_cast<float>(aB.c[best].n) < kLearnMinShare * static_cast<float>(aB.total) || !(aB.c[best].mean >= kMinRefLengthM))
        return false;
    aB.ref = aB.c[best].mean;
    aB.ready = true;
    return true;
}

inline float TranslationLength(const uint8_t* aBones, int32_t aIndex)
{
    const float* t = reinterpret_cast<const float*>(aBones + static_cast<size_t>(aIndex) * integ::kGameBoneStride);
    return std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
}

// Reference scale: a layer that gives the skeleton other bone lengths on purpose says so per bone (length now / length without that
// layer). The learned references stay the lengths without it: a sample is divided by the scale, a reference multiplied with it. Null = all 1.
inline float RefScale(const float* aScale, int aBone) { return aScale ? aScale[aBone] : 1.0f; }

// Learns one call's lengths (the pose motion matching owns). Returns the number of bones that became ready.
inline int Learn(Learner& aL, const uint8_t* aBones, uint32_t aCount, const Rig& aRig, const float* aScale = nullptr)
{
    if (!aRig.ok || !aBones || aL.readyCount >= uint32_t(kBones))
        return 0;
    int became = 0;
    for (int k = 0; k < kBones; ++k)
    {
        if (aRig.idx[k] < 0 || static_cast<uint32_t>(aRig.idx[k]) >= aCount)
            continue;
        if (LearnSample(aL.bone[k], TranslationLength(aBones, aRig.idx[k]) / RefScale(aScale, k)))
        {
            ++became;
            ++aL.readyCount;
        }
    }
    return became;
}

// ------------------------------------------------------------------------------------------------ limiter

struct Result
{
    int written = 0;       // bones whose translation was changed
    int outOfBand = 0;     // bones whose ratio left the inner band (written or not)
    int worstBone = -1;    // list index of the bone with the largest |ratio - 1| outside the inner band
    float worstRatio = 1.0f; // its ratio before the guard
    float worstAfter = 1.0f; // its ratio after the guard (with the fade)
};

// Limits the lengths of the ready bones on the local records of one call. aWeight 0..1 = the faded share of the correction (0 = nothing
// written). Bones inside the inner band are not written at all (bit for bit). No allocation.
inline Result Apply(uint8_t* aBones, uint32_t aCount, const Rig& aRig, const Learner& aL, float aWeight, const float* aScale = nullptr)
{
    Result res;
    if (!aRig.ok || !aBones || !std::isfinite(aWeight))
        return res;
    const float w = aWeight < 0.0f ? 0.0f : (aWeight > 1.0f ? 1.0f : aWeight);
    float worst = kInnerBand;
    for (int k = 0; k < kBones; ++k)
    {
        const BoneLearn& b = aL.bone[k];
        if (!b.ready || aRig.idx[k] < 0 || static_cast<uint32_t>(aRig.idx[k]) >= aCount)
            continue;
        float* t = reinterpret_cast<float*>(aBones + static_cast<size_t>(aRig.idx[k]) * integ::kGameBoneStride);
        const float len = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
        if (!std::isfinite(len) || !(len > kMinLengthM))
            continue;
        const float ref = b.ref * RefScale(aScale, k);
        const float r = len / ref;
        const float lr = LimitRatio(r);
        if (!(lr != r) || !std::isfinite(lr))
            continue;
        ++res.outOfBand;
        const float target = ref * lr;
        const float newLen = len + w * (target - len);
        if (std::fabs(r - 1.0f) > worst)
        {
            worst = std::fabs(r - 1.0f);
            res.worstBone = k;
            res.worstRatio = r;
            res.worstAfter = newLen / ref;
        }
        if (!(w > 0.0f))
            continue;
        const float s = newLen / len;
        t[0] *= s;
        t[1] *= s;
        t[2] *= s;
        ++res.written;
    }
    return res;
}

// Fade toward aWanted (0 or 1) by dt / kFadeSeconds.
inline float FadeStep(float aFade, bool aWanted, float aDt)
{
    const float dt = std::isfinite(aDt) ? (aDt < 0.0f ? 0.0f : (aDt > kMaxStepSeconds ? kMaxStepSeconds : aDt)) : 0.0f;
    const float step = dt / kFadeSeconds;
    float f = aWanted ? aFade + step : aFade - step;
    return f < 0.0f ? 0.0f : (f > 1.0f ? 1.0f : f);
}

// ------------------------------------------------------------------------------------------------ runtime glue
namespace rt
{
struct RigMsg
{
    Rig rig;
    uint64_t rigPtr = 0;
    uint32_t generation = 0, pad = 0;
};
static_assert(sizeof(RigMsg) % 4 == 0);

// One finished correction episode (FK thread -> game thread log line).
struct EpisodeMsg
{
    uint32_t seq = 0;
    int32_t bone = -1;          // list index of the worst bone
    float ratioMax = 1.0f;      // largest ratio of any guarded bone outside the inner band (before the guard)
    float ratioMin = 1.0f;      // smallest such ratio
    float afterWorst = 1.0f;    // ratio after the guard at the worst frame
    uint32_t calls = 0;         // calls of the episode with a bone outside the inner band
    uint32_t written = 0;       // of them, calls that wrote
    float seconds = 0.0f;       // duration
    uint32_t gameOwned = 0;     // calls of the episode at motion weight 0 (the game's own pose)
    uint32_t owner = 0;         // write owner of the call (0 = early mapping stage, 1 = FK stage)
};
static_assert(sizeof(EpisodeMsg) % 4 == 0);

// Learned reference lengths of the armed rig (FK thread -> game thread log line, once per arm).
struct LearnedMsg
{
    uint32_t seq = 0;
    uint32_t generation = 0;
    uint64_t rigPtr = 0;
    float ref[kBones] = {};
    int32_t body = -1; // body the lengths were learned for (0 woman / 1 man)
    uint32_t pad = 0;
};
static_assert(sizeof(LearnedMsg) % 4 == 0);

// Reference scale in force (SetReferenceScale).
struct ScaleMsg
{
    float scale[kBones] = {};
    int32_t body = -1;       // body the scale is for (0 woman / 1 man); ignored while another body is live
    uint32_t generation = 0; // arm it was set in; an arm or disarm ends it
};
static_assert(sizeof(ScaleMsg) % 4 == 0);

inline std::atomic<bool> g_enabled{true};       // setting body.rigLengthGuard (DLL default on)
inline integ::SeqlockBuffer<RigMsg> g_rig;
inline std::atomic<bool> g_rigOk{false};
inline std::atomic<uint32_t> g_generation{0};   // bumped by every arm / disarm: the FK side starts learning again
inline std::atomic<bool> g_fading{false};       // the FK side's fade weight is above 0 (a switch-off still fades out)
inline std::atomic<bool> g_learned{false};      // every bone of the current generation and body is learned (reset by arm / disarm / body change)
inline std::atomic<int64_t> g_lastWriteTicks{0};
inline integ::SeqlockBuffer<EpisodeMsg> g_episodeMsg;
inline integ::SeqlockBuffer<LearnedMsg> g_learnedMsg;
inline integ::SeqlockBuffer<ScaleMsg> g_scaleMsg;
inline std::atomic<bool> g_scaled{false};       // a reference scale was set; false = nobody uses it, the guard works on the learned lengths
// diagnostics (relaxed)
inline std::atomic<uint64_t> g_calls{0}, g_writes{0}, g_busySkips{0}, g_episodes{0};

inline constexpr int32_t kBodyNotSeen = -2; // State::body before the first call of a generation

// FK-thread state; one call at a time owns it (g_busy).
struct State
{
    uint32_t generation = 0;
    int32_t body = kBodyNotSeen; // reported live body the learner belongs to
    Learner learn;
    float fade = 0.0f;
    int64_t lastTicks = 0;
    bool learnedSent = false;
    // episode
    bool inEpisode = false;
    int64_t episodeStart = 0, episodeLast = 0;
    EpisodeMsg ep;
};
inline State g_state;
inline std::atomic_flag g_busy = ATOMIC_FLAG_INIT;
inline uint32_t g_episodeSeq = 0; // under g_busy
inline uint32_t g_learnedSeq = 0; // under g_busy

inline void SetEnabled(bool aOn) { g_enabled.store(aOn, std::memory_order_relaxed); }
inline bool Enabled() { return g_enabled.load(std::memory_order_relaxed); }

// Game thread, arm time (resolved by name, fail closed). Any arm forgets the learned lengths (a new rig may be the other body).
inline void OnArmed(void* aRig, const std::vector<uint64_t>& aHashes)
{
    RigMsg m;
    m.rig = ResolveRig(std::span<const uint64_t>(aHashes));
    m.rigPtr = reinterpret_cast<uint64_t>(aRig);
    m.generation = g_generation.fetch_add(1, std::memory_order_relaxed) + 1;
    g_learned.store(false, std::memory_order_relaxed);
    g_rig.Publish(m);
    g_rigOk.store(m.rig.ok != 0 && m.rigPtr != 0, std::memory_order_release);
}
inline void OnDisarmed()
{
    RigMsg m;
    m.generation = g_generation.fetch_add(1, std::memory_order_relaxed) + 1;
    g_learned.store(false, std::memory_order_relaxed);
    g_rig.Publish(m);
    g_rigOk.store(false, std::memory_order_release);
}

// Bone lengths changed on purpose (RefScale above): aScale in the order of kBoneNames, for aBody (0 woman / 1 man). Called on the pose
// thread by the one layer that writes them, every time the lengths change and before the FkPass that sees these records; it stays in force
// until the next call. Without it the guard would cut a bone that became longer. ClearReferenceScale when the records have V's own
// lengths again. False (and cleared) when a value is not a positive number. No lock, no allocation.
inline void ClearReferenceScale() { g_scaled.store(false, std::memory_order_release); }
inline bool SetReferenceScale(std::span<const float, kBones> aScale, int32_t aBody)
{
    ScaleMsg m;
    for (int k = 0; k < kBones; ++k)
    {
        if (!std::isfinite(aScale[k]) || !(aScale[k] > 0.0f))
        {
            ClearReferenceScale();
            return false;
        }
        m.scale[k] = aScale[k];
    }
    m.body = aBody;
    m.generation = g_generation.load(std::memory_order_relaxed);
    g_scaleMsg.Publish(m);
    g_scaled.store(true, std::memory_order_release);
    return true;
}

// FK detour, cheap gate: relaxed loads while idle.
inline bool Active()
{
    return (g_enabled.load(std::memory_order_relaxed) || g_fading.load(std::memory_order_relaxed)) && g_rigOk.load(std::memory_order_acquire);
}
// The FK detour reads the published pose (FullMotionPose) only while this is true: the setting is on and the lengths are not learned yet.
inline bool Learning()
{
    return g_enabled.load(std::memory_order_relaxed) && !g_learned.load(std::memory_order_relaxed);
}
// The skin helper recompute window of the weight-0 writers, while the guard is on: once the lengths are learned, on every call the game's
// own pose is shown (motion weight 0: the window measures the engine's helper deviation there, so the first write of a run finds a fresh
// reference; a call without a write only measures) and for kWindowTailSeconds after the last write (the helpers fade back). Before the
// lengths are learned nothing can be written, so the game's own pose opens no window.
inline bool WindowWanted(int64_t aNowTicks, int64_t aTps, bool aMotionOwns)
{
    if (!Active() || aTps <= 0)
        return false;
    if (!aMotionOwns)
        return g_learned.load(std::memory_order_relaxed);
    const int64_t last = g_lastWriteTicks.load(std::memory_order_relaxed);
    return last != 0 && aNowTicks >= last && static_cast<double>(aNowTicks - last) <= kWindowTailSeconds * static_cast<double>(aTps);
}

inline void EndEpisode(State& aS)
{
    if (!aS.inEpisode)
        return;
    aS.inEpisode = false;
    aS.ep.seq = ++g_episodeSeq;
    g_episodeMsg.Publish(aS.ep);
    g_episodes.fetch_add(1, std::memory_order_relaxed);
}

// The whole FK-stage pass (FkHook.cpp ApplyMotionMatching, after the seated neck cut): third person only (aPerspectiveAllows), the armed
// player rig only. aMotionOwns = the motion matching pose is published with a weight above 0 (log only); aFullMotionPose = the records
// are the full motion matching pose of the live body (FullMotionPose; the only learning calls); aOwner = 0 early mapping stage, 1 FK stage
// (log only); aLiveBody = the reported body (integ::KnownBody, every call): when it differs from the body the learner belongs to, the
// learned lengths are forgotten and learning starts again (fail closed until relearned). Returns true when records were written. No
// allocation, no locks (a busy state skips the call), no logging.
inline bool FkPass(uint8_t* aBones, uint32_t aCount, void* aRig, int64_t aNowTicks, int64_t aTps, bool aPerspectiveAllows,
                   bool aMotionOwns, bool aFullMotionPose, uint32_t aOwner, int32_t aLiveBody)
{
    if (!aBones || aTps <= 0 || !Active())
        return false;
    RigMsg m;
    if (!g_rig.Read(m) || !m.rig.ok || m.rigPtr != reinterpret_cast<uint64_t>(aRig))
        return false;
    ScaleMsg sm;
    const float* scale = nullptr;
    if (g_scaled.load(std::memory_order_acquire))
    {
        if (!g_scaleMsg.Read(sm))
            return false; // the lengths to compare with are not known in this call: nothing is learned or cut
        if (sm.generation == m.generation && sm.body == aLiveBody)
            scale = sm.scale;
    }
    if (g_busy.test_and_set(std::memory_order_acquire))
    {
        g_busySkips.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    State& s = g_state;
    if (s.generation != m.generation)
    {
        EndEpisode(s);
        s = State{};
        s.generation = m.generation;
        g_learned.store(false, std::memory_order_relaxed);
    }
    if (s.body != aLiveBody)
    {
        // another body (or none): lengths learned for the previous one are never reused
        EndEpisode(s);
        const int64_t lastTicks = s.lastTicks;
        s = State{};
        s.generation = m.generation;
        s.body = aLiveBody;
        s.lastTicks = lastTicks;
        g_learned.store(false, std::memory_order_relaxed);
    }
    g_calls.fetch_add(1, std::memory_order_relaxed);
    const double gap = s.lastTicks != 0 ? static_cast<double>(aNowTicks - s.lastTicks) / static_cast<double>(aTps) : 1e9;
    s.lastTicks = aNowTicks;
    // a denied perspective (first person) or a gap restarts the fade from 0: a correction already needed when writing is allowed again
    // ramps in instead of snapping
    if (!aPerspectiveAllows || !(gap >= 0.0 && gap <= kGapSeconds))
        s.fade = 0.0f;
    if (!aPerspectiveAllows)
    {
        EndEpisode(s);
        g_fading.store(false, std::memory_order_relaxed);
        g_busy.clear(std::memory_order_release);
        return false;
    }
    const bool enabled = g_enabled.load(std::memory_order_relaxed);
    if (enabled && aFullMotionPose && s.learn.readyCount < uint32_t(kBones))
    {
        Learn(s.learn, aBones, aCount, m.rig, scale);
        if (s.learn.readyCount == uint32_t(kBones) && !s.learnedSent)
        {
            LearnedMsg lm;
            lm.seq = ++g_learnedSeq;
            lm.generation = m.generation;
            lm.rigPtr = m.rigPtr;
            lm.body = s.body;
            for (int k = 0; k < kBones; ++k)
                lm.ref[k] = s.learn.bone[k].ref;
            g_learnedMsg.Publish(lm);
            s.learnedSent = true;
            g_learned.store(true, std::memory_order_relaxed);
        }
    }
    const float dt = gap <= kGapSeconds ? static_cast<float>(gap) : 0.0f;
    // the fade starts once every bone is learned, so no bone's correction switches on in one call
    s.fade = FadeStep(s.fade, enabled && s.learn.readyCount == uint32_t(kBones), dt);
    g_fading.store(s.fade > 0.0f, std::memory_order_relaxed);
    if (!enabled && !(s.fade > 0.0f))
    {
        EndEpisode(s); // switched off and faded out: nothing more is written until the setting is on again
        g_busy.clear(std::memory_order_release);
        return false;
    }
    const Result r = Apply(aBones, aCount, m.rig, s.learn, s.fade, scale);
    if (r.outOfBand > 0)
    {
        if (!s.inEpisode)
        {
            s.inEpisode = true;
            s.episodeStart = aNowTicks;
            s.ep = EpisodeMsg{};
            s.ep.ratioMax = r.worstRatio;
            s.ep.ratioMin = r.worstRatio;
            s.ep.bone = r.worstBone;
            s.ep.afterWorst = r.worstAfter;
            s.ep.owner = aOwner;
        }
        EpisodeMsg& e = s.ep;
        if (std::fabs(r.worstRatio - 1.0f) > std::fabs(e.ratioMax - 1.0f) && std::fabs(r.worstRatio - 1.0f) > std::fabs(e.ratioMin - 1.0f))
        {
            e.bone = r.worstBone;
            e.afterWorst = r.worstAfter;
        }
        e.ratioMax = r.worstRatio > e.ratioMax ? r.worstRatio : e.ratioMax;
        e.ratioMin = r.worstRatio < e.ratioMin ? r.worstRatio : e.ratioMin;
        ++e.calls;
        if (r.written > 0)
            ++e.written;
        if (!aMotionOwns)
            ++e.gameOwned;
        s.episodeLast = aNowTicks;
        e.seconds = static_cast<float>(static_cast<double>(aNowTicks - s.episodeStart) / static_cast<double>(aTps));
    }
    else
        EndEpisode(s);
    if (r.written > 0)
    {
        g_writes.fetch_add(1, std::memory_order_relaxed);
        g_lastWriteTicks.store(aNowTicks, std::memory_order_relaxed);
    }
    g_busy.clear(std::memory_order_release);
    return r.written > 0;
}

// Game thread (feed, trace on): formats at most one finished episode and the learned lengths once per arm. aLog receives each line.
inline void DrainLog(void (*aLog)(const char*))
{
    static uint32_t s_episodeSeen = 0, s_learnedSeen = 0;
    if (!aLog)
        return;
    char line[512];
    LearnedMsg lm;
    if (g_learnedMsg.Read(lm) && lm.seq != s_learnedSeen)
    {
        s_learnedSeen = lm.seq;
        int n = std::snprintf(line, sizeof(line), "UTPP RIGLEN learned rig=%llu gen=%u body=%d", static_cast<unsigned long long>(lm.rigPtr),
                              lm.generation, lm.body);
        for (int k = 0; k < kBones && n > 0 && n < int(sizeof(line)) - 32; ++k)
            n += std::snprintf(line + n, sizeof(line) - size_t(n), " %.*s=%.4f", int(kBoneNames[k].size()), kBoneNames[k].data(),
                               static_cast<double>(lm.ref[k]));
        aLog(line);
    }
    EpisodeMsg e;
    if (g_episodeMsg.Read(e) && e.seq != s_episodeSeen)
    {
        s_episodeSeen = e.seq;
        const std::string_view name = e.bone >= 0 && e.bone < kBones ? kBoneNames[e.bone] : std::string_view("-");
        std::snprintf(line, sizeof(line),
                      "UTPP RIGLEN episode=%u bone=%.*s ratioMax=%.3f ratioMin=%.3f after=%.3f calls=%u written=%u gameOwned=%u dur=%.2f "
                      "owner=%s writes=%llu busy=%llu",
                      e.seq, int(name.size()), name.data(), static_cast<double>(e.ratioMax), static_cast<double>(e.ratioMin),
                      static_cast<double>(e.afterWorst), e.calls, e.written, e.gameOwned, static_cast<double>(e.seconds),
                      e.owner == 0 ? "mapping" : "fk", static_cast<unsigned long long>(g_writes.load(std::memory_order_relaxed)),
                      static_cast<unsigned long long>(g_busySkips.load(std::memory_order_relaxed)));
        aLog(line);
    }
}
} // namespace rt
} // namespace utpp::mm::riglength

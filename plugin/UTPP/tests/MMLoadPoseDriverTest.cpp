// Load pose through the REAL v1 host and the REAL motion driver (src/MotionHost.cpp + src/MotionDriver.cpp, the plugin's seam hooks
// with armedKeep): the boot pose (v1 standing idle published by Tick) hands over to the first real locomotion feeds that the motion
// driver owns without a pop, and a re-arm to a rig that only grew (helper bones inserted, every game index shifted) while the driver
// runs - standing, walking, or in the middle of its hand-in blend from the boot pose - keeps the weight and the pose continuous.
// Bone steps are compared by bone NAME (game hash), so a re-arm that moves every index is measured like any other frame.
// Usage: utpp_mm_loco_load_pose_driver_test <data dir> <v1 database> [<full v1 database: the crouched boot pose case>]
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main

#include <unordered_map>

namespace
{
int64_t g_freqLp = 0;
int64_t g_tLp = 0;
void StepClock(double aSeconds = 1.0 / 60.0)
{
    g_tLp += static_cast<int64_t>(aSeconds * static_cast<double>(g_freqLp));
    motionhost::TestSetQpcTicks(g_tLp);
}

mm::integ::PoseSnapshot& SnapLp()
{
    static mm::integ::PoseSnapshot s; // large: not on the stack
    if (!g_mmPose.Read(s))
        s.weight = -1.0f;
    return s;
}

// a published snapshot with the game hashes of its rig (to compare bones by name across a re-arm and across the v1 / v2 layouts)
struct Shot
{
    mm::integ::PoseSnapshot s;
    const std::vector<uint64_t>* hashes = nullptr;
};
// largest rotation step (deg) between two published snapshots over the bones both carry, matched by game bone name; firstBone on
float MaxStepByName(const Shot& a, const Shot& b)
{
    std::unordered_map<uint64_t, uint32_t> slotOfB;
    const uint32_t nb = std::min(b.s.numBones, mm::integ::kMaxMMBones);
    for (uint32_t j = b.s.firstBone; j < nb; ++j)
    {
        const int32_t gi = b.s.gameIndex[j];
        if (gi >= 0 && static_cast<size_t>(gi) < b.hashes->size())
            slotOfB.emplace((*b.hashes)[static_cast<size_t>(gi)], j);
    }
    float m = 0.0f;
    const uint32_t na = std::min(a.s.numBones, mm::integ::kMaxMMBones);
    for (uint32_t i = a.s.firstBone; i < na; ++i)
    {
        const int32_t gi = a.s.gameIndex[i];
        if (gi < 0 || static_cast<size_t>(gi) >= a.hashes->size())
            continue;
        const auto it = slotOfB.find((*a.hashes)[static_cast<size_t>(gi)]);
        if (it == slotOfB.end())
            continue;
        const float* p = &a.s.pose[size_t(i) * 7 + 3];
        const float* q = &b.s.pose[size_t(it->second) * 7 + 3];
        const float d = std::fabs(p[0] * q[0] + p[1] * q[1] + p[2] * q[2] + p[3] * q[3]);
        m = std::max(m, 2.0f * std::acos(std::min(1.0f, d)) * 57.2957795f);
    }
    return m;
}

// grown rig: aExtras helper names inserted before every database bone from index 2 on (every index shifts), parents remapped
Rig GrownRig(const Rig& aBase, int aExtras)
{
    Rig r;
    std::vector<int32_t> newOf(aBase.hashes.size(), -1);
    std::vector<int16_t> raw;
    int extra = 0;
    for (size_t b = 0; b < aBase.hashes.size(); ++b)
    {
        if (extra < aExtras && b >= 2)
        {
            r.hashes.push_back(mm::integ::CNameHash("utpp_test_grown_" + std::to_string(extra++)));
            raw.push_back(-2);
        }
        newOf[b] = static_cast<int32_t>(r.hashes.size());
        r.hashes.push_back(aBase.hashes[b]);
        raw.push_back(aBase.parents[b]);
    }
    r.parents.resize(r.hashes.size());
    int16_t lastDb = 0;
    for (size_t i = 0; i < r.hashes.size(); ++i)
    {
        if (raw[i] == -2)
            r.parents[i] = lastDb;
        else
        {
            r.parents[i] = raw[i] < 0 ? int16_t(-1) : static_cast<int16_t>(newOf[size_t(raw[i])]);
            lastDb = static_cast<int16_t>(i);
        }
    }
    r.bones = static_cast<uint32_t>(r.hashes.size());
    return r;
}

uint8_t g_rigGrown[16];

// camera: third-person permission + the boot heartbeat (standing)
int g_beatMode = 1; // the camera's boot heartbeat: 1 standing, 2 crouching
void Beat()
{
    g_hot.perspectiveWrite.Publish(true, g_tLp);
    motionhost::SetBootPose(g_beatMode);
}

motionhost::FeedInput StandIn(float aSpeed)
{
    motionhost::FeedInput f;
    f.dt = 1.0f / 60.0f;
    f.tppActive = true;
    f.haveAir = true;
    f.onGround = true;
    f.distToGround = -2.0f;
    f.locoState = mm::integ::kLocoStand;
    f.velWorld[1] = aSpeed;
    f.move[1] = aSpeed > 0.0f ? 1.0f : 0.0f;
    f.haveTarget = aSpeed > 0.0f;
    f.targetYawDeg = 0.0f;
    return f;
}

struct FeedStats
{
    int feeds = 0, v2Feeds = 0;
    float minW = 9.0f, maxStep = 0.0f, firstStep = 0.0f;
    std::vector<Shot> shots; // every published snapshot of the run
};

// aN feeds at aSpeed; every feed's published snapshot compared by name with the previous one (aPrev, updated)
FeedStats FeedRun(int aN, float aSpeed, Shot& aPrev, const std::vector<uint64_t>* aHashes, int aRearmAt = -1, const Rig* aRearm = nullptr,
                  const std::vector<uint64_t>* aRearmHashes = nullptr, float* aRearmStep = nullptr, float* aRearmW = nullptr)
{
    FeedStats st;
    for (int i = 0; i < aN; ++i)
    {
        if (i == aRearmAt && aRearm)
        {
            // the third-person head item's re-arm: the rig grew; the host keeps the pose (armedKeep), a Tick republish follows
            motionhost::OnArmed(g_rigGrown, aRearm->hashes, aRearm->parents);
            aHashes = aRearmHashes;
            const Shot at{SnapLp(), aHashes};
            if (aRearmW)
                *aRearmW = at.s.weight;
            if (aRearmStep)
                *aRearmStep = MaxStepByName(aPrev, at);
        }
        StepClock();
        Beat();
        motionhost::FeedInput f = StandIn(aSpeed);
        motiondriver::FeedAirFromInput(f);
        g_log = HookLog{};
        motionhost::Feed(f);
        const Shot cur{SnapLp(), aHashes};
        const float step = MaxStepByName(aPrev, cur);
        if (i == 0)
            st.firstStep = step;
        if (aRearmStep && i == aRearmAt)
            *aRearmStep = std::max(*aRearmStep, step);
        st.maxStep = std::max(st.maxStep, step);
        st.minW = std::min(st.minW, cur.s.weight);
        st.v2Feeds += (g_log.stepResult && g_log.applyResult && cur.s.source == mm::integ::kPoseSourceDriver) ? 1 : 0;
        ++st.feeds;
        st.shots.push_back(cur);
        aPrev = cur;
    }
    return st;
}

// largest bone deviation (deg, by name) of a run from the reference run (same inputs, no re-arm), feed by feed from aFrom on: 0 when
// the re-arm changes nothing of what is shown
float DeviationFrom(const FeedStats& aRef, const FeedStats& aRun, int aFrom)
{
    float m = 0.0f;
    for (size_t i = static_cast<size_t>(std::max(aFrom, 0)); i < aRef.shots.size() && i < aRun.shots.size(); ++i)
        m = std::max(m, MaxStepByName(aRef.shots[i], aRun.shots[i]));
    return m;
}

// a fresh load: disarm, reload the v1 database, arm the rig, 30 boot ticks with the camera's heartbeats (no feed)
bool ArmAndBoot(const Rig& aRig, Shot& aLast, int aBootMode = 1)
{
    g_beatMode = aBootMode;
    // as a save load in the game: the player goes (disarm), the loading time passes without feeds, the new player is armed; the motion
    // driver stays enabled with its bundle loaded and gets no Step before the first locomotion feed (its arm hook clears its pose)
    StepClock(1.0);
    g_hot.perspectiveWrite.Reset();
    if (!ResetBase(aRig)) // disarm, database, arm (opens the boot window), MM on
        return false;
    g_log = HookLog{};
    for (int i = 0; i < 30; ++i)
    {
        StepClock();
        Beat();
        motionhost::Tick();
    }
    aLast = Shot{SnapLp(), &aRig.hashes};
    g_beatMode = 1; // the feeds that follow: the camera reports V standing
    return true;
}
} // namespace

int main(int argc, char** argv)
{
    if (argc != 3 && argc != 4)
    {
        std::puts("usage: utpp_mm_loco_load_pose_driver_test <data dir> <base database> [<full base database (crouch idle)>]");
        return 2;
    }
    const std::string data = argv[1];
    const motiondriver::Paths paths = DataPaths(data, "woman");
    Rig rig;
    if (!RigFromDb(paths.files.db, rig))
    {
        std::puts("FAIL motion database / rig");
        return 3;
    }
    const Rig grown = GrownRig(rig, 26);
    g_baseDb = std::wstring(argv[2], argv[2] + std::strlen(argv[2]));
    LARGE_INTEGER fq{};
    QueryPerformanceFrequency(&fq);
    g_freqLp = fq.QuadPart;
    g_tLp = QpcNow();
    motionhost::TestSetQpcTicks(g_tLp);
    g_hot.perspectiveWriteMaxAge.store(g_freqLp / 2);
    motiondriver::SetPathsOverride(0, paths);
    motiondriver::SetRigBody(0);
    motiondriver::SetOverlayInputs(0, 0, false, false);
    motionhost::MotionHooks hooks{&WStep, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &WFrame, &motiondriver::OwnsTraversal,
                                  nullptr, &motiondriver::TravActive};
    hooks.armedKeep = &motiondriver::OnArmedKeep; // as the plugin's MotionDriverNatives kHooks
    motionhost::SetMotionHooks(&hooks);
    motionhost::SetLoadPose(true);
    motionhost::SetHoldPose(true);
    motiondriver::SetEnabled(true);
    (void)motiondriver::Step({}, 0, 1.0f / 60.0f); // starts the bundle loader (as the slide host test); the arm below clears its pose
    motiondriver::WaitLoader();
    char buf[320];

    // ---------------------------------------------------------------- D1 boot pose -> first real feeds owned by the motion driver
    {
        Shot last;
        Check(ArmAndBoot(rig, last), "D1 host + driver armed, boot window open");
        const std::string st0 = motionhost::Status();
        // the boot pose is the host's standing idle: the driver (armed, no Step since the arm) publishes nothing of its own over it
        const bool shown = last.s.weight >= 0.999f && StatusField(st0, " boot=") == "shown" && last.s.source == mm::integ::kPoseSourceHost;
        Shot prev = last;
        const FeedStats early = FeedRun(12, 0.0f, prev, &rig.hashes); // the first 0.2 s
        const FeedStats later = FeedRun(48, 0.0f, prev, &rig.hashes); // 0.2 .. 1.0 s
        std::snprintf(buf, sizeof buf,
                      "boot shown %d (w %.3f), first feeds: v2 %d/%d, min w %.3f, step at the hand-over %.2f deg, largest per-frame step 0-0.2 s "
                      "%.2f deg, 0.2-1 s %.2f deg (v2 %d/%d)",
                      shown ? 1 : 0, static_cast<double>(last.s.weight), early.v2Feeds, early.feeds, static_cast<double>(std::min(early.minW, later.minW)),
                      static_cast<double>(early.firstStep), static_cast<double>(early.maxStep), static_cast<double>(later.maxStep), later.v2Feeds,
                      later.feeds);
        std::printf("INFO D1 %s\n", buf);
        Check(shown, "D1 boot pose (the host's idle, not a driver pose of before the arm) shown at full weight before the first feed", buf);
        Check(later.v2Feeds == later.feeds && early.v2Feeds >= early.feeds - 2, "D1 the motion driver owns the pose from the first feeds on", buf);
        Check(std::min(early.minW, later.minW) >= 0.999f && early.maxStep <= 10.0f && later.maxStep <= 10.0f,
              "D1 boot pose -> motion driver: weight never below 0.999, no per-frame bone step above 10 deg in the first second", buf);
    }

    // ---------------------------------------------------------------- D2 grown re-arm while the driver runs (standing, walking)
    for (const float speed : {0.0f, 1.6f})
    {
        Shot last;
        ArmAndBoot(rig, last);
        Shot prev = last;
        (void)FeedRun(90, speed, prev, &rig.hashes); // 1.5 s: the hand-in from the boot pose is long over
        Shot ref = prev;
        const FeedStats base = FeedRun(30, speed, ref, &rig.hashes); // reference: the same span without a re-arm
        Shot last2;
        ArmAndBoot(rig, last2);
        Shot prev2 = last2;
        (void)FeedRun(90, speed, prev2, &rig.hashes);
        const std::string kept0 = StatusField(motionhost::Status(), " rearmGrowKept=");
        float rearmStep = 0.0f, rearmW = -1.0f;
        const FeedStats st = FeedRun(30, speed, prev2, &rig.hashes, 1, &grown, &grown.hashes, &rearmStep, &rearmW);
        const std::string kept1 = StatusField(motionhost::Status(), " rearmGrowKept=");
        const float dev = DeviationFrom(base, st, 1);
        std::snprintf(buf, sizeof buf,
                      "%s: kept %s -> %s, w at the re-arm %.3f, min w %.3f, step at the re-arm %.2f deg, largest per-frame step %.2f deg "
                      "(same span without a re-arm %.2f deg), deviation from the run without a re-arm %.3f deg, v2 %d/%d",
                      speed > 0.0f ? "walking" : "standing", kept0.c_str(), kept1.c_str(), static_cast<double>(rearmW), static_cast<double>(st.minW),
                      static_cast<double>(rearmStep), static_cast<double>(st.maxStep), static_cast<double>(base.maxStep), static_cast<double>(dev),
                      st.v2Feeds, st.feeds);
        std::printf("INFO D2 %s\n", buf);
        Check(kept1 == std::to_string(std::stoull(kept0.empty() ? "0" : kept0) + 1) && rearmW >= 0.999f && st.minW >= 0.999f &&
                  st.v2Feeds == st.feeds,
              std::string("D2 grown re-arm while the driver runs (") + (speed > 0.0f ? "walking" : "standing") +
                  "): kept, weight never below 0.999, the driver keeps the pose on every feed",
              buf);
        Check(rearmStep <= base.maxStep + 2.0f && st.maxStep <= base.maxStep + 2.0f && dev <= 0.5f,
              std::string("D2 grown re-arm (") + (speed > 0.0f ? "walking" : "standing") +
                  "): no bone step above the same span without a re-arm + 2 deg (no pop), the shown pose within 0.5 deg of the run without it",
              buf);
    }

    // ---------------------------------------------------------------- D3 grown re-arm inside the hand-in blend from the boot pose
    // standing (boot idle -> driver idle: close poses), walking off at once, and a crouched boot pose handed in to a standing driver
    // pose (the hand-in blend carries a large change: a blend that stopped at the re-arm would pop)
    struct HandIn
    {
        const char* name;
        float speed;
        int bootMode;
    };
    const std::wstring subsetDb = g_baseDb;
    for (const HandIn& h : {HandIn{"standing", 0.0f, 1}, HandIn{"walking", 1.6f, 1}, HandIn{"crouched boot pose, standing feeds", 0.0f, 2}})
    {
        if (h.bootMode == 2)
        {
            if (argc < 4)
            {
                std::printf("INFO D3 %s skipped (no full database argument)\n", h.name);
                continue;
            }
            g_baseDb = std::wstring(argv[3], argv[3] + std::strlen(argv[3])); // the subset database has no crouch idle
        }
        const float speed = h.speed;
        Shot last;
        ArmAndBoot(rig, last, h.bootMode);
        Shot prev = last;
        const FeedStats ref = FeedRun(20, speed, prev, &rig.hashes); // reference: hand-in without a re-arm
        Shot last2;
        ArmAndBoot(rig, last2, h.bootMode);
        const std::string bootClip = StatusField(motionhost::Status(), " clip=") + " src " + std::to_string(last2.s.source) + " bones " +
                                     std::to_string(last2.s.numBones) + " applied " + std::to_string(g_log.applyResult ? 1 : 0);
        const float bootDiff = MaxStepByName(last2, ref.shots.back()); // boot pose vs the driver pose after the hand-in
        Shot prev2 = last2;
        float rearmStep = 0.0f, rearmW = -1.0f;
        const FeedStats st = FeedRun(20, speed, prev2, &rig.hashes, 3, &grown, &grown.hashes, &rearmStep, &rearmW);
        const float dev = DeviationFrom(ref, st, 3);
        std::snprintf(buf, sizeof buf,
                      "%s (boot %s, %.1f deg from the driver pose 20 feeds later), re-arm on the 4th feed: w %.3f, min w %.3f, step at the re-arm %.2f deg, largest per-frame step %.2f deg (the same "
                      "hand-in without a re-arm %.2f deg), deviation from the hand-in without a re-arm %.3f deg, v2 %d/%d",
                      h.name, bootClip.c_str(), static_cast<double>(bootDiff), static_cast<double>(rearmW), static_cast<double>(st.minW),
                      static_cast<double>(rearmStep), static_cast<double>(st.maxStep), static_cast<double>(ref.maxStep), static_cast<double>(dev),
                      st.v2Feeds, st.feeds);
        std::printf("INFO D3 %s\n", buf);
        Check(rearmW >= 0.999f && st.minW >= 0.999f && rearmStep <= ref.maxStep + 2.0f && st.maxStep <= ref.maxStep + 2.0f && dev <= 0.5f,
              std::string("D3 grown re-arm in the middle of the hand-in blend from the boot pose (") + h.name +
                  "): the blend continues on the new rig (no step above the same hand-in without a re-arm + 2 deg, the shown pose within 0.5 deg of it, weight kept)",
              buf);
        g_baseDb = subsetDb;
    }

    motionhost::SetMotionHooks(nullptr);
    motiondriver::SetEnabled(false);
    motiondriver::Shutdown();
    motionhost::TestSetQpcTicks(-1);
    std::printf("load pose driver: %d PASS %d FAIL\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

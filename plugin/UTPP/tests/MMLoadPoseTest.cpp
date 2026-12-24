// Load pose offline test (MotionHost.hpp SetLoadPose / SetBootPose; setting mm.loadPose): the real MMDriver, no game.
// Usage: utpp_mm_loco_load_pose_test <database.utppmm> [<full database.utppmm>]
// Boot pose: after an arm, with the camera's third-person permission and boot heartbeat but no locomotion feed, Tick publishes a
// standing idle at full weight (arms down, not the game's T-pose); an in-session load re-seeds it (never the pose from before the
// load); the first real feed continues from it (no fade) or releases at once in a vehicle / scene; no boot pose without third
// person, without the heartbeat, off foot, with the setting or MM off, after the cap or a disarm. Re-arm keep: a re-arm to a rig
// that only grew (extra helper bones, indices shifted) keeps the weight with the new map and rig and calls the motion driver's
// keep hook; a missing bone, a parent change, a rig that did not grow or lost a bone resets as before. T-pose watchdog counter.

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "../src/BaseDatabase.hpp"
#include "../src/MotionHost.hpp"
#include "../src/State.hpp"
#include "../src/mm/GameIntegration.hpp"
#include "../src/mm/VehicleTransition.hpp"

namespace utpp
{
HotState g_hot;
mm::integ::SeqlockBuffer<mm::integ::PoseSnapshot> g_mmPose;
} // namespace utpp

namespace
{
using namespace utpp::motionhost;
namespace integ = utpp::mm::integ;

int g_pass = 0, g_fail = 0;
void Check(const std::string& aName, bool aOk, const std::string& aDetail = {})
{
    (aOk ? g_pass : g_fail)++;
    std::printf("[%s] %s%s%s\n", aOk ? "PASS" : "FAIL", aName.c_str(), aDetail.empty() ? "" : " -- ", aDetail.c_str());
}

// ---- clock (TestSetQpcTicks): one game frame = 1/60 s
int64_t g_freq = 0;
int64_t g_t = 0;
void Step(double aSeconds = 1.0 / 60.0)
{
    g_t += static_cast<int64_t>(aSeconds * static_cast<double>(g_freq));
    TestSetQpcTicks(g_t);
}

// camera heartbeats: third-person pose write permission + the load pose boot heartbeat
void Permission() { utpp::g_hot.perspectiveWrite.Publish(true, g_t); }
void Beats(int aMode = 1)
{
    Permission();
    SetBootPose(aMode);
}

integ::PoseSnapshot& Snap()
{
    static integ::PoseSnapshot s; // large: not on the stack
    if (!utpp::g_mmPose.Read(s))
        s.weight = -1.0f;
    return s;
}
float W() { return Snap().weight; }

std::string Field(const std::string& aStatus, const char* aKey)
{
    const std::string k = std::string(" ") + aKey + "=";
    const size_t p = aStatus.find(k);
    if (p == std::string::npos)
        return {};
    const size_t e = aStatus.find(' ', p + k.size());
    return aStatus.substr(p + k.size(), e == std::string::npos ? std::string::npos : e - p - k.size());
}

// ---- database rig
utpp::mm::Database g_db;
std::vector<uint64_t> g_hashes;
std::vector<int16_t> g_parents;
int32_t Bone(const char* aName)
{
    for (uint32_t b = 0; b < g_db.NumBones(); ++b)
        if (g_db.BoneName(b) == aName)
            return static_cast<int32_t>(b);
    return -1;
}

struct V3
{
    double x = 0, y = 0, z = 0;
};
struct Q4
{
    double x = 0, y = 0, z = 0, w = 1;
};
Q4 Mul(const Q4& a, const Q4& b)
{
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
V3 Rot(const Q4& q, const V3& v)
{
    const Q4 p{v.x, v.y, v.z, 0.0};
    const Q4 r = Mul(Mul(q, p), Q4{-q.x, -q.y, -q.z, q.w});
    return {r.x, r.y, r.z};
}
// model space of the snapshot pose (database bone order, FK from bone 0)
void Model(const integ::PoseSnapshot& aS, std::vector<V3>& aP, std::vector<Q4>& aQ)
{
    const uint32_t n = g_db.NumBones();
    aP.assign(n, V3{});
    aQ.assign(n, Q4{});
    for (uint32_t b = 0; b < n; ++b)
    {
        const float* d = &aS.pose[size_t(b) * 7];
        const V3 lp{d[0], d[1], d[2]};
        const Q4 lq{d[3], d[4], d[5], d[6]};
        const int32_t p = g_db.BoneParent(b);
        if (p < 0)
        {
            aP[b] = lp;
            aQ[b] = lq;
            continue;
        }
        const V3 r = Rot(aQ[size_t(p)], lp);
        aP[b] = {aP[size_t(p)].x + r.x, aP[size_t(p)].y + r.y, aP[size_t(p)].z + r.z};
        aQ[b] = Mul(aQ[size_t(p)], lq);
    }
}
// hands below the shoulders (m, the smaller of both sides): ~0 in the game's T-pose, > 0.3 with the arms down
double HandDrop(const integ::PoseSnapshot& aS)
{
    std::vector<V3> p;
    std::vector<Q4> q;
    Model(aS, p, q);
    const int32_t la = Bone("LeftArm"), lh = Bone("LeftHand"), ra = Bone("RightArm"), rh = Bone("RightHand");
    if (la < 0 || lh < 0 || ra < 0 || rh < 0)
        return -1.0;
    return std::min(p[size_t(la)].z - p[size_t(lh)].z, p[size_t(ra)].z - p[size_t(rh)].z);
}
// largest bone rotation step (deg) between two snapshots, body bones only
double MaxStepDeg(const integ::PoseSnapshot& a, const integ::PoseSnapshot& b)
{
    double m = 0.0;
    for (uint32_t i = a.firstBone; i < g_db.NumBones(); ++i)
    {
        const float* x = &a.pose[size_t(i) * 7 + 3];
        const float* y = &b.pose[size_t(i) * 7 + 3];
        const double dot = std::fabs(double(x[0]) * y[0] + double(x[1]) * y[1] + double(x[2]) * y[2] + double(x[3]) * y[3]);
        m = std::max(m, 2.0 * std::acos(std::min(1.0, dot)) * 57.29577951308232);
    }
    return m;
}

// ---- driving
FeedInput StandFeed()
{
    FeedInput in;
    in.locoState = 1;
    in.tppActive = true;
    in.dt = 1.0f / 60.0f;
    return in;
}
FeedInput RunFeed()
{
    FeedInput in = StandFeed();
    in.velWorld[1] = 4.0f;
    in.move[1] = 1.0f;
    return in;
}
void Feeds(const FeedInput& aIn, int aN, float* aMinW = nullptr)
{
    for (int i = 0; i < aN; ++i)
    {
        Step();
        Feed(aIn);
        if (aMinW)
            *aMinW = std::min(*aMinW, W());
    }
}
// aBeat: 0 no heartbeats, 1 permission + boot stand, 2 permission + boot crouch, 3 permission only, 4 boot heartbeat only,
// 5 permission + boot denied (off foot)
void Ticks(int aN, int aBeat = 1, float* aMinW = nullptr, float* aMaxW = nullptr)
{
    for (int i = 0; i < aN; ++i)
    {
        Step();
        if (aBeat == 1 || aBeat == 2)
            Beats(aBeat);
        else if (aBeat == 3)
            Permission();
        else if (aBeat == 4)
            SetBootPose(1);
        else if (aBeat == 5)
            Beats(0);
        Tick();
        if (aMinW)
            *aMinW = std::min(*aMinW, W());
        if (aMaxW)
            *aMaxW = std::max(*aMaxW, W());
    }
}

int g_rigA = 0, g_rigB = 0, g_rigC = 0, g_rigD = 0, g_rigE = 0, g_rigF = 0;

// a save load: player gone (disarm), the loading time without feeds, the new player armed (same names)
void Load(void* aRig, const std::vector<uint64_t>& aHashes, const std::vector<int16_t>& aParents, double aGapS = 1.0)
{
    utpp::g_hot.armed.store(false);
    utpp::g_hot.perspectiveWrite.Reset();
    OnDisarmed();
    Step(aGapS);
    OnArmed(aRig, aHashes, aParents);
    utpp::g_hot.armed.store(true);
}

// a fresh session on rig A: database reloaded (session reset), setting on, MM on, hold on
bool Fresh(const std::string& aPath)
{
    const bool ok = LoadDatabase(std::wstring(aPath.begin(), aPath.end()), "default");
    SetEnabled(true);
    SetHoldPose(true);
    SetLoadPose(true);
    SetBootPose(1);
    g_t += g_freq * 5; // every heartbeat of the previous case is stale
    TestSetQpcTicks(g_t);
    utpp::g_hot.perspectiveWrite.Reset();
    utpp::g_hot.armed.store(false);
    OnDisarmed();
    OnArmed(&g_rigA, g_hashes, g_parents);
    utpp::g_hot.armed.store(true);
    return ok;
}

// grown rig: 26 extra helper names interleaved before the first database bones (every index shifts), parents remapped
struct Rig
{
    std::vector<uint64_t> hashes;
    std::vector<int16_t> parents;
    std::vector<int32_t> newIndexOf; // database bone -> index in this rig (-1 = removed)
};
Rig Grown(int aExtras, const char* aTag)
{
    Rig r;
    r.newIndexOf.assign(g_hashes.size(), -1);
    std::vector<int16_t> rawParents;
    int extra = 0;
    for (size_t b = 0; b < g_hashes.size(); ++b)
    {
        if (extra < aExtras && b >= 2)
        {
            const std::string n = std::string("utpp_test_") + aTag + "_" + std::to_string(extra++);
            r.hashes.push_back(integ::CNameHash(n));
            rawParents.push_back(-2); // parent: the previous database bone (set below)
        }
        r.newIndexOf[b] = static_cast<int32_t>(r.hashes.size());
        r.hashes.push_back(g_hashes[b]);
        rawParents.push_back(g_parents[b]);
    }
    r.parents.resize(r.hashes.size());
    int16_t lastDb = 0;
    for (size_t i = 0; i < r.hashes.size(); ++i)
    {
        if (rawParents[i] == -2)
            r.parents[i] = lastDb;
        else
        {
            r.parents[i] = rawParents[i] < 0 ? int16_t(-1) : static_cast<int16_t>(r.newIndexOf[size_t(rawParents[i])]);
            lastDb = static_cast<int16_t>(i);
        }
    }
    return r;
}

// one animation frame of the vehicle hold (the permission denied) on a rig: the game records in their identity pose
void DeniedFrame(void* aRig, size_t aBones)
{
    std::vector<uint8_t> rec(aBones * integ::kGameBoneStride, 0);
    for (size_t b = 0; b < aBones; ++b)
    {
        float* r = reinterpret_cast<float*>(rec.data() + b * integ::kGameBoneStride);
        r[2] = b < 4 ? 0.9f : 0.05f;
        r[integ::kGameRotOffsetFloats + 3] = 1.0f;
    }
    utpp::mm::vehtrans::FkSide(rec.data(), static_cast<uint32_t>(aBones), reinterpret_cast<uint64_t>(aRig), g_t, false);
}

struct SeamCount
{
    int armed = 0, keep = 0;
} g_seam;
void SeamArmed(uint64_t, const std::vector<uint64_t>&, const std::vector<int16_t>&) { ++g_seam.armed; }
void SeamKeep(uint64_t, const std::vector<uint64_t>&, const std::vector<int16_t>&) { ++g_seam.keep; }
} // namespace

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::printf("usage: utpp_mm_loco_load_pose_test <database.utppmm>\n");
        return 2;
    }
    const std::string path = argv[1];
    LARGE_INTEGER f{};
    QueryPerformanceFrequency(&f);
    g_freq = f.QuadPart;
    g_t = g_freq * 100;
    TestSetQpcTicks(g_t);
    utpp::g_hot.perspectiveWriteMaxAge.store(g_freq / 2);

    std::string err;
    if (!g_db.LoadFromFile(path.c_str(), kExpectedRigHash, err))
    {
        std::printf("[FAIL] database: %s\n", err.c_str());
        return 1;
    }
    for (uint32_t b = 0; b < g_db.NumBones(); ++b)
    {
        g_hashes.push_back(integ::CNameHash(g_db.BoneName(b)));
        g_parents.push_back(static_cast<int16_t>(g_db.BoneParent(b)));
    }
    char buf[160];

    // ---------------------------------------------------------------- T1 load boot (first load after the game start)
    bool loaded = Fresh(path);
    {
        float minW = 2.0f;
        Ticks(30, 1, &minW);
        const integ::PoseSnapshot s = Snap();
        const std::string st = Status();
        const std::string clip = Field(st, "clip");
        const double drop = HandDrop(s);
        std::snprintf(buf, sizeof buf, "minW %.3f mmActive %d clip %s handDrop %.2f m upper %.2f boot=%s", minW,
                      utpp::g_hot.mmActive.load() ? 1 : 0, clip.c_str(), drop, s.upperScale, Field(st, "boot").c_str());
        Check("T1 load boot: no feed, third person, on foot -> a standing idle at full weight from the first tick (mmActive, clip "
              "Stand_Idle, hands > 30 cm below the shoulders: not the T-pose, upper body not masked)",
              loaded && minW >= 0.999f && utpp::g_hot.mmActive.load() && clip.find("Stand_Idle") != std::string::npos && drop > 0.3 &&
                  s.upperScale == 1.0f && s.rig == reinterpret_cast<uint64_t>(&g_rigA),
              buf);
        Check("T1 status: boot window shown, one boot episode", Field(st, "boot") == "shown" && Field(st, "bootEpisodes") == "1", Field(st, "boot") + " " + Field(st, "bootEpisodes"));
        // the idle keeps playing (the snapshot is republished every tick, not frozen)
        const uint64_t seq0 = Snap().sequence;
        Ticks(5);
        Check("T1 republished every tick (the pose never goes stale for the writers)", Snap().sequence >= seq0 + 5 && W() >= 0.999f);
    }

    // ---------------------------------------------------------------- T1r in-session reload re-seeds (not the pre-load pose)
    loaded = Fresh(path) && loaded;
    {
        Ticks(5); // boot
        Feeds(RunFeed(), 150); // running at 4 m/s
        const std::string before = Field(Status(), "clip");
        Load(&g_rigA, g_hashes, g_parents);
        float minW = 2.0f;
        Ticks(30, 1, &minW);
        const std::string after = Field(Status(), "clip");
        const integ::PoseSnapshot s = Snap();
        std::snprintf(buf, sizeof buf, "before the load %s, boot %s, minW %.3f handDrop %.2f", before.c_str(), after.c_str(), minW, HandDrop(s));
        Check("T1r in-session reload (the previous session ran): re-seeded standing idle at full weight, never the running pose of the "
              "previous session",
              before.find("Stand_Idle") == std::string::npos && after.find("Stand_Idle") != std::string::npos && minW >= 0.999f &&
                  HandDrop(s) > 0.3,
              buf);
    }

    // ---------------------------------------------------------------- T2 first real feed
    loaded = Fresh(path) && loaded;
    {
        Ticks(30);
        const std::string firstFeeds0 = Field(Status(), "bootFirstFeeds");
        const integ::PoseSnapshot last = Snap();
        float minW = 2.0f;
        Step();
        Feed(StandFeed());
        const integ::PoseSnapshot first = Snap();
        const double step = MaxStepDeg(last, first);
        // per-frame bone steps over the first 1.5 s after the hand-over against the next 1.5 s (steady standing)
        double early = 0.0, later = 0.0;
        integ::PoseSnapshot prev = first;
        for (int i = 0; i < 180; ++i)
        {
            Step();
            Feed(StandFeed());
            const integ::PoseSnapshot cur = Snap();
            if (i < 30)
                minW = std::min(minW, cur.weight);
            (i < 90 ? early : later) = std::max(i < 90 ? early : later, MaxStepDeg(prev, cur));
            prev = cur;
        }
        minW = std::min(minW, first.weight);
        const std::string st = Status();
        std::snprintf(buf, sizeof buf, "first feed w %.3f, min w over 31 feeds %.3f, largest bone step at the hand-over %.1f deg, "
                      "largest per-frame step 0-1.5 s %.2f deg / 1.5-3 s %.2f deg, boot=%s firstFeeds=%s",
                      first.weight, minW, step, early, later, Field(st, "boot").c_str(), Field(st, "bootFirstFeeds").c_str());
        Check("T2 first real feed (standing): MM continues from the boot pose - weight never below 0.999 (no fade from the T-pose), "
              "bone step at the hand-over <= 10 deg, every per-frame step of the first 1.5 s <= 10 deg, boot window closed",
              minW >= 0.999f && step <= 10.0 && early <= 10.0 && Field(st, "boot") == "off" &&
                  std::stoull(Field(st, "bootFirstFeeds")) == std::stoull(firstFeeds0) + 1, buf);
    }
    for (int rel = 0; rel < 2; ++rel)
    {
        loaded = Fresh(path) && loaded;
        Ticks(30);
        FeedInput in = StandFeed();
        in.psmBlock = rel == 0 ? uint32_t(integ::kPsmVehicle) : uint32_t(integ::kPsmScene);
        Step();
        Feed(in);
        const float w0 = W();
        float maxW = w0;
        for (int i = 0; i < 10; ++i)
        {
            Step();
            Feed(in);
            maxW = std::max(maxW, W());
        }
        std::snprintf(buf, sizeof buf, "w at the first feed %.3f, max over 10 more %.3f", w0, maxW);
        Check(std::string("T2 first feed in a ") + (rel == 0 ? "vehicle" : "scene") +
                  ": released to the game at once (weight 0 on that feed, as without the boot pose)",
              w0 <= 0.0f && maxW <= 0.0f, buf);
    }
    // a synthetic feed never ends the boot window (it is not a locomotion update)
    loaded = Fresh(path) && loaded;
    {
        Ticks(10);
        const std::string firstFeeds0 = Field(Status(), "bootFirstFeeds");
        FeedInput syn = StandFeed();
        syn.synthetic = true;
        Step();
        Feed(syn);
        Check("T2s a synthetic feed does not end the boot window", Field(Status(), "boot") == "shown" &&
              Field(Status(), "bootFirstFeeds") == firstFeeds0, Field(Status(), "boot"));
    }

    // ---------------------------------------------------------------- T3 negatives
    struct Neg
    {
        const char* name;
        int beat;
    };
    for (const Neg& n : {Neg{"no third-person permission (first person)", 4}, Neg{"no boot heartbeat (older camera module)", 3},
                         Neg{"heartbeat: V off foot (mounted / workspot / scene)", 5}, Neg{"no heartbeat at all", 0}})
    {
        loaded = Fresh(path) && loaded;
        float maxW = 0.0f;
        Ticks(60, n.beat, nullptr, &maxW);
        Check(std::string("T3 ") + n.name + ": no boot pose (weight stays 0)", maxW <= 0.0f, std::to_string(maxW));
    }
    loaded = Fresh(path) && loaded;
    {
        SetLoadPose(false);
        float maxW = 0.0f;
        Ticks(60, 1, nullptr, &maxW);
        Check("T3 setting off: no boot pose", maxW <= 0.0f && Field(Status(), "loadPose") == "0", std::to_string(maxW));
        SetLoadPose(true);
    }
    loaded = Fresh(path) && loaded;
    {
        SetEnabled(false);
        float maxW = 0.0f;
        Ticks(60, 1, nullptr, &maxW);
        Check("T3 motion matching off (game animations): no boot pose", maxW <= 0.0f, std::to_string(maxW));
        SetEnabled(true);
    }
    loaded = Fresh(path) && loaded;
    {
        Ticks(30);
        const bool shown = W() >= 0.999f;
        Ticks(30, 5); // the camera reports V mounted (a save in a car read late)
        Check("T3 shown, then the heartbeat reports V off foot: stopped at once (weight 0)", shown && W() <= 0.0f && Field(Status(), "boot") == "off");
    }
    loaded = Fresh(path) && loaded;
    {
        Ticks(30);
        const bool shown = W() >= 0.999f;
        utpp::g_hot.perspectiveWrite.Reset(); // third person off: the camera revokes the permission, its boot heartbeat stays
        const uint64_t seq0 = Snap().sequence;
        Ticks(20, 4);
        const bool paused = Field(Status(), "boot") == "shown" && Snap().sequence == seq0;
        Ticks(50, 4);
        std::snprintf(buf, sizeof buf, "after 0.33 s %s, after 1.17 s w %.3f boot=%s", paused ? "paused" : "ended", W(), Field(Status(), "boot").c_str());
        Check("T3 shown, then third person off: nothing is republished, after 1 s without the permission the boot pose ends (weight 0)",
              shown && paused && W() <= 0.0f && Field(Status(), "boot") == "off", buf);
    }
    loaded = Fresh(path) && loaded;
    {
        Ticks(19 * 60);
        const bool at19 = W() >= 0.999f;
        Ticks(2 * 60);
        std::snprintf(buf, sizeof buf, "19 s: w %d, 21 s: w %.3f boot=%s stops=%s", at19 ? 1 : 0, W(), Field(Status(), "boot").c_str(),
                      Field(Status(), "bootStops").c_str());
        Check("T3 cap: shown for up to 20 s without a locomotion feed, then stopped", at19 && W() <= 0.0f && Field(Status(), "boot") == "off", buf);
    }
    // a re-arm keeps a fresh feed stream from being re-seeded (no boot pose while feeds arrive)
    loaded = Fresh(path) && loaded;
    {
        Ticks(5);
        Feeds(RunFeed(), 120);
        static int rigSame = 0;
        OnArmed(&rigSame, g_hashes, g_parents); // another pointer, same bones: resets as before
        Step();
        Beats(1);
        Tick(); // feeds are fresh (not stale): the boot window does not seed
        Check("T3 re-arm while running (feeds fresh): no boot pose seeded before the next feed (weight 0, the reset as before)", W() <= 0.0f &&
              Field(Status(), "boot") == "waiting", Field(Status(), "boot"));
        Feeds(RunFeed(), 1);
        Check("T3 ... the next feed closes the boot window", Field(Status(), "boot") == "off");
    }

    // ---------------------------------------------------------------- T4 garment re-arm keep (rig grew, indices shifted)
    const Rig grown = Grown(26, "garment");
    const int32_t hips = Bone("Hips");
    loaded = Fresh(path) && loaded;
    {
        Ticks(5);
        Feeds(StandFeed(), 60);
        const float wBefore = W();
        OnArmed(&g_rigB, grown.hashes, grown.parents);
        const integ::PoseSnapshot s = Snap();
        float minW = 2.0f;
        Feeds(StandFeed(), 30, &minW);
        std::snprintf(buf, sizeof buf, "w before %.3f, at the re-arm %.3f, min over 30 feeds %.3f, rig ok %d, Hips index %d (want %d), kept %s",
                      wBefore, s.weight, minW, s.rig == reinterpret_cast<uint64_t>(&g_rigB) ? 1 : 0, hips >= 0 ? s.gameIndex[hips] : -9,
                      hips >= 0 ? grown.newIndexOf[size_t(hips)] : -9, Field(Status(), "rearmGrowKept").c_str());
        Check("T4 garment re-arm 75 -> 101 bones (every index shifted, names / parents unchanged) on foot: weight kept at once "
              "(>= 0.999, no T-pose frame), the snapshot carries the new rig and map, no fade over the next 30 feeds",
              wBefore >= 0.999f && s.weight >= 0.999f && minW >= 0.999f && s.rig == reinterpret_cast<uint64_t>(&g_rigB) && hips >= 0 &&
                  s.gameIndex[hips] == grown.newIndexOf[size_t(hips)] && Field(Status(), "rearmGrowKept") == "1",
              buf);
    }
    // during the boot window (619 -> 645 right after the load, before the first feed)
    loaded = Fresh(path) && loaded;
    {
        Ticks(20);
        OnArmed(&g_rigB, grown.hashes, grown.parents);
        utpp::g_hot.perspectiveWrite.Reset(); // the arm resets the permission until the camera's next frame
        const float wAt = W();
        float minW = 2.0f;
        Ticks(20, 1, &minW);
        std::snprintf(buf, sizeof buf, "w at the re-arm %.3f, min over 20 ticks %.3f, boot=%s", wAt, minW, Field(Status(), "boot").c_str());
        Check("T4b grown re-arm inside the boot window: the boot pose continues on the new rig (weight 1, still shown)",
              wAt >= 0.999f && minW >= 0.999f && Field(Status(), "boot") == "shown" && Snap().rig == reinterpret_cast<uint64_t>(&g_rigB), buf);
    }
    // motion driver seam: the keep hook, not the re-arm hook
    loaded = Fresh(path) && loaded;
    {
        Ticks(5);
        Feeds(StandFeed(), 60);
        MotionHooks h{};
        h.armed = &SeamArmed;
#ifndef UTPP_TEST_BASELINE // baseline build of this test against the previous host (no keep hook in the seam)
        h.armedKeep = &SeamKeep;
#endif
        SetMotionHooks(&h);
        g_seam = {};
        OnArmed(&g_rigB, grown.hashes, grown.parents);
        const SeamCount grownCalls = g_seam;
        g_seam = {};
        OnArmed(&g_rigC, grown.hashes, grown.parents); // same size: not grown
        const SeamCount resetCalls = g_seam;
        SetMotionHooks(nullptr);
        std::snprintf(buf, sizeof buf, "grown: keep %d armed %d; not grown: keep %d armed %d", grownCalls.keep, grownCalls.armed, resetCalls.keep,
                      resetCalls.armed);
        Check("T4s motion driver: a kept grown re-arm calls armedKeep (state kept), any other re-arm calls armed (re-entry as before)",
              grownCalls.keep == 1 && grownCalls.armed == 0 && resetCalls.keep == 0 && resetCalls.armed == 1, buf);
    }

    // ---------------------------------------------------------------- T5 re-arm negatives (reset as before)
    struct RNeg
    {
        const char* name;
        Rig rig;
    };
    std::vector<RNeg> negs;
    {
        Rig missing = Grown(26, "missing");
        const int32_t lf = Bone("LeftFoot"); // a mapped database bone renamed: the map fails
        missing.hashes[size_t(missing.newIndexOf[size_t(lf)])] = integ::CNameHash("utpp_test_not_a_foot");
        negs.push_back({"a database bone missing (map fails)", missing});
        Rig parent = Grown(26, "parent");
        const int32_t ll = Bone("LeftLeg");
        parent.parents[size_t(parent.newIndexOf[size_t(ll)])] = static_cast<int16_t>(parent.newIndexOf[size_t(hips)]); // LeftLeg under Hips
        negs.push_back({"a parent changed (map fails)", parent});
        Rig lost = Grown(26, "lost");
        lost.hashes.push_back(integ::CNameHash("utpp_test_more"));
        lost.parents.push_back(0);
        negs.push_back({"bigger but a bone of the old rig gone (not only grown)", lost});
    }
    for (const RNeg& n : negs)
    {
        loaded = Fresh(path) && loaded;
        Ticks(5);
        // the old rig: rig B (grown) for the "lost" case, so that its extra names are the ones that disappear
        const bool fromB = std::string(n.name).find("gone") != std::string::npos;
        if (fromB)
            OnArmed(&g_rigB, grown.hashes, grown.parents);
        Feeds(StandFeed(), 60);
        const float wBefore = W();
        OnArmed(&g_rigD, n.rig.hashes, n.rig.parents);
        Check(std::string("T5 re-arm negative: ") + n.name + " -> weight reset to 0 at once (as before)", wBefore >= 0.999f && W() <= 0.0f,
              std::to_string(wBefore) + " -> " + std::to_string(W()));
    }
    loaded = Fresh(path) && loaded;
    {
        Ticks(5);
        Feeds(StandFeed(), 60);
        OnArmed(&g_rigE, g_hashes, g_parents); // another pointer, the same bones (did not grow)
        Check("T5 re-arm negative: same bones on another rig (did not grow) -> reset as before", W() <= 0.0f);
    }
    loaded = Fresh(path) && loaded;
    {
        Ticks(5);
        Feeds(StandFeed(), 60);
        SetLoadPose(false);
        OnArmed(&g_rigF, grown.hashes, grown.parents);
        Check("T5 re-arm negative: setting off -> a grown rig resets as before", W() <= 0.0f);
        SetLoadPose(true);
    }

    // ---------------------------------------------------------------- T6 disarm
    loaded = Fresh(path) && loaded;
    {
        Ticks(30);
        const bool shown = W() >= 0.999f;
        utpp::g_hot.armed.store(false);
        OnDisarmed();
        float maxW = 0.0f;
        Ticks(30, 1, nullptr, &maxW);
        const bool none = maxW <= 0.0f && Field(Status(), "boot") == "off";
        OnArmed(&g_rigA, g_hashes, g_parents);
        utpp::g_hot.armed.store(true);
        Ticks(10);
        Check("T6 disarm: weight 0 and no boot pose until the next arm; the next arm shows it again", shown && none && W() >= 0.999f);
    }

    // ---------------------------------------------------------------- T7 T-pose watchdog (diagnostic counter)
    loaded = Fresh(path) && loaded;
    {
        SetLoadPose(false);
        const uint64_t e0 = TposeRiskEpisodes();
        Ticks(30, 1); // third person, no pose, no feed: 0.5 s
        const uint64_t e1 = TposeRiskEpisodes();
        Ticks(30, 1);
        const uint64_t e2 = TposeRiskEpisodes();
        SetLoadPose(true);
        loaded = Fresh(path) && loaded;
        const uint64_t e3 = TposeRiskEpisodes();
        Ticks(60, 5); // off foot reported by the camera: a release, not a risk
        Ticks(60, 1); // boot pose shown
        const uint64_t e4 = TposeRiskEpisodes();
        std::snprintf(buf, sizeof buf, "episodes %llu -> %llu -> %llu, release/boot %llu -> %llu", (unsigned long long)e0, (unsigned long long)e1,
                      (unsigned long long)e2, (unsigned long long)e3, (unsigned long long)e4);
        Check("T7 watchdog: no MM pose in third person for > 0.3 s outside release states = one episode (not one per tick); off foot "
              "and a shown boot pose count none",
              e1 == e0 + 1 && e2 == e1 && e4 == e3, buf);
    }

    // the watchdog also sees a snapshot that still carries weight 1 but is older than the writers accept (stale = the game pose)
    loaded = Fresh(path) && loaded;
    {
        Ticks(30);
        const uint64_t e0 = TposeRiskEpisodes();
        Ticks(84, 3); // the permission stays, the heartbeat stops: valid 0.5 s more, then the boot pose pauses (its snapshot goes stale
                      // after 0.5 s, the window ends after 1 s of pause)
        const uint64_t e1 = TposeRiskEpisodes();
        std::snprintf(buf, sizeof buf, "episodes %llu -> %llu, w %.3f, snapshot age %.2f s", (unsigned long long)e0, (unsigned long long)e1, W(),
                      static_cast<double>(g_t - Snap().publishTicks) / static_cast<double>(g_freq));
        Check("T7s watchdog: a published weight-1 snapshot older than the writers accept counts as no pose (one episode)", e1 == e0 + 1 && W() >= 0.999f,
              buf);
    }

    // ---------------------------------------------------------------- T8 vehicle flow: a re-arm inside the exit window opens no boot window
    loaded = Fresh(path) && loaded;
    {
        Ticks(5);
        Feeds(StandFeed(), 30);
        FeedInput ride = StandFeed();
        ride.psmBlock = integ::kPsmVehicle;
        Feeds(ride, 10);
        Feeds(StandFeed(), 1); // the vehicle bit fell: the exit window opens
        static int rigOther = 0;
        OnArmed(&rigOther, g_hashes, g_parents); // another rig inside the exit window: reset as before
        const std::string boot = Field(Status(), "boot");
        Step(0.3); // the exit feeds pause (landing state): stale
        float maxW = 0.0f;
        Ticks(30, 1, nullptr, &maxW);
        std::snprintf(buf, sizeof buf, "boot after the re-arm %s, max w over 30 stale ticks with permission + heartbeat %.3f", boot.c_str(), maxW);
        Check("T8 re-arm with another rig inside the vehicle exit window: no boot window (no stand idle over the exit, the exit state "
              "is not reset by a seed)",
              boot == "off" && maxW <= 0.0f, buf);
    }

    // ---------------------------------------------------------------- T8b a save loaded out of a ride: no vehicle history for the next player
    loaded = Fresh(path) && loaded;
    {
        Ticks(5);
        Feeds(StandFeed(), 30);
        FeedInput ride = StandFeed();
        ride.psmBlock = integ::kPsmVehicle;
        for (int i = 0; i < 30; ++i) // third-person ride under the vehicle hold
        {
            Feeds(ride, 1);
            DeniedFrame(&g_rigA, g_hashes.size());
        }
        static int rigNext = 0;
        Load(&rigNext, g_hashes, g_parents, 8.0);
        Ticks(60);
        const float wBoot = W();
        float minW = 2.0f;
        Feeds(StandFeed(), 10, &minW);
        const std::string window = Field(Status(), "exitWindow");
        std::snprintf(buf, sizeof buf, "boot w %.3f, min w over the first 10 feeds %.3f, exit window %s", wBoot, minW, window.c_str());
        Check("T8b a save on foot loaded out of a third-person ride: the first feeds continue the load pose at full weight (no exit edge, no exit "
              "window of the old ride)",
              wBoot >= 0.999f && minW >= 0.999f && !window.empty() && std::atof(window.c_str()) == 0.0, buf);
    }

    // ---------------------------------------------------------------- T8c the player's rig is replaced after the ride began (a save loaded in a vehicle)
    loaded = Fresh(path) && loaded;
    {
        const Rig full = Grown(26, "ride");
        const auto& k = utpp::mm::vehtrans::g_counters;
        Ticks(5);
        Feeds(StandFeed(), 30);
        FeedInput ride = StandFeed();
        ride.psmBlock = integ::kPsmVehicle;
        Feeds(ride, 3);
        static int rigFull = 0;
        OnArmed(&rigFull, full.hashes, full.parents);
        const uint64_t caps0 = k.captures.load(), skips0 = k.popSkipRig.load(), handed0 = k.exitsHanded.load(), mounts0 = k.mounts.load();
        for (int i = 0; i < 20; ++i)
        {
            Feeds(ride, 1);
            DeniedFrame(&rigFull, full.hashes.size());
        }
        const uint64_t caps = k.captures.load() - caps0, skips = k.popSkipRig.load() - skips0, mounts = k.mounts.load() - mounts0;
        Feeds(StandFeed(), 1);
        const uint64_t handed = k.exitsHanded.load() - handed0;
        std::snprintf(buf, sizeof buf, "captures %llu, frames the pop filter skipped %llu, new mount transitions %llu, exits handed in %llu, w on the exit feed %.3f",
                      (unsigned long long)caps, (unsigned long long)skips, (unsigned long long)mounts, (unsigned long long)handed, W());
        Check("T8c another rig armed inside a ride: the ride capture and the pop filter run on it (no new mount transition) and the exit is handed in from "
              "the capture",
              caps == 20 && skips == 0 && mounts == 0 && handed == 1 && W() >= 0.999f, buf);
        const bool pinned = utpp::mm::vehtrans::ExitHoldActive();
        FeedInput fpp = StandFeed();
        fpp.tppActive = false;
        Feeds(fpp, 1);
        Check("T8d the exit pose is pinned until the permission returns, a switch to first person ends it at once",
              pinned && !utpp::mm::vehtrans::ExitHoldActive());
    }

    // ---------------------------------------------------------------- T9 first feed with the script TPP flag still off
    loaded = Fresh(path) && loaded;
    {
        Ticks(30);
        FeedInput in = StandFeed();
        in.tppActive = false;
        Step();
        Permission(); // the camera still writes the third-person view
        Feed(in);
        const float w0 = W();
        std::snprintf(buf, sizeof buf, "w on that feed %.3f", w0);
        Check("T9 first feed with a stale script TPP flag while the camera writes third person: the boot pose is not cut at once (the "
              "TPP gate fades it as it always did)",
              w0 > 0.5f, buf);
    }

    // ---------------------------------------------------------------- T10 arms-only T-pose path: aim with empty hands on the first feeds
    loaded = Fresh(path) && loaded;
    {
        SetUpperMaskStates(7); // stale states of a session with a weapon (melee | aim | exit)
        Ticks(30);
        FeedInput in = StandFeed();
        // PSM UpperBody Aim (field = state + 1 in bits 13..15), weapon state known, nothing drawn
        in.psmBlock = (uint32_t(integ::kPsmUpperBodyAim + 1) << integ::kPsmUpperShift) | integ::kPsmWeaponKnown;
        float minUpper = 2.0f, minW = 2.0f;
        for (int i = 0; i < 30; ++i)
        {
            Step();
            Feed(in);
            minUpper = std::min(minUpper, Snap().upperScale);
            minW = std::min(minW, W());
        }
        std::snprintf(buf, sizeof buf, "min upperScale %.3f, min w %.3f, last upperScale %.3f, last w %.3f", minUpper, minW,
                      Snap().upperScale, W());
        Check("T10 right-click aim with empty hands on the first feeds (mask states still with aim): the upper body stays on the MM pose "
              "(upperScale 1, no arms-only T-pose)",
              minUpper >= 0.999f && minW >= 0.999f, buf);
        SetUpperMaskStates(7);
    }

    // ---------------------------------------------------------------- T11 matcher re-initialised while the boot pose is shown
    // (settings apply at a load: SetEnabled(true) again, SetTransitionCost, SetTagFilter): the boot pose keeps being republished on
    // the standing idle (re-seeded), it never freezes into a stale snapshot (= the game T-pose for the FK writers)
    struct Reinit
    {
        const char* name;
        int kind;
    };
    for (const std::string& db : {path, argc >= 3 ? std::string(argv[2]) : std::string()})
    {
        if (db.empty())
            continue;
        for (const Reinit& r : {Reinit{"SetEnabled(true) again", 0}, Reinit{"SetTransitionCost", 1}, Reinit{"SetTagFilter(\"\")", 2}})
        {
            loaded = Fresh(db) && loaded;
            Ticks(30);
            const uint64_t seq0 = Snap().sequence;
            integ::PoseSnapshot prev = Snap();
            if (r.kind == 0)
                SetEnabled(true);
            else if (r.kind == 1)
                SetTransitionCost(0.15f);
            else
                SetTagFilter("");
            float minW = 2.0f;
            double maxStep = 0.0;
            for (int i = 0; i < 30; ++i)
            {
                Ticks(1, 1, &minW);
                const integ::PoseSnapshot cur = Snap();
                maxStep = std::max(maxStep, MaxStepDeg(prev, cur));
                prev = cur;
            }
            const std::string clip = Field(Status(), "clip");
            std::snprintf(buf, sizeof buf, "%s: sequence +%llu over 30 ticks, min w %.3f, clip %s, largest per-tick step %.1f deg, boot=%s",
                          db == path ? "subset db" : "full db", static_cast<unsigned long long>(Snap().sequence - seq0), minW, clip.c_str(),
                          maxStep, Field(Status(), "boot").c_str());
            Check(std::string("T11 boot pose shown, then ") + r.name + " (matcher re-initialised): still republished every tick at full "
                      "weight on the standing idle, no per-tick step above 10 deg",
                  Snap().sequence >= seq0 + 30 && minW >= 0.999f && clip.find("Stand_Idle") != std::string::npos && maxStep <= 10.0 &&
                      Field(Status(), "boot") == "shown",
                  buf);
        }
    }

    // ---------------------------------------------------------------- T12 pause menu / photo mode during the boot pose: the sim clock
    // stands still and the camera revokes the permission and its heartbeat. Neither the cap nor the 1 s denial may run on wall time.
    {
        static double s_sim = 0.0;
        static bool s_simOk = true;
        SetSimClock([](double& aS) {
            aS = s_sim;
            return s_simOk;
        });
        const auto run = [&](int aN, bool aSimRuns, int aBeat, float* aMinW = nullptr) {
            for (int i = 0; i < aN; ++i)
            {
                if (aSimRuns)
                    s_sim += 1.0 / 60.0;
                Ticks(1, aBeat, aMinW);
            }
        };
        loaded = Fresh(path) && loaded;
        run(30, true, 1);
        const bool shown = W() >= 0.999f && Field(Status(), "boot") == "shown";
        run(30 * 60, false, 0); // 30 s in the pause menu: sim frozen, no permission, no heartbeat
        const std::string inMenu = Field(Status(), "boot");
        float minW = 2.0f;
        run(10, true, 1);
        run(30, true, 1, &minW); // back in the game
        std::snprintf(buf, sizeof buf, "shown %d, after 30 s of pause boot=%s, after the pause boot=%s min w over 30 ticks %.3f", shown ? 1 : 0,
                      inMenu.c_str(), Field(Status(), "boot").c_str(), minW);
        Check("T12 30 s in a pause menu right after the load (sim clock frozen, no permission / heartbeat): the boot window survives and "
              "the standing idle is shown again at full weight after the menu",
              shown && inMenu == "shown" && Field(Status(), "boot") == "shown" && minW >= 0.999f, buf);
        // a frozen sim with the permission still written (photo mode style): 30 s do not count towards the cap; 21 s of running sim do
        loaded = Fresh(path) && loaded;
        run(30, true, 1);
        run(30 * 60, false, 1);
        const std::string frozen = Field(Status(), "boot");
        const float wFrozen = W();
        run(15 * 60, true, 1);
        const bool at15 = W() >= 0.999f;
        run(6 * 60, true, 1);
        std::snprintf(buf, sizeof buf, "after 30 s frozen boot=%s w %.3f, 15 s running w %d, 21 s running boot=%s w %.3f", frozen.c_str(), wFrozen,
                      at15 ? 1 : 0, Field(Status(), "boot").c_str(), W());
        Check("T12 the cap counts game (sim) time while the boot pose is shown: 30 s frozen do not end it, 21 s of game time do",
              frozen == "shown" && wFrozen >= 0.999f && at15 && Field(Status(), "boot") == "off" && W() <= 0.0f, buf);
        // two stalled frames (no Tick for 1.5 s each, the sim clock advanced one frame each) without permission / heartbeat: two frames
        // of game time are not a second of third person off
        loaded = Fresh(path) && loaded;
        run(30, true, 1);
        for (int i = 0; i < 2; ++i)
        {
            s_sim += 1.0 / 60.0;
            Step(1.5);
            Tick();
        }
        const std::string afterStall = Field(Status(), "boot");
        run(10, true, 1);
        Check("T12 two 1.5 s frame stalls with denied ticks do not end the boot window (it continues at full weight)",
              afterStall == "shown" && Field(Status(), "boot") == "shown" && W() >= 0.999f, afterStall + " / " + Field(Status(), "boot"));
        SetSimClock(nullptr);
    }

    // ---------------------------------------------------------------- T1f the shipped (full) database: its first idle is a crouch
    // idle (the matcher's own start state) - the seed must still stand; a crouching heartbeat seeds the crouch idle
    if (argc >= 3)
    {
        const std::string full = argv[2];
        loaded = Fresh(full) && loaded;
        Ticks(20, 1);
        const std::string stand = Field(Status(), "clip");
        const double drop = HandDrop(Snap());
        const float wStand = W();
        loaded = Fresh(full) && loaded;
        Ticks(20, 2);
        const std::string crouch = Field(Status(), "clip");
        std::snprintf(buf, sizeof buf, "stand: %s w %.3f handDrop %.2f; crouch: %s w %.3f", stand.c_str(), wStand, drop, crouch.c_str(), W());
        Check("T1f full database: standing heartbeat -> the standing idle (not its first idle, a crouch), crouching heartbeat -> "
              "the crouch idle, both at full weight",
              loaded && wStand >= 0.999f && stand.find("Stand_Idle") != std::string::npos && drop > 0.3 && W() >= 0.999f &&
                  crouch.find("Crouch_Idle") != std::string::npos,
              buf);
    }
    else
        std::printf("[INFO] T1f skipped (no full database argument)\n");

    TestSetQpcTicks(-1);
    std::printf("%s: %d passed, %d failed\n", g_fail ? "FAIL" : "OK", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

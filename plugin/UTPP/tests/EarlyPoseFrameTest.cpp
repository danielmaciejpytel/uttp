// One whole frame of each pose owner through the real hooks, at unit level: the main mapping job (MappingDetour -> early write of the
// Mapping owner), a deformer mapping job (native helper copies), then the FK call (FkDetour -> FK-side layers -> skin helper Evaluate).
// The game is replaced by fake rig / mapping / descriptor memory and fake original functions; the bone data is the recorded woman fixture
// (Build/test-data/body_helper_woman) with its approved helper bundle.
// Every frame kind runs under the Mapping owner and, as the control, under the FK owner; the skin helper recompute must see the same
// core writers (coverage row), take the same route and leave the same records under both owners:
//   normal locomotion, vehicle transition (weight 0), vault episode (window open, live motion write), reload with the contact solve (authored Pistol2H clip and
//   rifle game clip), a frame whose main job is not admitted, a frame without a main job, and a main job on another worker thread.
// Last, both hooks get an unreadable output descriptor: the pose latch must close and the first-fault record must be published.
// usage: EarlyPoseFrameTest <woman helper fixture dir>
#include "BodyHeightSliders.hpp"
#include "../src/BodyHelperRuntime.hpp"
#include "../src/BodyLengthsRuntime.hpp"
#include "../src/BodyShapeRuntime.hpp"
#include "../src/EarlyPoseRuntime.hpp"
#include "../src/FaultReport.hpp"
#include "../src/FkHook.hpp"
#include "../src/PoseHook.hpp"
#include "../src/State.hpp"
#include "../src/mm/BodyDeformerTrace.hpp"
#include "../src/mm/BodyHeightRuntime.hpp"
#include "../src/mm/CoreWriteRecord.hpp"
#include "../src/mm/GameIntegration.hpp"
#include "../src/mm/AimOffsetRuntime.hpp"
#include "../src/mm/HeadLookRuntime.hpp"
#include "../src/mm/MeleeAimRuntime.hpp"
#include "../src/mm/NativeReloadContactsRuntime.hpp"
#include "../src/mm/RigLengthGuard.hpp"
#include "../src/mm/VaultTorso.hpp"
#include "../src/mm/VehicleTransition.hpp"
#include "../src/ragdoll/RagdollEpisode.hpp"
#include "../src/ragdoll/RagdollSlotProbe.hpp"

#include <Windows.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

// The ragdoll slot probe needs the game; its two FK-side entry points are inert here (no ragdoll episode runs in this test).
namespace utpp::ragdollslot
{
ragdoll::RdKeep& Keep() { static ragdoll::RdKeep keep; return keep; }
void OnPlayerFk(const uint8_t*, void*, int64_t) {}
} // namespace utpp::ragdollslot

// The performance counter of this whole program, hooks included: it goes on by one tick per reading and by the time the test waits, so a
// picture comes at its set time however busy the machine is. The definition of the import slot takes the place of the system's.
std::atomic<int64_t> g_counter{1'000'000'000};
BOOL WINAPI ReadCounter(LARGE_INTEGER* aOut) { aOut->QuadPart = g_counter.fetch_add(1) + 1; return TRUE; }
extern "C" decltype(&ReadCounter) __imp_QueryPerformanceCounter = &ReadCounter;

using namespace utpp;
namespace fs = std::filesystem;
namespace br = utpp::bodyhelperruntime;
namespace cw = utpp::mm::corewrite;
namespace er = utpp::earlyruntime;
namespace vt = utpp::mm::vehtrans;
namespace rcr = utpp::mm::reload_contacts_runtime;

namespace
{
int g_checks = 0, g_failures = 0;
void check(bool ok, const std::string& label)
{
    ++g_checks;
    if (!ok) { ++g_failures; std::printf("FAIL %s\n", label.c_str()); }
}
int64_t Now() { LARGE_INTEGER q{}; QueryPerformanceCounter(&q); return q.QuadPart; }
int64_t Hz() { LARGE_INTEGER q{}; QueryPerformanceFrequency(&q); return q.QuadPart; }
void WaitMs(double aMs) { g_counter.fetch_add(int64_t(aMs * double(Hz()) / 1e3)); }
double RealUs() { return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now().time_since_epoch()).count(); } // for costs

// ---- fixture: recorded merged woman rig (names, parents) + one recorded frame (12 floats per bone) + the helper bundle files
struct Fixture
{
    std::vector<uint64_t> names; std::vector<int16_t> parents; std::vector<float> bones;
    std::string program, binding;
};
std::string ReadAll(const fs::path& p) { std::ifstream i(p, std::ios::binary); std::ostringstream o; o << i.rdbuf(); return o.str(); }
bool LoadFixture(const std::string& dir, Fixture& fx)
{
    std::ifstream in(dir + "/frames.txt");
    if (!in) return false;
    std::string tag, label; uint32_t rig = 0, count = 0; int version = 0;
    in >> tag >> version >> tag >> rig;
    fx.names.resize(rig); fx.parents.resize(rig); fx.bones.assign(size_t(rig) * 12, 0.f);
    for (uint32_t i = 0; i < rig; ++i)
    {
        uint32_t idx = 0; std::string hash, name; int parent = 0;
        in >> tag >> idx >> hash >> parent >> name;
        fx.names[i] = std::strtoull(hash.c_str(), nullptr, 16); fx.parents[i] = int16_t(parent);
    }
    bool take = false;
    while (in >> tag)
    {
        if (tag == "FRAME") { in >> label >> count; take = label == "stand_armed.s1"; }
        else if (tag == "R")
        {
            uint32_t idx = 0; in >> idx; float v[12];
            for (auto& x : v) in >> x;
            if (take && idx < rig) std::memcpy(&fx.bones[size_t(idx) * 12], v, sizeof v);
        }
    }
    fx.program = ReadAll(fs::path(dir) / "program.ir"); fx.binding = ReadAll(fs::path(dir) / "binding.dat");
    return !fx.program.empty() && !fx.binding.empty();
}

// ---- fake game memory (only the fields the hooks read: see PoseHook.cpp / FkHook.cpp / State.hpp)
struct NameArray { const uint64_t* entries; uint32_t capacity; uint32_t size; }; // DynArray<CName> layout
void PutNames(uint8_t* aBase, size_t aOff, const std::vector<uint64_t>& aNames)
{
    const NameArray a{aNames.data(), uint32_t(aNames.size()), uint32_t(aNames.size())};
    std::memcpy(aBase + aOff, &a, sizeof a);
}
template <class T> void Put(uint8_t* aBase, size_t aOff, T aValue) { std::memcpy(aBase + aOff, &aValue, sizeof aValue); }

alignas(16) uint8_t g_metaRig[0x40]{};   // merged rig: names @0x20 (the player rig pointer of the hooks)
alignas(16) uint8_t g_desc[0x40]{};      // output descriptor: bones @0x00, count @0x0C, tag @0x18
constexpr uint64_t kTag = 0xABCDEF01ull;
std::vector<float> g_bones;              // the descriptor's bone buffer
Fixture g_fx;

// One mapping job of the frame: a source rig (names @0x50), a pair table (pairs @0x40, per-LOD counts @0x50), the context (table @0x30,
// descriptor @0x38), the graph (source rig @0x40; the test keeps its job pointer @0x00) and the source pose (bones @0x30).
struct Job
{
    std::vector<uint64_t> names; std::vector<uint32_t> pairs; std::vector<float> source;
    uint8_t rig[0x60]{}; uint8_t table[0x60]{}; uint8_t context[0x40]{}; uint8_t graph[0x48]{}; uint8_t sourceDesc[0x40]{};
    uint16_t counts[8]{};
    void Wire()
    {
        PutNames(rig, 0x50, names);
        Put<const uint32_t*>(table, 0x40, pairs.data());
        for (auto& c : counts) c = uint16_t(pairs.size() / 2);
        Put<const uint16_t*>(table, 0x50, counts);
        Put<const uint8_t*>(context, 0x30, table);
        Put<uint8_t*>(context, 0x38, g_desc);
        Put<Job*>(graph, 0x00, this);
        Put<const uint8_t*>(graph, 0x40, rig);
        Put<const float*>(sourceDesc, 0x30, source.data());
    }
};
// The game's merge: every pair copies the source record to the destination record.
void* FakeMapping(void* aGraph, void*, void*, unsigned int)
{
    Job* j = nullptr; std::memcpy(&j, aGraph, sizeof j);
    for (size_t i = 0; i + 1 < j->pairs.size(); i += 2)
        std::memcpy(&g_bones[size_t(j->pairs[i + 1]) * 12], &j->source[size_t(j->pairs[i]) * 12], 48);
    return nullptr;
}
uint64_t g_fkCalls = 0;
std::vector<float> g_atFk; // the records as the kinematics receive them
void* FakeFk(void*, void*) { ++g_fkCalls; g_atFk = g_bones; return nullptr; }
void RunJob(Job& aJob) { MappingDetour(aJob.graph, aJob.context, aJob.sourceDesc, 0); }

// ---- the motion pose: core bones of the merged rig (not helpers), the fixture pose with the left upper arm turned by 8 degrees
const char* const kCore[] = {"Hips", "Spine", "Spine1", "Spine2", "Spine3", "Neck", "Neck1", "Head", "LeftShoulder", "LeftArm",
                             "LeftForeArm", "LeftHand", "WeaponLeft", "RightShoulder", "RightArm", "RightForeArm", "RightHand",
                             "WeaponRight", "LeftUpLeg", "LeftLeg", "LeftFoot", "RightUpLeg", "RightLeg", "RightFoot"};
const char* const kAnchorsOnly[] = {"reference_joint", "LeftEye", "RightEye"}; // with WeaponLeft / WeaponRight above: the 5 main anchors
std::vector<uint32_t> g_coreDst;   // destination index per core bone
std::vector<int> g_coreParent;     // database parent per core bone (-1 = root of the subset)
std::vector<uint64_t> g_catalog;   // required helper catalog of the bundle (receipt + forbidden early names)
int32_t Find(uint64_t aHash)
{
    for (size_t i = 0; i < g_fx.names.size(); ++i) if (g_fx.names[i] == aHash) return int32_t(i);
    return -1;
}
void RotateZ(float* q, float deg)
{
    const float h = deg * 3.14159265f / 360.f; const float x = q[0], y = q[1], z = q[2], w = q[3];
    const float s = std::sin(h), c = std::cos(h);
    q[0] = c * x + s * y; q[1] = c * y - s * x; q[2] = c * z + s * w; q[3] = c * w - s * z;
}
int32_t g_body = 0; // the fixture's: 0 woman, 1 man
mm::integ::PoseSnapshot MotionPose(float aWeight, int64_t aTicks)
{
    mm::integ::PoseSnapshot s;
    s.weight = aWeight; s.numBones = uint32_t(g_coreDst.size()); s.firstBone = 0;
    s.source = mm::integ::kPoseSourceDriver; s.rig = reinterpret_cast<uint64_t>(g_metaRig); s.publishTicks = aTicks; s.sequence = 1;
    s.bodyType = g_body;
    for (uint32_t b = 0; b < mm::integ::kMaxMMBones; ++b) s.gameIndex[b] = -1;
    for (uint32_t b = 0; b < s.numBones; ++b)
    {
        const float* r = &g_fx.bones[size_t(g_coreDst[b]) * 12];
        float* d = &s.pose[size_t(b) * 7];
        d[0] = r[0]; d[1] = r[1]; d[2] = r[2]; d[3] = r[4]; d[4] = r[5]; d[5] = r[6]; d[6] = r[7];
        if (std::string(kCore[b]) == "LeftArm") RotateZ(d + 3, 8.f);
        s.gameIndex[b] = int32_t(g_coreDst[b]);
        if (b >= 2) s.upperBits[b >> 5] |= 1u << (b & 31u); // upper body = everything above Spine (arms, chest, head, weapons)
    }
    return s;
}

// ---- jobs: the main job (core + anchors, the game's pass-0 pose = the fixture) and the deformer job (native helper copies)
Job g_main, g_helper;
bool BuildJobs()
{
    for (const char* n : kCore)
    {
        const int32_t d = Find(mm::integ::CNameHash(n));
        if (d < 0) { std::printf("core bone %s not in the fixture rig\n", n); return false; }
        g_main.names.push_back(mm::integ::CNameHash(n)); g_coreDst.push_back(uint32_t(d));
    }
    for (const char* n : kAnchorsOnly)
    {
        if (Find(mm::integ::CNameHash(n)) < 0) { std::printf("anchor %s not in the fixture rig\n", n); return false; }
        g_main.names.push_back(mm::integ::CNameHash(n));
    }
    for (size_t i = 0; i < g_main.names.size(); ++i)
    {
        const int32_t d = Find(g_main.names[i]);
        g_main.pairs.push_back(uint32_t(i)); g_main.pairs.push_back(uint32_t(d));
        g_main.source.insert(g_main.source.end(), &g_fx.bones[size_t(d) * 12], &g_fx.bones[size_t(d) * 12] + 12);
    }
    for (size_t b = 0; b < g_coreDst.size(); ++b)
    {
        int p = g_fx.parents[g_coreDst[b]], found = -1;
        while (p >= 0 && found < 0)
        {
            for (size_t k = 0; k < b; ++k) if (int(g_coreDst[k]) == p) found = int(k);
            p = g_fx.parents[size_t(p)];
        }
        g_coreParent.push_back(found);
    }
    for (uint64_t h : g_catalog)
    {
        const int32_t d = Find(h);
        if (d < 0) { std::printf("catalog helper %016llx not in the rig\n", static_cast<unsigned long long>(h)); return false; }
        if (std::find(g_main.names.begin(), g_main.names.end(), h) != g_main.names.end())
        { std::printf("catalog helper %016llx is a core bone of the test\n", static_cast<unsigned long long>(h)); return false; }
        g_helper.pairs.push_back(uint32_t(g_helper.names.size())); g_helper.pairs.push_back(uint32_t(d));
        g_helper.names.push_back(h);
        g_helper.source.insert(g_helper.source.end(), &g_fx.bones[size_t(d) * 12], &g_fx.bones[size_t(d) * 12] + 12);
    }
    g_main.Wire(); g_helper.Wire();
    return true;
}

// ---- arming (disarmed -> owner -> receipt plan, helper plans, early policy -> armed), as the plugin does at arm time
// The owner goes through the plugin's arm-path choice (ArmOwnerForRig); aEarlyCatalog replaces the early helper catalog (nullptr = the
// bundle's catalog), aChoice receives the choice. True = everything armed and the requested owner took the rig.
er::ArmChoice g_lastChoice;
bool Arm(er::Owner aOwner, const fs::path& aWork, const std::vector<uint64_t>* aEarlyCatalog = nullptr)
{
    g_hot.armed.store(false);
    er::Disarm(); shadowcopy::Disarm();
    if (!er::SelectOwner(aOwner)) return false;
    g_bones = g_fx.bones;
    Put<float*>(g_desc, 0x00, g_bones.data()); Put<uint32_t>(g_desc, 0x0C, uint32_t(g_fx.names.size())); Put<uint64_t>(g_desc, 0x18, kTag);
    PutNames(g_metaRig, 0x20, g_fx.names);
    const uint64_t rig = reinterpret_cast<uint64_t>(g_metaRig);
    g_hot.playerDesc.store(reinterpret_cast<uint64_t>(g_desc)); g_hot.playerRig.store(rig);
    g_hot.playerBones.store(uint32_t(g_fx.names.size())); g_hot.trackA.store(kTag); g_hot.trackB.store(0);
    g_hot.matchMode.store(0); g_hot.fault.store(false); g_hot.mmActive.store(true);
    g_hot.perspectiveWriteMaxAge.store(Hz() * 30); g_hot.mmStaleTicks.store(0);
    bool ok = br::Load(aWork.wstring()) && br::ApplyEnabled();
    ok = posediag::PrepareCycleCensus(rig, g_fx.names, g_catalog) && ok;
    ok = br::PrepareArm(rig, g_fx.parents, g_fx.names, g_catalog) && ok;
    ok = er::ArmOwnerForRig(true, rig, uint32_t(g_fx.names.size()), kTag, 0, g_fx.names, aEarlyCatalog ? *aEarlyCatalog : g_catalog,
                            g_lastChoice) && ok;
    ok = ok && g_lastChoice.owner == aOwner && !g_lastChoice.fellBack;
    shadowcopy::Arm(rig, g_fx.names, g_fx.parents);
    mm::vaulttorso::rt::OnArmed(g_metaRig, g_fx.names, g_fx.parents);
    g_hot.armed.store(true);
    return ok;
}

// ---- one frame: the game pose, the motion pose, the main job (optional, optionally on another thread), the deformer job, the FK call
struct FrameSpec
{
    float weight = 1.f; bool mmActive = true; bool mainJob = true; bool mainOnOtherThread = false; bool rigMismatch = false;
    bool vault = false; int32_t overlay = 0; bool reloadEligible = false; bool authored = false;
    bool endTransitionBeforeFk = false; // the game thread ends the vehicle transition between the mapping jobs and the FK call
    bool firstPerson = false;           // the camera withdraws the third-person write window
    float longGun = 0.f, pistol = 0.f, twoHand = 0.f; // what the motion pose holds
    bool gameUpper = false;                           // the upper body is on the game pose
    float strike = 0.f;                               // weight of the melee aim tilt
    float upper = 1.f;                                // share of the motion pose on its arms
};
struct FrameOut
{
    uint32_t record = 0;                     // core write record the helper evaluation saw
    std::array<uint64_t, br::kWriterRows> rowCalls{};   // coverage delta per writer row (any outcome)
    std::array<uint64_t, size_t(br::Outcome::Count)> outcome{};   // coverage delta per outcome (all rows)
    std::vector<float> bones;
    uint64_t earlyApplied = 0, mmApplied = 0, rcOwnerOk = 0, rcCaptured = 0, rcFinish = 0;
    uint64_t legStages = 0; // runs of the leg stages (body height / ground feet; without a player transform each run counts as noSource)
};
FrameOut RunFrame(const FrameSpec& f)
{
    FrameOut out;
    g_bones = g_fx.bones; // the pose the game evaluates before the merge of this frame
    const auto cov0 = br::ReadCoverage();
    const auto e0 = er::ReadCounters();
    const uint64_t mm0 = g_hot.mmAppliedCalls.value.load(), rc0 = g_hot.rcOwnerOk.value.load(), cap0 = g_hot.rcCaptured.value.load(),
                   fin0 = g_hot.rcFinishWritten.value.load();
    const uint64_t stages0 = mm::bodyheight::rt::g_noSource.load();
    const int64_t t = Now();
    g_hot.mmActive.store(f.mmActive);
    g_hot.perspectiveWrite.Publish(!f.firstPerson, t);
    auto snap = MotionPose(f.weight, t);
    if (f.rigMismatch) snap.rig += 8;
    snap.traceOverlay = f.overlay; snap.reloadContactsEligible = f.reloadEligible; snap.reloadAuthoredClip = f.authored && f.reloadEligible;
    snap.reloadContactsWeight = f.reloadEligible ? 1.f : 0.f; snap.traceAction = 2;
    snap.longGunWeight = f.longGun; snap.pistolWeight = f.pistol; snap.twoHandWeight = f.twoHand;
    snap.upperScale = f.gameUpper ? 0.f : f.upper;
    snap.meleeAimWeight = f.strike;
    g_mmPose.Publish(snap);
    if (f.vault)
    {
        mm::vaulttorso::rt::g_foot.store(true); mm::vaulttorso::rt::g_weight.store(1.f); mm::vaulttorso::rt::g_pubTicks.store(t);
    }
    if (f.mainJob)
    {
        if (f.mainOnOtherThread) { std::thread worker([] { RunJob(g_main); }); worker.join(); }
        else RunJob(g_main);
    }
    RunJob(g_helper);
    if (f.endTransitionBeforeFk) vt::Abort();
    FkDetour(g_desc, g_metaRig);
    out.record = cw::Current();
    if (f.vault) { mm::vaulttorso::rt::g_weight.store(0.f); mm::vaulttorso::rt::g_foot.store(false); }
    const auto cov1 = br::ReadCoverage();
    for (size_t w = 0; w < br::kWriterRows; ++w)
        for (size_t o = 0; o < size_t(br::Outcome::Count); ++o)
        {
            const uint64_t d = cov1.byWriter[w][o] - cov0.byWriter[w][o];
            out.rowCalls[w] += d; out.outcome[o] += d;
        }
    out.legStages = mm::bodyheight::rt::g_noSource.load() - stages0;
    out.bones = g_bones;
    out.earlyApplied = er::ReadCounters().applied - e0.applied;
    out.mmApplied = g_hot.mmAppliedCalls.value.load() - mm0;
    out.rcOwnerOk = g_hot.rcOwnerOk.value.load() - rc0;
    out.rcCaptured = g_hot.rcCaptured.value.load() - cap0;
    out.rcFinish = g_hot.rcFinishWritten.value.load() - fin0;
    return out;
}
std::string Row(const FrameOut& o)
{
    std::string s;
    for (size_t w = 0; w < br::kWriterRows; ++w)
        if (o.rowCalls[w]) s += std::string(s.empty() ? "" : "+") + (w == br::kNoWriter ? "none" : cw::kWriterNames[w]);
    s += " ->";
    for (size_t k = 0; k < size_t(br::Outcome::Count); ++k)
        if (o.outcome[k]) s += std::string(" ") + br::kOutcomeNames[k];
    return s;
}
uint32_t Writers(const FrameOut& o) { return o.record & cw::kWriterMask; }
double MaxDiff(const std::vector<float>& a, const std::vector<float>& b)
{
    double m = 0;
    for (size_t i = 0; i < a.size() && i < b.size(); ++i) m = std::fmax(m, std::fabs(double(a[i]) - double(b[i])));
    return a.size() == b.size() ? m : 1e9;
}

// ---- the frame kinds, run in one sequence per owner (the same sequence for both)
struct Run
{
    FrameOut normal, normalAgain, notAdmitted, noMain, vehicleRef, vehicleWritten, vault, reloadAuthored, reloadRifle, otherThread,
             afterOtherThread, lateFk, noMainAfterSkip, vehicleEnded;
    bool reloadConfig = false;
};
Run RunAll(er::Owner aOwner, const fs::path& aWork)
{
    Run r;
    const std::string L = aOwner == er::Owner::Mapping ? "Mapping: " : "FK: ";
    check(Arm(aOwner, aWork), L + "arm (bundle, receipt plan, helper plans" + (aOwner == er::Owner::Mapping ? ", early policy)" : ")"));
    check(er::CurrentOwner() == aOwner, L + "owner selected");
    check(shadowcopy::Status() == shadowcopy::ArmStatus::Ready,
          L + "the recorded merged rig's shadow skeleton has the expected shape (" + shadowcopy::StatusName() + ")");
    r.normal = RunFrame({});
    r.normalAgain = RunFrame({});
    // the main job is there but not admitted (motion pose of another rig): nothing writes under either owner
    { FrameSpec f; f.rigMismatch = true; r.notAdmitted = RunFrame(f); }
    // no main job at all in this frame (after a written frame): nothing of the previous frame may be counted
    RunFrame({});
    { FrameSpec f; f.mainJob = false; r.noMain = RunFrame(f); }
    // a cycle whose jobs wrote but whose FK call is late (no new main job in between): the next FK call consumes that cycle's receipt,
    // so it carries that cycle's writers once; the FK call after it has none
    g_bones = g_fx.bones; g_mmPose.Publish(MotionPose(1.f, Now())); RunJob(g_main); RunJob(g_helper);
    { FrameSpec f; f.mainJob = false; r.lateFk = RunFrame(f); r.noMainAfterSkip = RunFrame(f); }
    // vehicle transition at motion weight 0, vehicle camera in third person: a reference frame (window open, nothing written), then a
    // frame the mount transition writes
    {
        vt::Abort();
        vt::SetBoneRoles(vt::BuildBoneRoles(uint32_t(g_coreDst.size()), 0, [](uint32_t b) { return std::string_view(kCore[b]); }));
        vt::SetVehicleCapture(true, reinterpret_cast<uint64_t>(g_metaRig));
        vt::SetMountTpp(true);
        FrameSpec f; f.weight = 0.f; f.mmActive = false;
        r.vehicleRef = RunFrame(f);
        const float p0[3] = {10.f, 20.f, 0.f}, p1[3] = {10.8f, 20.f, 0.f};
        const int64_t t0 = Now();
        vt::BeginMount(MotionPose(1.f, t0), p0, 30.f, t0);
        vt::UpdateWorld(p1, 100.f, t0);
        r.vehicleWritten = RunFrame(f);
        // the transition writes again and the game thread ends it before the FK call of that cycle
        { FrameSpec e = f; e.endTransitionBeforeFk = true; r.vehicleEnded = RunFrame(e); }
        vt::Abort(); vt::SetVehicleCapture(false, 0); vt::SetMountTpp(false);
    }
    // vault limiter episode running (weight 1, third person: the weight-0 writer window is open) while the motion pose is still written;
    // the standing fixture chest is above the floor, so the limiter itself corrects nothing (no vault writer bit on either owner)
    { FrameSpec f; f.vault = true; r.vault = RunFrame(f); }
    // reloads with the contact solve: the authored Pistol2H clip and a rifle game clip
    {
        rcr::Prepared p;
        r.reloadConfig = rcr::FillPrepared(p, reinterpret_cast<uint64_t>(g_metaRig), uint32_t(g_coreDst.size()),
                                           MotionPose(1.f, 0).gameIndex, [](uint32_t i) { return g_coreParent[i]; },
                                           [](uint32_t i) { return std::string_view(kCore[i]); });
        rcr::g_config.Publish(r.reloadConfig ? p : rcr::Prepared{});
        FrameSpec f; f.reloadEligible = true;
        f.overlay = int32_t(mm::ov::PoseOverlay::Pistol2H); f.authored = true; r.reloadAuthored = RunFrame(f);
        f.overlay = int32_t(mm::ov::PoseOverlay::Rifle); f.authored = false; r.reloadRifle = RunFrame(f);
        rcr::g_config.Publish(rcr::Prepared{});
    }
    // the main job on another worker thread than the FK call
    { FrameSpec f; f.mainOnOtherThread = true; r.otherThread = RunFrame(f); }
    r.afterOtherThread = RunFrame({});
    g_hot.armed.store(false);
    return r;
}

uint64_t Fnv(const std::vector<float>& aBones)
{
    uint64_t h = 0xcbf29ce484222325ull;
    const auto* b = reinterpret_cast<const uint8_t*>(aBones.data());
    for (size_t i = 0; i < aBones.size() * sizeof(float); ++i) { h ^= b[i]; h *= 0x100000001b3ull; }
    return h;
}
void Report(const char* aName, const FrameOut& m, const FrameOut& k)
{
    std::printf("  %-18s Mapping: writers 0x%02x %-28s | FK: writers 0x%02x %-28s record 0x%08x bones %016llx\n", aName, Writers(m),
                Row(m).c_str(), Writers(k), Row(k).c_str(), k.record, static_cast<unsigned long long>(Fnv(k.bones)));
}
double MaxDiffMain(const std::vector<float>& a, const std::vector<float>& b);
// The helper evaluation of the Mapping frame saw the writers of the FK frame and ended with the same outcome.
void Same(const char* aName, const FrameOut& m, const FrameOut& k, bool aBones)
{
    const std::string L = std::string(aName) + ": ";
    check(Writers(m) == Writers(k), L + "the helper evaluation sees the same core writers under both owners");
    check(m.rowCalls == k.rowCalls && m.outcome == k.outcome, L + "same coverage row and outcome under both owners (" + Row(m) + " vs " + Row(k) + ")");
    if (aBones)
        check(MaxDiffMain(m.bones, k.bones) < 1e-6, L + "the frame leaves the same records under both owners, shadow skeleton apart (max diff " +
              std::to_string(MaxDiffMain(m.bones, k.bones)) + ")");
}

// ---- shadow skeleton: the fixture rig with the game's 26 shadow bones appended, parents as in the game's shadow rig (shadow_X under
// shadow_(parent of X), shadow_Hips under the hips' parent, shadow_ToeBase under shadow_Foot)
constexpr const char* kShadowMain[24] = {
    "Hips", "Spine", "Spine1", "Spine2", "Spine3", "LeftUpLeg", "RightUpLeg", "LeftLeg", "RightLeg", "LeftFoot", "RightFoot",
    "LeftShoulder", "RightShoulder", "Neck", "Neck1", "Head", "LeftArm", "RightArm", "LeftForeArm", "RightForeArm", "LeftHand",
    "RightHand", "WeaponLeft", "WeaponRight"};
struct ShadowRig { std::vector<int32_t> main, shadow; int32_t toe[2]{}, heel[2]{}, shadowToe[2]{}; };
int32_t FindIn(const Fixture& fx, const std::string& aName)
{
    const uint64_t h = mm::integ::CNameHash(aName);
    for (size_t i = 0; i < fx.names.size(); ++i) if (fx.names[i] == h) return int32_t(i);
    return -1;
}
// The recorded merged rig carries the shadow skeleton (its records are not part of the recorded frame, so they start at 0).
bool FindShadow(const Fixture& fx, ShadowRig& s)
{
    for (const char* n : kShadowMain)
    {
        s.main.push_back(FindIn(fx, n)); s.shadow.push_back(FindIn(fx, std::string("shadow_") + n));
        if (s.main.back() < 0 || s.shadow.back() < 0) return false;
    }
    const char* sides[2] = {"Left", "Right"};
    for (int k = 0; k < 2; ++k)
    {
        s.toe[k] = FindIn(fx, std::string(sides[k]) + "ToeBase"); s.heel[k] = FindIn(fx, std::string(sides[k]) + "Heel");
        s.shadowToe[k] = FindIn(fx, std::string("shadow_") + sides[k] + "ToeBase");
        if (s.toe[k] < 0 || s.heel[k] < 0 || s.shadowToe[k] < 0) return false;
    }
    return true;
}
ShadowRig g_shadow;
// Place, rotation and scale of a bone in the model as the kinematics combine them, in double: p' = p + r (s * t), r' = r q, s' = s * scale.
struct Placed { double p[3]{}, q[4]{0, 0, 0, 1}, s[3]{1, 1, 1}; };
void TurnBy(const double* q, const double* v, double* o)
{
    const double tx = 2 * (q[1] * v[2] - q[2] * v[1]), ty = 2 * (q[2] * v[0] - q[0] * v[2]), tz = 2 * (q[0] * v[1] - q[1] * v[0]);
    o[0] = v[0] + q[3] * tx + q[1] * tz - q[2] * ty; o[1] = v[1] + q[3] * ty + q[2] * tx - q[0] * tz; o[2] = v[2] + q[3] * tz + q[0] * ty - q[1] * tx;
}
Placed Place(const std::vector<float>& aBones, int32_t aBone)
{
    std::vector<int32_t> way;
    for (int32_t b = aBone; b >= 0; b = g_fx.parents[size_t(b)]) way.push_back(b);
    Placed o;
    for (size_t i = way.size(); i-- > 0;)
    {
        const float* r = &aBones[size_t(way[i]) * 12];
        const double t[3] = {o.s[0] * r[0], o.s[1] * r[1], o.s[2] * r[2]}, b[4] = {r[4], r[5], r[6], r[7]};
        double v[3];
        TurnBy(o.q, t, v);
        for (int c = 0; c < 3; ++c) o.p[c] += v[c], o.s[c] *= r[8 + c];
        const double a[4] = {o.q[0], o.q[1], o.q[2], o.q[3]};
        o.q[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1]; o.q[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
        o.q[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3]; o.q[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
        const double n = std::sqrt(o.q[0] * o.q[0] + o.q[1] * o.q[1] + o.q[2] * o.q[2] + o.q[3] * o.q[3]);
        for (double& c : o.q) c /= n;
    }
    return o;
}
double Apart(const Placed& a, const Placed& b)
{
    return std::sqrt((a.p[0] - b.p[0]) * (a.p[0] - b.p[0]) + (a.p[1] - b.p[1]) * (a.p[1] - b.p[1]) + (a.p[2] - b.p[2]) * (a.p[2] - b.p[2]));
}
double BoneLength(const std::vector<float>& b, int32_t aBone)
{
    const float* r = &b[size_t(aBone) * 12];
    return std::sqrt(double(r[0]) * r[0] + double(r[1]) * r[1] + double(r[2]) * r[2]);
}
bool IsShadow(size_t aBone)
{
    if (std::find(g_shadow.shadow.begin(), g_shadow.shadow.end(), int32_t(aBone)) != g_shadow.shadow.end()) return true;
    return int32_t(aBone) == g_shadow.shadowToe[0] || int32_t(aBone) == g_shadow.shadowToe[1];
}
// Records outside the shadow skeleton. The test has no game shadow pass (it runs after the early owner's write in the game), so under
// the Mapping owner the shadow records keep their start values while the FK owner sets them; they are checked on their own.
double MaxDiffMain(const std::vector<float>& a, const std::vector<float>& b)
{
    if (a.size() != b.size()) return 1e9;
    double m = 0;
    for (size_t i = 0; i < a.size(); ++i)
        if (!IsShadow(i / 12)) m = std::fmax(m, std::fabs(double(a[i]) - double(b[i])));
    return m;
}
double RecordDiff(const std::vector<float>& a, int32_t ia, const std::vector<float>& b, int32_t ib)
{
    double m = 0;
    for (int c = 0; c < 12; ++c) m = std::fmax(m, std::fabs(double(a[size_t(ia) * 12 + c]) - double(b[size_t(ib) * 12 + c])));
    return m;
}
// local(Heel) * local(ToeBase) in double (translation, rotation, scale), compared with the shadow toe record
double ToeDiff(const std::vector<float>& b, int32_t aHeel, int32_t aToe, int32_t aShadowToe)
{
    const float* h = &b[size_t(aHeel) * 12]; const float* t = &b[size_t(aToe) * 12]; const float* s = &b[size_t(aShadowToe) * 12];
    const double hx = h[4], hy = h[5], hz = h[6], hw = h[7];
    const double v[3] = {double(h[8]) * t[0], double(h[9]) * t[1], double(h[10]) * t[2]};
    // rotate v by (hx, hy, hz, hw) through the rotation matrix
    const double r[3] = {
        (1 - 2 * (hy * hy + hz * hz)) * v[0] + 2 * (hx * hy - hz * hw) * v[1] + 2 * (hx * hz + hy * hw) * v[2],
        2 * (hx * hy + hz * hw) * v[0] + (1 - 2 * (hx * hx + hz * hz)) * v[1] + 2 * (hy * hz - hx * hw) * v[2],
        2 * (hx * hz - hy * hw) * v[0] + 2 * (hy * hz + hx * hw) * v[1] + (1 - 2 * (hx * hx + hy * hy)) * v[2]};
    const double tx = t[4], ty = t[5], tz = t[6], tw = t[7];
    const double q[4] = {hw * tx + hx * tw + hy * tz - hz * ty, hw * ty - hx * tz + hy * tw + hz * tx,
                         hw * tz + hx * ty - hy * tx + hz * tw, hw * tw - hx * tx - hy * ty - hz * tz};
    const double want[11] = {h[0] + r[0], h[1] + r[1], h[2] + r[2], double(t[3]), q[0], q[1], q[2], q[3],
                             double(h[8]) * t[8], double(h[9]) * t[9], double(h[10]) * t[10]};
    double m = 0;
    for (int c = 0; c < 11; ++c) m = std::fmax(m, std::fabs(want[c] - double(s[c])));
    return m;
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 2) { std::printf("usage: EarlyPoseFrameTest <helper fixture dir> [woman|man]\n"); return 2; }
    const std::string bodyName = argc > 2 ? argv[2] : "woman";
    g_body = bodyName == "man" ? 1 : 0;
    check(LoadFixture(argv[1], g_fx), bodyName + " fixture and bundle load");
    if (g_failures) return 1;
    const fs::path work = fs::temp_directory_path() / ("utpp_early_pose_frame_test_" + std::to_string(GetCurrentProcessId()));
    {
        std::error_code ec; fs::remove_all(work, ec);
        fs::create_directories(work / "skin_helpers" / bodyName);
        std::ofstream(work / "skin_helpers" / "mode.txt", std::ios::binary) << "APPLY\n";
        std::ofstream(work / "skin_helpers" / bodyName / "program.ir", std::ios::binary) << g_fx.program;
        std::ofstream(work / "skin_helpers" / bodyName / "binding.dat", std::ios::binary) << g_fx.binding;
    }
    check(br::Load(work.wstring()) && br::ApplyEnabled(), "APPLY bundle loads");
    // The plugin's default: the built-in early stage catalog is the receipt catalog and the early policy; it holds every helper the
    // bundle owns (the bundle's own catalog only applies under the off switch).
    {
        const auto bundle = br::RequiredCatalog();
        const auto builtin = er::BuiltinHelperCatalog();
        bool covers = !bundle.empty();
        for (uint64_t h : bundle) covers = covers && std::find(builtin.begin(), builtin.end(), h) != builtin.end();
        check(covers, "the built-in early stage catalog holds every helper of the bundle (" + std::to_string(bundle.size()) + " of " +
                      std::to_string(builtin.size()) + ")");
        g_catalog.assign(builtin.begin(), builtin.end());
    }
    check(!g_catalog.empty() && BuildJobs(), "jobs built from the fixture rig");
    check(FindShadow(g_fx, g_shadow), "the fixture rig holds the 24 shadow bones and both shadow toes");
    if (g_failures) return 1;
    *MappingOriginalSlot() = &FakeMapping;
    *FkOriginalSlot() = &FakeFk;
    std::printf("fixture rig %zu bones, %zu core bones, %zu required helpers\n", g_fx.names.size(), g_coreDst.size(), g_catalog.size());

    const Run m = RunAll(er::Owner::Mapping, work);
    const Run k = RunAll(er::Owner::FK, work);
    std::printf("frame kinds (core writers seen by the helper evaluation, coverage row -> outcome):\n");
    Report("normal", m.normal, k.normal); Report("normal again", m.normalAgain, k.normalAgain);
    Report("not admitted", m.notAdmitted, k.notAdmitted); Report("no main job", m.noMain, k.noMain);
    Report("vehicle reference", m.vehicleRef, k.vehicleRef); Report("vehicle written", m.vehicleWritten, k.vehicleWritten);
    Report("vehicle ended", m.vehicleEnded, k.vehicleEnded);
    Report("vault", m.vault, k.vault); Report("reload authored", m.reloadAuthored, k.reloadAuthored);
    Report("reload rifle", m.reloadRifle, k.reloadRifle); Report("other thread", m.otherThread, k.otherThread);
    Report("after other thread", m.afterOtherThread, k.afterOtherThread);
    Report("late FK", m.lateFk, k.lateFk);
    Report("FK after late FK", m.noMainAfterSkip, k.noMainAfterSkip);
    std::printf("reload config %d/%d; Mapping rcOwnerOk %llu/%llu captured %llu/%llu finish %llu/%llu; FK rcOwnerOk %llu/%llu\n",
                m.reloadConfig, k.reloadConfig, (unsigned long long)m.reloadAuthored.rcOwnerOk, (unsigned long long)m.reloadRifle.rcOwnerOk,
                (unsigned long long)m.reloadAuthored.rcCaptured, (unsigned long long)m.reloadRifle.rcCaptured,
                (unsigned long long)m.reloadAuthored.rcFinish, (unsigned long long)m.reloadRifle.rcFinish,
                (unsigned long long)k.reloadAuthored.rcOwnerOk, (unsigned long long)k.reloadRifle.rcOwnerOk);

    // normal locomotion frame: one early write under Mapping, one FK-side write under FK; the helpers are recomputed on the published path
    check(m.normal.earlyApplied == 1 && m.normal.mmApplied == 1 && k.normal.earlyApplied == 0 && k.normal.mmApplied == 1,
          "normal: exactly one motion write per frame (Mapping: early job, FK: FK call)");
    check(m.normal.legStages == 1 && k.normal.legStages == 1 && m.noMain.legStages == 0,
          "the leg stages run once per frame, with the main job only (Mapping " + std::to_string(m.normal.legStages) + ", FK " +
              std::to_string(k.normal.legStages) + ", no main job " + std::to_string(m.noMain.legStages) + ")");
    check(Writers(k.normal) == cw::Bit(cw::kDriver) && k.normal.outcome[size_t(br::Outcome::Committed)] == 1,
          "normal (FK control): driver writer, helpers committed");
    Same("normal", m.normal, k.normal, true);
    Same("normal again", m.normalAgain, k.normalAgain, true);
    check(MaxDiff(m.normal.bones, g_fx.bones) > 1e-4, "normal: the motion pose changed the records (the frame is not a no-op)");
    // frames without an admitted early write: no writer of an earlier frame may be counted
    check(Writers(m.notAdmitted) == 0 && Writers(k.notAdmitted) == 0, "not admitted: no core writer under either owner");
    Same("not admitted", m.notAdmitted, k.notAdmitted, true);
    check(Writers(m.noMain) == 0 && m.noMain.rowCalls[br::kNoWriter] == 1,
          "no main job (Mapping): no core writer of the previous frame leaks into this frame");
    check(Writers(k.noMain) == cw::Bit(cw::kDriver), "no main job (FK control): the FK call writes the motion pose");
    check(Writers(m.lateFk) == cw::Bit(cw::kDriver), "late FK call (Mapping): it consumes the pending cycle and its writer");
    check(Writers(m.noMainAfterSkip) == 0 && m.noMainAfterSkip.rowCalls[br::kNoWriter] == 1,
          "FK call after the late one (Mapping): the consumed cycle's writers are not counted again");
    // vehicle transition: the reference frame is measured, the written frame takes the weight-0 writer route on both owners
    Same("vehicle reference", m.vehicleRef, k.vehicleRef, false);
    check(k.vehicleWritten.record & cw::Bit(cw::kVehicleTransition), "vehicle written (FK control): the transition wrote core bones");
    Same("vehicle written", m.vehicleWritten, k.vehicleWritten, false);
    // Mapping only (the FK owner writes nothing once the transition has ended): the main job wrote the transition inside the window it
    // opened, so the helpers follow that write on the weight-0 route even though the window is closed by the time of the FK call
    check(Writers(k.vehicleEnded) == 0, "vehicle ended (FK control): nothing written after the end");
    check(Writers(m.vehicleEnded) == cw::Bit(cw::kVehicleTransition) && (m.vehicleEnded.record & cw::kZeroWindow) &&
          m.vehicleEnded.outcome[size_t(br::Outcome::Committed)] == 1,
          "vehicle ended (Mapping): the transition write of the main job is recomputed on the weight-0 route (" + Row(m.vehicleEnded) + ")");
    // vault with a live motion write: the published path on both owners
    check((k.vault.record & cw::kZeroWindow) && (k.vault.record & cw::Bit(cw::kDriver)), "vault (FK control): window open and the motion pose written");
    Same("vault", m.vault, k.vault, true);
    // reloads: the contact solve is admitted under Mapping only (authored and rifle game clip); the helpers see the motion writer on both
    check(m.reloadAuthored.rcOwnerOk == 1 && m.reloadRifle.rcOwnerOk == 1, "reload (Mapping): the contact solve admits the authored and the rifle clip");
    check(k.reloadAuthored.rcOwnerOk == 0, "reload (FK control): the authored clip is never corrected under FK");
    Same("reload authored", m.reloadAuthored, k.reloadAuthored, false);
    Same("reload rifle", m.reloadRifle, k.reloadRifle, false);
    // main job on another thread: the mapping-cycle receipt of the FK thread has no main job, so the helper evaluation is refused on
    // both owners (same outcome); under Mapping the writers travel with that receipt, so this call has none, and nothing of the other
    // thread's job reaches the next frame of this thread
    check(m.otherThread.earlyApplied == 1, "other thread (Mapping): the early job wrote");
    check(m.otherThread.outcome == k.otherThread.outcome && m.otherThread.outcome[size_t(br::Outcome::Receipt)] == 1,
          "other thread: the helper evaluation is refused on the receipt under both owners");
    check(Writers(m.otherThread) == 0 && m.otherThread.rowCalls[br::kNoWriter] == 1,
          "other thread (Mapping): no writer is credited to a call outside the job's cycle");
    Same("after other thread", m.afterOtherThread, k.afterOtherThread, true);

    // ---- health check of the Mapping owner (the periodic warning): quiet while jobs are admitted or the motion pose is legitimately
    // refused (weight 0, first person); reported when jobs arrive and none is admitted
    {
        er::Counters a{}, b{};
        b.calls = 10; b.notReady = 10;
        check(er::MappingStalled(a, b), "health: jobs without an admitted one are reported");
        b.applied = 1; check(!er::MappingStalled(a, b), "health: one admitted job is healthy");
        b.applied = 0; b.poseRejected = 1; check(!er::MappingStalled(a, b), "health: a pose rejection (weight 0 / stale) stays quiet");
        b.poseRejected = 0; b.perspectiveRejected = 1; check(!er::MappingStalled(a, b), "health: a first-person rejection stays quiet");
        check(!er::MappingStalled(a, a), "health: no jobs, nothing to report");
        check(Arm(er::Owner::Mapping, work), "health: Mapping armed");
        const auto c0 = er::ReadCounters(); RunFrame({});
        const auto c1 = er::ReadCounters(); { FrameSpec f; f.weight = 0.f; RunFrame(f); }
        const auto c2 = er::ReadCounters(); { FrameSpec f; f.firstPerson = true; RunFrame(f); }
        const auto c3 = er::ReadCounters();
        er::Disarm(); RunFrame({}); // the policy is gone while armed: every job is refused as not ready
        const auto c4 = er::ReadCounters();
        check(!er::MappingStalled(c0, c1) && c1.applied == c0.applied + 1, "health: a written frame is healthy");
        check(!er::MappingStalled(c1, c2), "health: a weight-0 frame stays quiet");
        check(!er::MappingStalled(c2, c3), "health: a first-person frame stays quiet");
        check(er::MappingStalled(c3, c4) && c4.notReady > c3.notReady, "health: a frame whose job is no longer admitted is reported");
        g_hot.armed.store(false);
    }

    // ---- early arm step not ready for a rig (a catalog helper missing from the rig): the FK owner takes that rig and writes the pose;
    // the next ready rig returns to the early owner
    {
        const uint64_t rig = reinterpret_cast<uint64_t>(g_metaRig);
        std::vector<uint64_t> wide = g_catalog;
        wide.push_back(mm::integ::CNameHash("utpp_test_bone_absent_from_rig"));
        Arm(er::Owner::Mapping, work, &wide);
        check(g_lastChoice.fellBack && g_lastChoice.owner == er::Owner::FK && g_lastChoice.missingHelpers == 1 &&
              g_lastChoice.missingAnchors == 0, "fallback: a missing helper hands the rig to the FK owner (1 helper missing)");
        check(er::CurrentOwner() == er::Owner::FK && er::RequestedOwner() == er::Owner::Mapping,
              "fallback: FK writes this rig, the early owner stays requested");
        const FrameOut f1 = RunFrame({});
        check(f1.earlyApplied == 0 && f1.mmApplied == 1 && Writers(f1) == cw::Bit(cw::kDriver) && MaxDiff(f1.bones, g_fx.bones) > 1e-4,
              "fallback: the FK call writes the motion pose (no silent loss)");
        er::ArmChoice refused;
        check(!er::ArmOwnerForRig(true, rig, uint32_t(g_fx.names.size()), kTag, 0, g_fx.names, g_catalog, refused) &&
              er::CurrentOwner() == er::Owner::FK, "fallback: the owner does not change while armed");
        check(Arm(er::Owner::Mapping, work) && er::CurrentOwner() == er::Owner::Mapping,
              "fallback: arming a ready rig returns to the early owner");
        const FrameOut f2 = RunFrame({});
        check(f2.earlyApplied == 1 && f2.mmApplied == 1, "fallback: the early job writes again after the return");
        check(MaxDiffMain(f1.bones, f2.bones) < 1e-6, "fallback: the FK-written frame equals the early-written frame (shadow skeleton apart)");
        g_hot.armed.store(false);
        er::ArmChoice noHook;
        check(er::ArmOwnerForRig(false, rig, uint32_t(g_fx.names.size()), kTag, 0, g_fx.names, g_catalog, noHook) && noHook.fellBack &&
              noHook.missingHelpers == 0 && er::CurrentOwner() == er::Owner::FK, "fallback: no mapping hook hands the rig to the FK owner");
        er::Disarm();
    }

    // ---- shadow skeleton under the FK owner: set from the written main bones after the write, untouched otherwise
    {
        const ShadowRig& s = g_shadow;
        Arm(er::Owner::FK, work);
        check(shadowcopy::Status() == shadowcopy::ArmStatus::Ready, std::string("shadow: copy armed (") + shadowcopy::StatusName() + ")");
        const int32_t leftArm = FindIn(g_fx, "LeftArm");
        const FrameOut w = RunFrame({});
        double pairDiff = 0, toeDiff = 0;
        for (size_t j = 0; j < s.main.size(); ++j) pairDiff = std::fmax(pairDiff, RecordDiff(w.bones, s.shadow[j], w.bones, s.main[j]));
        for (int side = 0; side < 2; ++side) toeDiff = std::fmax(toeDiff, ToeDiff(w.bones, s.heel[side], s.toe[side], s.shadowToe[side]));
        check(RecordDiff(w.bones, leftArm, g_fx.bones, leftArm) > 1e-4, "shadow: the motion pose moved LeftArm");
        check(pairDiff == 0.0, "shadow: the 24 shadow bones equal their main bones after the FK write (max diff " + std::to_string(pairDiff) + ")");
        check(toeDiff < 1e-5, "shadow: shadow_ToeBase = Heel * ToeBase (max diff " + std::to_string(toeDiff) + ")");
        auto untouched = [&](const FrameOut& o) {
            double d = 0;
            for (size_t j = 0; j < s.shadow.size(); ++j) d = std::fmax(d, RecordDiff(o.bones, s.shadow[j], g_fx.bones, s.shadow[j]));
            for (int side = 0; side < 2; ++side) d = std::fmax(d, RecordDiff(o.bones, s.shadowToe[side], g_fx.bones, s.shadowToe[side]));
            return d == 0.0;
        };
        { FrameSpec f; f.weight = 0.f; check(untouched(RunFrame(f)), "shadow: weight 0 leaves the game's shadow pose"); }
        { FrameSpec f; f.firstPerson = true; check(untouched(RunFrame(f)), "shadow: first person leaves the game's shadow pose"); }
        Arm(er::Owner::Mapping, work);
        check(shadowcopy::Status() == shadowcopy::ArmStatus::Ready && er::CurrentOwner() == er::Owner::Mapping,
              "shadow: Mapping owner armed on the shadow rig");
        check(untouched(RunFrame({})), "shadow: the Mapping owner never sets the shadow bones (the game's pass runs after its write)");
        // a corrector of the FK stage (vault torso limiter on the game's pose, motion weight 0) runs after the game's shadow pass for every
        // owner: the shadow bones follow what it wrote
        {
            const std::vector<float> upright = g_fx.bones, source = g_main.source;
            float* q = &g_fx.bones[size_t(FindIn(g_fx, "Hips")) * 12 + 4]; // x y z w
            const float s45 = std::sqrt(0.5f), x = q[0], y = q[1], z = q[2], w4 = q[3];
            q[0] = s45 * x - s45 * w4; q[1] = s45 * y + s45 * z; q[2] = s45 * z - s45 * y; q[3] = s45 * w4 + s45 * x; // chest level with the ground
            std::memcpy(&g_main.source[4], q, 4 * sizeof(float)); // Hips is the first bone of the main job
            FrameSpec f; f.weight = 0.f; f.vault = true;
            const FrameOut v = RunFrame(f);
            const int32_t spine = FindIn(g_fx, "Spine1");
            double d = 0;
            for (size_t j = 0; j < s.main.size(); ++j) d = std::fmax(d, RecordDiff(v.bones, s.shadow[j], v.bones, s.main[j]));
            check(Writers(v) == cw::Bit(cw::kVaultTorso) && RecordDiff(v.bones, spine, g_fx.bones, spine) > 1e-4,
                  "shadow: the vault limiter turned the spine under the Mapping owner");
            check(d == 0.0, "shadow: the shadow bones follow a corrector of the FK stage (max diff " + std::to_string(d) + ")");
            g_fx.bones = upright;
            std::copy(source.begin(), source.end(), g_main.source.begin()); // in place: the job keeps the buffer pointer
        }
        g_hot.armed.store(false);
        // the game's reference pose: Heel and ToeBase of the shadow rig give its shadow_ToeBase
        Arm(er::Owner::FK, work);
        std::vector<float> ref = g_fx.bones;
        const float heel[12] = {0.0610666685f, -2.84217088e-16f, 0.f, 0.f, 3.94609158e-18f, -9.86522895e-19f, 0.879211128f, 0.476432562f, 1, 1, 1, 1};
        const float toe[12] = {0.171654835f, 1.24344979e-16f, 1.79412039e-15f, 0.f, 2.19228608e-18f, 3.50765773e-18f, 0.147201985f, 0.989106476f,
                               0.99999994f, 0.99999994f, 1, 1};
        const float want[8] = {-0.032661017f, 0.143807173f, 0.f, 0.f, 0.f, 0.f, 0.939765215f, 0.341820896f};
        std::memcpy(&ref[size_t(s.heel[0]) * 12], heel, sizeof heel); std::memcpy(&ref[size_t(s.toe[0]) * 12], toe, sizeof toe);
        const uint32_t n = shadowcopy::Apply(reinterpret_cast<uint8_t*>(ref.data()), uint32_t(g_fx.names.size()), reinterpret_cast<uint64_t>(g_metaRig));
        double refDiff = 0;
        for (int c = 0; c < 8; ++c) refDiff = std::fmax(refDiff, std::fabs(double(ref[size_t(s.shadowToe[0]) * 12 + c]) - want[c]));
        check(n == 26 && refDiff < 1e-6, "shadow: the reference Heel and ToeBase give the game's reference shadow_LeftToeBase (max diff " +
              std::to_string(refDiff) + ")");
        check(shadowcopy::Apply(reinterpret_cast<uint8_t*>(ref.data()), uint32_t(g_fx.names.size()) - 1, reinterpret_cast<uint64_t>(g_metaRig)) == 0,
              "shadow: a pose of another bone count is not touched");
        g_hot.armed.store(false);
        // a rig whose shadow toe hangs under another bone is refused as a whole
        Fixture bent = g_fx; bent.parents[size_t(s.shadowToe[1])] = int16_t(s.heel[1]);
        check(shadowcopy::Arm(reinterpret_cast<uint64_t>(g_metaRig), bent.names, bent.parents) == 0 &&
              shadowcopy::Status() == shadowcopy::ArmStatus::ShapeMismatch, "shadow: a rig of another shape is refused");
        // a rig without the shadow skeleton: nothing to copy
        Fixture plain = g_fx;
        for (int32_t i : s.shadow) plain.names[size_t(i)] = 0x1000u + uint64_t(i);
        for (int32_t i : s.shadowToe) plain.names[size_t(i)] = 0x1000u + uint64_t(i);
        check(shadowcopy::Arm(reinterpret_cast<uint64_t>(g_metaRig), plain.names, plain.parents) == 0 &&
              shadowcopy::Status() == shadowcopy::ArmStatus::NoShadowBones, "shadow: a rig without shadow bones is left alone");
        shadowcopy::Disarm();
    }

    // ---- head look through both hooks: its held turn and its target age with the kinematics calls (mm/HeadLookRuntime.hpp). A long picture
    // keeps the turn; pictures without the motion pose, or without a target, end it.
    for (const er::Owner owner : {er::Owner::Mapping, er::Owner::FK})
    {
        namespace hl = utpp::headlook;
        const std::string L = owner == er::Owner::Mapping ? "head look (Mapping): " : "head look (FK): ";
        check(Arm(owner, work), L + "armed");
        hl::OnArmed(g_metaRig, g_fx.names, g_fx.parents);
        check(hl::RigOk(), L + "the rig has the neck and the head");
        RunFrame({});
        const std::vector<float> plain = g_atFk;
        const size_t head = size_t(FindIn(g_fx, "Head")) * 12 + 4;
        const auto picture = [&](double aMs, bool aSend = true, const FrameSpec& f = {}) { // -> turn of the head bone in its parent, degrees
            WaitMs(aMs);
            const float target[3] = {-4.f, 0.5f, 1.6f};
            if (aSend) hl::SetTarget(true, true, target, 1.f, 0, 0.5f, 100.f);
            RunFrame(f);
            double way = 0;
            for (size_t c = 0; c < 4; ++c) way += std::pow(double(g_atFk[head + c]) - plain[head + c], 2);
            return 229.183118 * std::asin(std::fmin(1.0, std::sqrt(way) / 2));
        };
        const auto look = [&] { double d = 0; for (int i = 0; i < 90; ++i) d = picture(16); return d; };
        const double held = look();
        double off = 0;
        for (const double ms : {240., 300., 16., 1200., 600., 600., 16.}) off = std::fmax(off, std::fabs(picture(ms) - held));
        check(held > 15 && off < 0.5, L + "long pictures keep the turn (" + std::to_string(held) + " deg, at most " + std::to_string(off) + " off)");
        FrameSpec none; none.weight = 0.f; none.mmActive = false;
        for (int i = 0; i < 20; ++i) picture(16, true, none);
        const double after = picture(16);
        check(after < 0.25 * held, L + "0.3 s without the motion pose: the head starts from rest (" + std::to_string(after) + " deg)");
        look();
        for (int i = 0; i < 120; ++i) picture(16, false);
        check(picture(16, false) < 0.05, L + "a target that is no longer sent ends");
        hl::OnDisarmed();
        g_hot.armed.store(false);
    }

    // ---- the gun aim offset and the melee aim tilt through both hooks: their ages run with the kinematics calls too (mm/HookClock.hpp). A long
    // picture keeps them; pictures without the motion pose end them.
    for (const er::Owner owner : {er::Owner::Mapping, er::Owner::FK})
        for (const bool strike : {false, true})
        {
            const std::string L = std::string(strike ? "melee aim tilt" : "gun aim offset") + (owner == er::Owner::Mapping ? " (Mapping): " : " (FK): ");
            check(Arm(owner, work), L + "armed");
            utpp::aimofs::OnArmed(g_metaRig, g_fx.names, g_fx.parents);
            utpp::meleeaim::OnArmed(g_metaRig, g_fx.names, g_fx.parents);
            FrameSpec f; f.gameUpper = true; f.strike = strike ? 1.f : 0.f;
            utpp::aimofs::SetTarget(false, false, nullptr);
            utpp::meleeaim::SetTarget(false, false, nullptr);
            RunFrame(f);
            const std::vector<float> plain = g_atFk;
            const size_t bone = size_t(FindIn(g_fx, strike ? "Spine3" : "RightHand")) * 12 + 4; // the gun is held in both hands: it turns at the wrist
            const auto picture = [&](double aMs, const FrameSpec& aFrame) { // -> turn of that bone in its parent, degrees
                WaitMs(aMs);
                const float target[3] = {-0.6f, 6.f, 3.2f};
                if (strike)
                    utpp::meleeaim::SetTarget(true, true, target);
                else
                {
                    utpp::aimofs::OnFeed(true, uint32_t(mm::integ::kPsmUpperBodyAim + 1) << mm::integ::kPsmUpperShift);
                    utpp::aimofs::SetTarget(true, true, target);
                }
                RunFrame(aFrame);
                double way = 0;
                for (size_t c = 0; c < 4; ++c) way += std::pow(double(g_atFk[bone + c]) - plain[bone + c], 2);
                return 229.183118 * std::asin(std::fmin(1.0, std::sqrt(way) / 2));
            };
            double held = 0, off = 0;
            for (int i = 0; i < 90; ++i) held = picture(16, f);
            for (const double ms : {240., 300., 16., 1200., 600., 600., 16.}) off = std::fmax(off, std::fabs(picture(ms, f) - held));
            check(held > 3 && off < 0.02 * held, L + "long pictures keep it (" + std::to_string(held) + " deg, at most " + std::to_string(off) + " off)");
            FrameSpec none; none.weight = 0.f; none.mmActive = false;
            for (int i = 0; i < 20; ++i) picture(16, none);
            const double after = picture(16, f);
            check(after < 0.05 * held, L + "0.3 s without the motion pose: it starts from nothing (" + std::to_string(after) + " deg)");
            utpp::aimofs::OnDisarmed();
            utpp::meleeaim::OnDisarmed();
            g_hot.armed.store(false);
        }

    // ---- bone lengths of the drawn body (BodyLengthsRuntime.hpp) through the real hooks: after every layer that writes core bones, before the
    // shadow copy, the helper recompute and the kinematics. The fixture of the woman only: the helper data of the lengths is hers.
    if (g_body == 0)
    {
        namespace bf = mm::bodyfigure;
        namespace bl = mm::bodylengths;
        namespace lr = utpp::bodylengthsruntime;
        const uint64_t rig = reinterpret_cast<uint64_t>(g_metaRig);
        const fs::path meshFrom = fs::path(std::string(argv[1]) + "_mesh"), meshTo = work / "skin_helpers" / "woman_mesh";
        std::error_code ec;
        fs::create_directories(meshTo, ec);
        for (const char* n : {"program.ir", "binding.dat"}) fs::copy_file(meshFrom / n, meshTo / n, fs::copy_options::overwrite_existing, ec);
        const bl::Bones bones = bl::FindBones(g_fx.names, g_fx.parents);
        check(bones.ok, "body lengths: the recorded rig has every bone");
        // the recorded frame carries an older, narrower clavicle: the pose of this part has the skeleton's lengths throughout
        const std::vector<float> recorded = g_fx.bones, recordedSource = g_main.source;
        const auto setLength = [&](int32_t aBone, double aLength) {
            const double f = aLength / BoneLength(g_fx.bones, aBone);
            for (int c = 0; c < 3; ++c) g_fx.bones[size_t(aBone) * 12 + size_t(c)] = float(g_fx.bones[size_t(aBone) * 12 + size_t(c)] * f);
        };
        const auto refill = [&] { // the main job brings the same pose; in place, the job keeps the buffer pointer
            for (size_t i = 0; i < g_main.names.size(); ++i)
                std::copy_n(&g_fx.bones[size_t(g_main.pairs[2 * i + 1]) * 12], 12, &g_main.source[i * 12]);
        };
        const auto armLengths = [&](const bl::Lengths& l) {
            for (int s = 0; s < 2; ++s) { setLength(bones.fore[s], l.fore[s]); setLength(bones.hand[s], l.hand[s]); }
            refill();
        };
        for (int s = 0; s < 2; ++s) setLength(bones.arm[s], bl::kRig.arm[s]);
        armLengths(bl::kRig);

        bf::Driver figure;
        // one step of the game thread, at the wanted state at once
        const auto step = [&](bool aShown, bool aRest = false, int32_t aBody = 0) {
            figure.Reset();
            figure.Step({aShown, true, aRest, false, aBody}, 0.016f);
        };
        const auto arm = [&](er::Owner aOwner) {
            const bool ok = Arm(aOwner, work);
            bf::g_meshReady.store(br::MeshLengthsArmed());
            return ok && lr::OnArmed(rig, g_fx.names, g_fx.parents);
        };
        const auto same = [](const std::vector<float>& a, const std::vector<float>& b) { return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * 4) == 0; };
        const auto near5 = [](double a, double b) { return std::fabs(a - b) < 1e-5; };
        const auto armsAre = [&](const std::vector<float>& b, const bl::Lengths& l) {
            bool ok = true;
            for (int s = 0; s < 2; ++s) ok = ok && near5(BoneLength(b, bones.fore[s]), l.fore[s]) && near5(BoneLength(b, bones.hand[s]), l.hand[s]);
            return ok;
        };
        const auto claviclesAre = [&](const std::vector<float>& b, const bl::Lengths& l) { return near5(BoneLength(b, bones.arm[0]), l.arm[0]) && near5(BoneLength(b, bones.arm[1]), l.arm[1]); };
        const auto chestIs = [&](const std::vector<float>& b, const bl::Lengths& l) {
            bool ok = near5(BoneLength(b, bones.neck), l.neck);
            for (int i = 0; i < 4; ++i) ok = ok && near5(BoneLength(b, bones.spine[i]), l.spine[i]);
            for (int s = 0; s < 2; ++s) ok = ok && near5(b[size_t(bones.root[s]) * 12], l.root[s].x);
            return ok;
        };
        const auto trunkIs = [&](const std::vector<float>& b, const bl::Lengths& l) { return chestIs(b, l) && claviclesAre(b, l); };
        const auto shadowEqual = [&](const std::vector<float>& b) {
            double d = 0;
            for (size_t j = 0; j < g_shadow.main.size(); ++j) d = std::fmax(d, RecordDiff(b, g_shadow.shadow[j], b, g_shadow.main[j]));
            return d == 0.0;
        };
        const auto served = [](const FrameOut& o) { return o.outcome[size_t(br::Outcome::Committed)] + o.outcome[size_t(br::Outcome::Fade)] > 0; };
        constexpr uint32_t kBit = cw::Bit(cw::kBodyLengths);
        const auto status = [] { char l[640]; lr::Describe(l, sizeof l); return std::string(l); };
        const auto helpersMoved = [&](const std::vector<float>& a, const std::vector<float>& b) { // the stage itself never writes them
            size_t n = 0;
            for (uint64_t h : g_catalog) n += RecordDiff(a, Find(h), b, Find(h)) > 1e-5;
            return n;
        };
        mm::integ::SetKnownBody(0);
        bf::g_own.store(true);
        std::vector<float> atMapping;
        for (const er::Owner owner : {er::Owner::Mapping, er::Owner::FK})
        {
            const std::string L = owner == er::Owner::Mapping ? "body lengths (Mapping): " : "body lengths (FK): ";
            check(arm(owner) && bf::g_meshReady.load(), L + "armed with the helper program of her own lengths");
            step(false);
            const FrameOut off = RunFrame({});
            const std::vector<float> before = g_atFk;
            check(!bf::g_active.load() && !(off.record & kBit) && !(off.record & cw::kZeroWindow) && armsAre(before, bl::kRig), L + "nothing to do: no mark, no window, no length");

            // the first call of a view is drawn at once, and its helpers are computed from this very pose
            check(arm(owner), L + "armed again");
            step(true);
            check(bf::g_active.load() && bf::g_ownShare.load() == 1.f, L + "the shares are published");
            const FrameOut opening = RunFrame({});
            const std::vector<float> atFirst = g_atFk;
            check((opening.record & kBit) && armsAre(atFirst, bl::kWoman) && trunkIs(atFirst, bl::kWoman) && served(opening), L + "the first frame of a view has her lengths and gets its helpers (" + Row(opening) + ")");
            const FrameOut drawn = RunFrame({});
            const std::vector<float> at = g_atFk;
            check((drawn.record & kBit) && armsAre(at, bl::kWoman) && trunkIs(at, bl::kWoman), L + "the kinematics receive the lengths of her mesh");
            check(MaxDiff(at, atFirst) < 1e-5, L + "... and the next one is the same picture (" + std::to_string(MaxDiff(at, atFirst)) + ")");
            check(served(drawn) && helpersMoved(at, before) > 20, L + "the skin helpers of that call are committed (" + Row(drawn) + ", " + std::to_string(helpersMoved(at, before)) + " helpers moved)");
            check(shadowEqual(at), L + "the shadow skeleton has the same body");
            bool legs = true;
            for (const char* n : {"Hips", "LeftUpLeg", "LeftLeg", "LeftFoot", "RightUpLeg", "RightLeg", "RightFoot", "Head"})
                legs = legs && RecordDiff(at, FindIn(g_fx, n), before, FindIn(g_fx, n)) == 0.0;
            check(legs, L + "hips, legs and head keep their records");
            check(drawn.mmApplied == 1 && drawn.earlyApplied == (owner == er::Owner::Mapping ? 1u : 0u), L + "one motion write as before");
            if (owner == er::Owner::Mapping) atMapping = at;
            else check(MaxDiffMain(at, atMapping) < 1e-6, L + "both owners draw the same body");
            std::printf("body lengths: shoulder joints %.2f -> %.2f cm\n", 100 * Apart(Place(before, bones.arm[0]), Place(before, bones.arm[1])),
                        100 * Apart(Place(at, bones.arm[0]), Place(at, bones.arm[1])));

            // a gun in both hands: from the weights of the published pose
            {
                FrameSpec f; f.longGun = f.twoHand = 1.f; f.overlay = int32_t(mm::ov::PoseOverlay::Rifle);
                RunFrame(f);
                const Placed r0 = Place(before, bones.hand[1]), r1 = Place(g_atFk, bones.hand[1]), l0 = Place(before, bones.hand[0]), l1 = Place(g_atFk, bones.hand[0]);
                const Placed gun = Place(before, bones.weaponRight);
                const double y[3] = {0, 1, 0}; double barrel[3], way[3], along = 0, across = 0, pair = 0;
                TurnBy(gun.q, y, barrel);
                for (int c = 0; c < 3; ++c) way[c] = r1.p[c] - r0.p[c], along += way[c] * barrel[c];
                for (int c = 0; c < 3; ++c)
                    across += std::pow(way[c] - along * barrel[c], 2), pair += std::pow((l1.p[c] - r1.p[c]) - (l0.p[c] - r0.p[c]), 2);
                check(std::sqrt(across) < 1e-4 && std::sqrt(pair) < 1e-4 && std::fabs(along) > 1e-4 && trunkIs(g_atFk, bl::kWoman),
                      L + "a long gun stays on its line with both hands (" + std::to_string(100 * along) + " cm along, " + std::to_string(100 * std::sqrt(across)) + " across)");
            }
            // the width stage behind it in the same call: hands, feet and head stay where the lengths put them
            {
                namespace bs = mm::bodyscale;
                namespace sh = utpp::bodyshaperuntime;
                bs::Driver height;
                sh::Stepper shape;
                const auto width = [&](const mm::bodyshape::Sliders& aSliders) {
                    sh::SetSliders(aSliders, {});
                    height.Reset(); shape.Reset();
                    height.Step({true, false, false, 1.f}, 0.016f);
                    const float length = shape.Step(height, true, 0, true, 0.016f);
                    bs::g_heightOnly.store(1.f); bs::g_applied.store(bs::WithLength(1.f, length)); bs::g_stepTicks.store(Now());
                };
                check(sh::OnArmed(rig, g_fx.names, g_fx.parents) == mm::bodyshape::RigStatus::Ready, L + "width stage armed");
                bs::SetArmed(true);
                double moved = 0;
                for (const float two : {0.f, 1.f})
                {
                    FrameSpec f; f.longGun = f.twoHand = two; if (two > 0.f) f.overlay = int32_t(mm::ov::PoseOverlay::Rifle);
                    sh::OnDisarmed(); bs::SetArmed(false);
                    RunFrame(f);
                    const std::vector<float> lengths = g_atFk;
                    sh::OnArmed(rig, g_fx.names, g_fx.parents); bs::SetArmed(true);
                    width({-6, -6, -8, 0});
                    const uint64_t writes = sh::g_written.load(), refusals = sh::g_refused.load();
                    const FrameOut both = RunFrame(f);
                    check(sh::g_written.load() == writes + 1 && sh::g_refused.load() == refusals && (both.record & kBit) && served(both),
                          L + "the width stage takes the pose with her lengths");
                    for (const char* n : {"LeftHand", "RightHand", "WeaponRight", "LeftFoot", "RightFoot", "Head"})
                        moved = std::fmax(moved, 100 * Apart(Place(lengths, FindIn(g_fx, n)), Place(g_atFk, FindIn(g_fx, n))));
                    std::printf("body lengths: with the width stage, joints %.2f -> %.2f cm\n", 100 * Apart(Place(lengths, bones.arm[0]), Place(lengths, bones.arm[1])),
                                100 * Apart(Place(g_atFk, bones.arm[0]), Place(g_atFk, bones.arm[1])));
                }
                check(moved < 0.001, L + "hands, gun, feet and head do not move by the width (" + std::to_string(moved) + " cm)");
                sh::SetSliders({}, {});
                sh::OnDisarmed();
                bs::SetArmed(false);
                bs::g_heightOnly.store(1.f); bs::g_applied.store(1.f); bs::g_stepTicks.store(0);
            }
            // the permission of the camera is gone before the feed says so: nothing is drawn, and the lengths are back at once
            {
                WaitMs(270); // a seat of the owner before is over
                FrameSpec f; f.firstPerson = true;
                const FrameOut out = RunFrame(f);
                check((out.record & kBit) && !(out.record & cw::kZeroWindow), L + "first person: her call is marked all the same, without the window");
                const std::vector<float> first = g_atFk;
                step(false);
                RunFrame(f);
                check(same(first, g_atFk) && armsAre(first, bl::kRig), L + "first person: the frame without the stage, byte for byte");
            }
            step(true);
            RunFrame({});
            RunFrame({});
            check(armsAre(g_atFk, bl::kWoman), L + "back in third person");

            // the game's own pose on foot (weight 0): marked with the window and drawn from the first call on
            {
                FrameSpec f; f.weight = 0.f; f.mmActive = false;
                check(arm(owner), L + "weight 0: armed");
                step(true);
                FrameOut last = RunFrame(f);
                bool marked = true, rule = armsAre(g_atFk, bl::kWoman);
                int draws = 0;
                for (int i = 0; i < 4; ++i)
                {
                    const FrameOut now = RunFrame(f);
                    marked = marked && (now.record & kBit) && (now.record & cw::kZeroWindow) && !(now.record & cw::kVehicleThirdPerson);
                    rule = rule && armsAre(g_atFk, bl::kWoman);
                    draws += armsAre(g_atFk, bl::kWoman);
                    last = now;
                }
                check(marked, L + "weight 0: every call is marked, with the window");
                check(rule, L + "weight 0: every call has her lengths");
                std::printf("body lengths: weight 0 on foot, %d of 4 frames drawn, last call %s\n", draws, Row(last).c_str());
            }
            // a seat: clavicles and arms only, the vehicle camera is the permission; a clip that has their lengths is marked and not written
            {
                vt::SetVehicleCapture(true, rig); vt::SetMountTpp(true);
                FrameSpec f; f.weight = 0.f; f.mmActive = false; f.firstPerson = true;
                check(arm(owner), L + "seat: armed");
                step(true, true);
                FrameOut last = RunFrame(f);
                bool marked = true, rule = armsAre(g_atFk, bl::kWoman);
                int draws = 0;
                for (int i = 0; i < 4; ++i)
                {
                    const FrameOut now = RunFrame(f);
                    draws += armsAre(g_atFk, bl::kWoman);
                    marked = marked && (now.record & kBit) && (now.record & cw::kZeroWindow) && (now.record & cw::kVehicleThirdPerson);
                    rule = rule && armsAre(g_atFk, bl::kWoman) && claviclesAre(g_atFk, bl::kWoman) && chestIs(g_atFk, bl::kRig);
                    last = now;
                }
                check(marked, L + "seat: every call is marked as a vehicle call");
                check(rule, L + "seat: every call has her clavicles and arms, the trunk keeps its lengths");
                std::printf("body lengths: seat, %d of 4 frames drawn, last call %s\n", draws, Row(last).c_str());
                const std::vector<float> skeleton = g_fx.bones;
                for (int s = 0; s < 2; ++s) setLength(bones.arm[s], bl::kWoman.arm[s]);
                armLengths(bl::kWoman);
                const FrameOut clip = RunFrame(f), again = RunFrame(f);
                bool core = true;
                for (const char* n : kCore) core = core && RecordDiff(g_atFk, FindIn(g_fx, n), g_fx.bones, FindIn(g_fx, n)) == 0.0;
                check((clip.record & kBit) && (again.record & kBit) && core, L + "seat: a clip with her clavicles and arms is marked, no core bone changes");
                g_fx.bones = skeleton;
                refill();
                // the motion pose does not say what the hands hold while the game's own seat pose is the picture; the vehicle flag is the stage's own
                {
                    FrameSpec g = f; g.mmActive = true; g.weight = g.longGun = g.twoHand = 1.f; g.overlay = int32_t(mm::ov::PoseOverlay::Rifle);
                    for (int i = 0; i < 12; ++i) { WaitMs(10); RunFrame(g); }
                    check(status().find("hands=0.00/0.00/") != std::string::npos, L + "seat: the hands hold nothing of the motion pose and not its last weapon (" + status() + ")");
                    g_bones = g_fx.bones;
                    cw::Begin();
                    lr::Stage(g_desc, g_metaRig, Now());
                    check((cw::Current() & cw::kVehicleThirdPerson) && (cw::Current() & cw::kZeroWindow), L + "seat: the stage itself marks the window as the vehicle's");
                }
                // the way out: the vehicle's permission ends one call before the camera's comes
                RunFrame(f);
                vt::SetVehicleCapture(false, 0); vt::SetMountTpp(false);
                const FrameOut between = RunFrame(f);
                const bool kept = armsAre(g_atFk, bl::kWoman);
                FrameSpec foot; foot.weight = 0.f; foot.mmActive = false;
                RunFrame(foot);
                check(kept && served(between) && armsAre(g_atFk, bl::kWoman), L + "the call between the seat and the third-person camera keeps her arms (" + Row(between) + ")");
                vt::SetVehicleCapture(true, rig); vt::SetMountTpp(true);
                RunFrame(f);
                vt::SetVehicleCapture(false, 0); vt::SetMountTpp(false);
                WaitMs(150);
                RunFrame(f);
                check(armsAre(g_atFk, bl::kWoman), L + "... at a low frame rate too, where three frames pass between the two");
                WaitMs(130);
                RunFrame(f);
                check(armsAre(g_atFk, bl::kRig), L + "... for 0.25 s at most");
            }
            // other bodies: the man without a slider and an unknown body do nothing; a body the helpers do not know gets no length
            check(arm(owner), L + "other bodies: armed");
            for (const int32_t body : {1, -1})
            {
                mm::integ::SetKnownBody(body);
                step(true, false, body);
                const FrameOut o = RunFrame({});
                check(!bf::g_active.load() && !(o.record & kBit) && same(g_atFk, before), L + "body " + std::to_string(body) + ": no mark, no byte");
            }
            mm::integ::SetKnownBody(1);
            bf::g_shoulderCm[1].store(2.f);
            step(true, false, 1);
            const FrameOut other = RunFrame({});
            check(bf::g_active.load() && !(other.record & kBit) && same(g_atFk, before), L + "slider of a body the helpers do not serve: no mark, no byte");
            bf::g_shoulderCm[1].store(0.f);
            mm::integ::SetKnownBody(0);
            // another skeleton: only this stage stays off
            std::vector<uint64_t> names = g_fx.names;
            names[size_t(bones.neck)] = 1;
            step(true);
            check(!lr::OnArmed(rig, names, g_fx.parents) && lr::Off() == lr::OffReason::Skeleton, L + "another skeleton is refused");
            const FrameOut refused = RunFrame({});
            check(!(refused.record & kBit) && same(g_atFk, before) && refused.mmApplied == 1, L + "... and the frame is the one without the stage");
            // arms of another length on the first poses
            check(arm(owner) && lr::Off() == lr::OffReason::None, L + "the next rig switches the stage on again");
            for (int s = 0; s < 2; ++s) setLength(bones.fore[s], 0.35);
            refill();
            bool untouched = true;
            for (uint32_t i = 0; i < lr::kFitCalls; ++i)
            {
                untouched = untouched && lr::Off() == lr::OffReason::None;
                const FrameOut o = RunFrame({});
                untouched = untouched && !(o.record & kBit);
            }
            check(untouched && lr::Off() == lr::OffReason::Lengths, L + "poses with other arms: never marked, off after " + std::to_string(lr::kFitCalls) + " calls");
            armLengths(bl::kRig);
            // a new rig and a new body are checked again
            check(arm(owner), L + "fit: armed");
            RunFrame({});
            const bool fitted = armsAre(g_atFk, bl::kWoman);
            const auto longArms = [&] { for (int s = 0; s < 2; ++s) setLength(bones.fore[s], 0.35); refill(); };
            longArms();
            check(arm(owner), L + "fit: armed again");
            const FrameOut newRig = RunFrame({});
            armLengths(bl::kRig);
            mm::integ::SetKnownBody(1);
            bf::g_shoulderCm[1].store(2.f);
            step(true, false, 1);
            RunFrame({});
            bf::g_shoulderCm[1].store(0.f);
            mm::integ::SetKnownBody(0);
            step(true);
            longArms();
            const FrameOut newBody = RunFrame({});
            armLengths(bl::kRig);
            check(fitted && !(newRig.record & kBit) && !(newBody.record & kBit), L + "a new rig and a new body are measured before anything is marked");
            // shares of nothing and a table that is gone: not a mark
            check(arm(owner), L + "nothing: armed");
            bf::g_shares.Publish({0, 0, 0, 0, 0});
            bf::g_active.store(true);
            const FrameOut nothing = RunFrame({});
            step(true);
            lr::OnDisarmed();
            const FrameOut gone = RunFrame({});
            check(!(nothing.record & kBit) && !(gone.record & kBit) && same(g_atFk, before), L + "no share or no rig: no mark, no byte");
        }
        // which calls may be written, and what the hands hold
        {
            const std::string L = "body lengths, calls: ";
            check(arm(er::Owner::Mapping), L + "armed");
            step(true);
            RunFrame({});
            alignas(16) static uint8_t otherRig[0x40];
            std::memcpy(otherRig, g_metaRig, sizeof otherRig);
            struct Call { bool kept; uint32_t record; };
            const auto call = [&](uint64_t aTag, void* aRig, uint32_t aCount) {
                std::vector<float> mine = g_fx.bones;
                alignas(16) uint8_t desc[0x40];
                std::memcpy(desc, g_desc, sizeof desc);
                Put<float*>(desc, 0x00, mine.data()); Put<uint64_t>(desc, 0x18, aTag); Put<uint32_t>(desc, 0x0C, aCount);
                g_hot.perspectiveWrite.Publish(true, Now()); g_hot.mmActive.store(false);
                FkDetour(desc, aRig);
                return Call{armsAre(mine, bl::kRig) && trunkIs(mine, bl::kRig), cw::Current()};
            };
            const uint32_t n = uint32_t(g_fx.names.size());
            const Call npc = call(kTag + 1, g_metaRig, n), rigOther = call(kTag, otherRig, n), few = call(kTag, g_metaRig, 20), mine = call(kTag, g_metaRig, n);
            check(npc.kept && !(npc.record & kBit), L + "another body on the player's rig keeps its bones, no mark");
            check(rigOther.kept && !(rigOther.record & kBit), L + "the player's body on another rig keeps its bones, no mark");
            check(few.kept && !mine.kept, L + "a pose with too few bones is left alone, the player's own is written");
            // a call that comes while another one is inside: it leaves its pose alone
            {
                const size_t bytes = g_fx.bones.size() * 4;
                static float* page = nullptr;
                static std::vector<float> inner;
                static bool innerWrote;
                static int entered;
                page = static_cast<float*>(VirtualAlloc(nullptr, bytes, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE));
                std::memcpy(page, g_fx.bones.data(), bytes);
                inner = g_fx.bones, innerWrote = false, entered = 0;
                void* const handler = AddVectoredExceptionHandler(1, [](EXCEPTION_POINTERS* e) -> LONG {
                    if (e->ExceptionRecord->ExceptionCode != STATUS_GUARD_PAGE_VIOLATION) return EXCEPTION_CONTINUE_SEARCH;
                    alignas(16) uint8_t desc[0x40];
                    std::memcpy(desc, g_desc, sizeof desc);
                    Put<float*>(desc, 0x00, inner.data());
                    ++entered;
                    innerWrote = lr::Stage(desc, g_metaRig, Now());
                    return EXCEPTION_CONTINUE_EXECUTION; // the guard is gone after its first use
                });
                alignas(16) uint8_t desc[0x40];
                std::memcpy(desc, g_desc, sizeof desc);
                Put<float*>(desc, 0x00, page);
                DWORD old = 0;
                VirtualProtect(page, 4096, PAGE_READWRITE | PAGE_GUARD, &old);
                g_hot.perspectiveWrite.Publish(true, Now());
                cw::Begin();
                const bool outer = lr::Stage(desc, g_metaRig, Now());
                RemoveVectoredExceptionHandler(handler);
                check(entered == 1 && outer && !innerWrote && same(inner, g_fx.bones), L + "a call that meets another one inside the stage leaves its pose alone");
                VirtualFree(page, 0, MEM_RELEASE);
            }
            // what counts as the motion pose for the hands
            const auto with = [&](bool aActive, double aAgeMs, bool aOtherRig, float aUpper = 1.f) {
                g_bones = g_fx.bones;
                const int64_t t = Now();
                g_hot.perspectiveWrite.Publish(true, t); g_hot.mmActive.store(aActive); g_hot.mmStaleTicks.store(uint64_t(Hz()) / 5);
                auto s = MotionPose(1.f, t - int64_t(aAgeMs * double(Hz()) / 1e3));
                s.longGunWeight = s.twoHandWeight = 1.f;
                s.upperScale = aUpper;
                if (aOtherRig) s.rig += 8;
                g_mmPose.Publish(s);
                cw::Begin();
                lr::Stage(g_desc, g_metaRig, t);
                g_hot.mmStaleTicks.store(0);
                return status();
            };
            const auto has = [](const std::string& l, const char* t) { return l.find(t) != std::string::npos; };
            const auto hands = [](const std::string& l) { return " (" + l.substr(l.find("hands="), 20) + ")"; };
            const auto fresh = with(true, 0, false), stale = with(true, 400, false), inactive = with(false, 0, false), other = with(true, 0, true);
            check(has(fresh, "hands=1.00/0.00/1.00"), L + "the hands hold what the motion pose says" + hands(fresh));
            check(has(stale, "hands=0.00/0.00"), L + "an old motion pose holds nothing" + hands(stale));
            check(has(inactive, "hands=0.00/0.00"), L + "an inactive motion pose holds nothing" + hands(inactive));
            check(has(other, "hands=0.00/0.00"), L + "the pose of another rig holds nothing" + hands(other));
            // arms the motion pose leaves to the game are drawn as the game's own pose
            {
                with(false, 0, false);
                const std::vector<float> game = g_bones;
                const auto left = with(true, 0, false, 0.f);
                with(false, 0, false); // the share of the arms goes over from pose to pose: each one starts anew
                const auto half = with(true, 0, false, 0.5f);
                with(false, 0, false);
                with(true, 0, false, 0.f);
                double most = 0;
                for (int s = 0; s < 2; ++s)
                    for (const int32_t bone : {bones.arm[s], bones.fore[s], bones.hand[s]}) most = std::fmax(most, RecordDiff(g_bones, size_t(bone), game, size_t(bone)));
                check(has(left, "hands=0.00/0.00") && has(half, "hands=0.50/0.00") && most < 1e-6,
                      L + "a motion pose without its arms: the arms of the game's pose, " + std::to_string(most) + " apart" + hands(left) + hands(half));
                with(false, 0, false);
                with(true, 0, false);
                const auto taken = with(true, 0, false, 0.f);
                WaitMs(110);
                const auto later = with(true, 0, false, 0.f);
                with(false, 0, false);
                check((has(taken, "hands=1.00/0.00") || has(taken, "hands=0.9")) && has(later, "hands=0.00/0.00"),
                      L + "arms that are taken in one picture go over within 0.1 s" + hands(taken) + hands(later));
            }
            // the left hand far from the gun, and its way past the weapon hand in the game's own pose: both arms of the pose decide
            const std::vector<float> pose = g_fx.bones;
            const auto handsApart = [&] { return 100 * Apart(Place(g_fx.bones, bones.hand[0]), Place(g_fx.bones, bones.hand[1])); };
            // turns the left upper arm of the recorded pose until the hands are as near to the wanted distance (cm) as it can bring them
            const auto turnLeft = [&](double aWanted) {
                std::vector<float> best = pose;
                double off = 1e9, at = 0;
                for (int axis = 0; axis < 3; ++axis)
                    for (int deg = -90; deg <= 90; deg += 5)
                    {
                        g_fx.bones = pose;
                        float* q = &g_fx.bones[size_t(bones.arm[0]) * 12 + 4];
                        const double p[4] = {q[0], q[1], q[2], q[3]}, w = std::cos(deg * 0.00872664626), v = std::sin(deg * 0.00872664626);
                        const double u[3] = {axis == 0 ? v : 0, axis == 1 ? v : 0, axis == 2 ? v : 0};
                        q[0] = float(p[3] * u[0] + p[0] * w + p[1] * u[2] - p[2] * u[1]), q[1] = float(p[3] * u[1] - p[0] * u[2] + p[1] * w + p[2] * u[0]);
                        q[2] = float(p[3] * u[2] + p[0] * u[1] - p[1] * u[0] + p[2] * w), q[3] = float(p[3] * w - p[0] * u[0] - p[1] * u[1] - p[2] * u[2]);
                        const double d = handsApart();
                        if (std::fabs(d - aWanted) < off) off = std::fabs(d - aWanted), at = d, best = g_fx.bones;
                    }
                g_fx.bones = best;
                refill();
                return at;
            };
            FrameSpec gun; gun.longGun = gun.twoHand = 1.f; gun.overlay = int32_t(mm::ov::PoseOverlay::Rifle);
            RunFrame(gun);
            const auto on = status();
            const double apart = turnLeft(1000);
            RunFrame(gun);
            const auto off = status();
            check(apart > 60 && has(on, "hands=1.00/0.00/1.00") && has(off, "hands=1.00/0.00/0.0"),
                  L + "a left hand " + std::to_string(int(apart)) + " cm from the gun does not hold it" + hands(on) + hands(off));
            FrameSpec own; own.weight = 0.f; own.mmActive = false; own.overlay = int32_t(mm::ov::PoseOverlay::Pistol1H);
            const auto rest = [](const FrameSpec& f) { for (int i = 0; i < 35; ++i) { WaitMs(10); RunFrame(f); } };
            rest(gun);
            RunFrame(own);
            const auto changed = status();
            rest(own);
            const auto later = status();
            check((has(changed, "hands=1.00/0.00") || has(changed, "hands=0.9")) && has(later, "hands=0.00/1.00/0.0"), L + "another weapon of the motion pose comes into the hands of the game's pose within 0.3 s" + hands(changed) + hands(later));
            {
                // on the way: the share the elapsed time gives
                rest(gun);
                const int64_t t = Now();
                while (double(Now() - t) < 0.12 * double(Hz())) { WaitMs(10); RunFrame(own); }
                const double x = std::fmax(0.0, 1 - double(Now() - t) / double(Hz()) / 0.30), want = x * x * (3 - 2 * x);
                const auto half = status();
                const double got = std::atof(half.c_str() + half.find("hands=") + 6);
                check(want > 0.2 && std::fabs(got - want) < 0.12, L + "... at the pace of the clock (" + std::to_string(want) + ")" + hands(half));
            }
            // a pause starts a new view, and a stage that was let go of starts anew as well: the weapon of that moment is in the hands at once
            rest(gun);
            WaitMs(300);
            RunFrame(own);
            const auto view = status();
            check(has(view, "hands=0.00/1.00"), L + "a new view has the weapon of its first pose" + hands(view));
            {
                rest(gun);
                const auto pairs = g_helper.pairs;
                g_helper.pairs.resize(2); g_helper.Wire(); // the helpers are not computed any more
                for (int i = 0; i < 70; ++i) { WaitMs(10); RunFrame(gun); }
                const auto shut = status();
                g_helper.pairs = pairs; g_helper.Wire();
                auto open = status();
                for (int i = 0; i < 10 && has(open, "gate=0.00"); ++i) { WaitMs(10); RunFrame(own); open = status(); }
                check(has(shut, "gate=0.00") && !has(open, "gate=0.00") && has(open, "hands=0.00/1.00"), L + "a stage that comes back has the weapon of its first pose" + hands(open));
                for (int i = 0; i < 60; ++i) { WaitMs(10); RunFrame(own); }
            }
            const double grip = turnLeft(0);
            RunFrame(own);
            const auto past = status();
            for (int i = 0; i < 45; ++i) { WaitMs(10); RunFrame(own); }
            const auto rests = status();
            std::printf("body lengths: left hand of the game's pose %.0f cm from the right one: at once%s, after 0.45 s%s\n", grip, hands(past).c_str(), hands(rests).c_str());
            check(grip < 25 && has(past, "hands=0.00/1.00/0.0") && has(rests, "hands=0.00/1.00/1.00"), L + "a left hand holds the weapon of the game's pose only when it rests there");
            // the motion pose lends its arms to a strike or a reload
            FrameSpec strike = gun; strike.upper = 0.f;
            const double wide = turnLeft(38);
            rest(strike);
            const auto struck = status();
            strike.weight = 0.f; strike.mmActive = false;
            rest(strike);
            const auto yielded = status();
            check(wide > 36 && wide < 40 && has(struck, "hands=1.00/0.00/1.00") && has(yielded, "hands=1.00/0.00/0.0"),
                  L + "in a strike the left hand holds a long gun " + std::to_string(int(wide)) + " cm away, in the game's own pose it does not" + hands(struck) + hands(yielded));
            // a motion pose without weight lends nothing, whatever its share of the arms is
            FrameSpec faded = strike; faded.mmActive = true;
            rest(faded);
            const auto none = status();
            faded.upper = 1.f;
            rest(faded);
            const auto whole = status();
            check(has(none, "hands=1.00/0.00/0.0") && hands(none) == hands(whole), L + "a motion pose without weight lends nothing" + hands(none) + hands(whole));
            FrameSpec reload = own; reload.weight = reload.pistol = 1.f; reload.mmActive = true; reload.upper = 0.f;
            turnLeft(1000);
            rest(reload);
            const auto away = status();
            turnLeft(0);
            for (int i = 0; i < 15; ++i) { WaitMs(10); RunFrame(reload); }
            const auto back = status();
            check(has(away, "hands=0.00/1.00/0.0") && has(back, "hands=0.00/1.00/1.00"), L + "in a reload the left hand is on the gun within 0.15 s" + hands(away) + hands(back));
            g_fx.bones = pose; refill();
        }
        // the rig length guard works on the skeleton's lengths, the length stage behind it
        {
            namespace rl = mm::riglength;
            check(arm(er::Owner::Mapping), "body lengths, order: armed");
            rl::rt::OnArmed(g_metaRig, g_fx.names);
            step(true);
            for (int i = 0; i < 400 && !rl::rt::g_learned.load(); ++i) RunFrame({});
            const std::vector<float> pose = g_fx.bones;
            setLength(bones.fore[0], bl::kRig.fore[0] * 1.3); // a clip of the game pulls one forearm apart
            refill();
            FrameSpec f; f.weight = 0.f; f.mmActive = false;
            step(false);
            for (int i = 0; i < 30; ++i) { RunFrame(f); WaitMs(8); }
            const double guard = BoneLength(g_atFk, bones.fore[0]);
            step(true);
            for (int i = 0; i < 30; ++i) { RunFrame(f); WaitMs(8); }
            const double with = BoneLength(g_atFk, bones.fore[0]), want = bl::kWoman.fore[0] + std::fmax(0.0, guard - bl::kRig.fore[0] * 1.12);
            check(rl::rt::g_learned.load() && guard < 0.34 && std::fabs(with - want) < 2e-4,
                  "body lengths, order: the stage works on the pose the rig length guard leaves (" + std::to_string(100 * guard) + " -> " + std::to_string(100 * with) + " cm)");
            g_fx.bones = pose; refill();
            rl::rt::OnDisarmed();
        }
        // calls whose helpers are not computed, on foot and in a seat
        for (const bool seat : {false, true})
        {
            const std::string L = seat ? "body lengths, unserved in a seat: " : "body lengths, unserved on foot: ";
            FrameSpec f; f.weight = 0.f; f.mmActive = false; f.firstPerson = seat;
            if (seat) { vt::SetVehicleCapture(true, rig); vt::SetMountTpp(true); }
            check(arm(er::Owner::Mapping), L + "armed");
            step(true, seat);
            for (int i = 0; i < 20; ++i) { RunFrame(f); WaitMs(10); }
            const std::vector<float> good = g_atFk;
            check(armsAre(good, bl::kWoman), L + "drawn with her arms while the helpers are computed");
            const auto hers = [&](const std::vector<float>& b) { return (bl::kRig.fore[0] - BoneLength(b, bones.fore[0])) / (bl::kRig.fore[0] - bl::kWoman.fore[0]); };
            const auto helperError = [&](const std::vector<float>& a) {
                double m = 0;
                for (uint64_t h : g_catalog)
                {
                    const size_t i = size_t(Find(h)) * 12;
                    m = std::fmax(m, std::hypot(std::hypot(double(a[i]) - good[i], double(a[i + 1]) - good[i + 1]), double(a[i + 2]) - good[i + 2]));
                }
                return m;
            };
            // the deformer job of the cycle is missing for 0.9 s
            const auto pairs = g_helper.pairs;
            g_helper.pairs.resize(2); g_helper.Wire();
            struct At { double ms, arms, helpers; };
            std::vector<At> at;
            const int64_t t0 = Now();
            const auto run = [&](double aUntilMs) {
                for (double ms = 0; (ms = double(Now() - t0) * 1e3 / double(Hz())) < aUntilMs;) { RunFrame(f); at.push_back({ms, hers(g_atFk), helperError(g_atFk)}); WaitMs(8); }
            };
            run(900);
            const double whole = at.back().helpers;
            double early = 1, slowest = 0;
            for (const At& a : at)
            {
                if (a.ms < 90) early = std::fmin(early, a.arms);
                if (a.arms > 1e-3) slowest = a.ms;
            }
            check(early == 1 && at.back().arms < 1e-4 && slowest > 380 && slowest < 700, L + "her arms stay 0.1 s, then go back within 0.4 s (" + std::to_string(int(slowest)) + " ms)");
            if (!seat)
            {
                // a pause in between: the first pictures afterwards are drawn whole, also while the helpers are still missing
                WaitMs(300);
                double least = 1;
                for (int i = 0; i < 6; ++i) { RunFrame(f); least = std::fmin(least, hers(g_atFk)); WaitMs(10); }
                check(least > 0.9999, L + "after a pause the next view starts with her arms (" + std::to_string(least) + ")");
                const int64_t t1 = Now();
                while (double(Now() - t1) < 0.7 * double(Hz())) { RunFrame(f); WaitMs(8); }
            }
            const int64_t t2 = Now();
            g_helper.pairs = pairs; g_helper.Wire();
            RunFrame(f);
            double jump = 0, was = hers(g_atFk);
            const size_t before = at.size();
            while (double(Now() - t2) < 0.6 * double(Hz()))
            {
                WaitMs(8);
                RunFrame(f);
                at.push_back({double(Now() - t0) * 1e3 / double(Hz()), hers(g_atFk), helperError(g_atFk)});
                jump = std::fmax(jump, at.back().arms - was), was = at.back().arms;
            }
            check(was > 0.9999 && jump < 0.25, L + "helpers that come back bring her arms back without a jump (" + std::to_string(jump) + " in one picture)");
            double apart = 0;
            for (size_t i = 0; i < at.size() && whole > 0; ++i)
                apart = std::fmax(apart, std::fabs(at[i].arms - (1 - at[i].helpers / whole)) * (i < before || at[i].ms > 0));
            std::printf("%sarms and helpers at most %.2f of the way apart\n", L.c_str(), apart);
            if (seat) { vt::SetVehicleCapture(false, 0); vt::SetMountTpp(false); }
        }
        // a ragdoll: the hooks leave its pose alone; a call that is already in the stage gives the lengths back within 0.033 s
        {
            check(arm(er::Owner::Mapping), "body lengths, ragdoll: armed");
            step(true);
            for (int i = 0; i < 5; ++i) { RunFrame({}); WaitMs(8); }
            const bool drawnBefore = armsAre(g_atFk, bl::kWoman);
            ragdoll::g_episode.Begin(0.0); ragdoll::g_episode.Tick(true, 0.1);
            const FrameOut fallen = RunFrame({});
            check(drawnBefore && ragdoll::GameOwned() && !(fallen.record & kBit) && armsAre(g_atFk, bl::kRig), "body lengths, ragdoll: the hooks do not reach the stage");
            const auto stage = [&] {
                g_bones = g_fx.bones;
                g_hot.perspectiveWrite.Publish(true, Now());
                cw::Begin();
                lr::Stage(g_desc, g_metaRig, Now());
            };
            const int64_t t = Now();
            while (double(Now() - t) < 0.06 * double(Hz())) { stage(); WaitMs(8); }
            stage();
            check(armsAre(g_bones, bl::kRig), "body lengths, ragdoll: a call in the stage gives them back within 0.06 s (" + status() + ")");
            ragdoll::g_episode.Abort(5.0);
        }
        // cost of the whole stage on the pose thread (shares, table, gate, query, hands, lengths); printed only
        {
            check(arm(er::Owner::Mapping), "body lengths cost: armed");
            step(true);
            RunFrame({});
            FrameSpec f; f.longGun = f.twoHand = 1.f;
            RunFrame(f);
            const std::vector<float> pose = g_fx.bones;
            std::vector<double> us;
            uint64_t draws = 0;
            for (int i = 0; i < 20000; ++i)
            {
                std::copy(pose.begin(), pose.end(), g_bones.begin());
                cw::Begin();
                const double t0 = RealUs();
                draws += lr::Stage(g_desc, g_metaRig, Now());
                us.push_back(RealUs() - t0);
            }
            std::sort(us.begin(), us.end());
            check(draws == us.size(), "body lengths cost: every call wrote");
            std::printf("body lengths: whole stage p50 %.2f us, p99 %.2f us, max %.2f us\n", us[us.size() / 2], us[us.size() * 99 / 100], us.back());
            step(false);
            const int64_t now = Now();
            const double t0 = RealUs();
            for (int i = 0; i < 1000000; ++i) draws += lr::Stage(g_desc, g_metaRig, now);
            std::printf("body lengths: nothing to do %.1f ns\n", (RealUs() - t0) * 1e-3);
            char line[640];
            lr::Describe(line, sizeof line);
            check(std::string(line).find("stage=on") != std::string::npos && std::string(line).find("helpers=ready") != std::string::npos, std::string("body lengths: status line (") + line + ")");
            std::printf("body lengths: %s\n", line);
        }
        // an exception in the stage: only the stage goes off, for this session
        {
            namespace fr = utpp::faultreport;
            check(arm(er::Owner::Mapping), "lengths fault: armed");
            step(true);
            RunFrame({});
            RunFrame({});
            check(armsAre(g_atFk, bl::kWoman), "lengths fault: drawn before it");
            const size_t bytes = g_fx.bones.size() * 4;
            auto* page = static_cast<float*>(VirtualAlloc(nullptr, bytes, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE));
            std::memcpy(page, g_fx.bones.data(), bytes);
            DWORD old = 0;
            VirtualProtect(page, bytes, PAGE_READONLY, &old);
            alignas(16) uint8_t desc[0x40];
            std::memcpy(desc, g_desc, sizeof desc);
            Put<float*>(desc, 0x00, page);
            g_hot.mmActive.store(false);
            g_mmPose.Publish(MotionPose(0.f, Now()));
            FkDetour(desc, g_metaRig);
            check(lr::Off() == lr::OffReason::Exception && !g_hot.fault.load(), "lengths fault: the stage is off, the pose stages go on");
            check(std::memcmp(page, g_fx.bones.data(), bytes) == 0, "lengths fault: no record changed");
            std::string line;
            fr::PrintPending([&](const char* s) { line = s; }, fr::g_bodyLengthsSlot, "the body length stage is");
            check(line.find("the body length stage is off for this session") != std::string::npos && line.find("(body lengths)") != std::string::npos &&
                      fr::g_slot.state.load() == fr::kEmpty, "lengths fault: reported in its own line (" + line + ")");
            check(lr::OnArmed(rig, g_fx.names, g_fx.parents) && lr::Off() == lr::OffReason::Exception, "lengths fault: a new rig does not switch it on again");
            const FrameOut next = RunFrame({});
            check(next.mmApplied == 1 && !(next.record & kBit) && armsAre(g_atFk, bl::kRig), "lengths fault: the next frame has the motion pose at the skeleton's lengths");
            VirtualFree(page, 0, MEM_RELEASE);
        }
        lr::OnDisarmed();
        figure.Reset();
        bf::g_own.store(false); bf::g_meshReady.store(false);
        mm::integ::SetKnownBody(-1);
        g_fx.bones = recorded;
        std::copy(recordedSource.begin(), recordedSource.end(), g_main.source.begin());
        g_hot.armed.store(false);
    }

    // ---- body shape and Root factor (BodyShapeRuntime.hpp) through the real hooks: after the helper recompute, before the kinematics
    {
        namespace bs = mm::bodyscale;
        namespace sh = utpp::bodyshaperuntime;
        const uint64_t rig = reinterpret_cast<uint64_t>(g_metaRig);
        const int32_t rootBone = FindIn(g_fx, "Root"), chest = FindIn(g_fx, "Spine3"), hand = FindIn(g_fx, "LeftHand"),
                      buttock = FindIn(g_fx, "l_leg_buttock_mscl_JNT");
        bs::Driver height;
        sh::Stepper shape;
        // one step of the game thread: a height factor and this body's sliders, on the game's body or on the base figure
        const auto step = [&](float aSize, const mm::bodyshape::Sliders& aSliders, bool aShown = true, bool aBase = false) {
            mm::bodyfigure::g_own.store(aBase);
            sh::SetSliders(g_body == 0 ? aSliders : mm::bodyshape::Sliders{}, g_body == 1 ? aSliders : mm::bodyshape::Sliders{});
            height.Reset(); shape.Reset();
            height.Step({aShown, false, false, aSize}, 0.016f);
            const float length = shape.Step(height, true, g_body, true, 0.016f);
            bs::g_heightOnly.store(height.Factor()); bs::g_applied.store(bs::WithLength(height.Factor(), length)); bs::g_stepTicks.store(Now());
        };
        const auto scale = [](const std::vector<float>& b, int32_t aBone, int aAxis) { return b[size_t(aBone) * 12 + 8 + size_t(aAxis)]; };
        const auto close = [](float a, float b) { return std::fabs(a - b) < 1e-6f; };
        const auto shadows = [&](const std::vector<float>& at) { // the shadow skeleton against the body, and its toes
            double pair = 0, toe = 0;
            for (size_t j = 0; j < g_shadow.main.size(); ++j) pair = std::fmax(pair, RecordDiff(at, g_shadow.shadow[j], at, g_shadow.main[j]));
            for (int side = 0; side < 2; ++side) toe = std::fmax(toe, ToeDiff(at, g_shadow.heel[side], g_shadow.toe[side], g_shadow.shadowToe[side]));
            return std::pair{pair, toe};
        };
        for (const er::Owner owner : {er::Owner::Mapping, er::Owner::FK})
        {
            const std::string L = owner == er::Owner::Mapping ? "body shape (Mapping): " : "body shape (FK): ";
            check(Arm(owner, work), L + "armed");
            check(sh::OnArmed(rig, g_fx.names, g_fx.parents) == mm::bodyshape::RigStatus::Ready, L + "the recorded rig is accepted");
            bs::SetArmed(true);
            step(1.f, {});
            const uint64_t writes = sh::g_written.load();
            const FrameOut plain = RunFrame({});
            const std::vector<float> before = g_atFk;
            check(!sh::Active() && sh::g_written.load() == writes, L + "sliders at 0: the stage never runs");
            step(1.f, {-4, -3, -4, 0});
            const FrameOut slim = RunFrame({});
            const std::vector<float> at = g_atFk;
            check(sh::g_written.load() == writes + 1 && close(scale(at, chest, 2) * scale(at, FindIn(g_fx, "Hips"), 2) * scale(at, FindIn(g_fx, "Spine"), 2) *
                      scale(at, FindIn(g_fx, "Spine1"), 2) * scale(at, FindIn(g_fx, "Spine2"), 2), 0.96f), L + "the kinematics receive the width");
            check(slim.record == plain.record && slim.outcome == plain.outcome, L + "the helper recompute runs before it, with the same writers and outcome");
            check(scale(at, buttock, 0) != 1.f && std::memcmp(&at[size_t(rootBone) * 12], &before[size_t(rootBone) * 12], 48) == 0,
                  L + "skin helpers are scaled, Root is not (height 0, length 0)");
            const auto [pair, toe] = shadows(at);
            check(pair == 0.0 && toe < 1e-5 && scale(at, FindIn(g_fx, "shadow_Hips"), 2) == scale(at, FindIn(g_fx, "Hips"), 2),
                  L + "the shadow skeleton has the same body (" + std::to_string(pair) + ", toes " + std::to_string(toe) + ")");
            // height and length
            step(1.05f, {0, 0, 0, 3});
            RunFrame({});
            check(close(scale(g_atFk, rootBone, 0), 1.05f * 1.03f) && close(scale(g_atFk, FindIn(g_fx, "Hips"), 2) * 1.03f, 1.f) && close(scale(g_atFk, FindIn(g_fx, "Hips"), 1) * 1.03f, 1.f) &&
                      scale(g_atFk, FindIn(g_fx, "Hips"), 0) == 1.f, L + "body length: Root and the width change together");
            check(scale(g_bones, rootBone, 0) == before[size_t(rootBone) * 12 + 8], L + "Root is taken back after the kinematics");
            // the shape is refused for this pose: no length either
            sh::OnArmed(rig + 8, g_fx.names, g_fx.parents);
            const uint64_t refused = sh::g_refused.load();
            RunFrame({});
            check(close(scale(g_atFk, rootBone, 0), 1.05f) && scale(g_atFk, FindIn(g_fx, "Hips"), 2) == 1.f && sh::g_refused.load() == refused + 1,
                  L + "a pose of another rig: only the height, counted as refused");
            sh::OnArmed(rig, g_fx.names, g_fx.parents);
            // no fresh step and no third-person permission: nothing
            step(1.05f, {-5, 0, 0, 3});
            bs::g_stepTicks.store(Now() - 2 * Hz());
            { FrameSpec f; f.firstPerson = true; f.weight = 0.f; RunFrame(f); }
            check(scale(g_atFk, rootBone, 0) == 1.f && scale(g_atFk, chest, 2) == 1.f && scale(g_atFk, FindIn(g_fx, "Hips"), 2) == 1.f,
                  L + "a stopped feed in first person: neither height nor shape");
            // sliders back at 0: the frame of before, byte for byte
            step(1.f, {});
            RunFrame({});
            check(std::memcmp(g_atFk.data(), before.data(), before.size() * 4) == 0, L + "back at 0 every byte is the same");
            // the base figure: sliders at 0 are the slimmer body, the opposite of the base is the game's
            const auto spine = [&](const std::vector<float>& b, int aAxis) {
                float s = 1.f;
                for (const char* n : {"Hips", "Spine", "Spine1"}) s *= scale(b, FindIn(g_fx, n), aAxis);
                return s;
            };
            for (const auto& [sliders, width, depth, waist] : {std::tuple{mm::bodyshape::Sliders{}, 0.94f, 0.94f, 0.92f}, {mm::bodyshape::Sliders{-4, 6, 0, 0}, 0.90f, 1.f, 0.92f}})
            {
                const uint64_t from = sh::g_written.load();
                step(1.f, sliders, true, true);
                const FrameOut on = RunFrame({});
                const auto [bodies, toes] = shadows(g_atFk);
                const std::string B = L + "base figure, width slider " + std::to_string(int(sliders.width)) + ": ";
                check(sh::g_written.load() == from + 1 && close(scale(g_atFk, FindIn(g_fx, "Hips"), 2), width) && close(scale(g_atFk, FindIn(g_fx, "Hips"), 1), depth) &&
                          close(spine(g_atFk, 2), width * waist), B + "the kinematics receive it");
                check(on.record == plain.record && on.outcome == plain.outcome && std::memcmp(&g_atFk[size_t(rootBone) * 12], &before[size_t(rootBone) * 12], 48) == 0,
                      B + "the same writers and outcome, Root as it was");
                check(bodies == 0.0 && toes < 1e-5, B + "the shadow skeleton has the same body (" + std::to_string(bodies) + ", toes " + std::to_string(toes) + ")");
            }
            const uint64_t slept = sh::g_written.load();
            step(1.f, {6, 6, 8, 0}, true, true);
            RunFrame({});
            check(!sh::Active() && sh::g_written.load() == slept && std::memcmp(g_atFk.data(), before.data(), before.size() * 4) == 0,
                  L + "base figure with sliders at +6, +6, +8: the stage never runs, every byte is the game's");
            step(1.f, {}, false, true);
            { FrameSpec f; f.firstPerson = true; f.weight = 0.f; RunFrame(f); }
            check(!sh::Active() && scale(g_atFk, chest, 2) == 1.f && scale(g_atFk, FindIn(g_fx, "Hips"), 2) == 1.f, L + "base figure in first person: the game's body");
            step(1.f, {});
        }
        // the crown of the drawn body at -10, 0 and 10 of the height slider: a point on the head bone at the game's crown height, taken through
        // the kinematics with the Root record they receive (position, rotation and scale of every parent)
        {
            namespace math = mm::math;
            const auto headOf = [](const std::vector<float>& b) {
                math::Vec3 p{0, 0, 0}, k{1, 1, 1};
                math::Quat q{0, 0, 0, 1};
                std::vector<int32_t> chain;
                for (int32_t i = FindIn(g_fx, "Head"); i >= 0; i = g_fx.parents[size_t(i)]) chain.insert(chain.begin(), i);
                for (const int32_t i : chain)
                {
                    const float* r = &b[size_t(i) * 12];
                    p = p + math::QuatRotate(q, {r[0] * k.x, r[1] * k.y, r[2] * k.z});
                    q = math::QuatNormalize(math::QuatMul(q, {r[4], r[5], r[6], r[7]}));
                    k = {k.x * r[8], k.y * r[9], k.z * r[10]};
                }
                return std::tuple{p, q, k};
            };
            const float game = bs::kStandingCm[g_body] / 100.f;
            step(1.f, {});
            RunFrame({});
            const auto [p0, q0, k0] = headOf(g_atFk);
            const math::Vec3 crown = math::QuatRotate(math::QuatInv(q0), math::Vec3{0, 0, game - p0.z}); // in the head's own frame, size 1
            const auto& sent = heightsliders::kSentCm;
            for (int at = 0; at < 3; ++at)
            {
                bs::SetHeights(g_body == 0 ? sent[0][at] : 0.f, g_body == 1 ? sent[1][at] : 0.f);
                step(bs::SizeOf(g_body), {});
                RunFrame({});
                const auto [p, q, s] = headOf(g_atFk);
                const float drawn = (p + math::QuatRotate(q, {crown.x * s.x, crown.y * s.y, crown.z * s.z})).z * 100.f;
                char d[160];
                std::snprintf(d, sizeof d, "height slider at %d: the drawn crown at %.2f cm, %+.2f against the game's (wanted %+.1f)", (at - 1) * 10, drawn, drawn - 100.f * game,
                              sent[g_body][at]);
                std::printf("INFO %s\n", d);
                check(std::fabs(drawn - 100.f * game - sent[g_body][at]) < 0.05f, d);
            }
            bs::SetHeights(0.f, 0.f);
            step(1.f, {});
        }
        // cost of the whole stage (state and table read, the shape, the second shadow copy), asleep, at the base figure and with every slider
        // moved; printed only
        for (const auto& [what, base, sliders] : {std::tuple{"asleep", false, mm::bodyshape::Sliders{}}, {"base figure", true, mm::bodyshape::Sliders{}},
                                                  {"every slider", true, mm::bodyshape::Sliders{-4, 4, -4, 2}}})
        {
            step(1.f, sliders, true, base);
            std::vector<double> us;
            for (int i = 0; i < 20000; ++i)
            {
                std::copy(g_fx.bones.begin(), g_fx.bones.end(), g_bones.begin());
                float root = 1.f;
                const double t0 = RealUs();
                if (sh::Active()) // as the kinematics hook asks
                    sh::Draw(g_desc, g_metaRig, Now(), root);
                us.push_back(RealUs() - t0);
            }
            std::sort(us.begin(), us.end());
            std::printf("body shape, %s: whole stage p50 %.2f us, p99 %.2f us, max %.2f us\n", what, us[us.size() / 2], us[us.size() * 99 / 100], us.back());
        }
        // a running recording gets one more row: the records after the stage
        {
            auto& capture = mm::bodytrace::g_postHelperCapture;
            mm::bodytrace::Map map;
            for (auto& i : map.index) i = -1;
            map.rig = rig; map.rigCount = uint32_t(g_fx.names.size());
            map.index[0] = FindIn(g_fx, "Hips"); map.index[1] = hand;
            check(Arm(er::Owner::Mapping, work) && capture.Arm(map), "recording: armed");
            sh::OnArmed(rig, g_fx.names, g_fx.parents);
            bs::SetArmed(true);
            step(1.f, {});
            RunFrame({});
            mm::bodytrace::PostHelperFrame a, b;
            check(capture.Pop(a) && !capture.Pop(b), "recording: one row per frame while the sliders are at 0");
            step(1.f, {-4, 0, 0, 0});
            RunFrame({});
            const bool two = capture.Pop(a) && capture.Pop(b);
            check(two && a.local[0][10] == 1.f && close(b.local[0][10], 0.96f) && b.ticks > a.ticks && b.receiptCycle == a.receiptCycle &&
                      b.receiptGeneration == a.receiptGeneration, "recording: the second row holds the scale the kinematics receive");
            capture.Cancel();
        }
        // an exception in the stage: only the stage goes off
        {
            namespace fr = utpp::faultreport;
            check(Arm(er::Owner::FK, work), "stage fault: armed");
            sh::OnArmed(rig, g_fx.names, g_fx.parents);
            bs::SetArmed(true);
            step(1.f, {-5, 0, 0, 3});
            const size_t bytes = g_fx.bones.size() * 4;
            auto* page = static_cast<float*>(VirtualAlloc(nullptr, bytes, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE));
            std::memcpy(page, g_fx.bones.data(), bytes);
            DWORD old = 0;
            VirtualProtect(page, bytes, PAGE_READONLY, &old);
            alignas(16) uint8_t desc[0x40];
            std::memcpy(desc, g_desc, sizeof desc);
            Put<float*>(desc, 0x00, page);
            g_hot.mmActive.store(false);
            g_mmPose.Publish(MotionPose(0.f, Now()));
            FkDetour(desc, g_metaRig);
            check(sh::Failed() && !sh::Active() && !sh::g_usable.load() && !g_hot.fault.load() && bs::g_armed.load(),
                  "stage fault: the stage is off, the pose stages and the height go on");
            check(std::memcmp(page, g_fx.bones.data(), bytes) == 0, "stage fault: no length on Root without the shape");
            std::string line;
            fr::PrintPending([&](const char* s) { line = s; }, fr::g_bodyShapeSlot, "the body shape stage is");
            check(line.find("the body shape stage is off for this session") != std::string::npos && line.find("(body shape)") != std::string::npos &&
                      fr::g_slot.state.load() == fr::kEmpty, "stage fault: reported in its own line (" + line + ")");
            check(sh::OnArmed(rig, g_fx.names, g_fx.parents) == mm::bodyshape::RigStatus::Ready && !sh::g_usable.load(), "stage fault: a new rig does not switch it on again");
            step(1.05f, {-5, 0, 0, 3});
            check(!sh::Active() && bs::Applied() == 1.05f, "stage fault: the next step takes the length back");
            const FrameOut next = RunFrame({});
            check(next.mmApplied == 1 && close(scale(g_atFk, rootBone, 0), 1.05f), "stage fault: the next frame has the motion pose and the height");
            VirtualFree(page, 0, MEM_RELEASE);
        }
        sh::SetSliders({}, {});
        sh::OnDisarmed();
        bs::SetArmed(false);
        bs::g_heightOnly.store(1.f); bs::g_applied.store(1.f); bs::g_stepTicks.store(0);
        g_hot.armed.store(false);
    }

    // ---- an unreadable output descriptor through both hooks (LAST: the fault latch and the process-wide fault record stay used):
    // the handler of each hook latches the pose stages off and publishes the first-fault record (FaultReport.hpp)
    {
        namespace fr = utpp::faultreport;
        auto* page = static_cast<uint8_t*>(VirtualAlloc(nullptr, 0x1000, MEM_RESERVE | MEM_COMMIT, PAGE_NOACCESS));
        check(page != nullptr, "fault: unreadable page");
        check(fr::g_slot.state.load() == fr::kEmpty, "fault: no earlier frame left a fault record");
        auto latched = [&](fr::Stage stage, const std::string& at) {
            check(g_hot.fault.load() && !g_hot.mmActive.load() && !g_hot.enabled.load() &&
                  g_hot.faultCode.load() == static_cast<uint32_t>(EXCEPTION_ACCESS_VIOLATION), at + "the pose stages are latched off");
            fr::Snapshot f;
            const bool taken = fr::Take(f);
            check(taken, at + "the record is published");
            const uint64_t base = reinterpret_cast<uint64_t>(page);
            check(taken && f.code == static_cast<uint32_t>(EXCEPTION_ACCESS_VIOLATION) && f.stage == stage &&
                  f.layer == fr::Layer::Identify && f.hasAccess && f.accessKind == 0 && f.accessTarget >= base &&
                  f.accessTarget < base + 0x1000 && f.further == 0, at + "stage, layer and the read of the descriptor are recorded");
        };
        if (page)
        {
            check(Arm(er::Owner::Mapping, work), "fault mapping: armed");
            g_hot.enabled.store(true);
            Job bad = g_main;
            bad.Wire();
            Put<uint8_t*>(bad.context, 0x38, page);
            RunJob(bad);
            latched(fr::Stage::Mapping, "fault mapping: ");

            fr::g_slot.state.store(fr::kEmpty);
            fr::g_slot.further.store(0);
            check(Arm(er::Owner::FK, work), "fault FK: armed");
            g_hot.enabled.store(true);
            FkDetour(page, g_metaRig);
            latched(fr::Stage::FK, "fault FK: ");
            g_hot.armed.store(false);
            er::Disarm();
            VirtualFree(page, 0, MEM_RELEASE);
        }
    }

    std::error_code ec; fs::remove_all(work, ec);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

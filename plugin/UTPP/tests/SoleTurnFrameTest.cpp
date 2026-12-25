// The soles on the ground (src/SoleTurnRuntime.cpp) in whole frames through the real hooks, under both pose owners: the main mapping job, a
// deformer job with the skin helpers, then the kinematics call. The game is replaced by fake rig / mapping / descriptor memory and fake
// original functions; the poses are recorded ones of both bodies (Build/test-data/body_helper_woman, body_helper_man) with their helper bundles.
//
// Checked: the same turn under both owners, also while the ragdoll owns the pose, in a seat and in a recording of the pose; the shadow toes
// follow; one buffer seen twice is turned once; first person, another skeleton and the switch leave every bit alone; the ground traced under
// each foot counts by its age, without it the level of the capsule; in a seat it is traced under the drawn feet and counts for a foot that
// reaches it, while V moves, sinks, leans with the vehicle and has another size; the angle of a flat foot and the height of the tip arrive;
// the figure, the height and the bone lengths of the mod change nothing in the turn; an exception ends only this stage.
// usage: SoleTurnFrameTest <helper fixture dir> woman|man
#include "../src/BodyHelperRuntime.hpp"
#include "../src/BodyLengthsRuntime.hpp"
#include "../src/BodyShapeRuntime.hpp"
#include "../src/EarlyPoseRuntime.hpp"
#include "../src/FaultReport.hpp"
#include "../src/FkHook.hpp"
#include "../src/PoseHook.hpp"
#include "../src/SoleTurnRuntime.hpp"
#include "../src/State.hpp"
#include "../src/mm/BodyDeformerTrace.hpp"
#include "../src/mm/BodyHeightRuntime.hpp"
#include "../src/mm/BodyScale.hpp"
#include "../src/mm/GameIntegration.hpp"
#include "../src/mm/GroundFeetRuntime.hpp"
#include "../src/mm/VehicleTransition.hpp"
#include "../src/ragdoll/RagdollEpisode.hpp"
#include "../src/ragdoll/RagdollSlotProbe.hpp"

#include <Windows.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// The ragdoll slot probe needs the game; its two entry points of the kinematics call are inert here.
namespace utpp::ragdollslot
{
ragdoll::RdKeep& Keep() { static ragdoll::RdKeep keep; return keep; }
void OnPlayerFk(const uint8_t*, void*, int64_t) {}
} // namespace utpp::ragdollslot

using namespace utpp;
namespace fs = std::filesystem;
namespace br = utpp::bodyhelperruntime;
namespace er = utpp::earlyruntime;
namespace fr = utpp::faultreport;
namespace gf = utpp::mm::groundfeet;
namespace rt = utpp::soleturnruntime;
namespace st = utpp::mm::soleturn;
namespace vt = utpp::mm::vehtrans;
using mm::math::Quat;
using mm::math::Vec3;

namespace
{
int g_checks = 0, g_failures = 0;
void Check(bool aOk, const std::string& aWhat)
{
    ++g_checks;
    if (!aOk)
        ++g_failures;
    std::printf("[%s] %s\n", aOk ? "PASS" : "FAIL", aWhat.c_str());
}
std::string Num(double v, const char* aFormat = "%.2f")
{
    char b[32];
    std::snprintf(b, sizeof b, aFormat, v);
    return b;
}
int64_t Now() { LARGE_INTEGER q{}; QueryPerformanceCounter(&q); return q.QuadPart; }
int64_t Hz() { LARGE_INTEGER q{}; QueryPerformanceFrequency(&q); return q.QuadPart; }

// ---- fixture: names, parents and one recorded pose of the merged rig, and the helper bundle of the body
struct Fixture
{
    std::vector<uint64_t> names;
    std::vector<int16_t> parents;
    std::vector<float> bones;
    std::string program, binding;
};
Fixture g_fx;
int g_body = 0;
std::string ReadAll(const fs::path& p) { std::ifstream i(p, std::ios::binary); std::ostringstream o; o << i.rdbuf(); return o.str(); }
bool LoadFixture(const std::string& dir)
{
    std::ifstream in(dir + "/frames.txt");
    if (!in)
        return false;
    std::string tag, label;
    uint32_t rig = 0, count = 0;
    int version = 0;
    in >> tag >> version >> tag >> rig;
    g_fx.names.resize(rig), g_fx.parents.resize(rig), g_fx.bones.assign(size_t(rig) * 12, 0.f);
    for (uint32_t i = 0; i < rig; ++i)
    {
        uint32_t idx = 0;
        std::string hash, name;
        int parent = 0;
        in >> tag >> idx >> hash >> parent >> name;
        g_fx.names[i] = std::strtoull(hash.c_str(), nullptr, 16), g_fx.parents[i] = int16_t(parent);
    }
    bool take = false;
    while (in >> tag)
        if (tag == "FRAME")
        {
            in >> label >> count;
            take = label == "stand_armed.s1";
        }
        else if (tag == "R")
        {
            uint32_t idx = 0;
            float v[12];
            in >> idx;
            for (auto& x : v)
                in >> x;
            if (take && idx < rig)
                std::memcpy(&g_fx.bones[size_t(idx) * 12], v, sizeof v);
        }
    g_fx.program = ReadAll(fs::path(dir) / "program.ir"), g_fx.binding = ReadAll(fs::path(dir) / "binding.dat");
    return !g_fx.program.empty() && !g_fx.binding.empty();
}
int32_t Find(uint64_t aHash)
{
    const auto it = std::find(g_fx.names.begin(), g_fx.names.end(), aHash);
    return it == g_fx.names.end() ? -1 : int32_t(it - g_fx.names.begin());
}
int32_t Find(const std::string& aName) { return Find(mm::integ::CNameHash(aName)); }

// ---- fake game memory (only the fields the hooks read: PoseHook.cpp, FkHook.cpp, State.hpp)
struct NameArray { const uint64_t* entries; uint32_t capacity, size; };
template <class T> void Put(uint8_t* aBase, size_t aOff, T aValue) { std::memcpy(aBase + aOff, &aValue, sizeof aValue); }
void PutNames(uint8_t* aBase, size_t aOff, const std::vector<uint64_t>& aNames) { Put(aBase, aOff, NameArray{aNames.data(), uint32_t(aNames.size()), uint32_t(aNames.size())}); }
alignas(16) uint8_t g_metaRig[0x40]{};      // names @0x20
alignas(16) uint8_t g_desc[0x40]{};         // bones @0x00, count @0x0C, tag @0x18
alignas(16) uint8_t g_component[0x1000]{};  // the player's transform, see Place
constexpr uint64_t kTag = 0xABCDEF01ull;
void Place(const Vec3& aAt = {}, const Quat& aRot = {}) // world place @0xE0 (1/131072 m), rotation @0xF0; without arguments upright at the origin
{
    const float at[3] = {aAt.x, aAt.y, aAt.z};
    for (size_t i = 0; i < 3; ++i)
        Put(g_component, 0xE0 + 4 * i, int32_t(std::lround(double(at[i]) * 131072.0)));
    Put(g_component, 0xF0, aRot);
}
std::vector<float> g_bones, g_atFk;         // the descriptor's bone buffer; the records as the kinematics receive them
struct Job
{
    std::vector<uint64_t> names; std::vector<uint32_t> pairs; std::vector<float> source;
    uint8_t rig[0x60]{}; uint8_t table[0x60]{}; uint8_t context[0x40]{}; uint8_t graph[0x48]{}; uint8_t sourceDesc[0x40]{};
    uint16_t counts[8]{};
    bool Add(uint64_t aName)
    {
        const int32_t d = Find(aName);
        if (d < 0)
            return false;
        pairs.push_back(uint32_t(names.size())), pairs.push_back(uint32_t(d));
        names.push_back(aName);
        source.insert(source.end(), &g_fx.bones[size_t(d) * 12], &g_fx.bones[size_t(d) * 12] + 12);
        return true;
    }
    void Wire()
    {
        PutNames(rig, 0x50, names);
        Put<const uint32_t*>(table, 0x40, pairs.data());
        for (auto& c : counts)
            c = uint16_t(pairs.size() / 2);
        Put<const uint16_t*>(table, 0x50, counts);
        Put<const uint8_t*>(context, 0x30, table), Put<uint8_t*>(context, 0x38, g_desc);
        Put<Job*>(graph, 0x00, this), Put<const uint8_t*>(graph, 0x40, rig);
        Put<const float*>(sourceDesc, 0x30, source.data());
    }
};
Job g_main, g_helper;
void* FakeMapping(void* aGraph, void*, void*, unsigned int)
{
    Job* j = nullptr;
    std::memcpy(&j, aGraph, sizeof j);
    for (size_t i = 0; i + 1 < j->pairs.size(); i += 2)
        std::memcpy(&g_bones[size_t(j->pairs[i + 1]) * 12], &j->source[size_t(j->pairs[i]) * 12], 48);
    return nullptr;
}
void* FakeFk(void*, void*) { g_atFk = g_bones; return nullptr; }
void RunJob(Job& aJob) { MappingDetour(aJob.graph, aJob.context, aJob.sourceDesc, 0); }

// ---- the motion pose: the core bones with the feet down to the toes; its left upper arm and both toes differ from the game's pose
const char* const kCore[] = {"Hips", "Spine", "Spine1", "Spine2", "Spine3", "Neck", "Neck1", "Head", "LeftShoulder", "LeftArm", "LeftForeArm", "LeftHand",
                             "WeaponLeft", "RightShoulder", "RightArm", "RightForeArm", "RightHand", "WeaponRight", "LeftUpLeg", "LeftLeg", "LeftFoot", "LeftHeel",
                             "LeftToeBase", "RightUpLeg", "RightLeg", "RightFoot", "RightHeel", "RightToeBase"};
const char* const kAnchorsOnly[] = {"reference_joint", "LeftEye", "RightEye"};
constexpr size_t kCoreCount = sizeof(kCore) / sizeof(kCore[0]);
int32_t g_coreDst[kCoreCount], g_coreParent[kCoreCount];
std::vector<uint64_t> g_catalog;
constexpr float kMotionToeDeg = 2.0f; // tip down
void Turn(float* q, float aHalfSin, float aHalfCos) // q * (0, 0, s, c)
{
    const Quat r = mm::math::QuatMul(Quat{q[0], q[1], q[2], q[3]}, Quat{0.f, 0.f, aHalfSin, aHalfCos});
    q[0] = r.x, q[1] = r.y, q[2] = r.z, q[3] = r.w;
}
mm::integ::PoseSnapshot MotionPose(float aWeight, int64_t aTicks)
{
    mm::integ::PoseSnapshot s;
    s.weight = aWeight, s.numBones = uint32_t(kCoreCount), s.firstBone = 0, s.source = mm::integ::kPoseSourceDriver;
    s.rig = reinterpret_cast<uint64_t>(g_metaRig), s.publishTicks = aTicks, s.sequence = 1, s.bodyType = g_body;
    for (uint32_t b = 0; b < mm::integ::kMaxMMBones; ++b)
        s.gameIndex[b] = b < kCoreCount ? g_coreDst[b] : -1;
    for (uint32_t b = 0; b < kCoreCount; ++b)
    {
        const float* r = &g_fx.bones[size_t(g_coreDst[b]) * 12];
        float* d = &s.pose[size_t(b) * 7];
        d[0] = r[0], d[1] = r[1], d[2] = r[2], d[3] = r[4], d[4] = r[5], d[5] = r[6], d[6] = r[7];
        const std::string_view name = kCore[b];
        if (name == "LeftArm")
            Turn(d + 3, 0.0698f, 0.99756f); // 8 deg
        if (name.ends_with("ToeBase"))
            Turn(d + 3, -std::sin(0.5f * kMotionToeDeg * st::kDegToRad), std::cos(0.5f * kMotionToeDeg * st::kDegToRad));
    }
    return s;
}
struct CoreDb // what the leg rig asks a database for
{
    bool Loaded() const { return true; }
    uint32_t NumBones() const { return uint32_t(kCoreCount); }
    int32_t BoneParent(uint32_t b) const { return g_coreParent[b]; }
    std::string_view BoneName(uint32_t b) const { return kCore[b]; }
};
bool BuildJobs()
{
    for (size_t b = 0; b < kCoreCount; ++b)
    {
        if ((g_coreDst[b] = Find(std::string(kCore[b]))) < 0 || !g_main.Add(g_fx.names[size_t(g_coreDst[b])]))
            return false;
        g_coreParent[b] = -1;
        for (int p = g_fx.parents[size_t(g_coreDst[b])]; p >= 0 && g_coreParent[b] < 0; p = g_fx.parents[size_t(p)])
            for (size_t k = 0; k < b; ++k)
                if (g_coreDst[k] == p)
                    g_coreParent[b] = int32_t(k);
    }
    for (const char* n : kAnchorsOnly)
        if (!g_main.Add(mm::integ::CNameHash(n)))
            return false;
    for (uint64_t h : g_catalog)
        if (!g_helper.Add(h))
            return false;
    g_main.Wire(), g_helper.Wire();
    return true;
}

// ---- arming, as the plugin does it
bool Arm(er::Owner aOwner, const fs::path& aWork)
{
    const uint64_t rig = reinterpret_cast<uint64_t>(g_metaRig);
    const uint32_t count = uint32_t(g_fx.names.size());
    g_hot.armed.store(false);
    er::Disarm(), shadowcopy::Disarm(), rt::OnDisarmed();
    if (!er::SelectOwner(aOwner))
        return false;
    g_bones = g_fx.bones;
    Put<float*>(g_desc, 0x00, g_bones.data()), Put<uint32_t>(g_desc, 0x0C, count), Put<uint64_t>(g_desc, 0x18, kTag);
    PutNames(g_metaRig, 0x20, g_fx.names);
    g_hot.playerDesc.store(reinterpret_cast<uint64_t>(g_desc)), g_hot.playerRig.store(rig), g_hot.playerBones.store(count);
    g_hot.trackA.store(kTag), g_hot.trackB.store(0), g_hot.matchMode.store(0), g_hot.fault.store(false), g_hot.mmActive.store(true);
    g_hot.perspectiveWriteMaxAge.store(Hz() * 30), g_hot.mmStaleTicks.store(0);
    er::ArmChoice choice;
    bool ok = br::Load(aWork.wstring()) && br::ApplyEnabled();
    ok = posediag::PrepareCycleCensus(rig, g_fx.names, g_catalog) && ok;
    ok = br::PrepareArm(rig, g_fx.parents, g_fx.names, g_catalog) && ok;
    ok = er::ArmOwnerForRig(true, rig, count, kTag, 0, g_fx.names, g_catalog, choice) && choice.owner == aOwner && !choice.fellBack && ok;
    shadowcopy::Arm(rig, g_fx.names, g_fx.parents);
    ok = rt::OnArmed(rig, g_fx.names, g_fx.parents) && ok;
    g_hot.armed.store(true);
    return ok;
}

rt::Set Wear(int aBody, float aAngle, float aFlat = 0.f, float aTipCm = 0.f) { return rt::SetShoe(aBody, {aAngle, aFlat, aTipCm}); }

// ---- frames
struct FrameSpec
{
    bool motion = true;       // the motion pose owns the body; false = the game's animation is drawn
    bool permission = true;   // of the camera: third person
    bool fresh = true;        // the game evaluates a pose; false = the buffer of the frame before comes back
};
// Ground in model space, z = c + x * hx + y * hy (m); the default is the level of the capsule.
struct Floor { double hx = 0, hy = 0, c = 0; };
Floor g_floor[2];     // under each foot of the recorded pose, the ball a little over its rest height
bool g_traced = true; // every frame has this ground, traced; false = the check brings ground of its own, or none
void PutGround(const Floor (&aFloors)[2], int64_t aTicks) // a plane per foot, given at a place beside the ball
{
    gf::rt::Underfoot u;
    for (int s = 0; s < 2; ++s)
    {
        gf::rt::Underfoot::Foot& f = u.foot[s];
        const Floor& g = aFloors[s];
        const double nz = 1.0 / std::sqrt(1.0 + g.hx * g.hx + g.hy * g.hy);
        f.known = 1, f.x = 0.3f + 0.2f * float(s), f.y = -0.4f + 0.3f * float(s), f.h = float(g.c + g.hx * f.x + g.hy * f.y);
        f.nx = float(-g.hx * nz), f.ny = float(-g.hy * nz), f.nz = float(nz);
    }
    u.ticks = aTicks;
    gf::rt::g_underfoot.Publish(u);
}
const std::vector<float>& Frame(const FrameSpec& f = {})
{
    if (g_traced)
        PutGround(g_floor, Now());
    if (f.fresh)
        g_bones = g_fx.bones;
    const int64_t t = Now();
    g_hot.mmActive.store(f.motion);
    g_hot.perspectiveWrite.Publish(f.permission, t);
    g_mmPose.Publish(MotionPose(f.motion ? 1.f : 0.f, t));
    if (f.fresh)
        RunJob(g_main), RunJob(g_helper);
    FkDetour(g_desc, g_metaRig);
    return g_atFk;
}
void Frames(double aSeconds, const FrameSpec& f = {})
{
    const int64_t t = Now();
    do
    {
        Frame(f);
        Sleep(5);
    } while (double(Now() - t) < aSeconds * double(Hz()));
    Frame(f);
}

// ---- reading a pose
struct Feet { int32_t heel[2], toe[2], shadow[2]; };
Feet g_feet;
Quat Rot(const std::vector<float>& b, int32_t i) { const float* r = &b[size_t(i) * 12 + 4]; return {r[0], r[1], r[2], r[3]}; }
double Apart(const Quat& a, const Quat& b) // deg
{
    return 2.0 * std::acos(std::min(1.0, std::fabs(double(mm::math::QuatDot(mm::math::QuatNormalize(a), mm::math::QuatNormalize(b)))))) * 180.0 / 3.14159265358979;
}
struct ToeState { double pitch = 0, roll = 0, ballCm = 0; Vec3 ball{}; }; // deg, sine, cm over the floor along its normal
ToeState StateOf(const std::vector<float>& b, int aSide, const Floor& g = {})
{
    std::vector<int32_t> way;
    for (int32_t i = g_feet.toe[aSide]; i >= 0; i = g_fx.parents[size_t(i)])
        way.push_back(i);
    Vec3 p{};
    Quat q{};
    for (size_t k = way.size(); k-- > 0;)
    {
        const float* r = &b[size_t(way[k]) * 12];
        p = p + mm::math::QuatRotate(q, Vec3{r[0], r[1], r[2]});
        q = mm::math::QuatMul(q, Rot(b, way[k]));
    }
    const float side = aSide == 0 ? 1.f : -1.f;
    const Vec3 f = mm::math::QuatRotate(q, Vec3{side * st::kBodies[g_body].ahead, side * st::kBodies[g_body].aside, 0.f}), z = mm::math::QuatRotate(q, Vec3{0.f, 0.f, 1.f});
    const double nz = 1.0 / std::sqrt(1.0 + g.hx * g.hx + g.hy * g.hy);
    const auto along = [&](const Vec3& v) { return nz * (v.z - g.hx * v.x - g.hy * v.y); };
    return {std::asin(std::clamp(along(f), -1.0, 1.0)) * 180.0 / 3.14159265358979, std::fabs(along(z)), 100.0 * (along(p) - nz * g.c), p};
}
// The turn a toe in this state gets, written down independently of the code under test (a foot near the ground, not on its edge): of a foot
// that has just come down, or of one that stands.
double WantOf(const ToeState& t, double aAngle, bool aStands = false, double aFlat = 0.0, double aTipCm = 0.0)
{
    const double under = (g_body == 1 ? 2.32 : 1.76) - t.ballCm, sole = 57.29578 * std::clamp(under + 7.0 * t.roll, 0.0, 1.2) / (aStands ? 8.5 : 5.75);
    const double tip = (under + 2.5 * t.roll - 0.1) * (aTipCm > 0.0 ? aAngle / std::max(aTipCm - 0.1, 0.3) : 57.29578 / 7.0), sunk = std::max(sole, tip);
    const double angle = aAngle + (aStands ? std::max(aFlat - aAngle, 0.0) * std::clamp(1.0 - (sunk + std::max(-t.pitch, 0.0)) / 3.0, 0.0, 1.0) : 0.0);
    const double back = std::min(t.pitch, 0.0) + std::max(t.pitch - 0.5, 0.0) - sunk, more = aStands ? 1.0 : 0.0;
    return std::clamp(angle + std::min(back, more), 0.0, angle + more);
}
// Turn of a drawn toe against the same toe in another pose, deg about its own z, down positive.
double TurnOf(const std::vector<float>& aDrawn, const std::vector<float>& aPlain, int aSide)
{
    const Quat d = mm::math::QuatMul(mm::math::QuatInv(Rot(aPlain, g_feet.toe[aSide])), Rot(aDrawn, g_feet.toe[aSide]));
    return -2.0 * std::atan2(double(d.z), double(d.w)) * 180.0 / 3.14159265358979;
}
bool SameBits(const std::vector<float>& a, const std::vector<float>& b) { return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * 4) == 0; }
bool ShadowFollows(const std::vector<float>& b)
{
    float most = 0.f;
    for (int s = 0; s < 2; ++s)
    {
        const Quat is = Rot(b, g_feet.shadow[s]), want = mm::math::QuatMul(Rot(b, g_feet.heel[s]), Rot(b, g_feet.toe[s]));
        most = std::max({most, std::fabs(is.x - want.x), std::fabs(is.y - want.y), std::fabs(is.z - want.z), std::fabs(is.w - want.w)});
    }
    return most < 1e-6f;
}
std::string Status() { char s[400]; rt::Describe(s, sizeof s); return s; }
uint64_t Written() { const std::string s = Status(); return std::strtoull(s.c_str() + s.find("written=") + 8, nullptr, 10); }

struct Owner
{
    std::vector<float> plain, turned, gamePlain, gameTurned; // drawn records: motion pose and game animation, without and with the turn
    std::array<double, 2> turn{};
};
constexpr float kShoes = 14.0f;
bool Expected(const std::vector<float>& aDrawn, const std::vector<float>& aPlain, std::string& aWhy, std::array<double, 2>* aTurn = nullptr)
{
    bool ok = true;
    aWhy.clear();
    for (int s = 0; s < 2; ++s)
    {
        const double want = WantOf(StateOf(aPlain, s, g_traced ? g_floor[s] : Floor{}), kShoes), got = TurnOf(aDrawn, aPlain, s);
        ok = ok && std::fabs(got - want) < 0.05 && (want > 3.0 || !g_traced); // over the level a foot of the recording may be too deep
        aWhy += std::string(s ? ", right " : "left ") + Num(got) + " deg (wanted " + Num(want) + ")";
        if (aTurn)
            (*aTurn)[size_t(s)] = got;
    }
    return ok;
}
// Both toes of a drawn pose have the turn their own pose allows over the ground of the frame.
void CheckTurned(const std::vector<float>& aDrawn, const std::vector<float>& aPlain, const std::string& aWhat, bool aAlso = true)
{
    std::string why;
    const bool ok = Expected(aDrawn, aPlain, why);
    Check(ok && aAlso, aWhat + ": " + why);
}
void NewView() { Sleep(300); } // no call for longer than a view lasts without one

// The ground traced under the feet.
Vec3 Turned(float aYaw, const Vec3& v) { return {std::cos(aYaw) * v.x - std::sin(aYaw) * v.y, std::sin(aYaw) * v.x + std::cos(aYaw) * v.y, v.z}; }
void Traced(const std::string& L, const Owner& o)
{
    using Under = gf::rt::Underfoot;
    const FrameSpec game{.motion = false};
    g_traced = false;
    // the floor of a slope with the ball so far over its rest height, cm
    const auto under = [&](double aHx, double aHy, int aSide, double aOverCm) {
        Floor g{aHx, aHy, 0.0};
        const double nz = 1.0 / std::sqrt(1.0 + aHx * aHx + aHy * aHy);
        g.c = 0.01 * (StateOf(o.gamePlain, aSide, g).ballCm - st::kBodies[g_body].ballCm - aOverCm) / nz;
        return g;
    };
    bool same = true;
    int apart = 0;
    std::string got;
    for (int k = 0; k < 4; ++k)
    {
        Floor floors[2];
        for (int s = 0; s < 2; ++s)
            floors[s] = under(s ? -0.06 : 0.04, (k + s) % 2 ? 0.07 : -0.05, s, k < 2 ? -0.15 - 0.1 * s : 0.4);
        NewView();
        PutGround(floors, Now());
        const auto drawn = Frame(game);
        for (int s = 0; s < 2; ++s)
        {
            const double is = TurnOf(drawn, o.gamePlain, s), want = WantOf(StateOf(o.gamePlain, s, floors[s]), kShoes);
            same = same && std::fabs(is - want) < 0.05;
            apart += want > 0.5 && want < kShoes - 0.5;
            got += " " + Num(is) + "/" + Num(want);
        }
    }
    Check(same && apart >= 4 && Status().find("ground=1/1") != std::string::npos, L + "each foot has its own traced ground, height and slope (turn/wanted, deg):" + got);
    const Floor high[2] = {under(0, 0, 0, -3.0), under(0, 0, 1, -3.0)};
    NewView();
    PutGround(high, Now());
    const auto deep = Frame(game);
    Check(TurnOf(deep, o.gamePlain, 0) == 0.0 && TurnOf(deep, o.gamePlain, 1) == 0.0, L + "both balls 3 cm too deep in traced ground: no turn");
    NewView();
    PutGround(high, Now() - int64_t(0.06 * double(Hz())));
    Frame(game);
    CheckTurned(g_atFk, o.gamePlain, L + "the same ground 0.06 s old: the level of the capsule", Status().find("ground=0/0") != std::string::npos);
    NewView();
    PutGround(high, 0);
    CheckTurned(Frame(game), o.gamePlain, L + "the same ground without a clock: the level of the capsule");

    // the turn opens slowly in the running stage too: the ground falls away under a foot that was too deep
    {
        NewView();
        const Floor low[2] = {under(0, 0, 0, 0.5), under(0, 0, 1, 0.5)};
        const auto step = [&](const Floor (&aFloors)[2]) {
            PutGround(aFloors, Now());
            const int64_t at = Now();
            const double turn = TurnOf(Frame(game), o.gamePlain, 0);
            return std::pair<double, int64_t>{turn, at};
        };
        auto last = step(high);
        const double zero = last.first;
        double most = -1e9;
        for (int i = 0; i < 12; ++i)
        {
            Sleep(8);
            const auto now = step(low);
            most = std::max(most, now.first - last.first - 150.0 * (double(now.second - last.second) / double(Hz()) + 0.002));
            last = now;
        }
        Check(zero == 0.0 && last.first > 3.0 && most <= 0.0, L + "opening in play stays under 150 deg/s (" + Num(last.first) + " deg after 12 frames)");
    }

    // from the traces of the script to the toe: a slope in the world, traced with the capsule of the frame before, 7 cm back and turned
    mm::bodyheight::LegRig legs;
    const bool rigged = legs.Init(CoreDb{});
    mm::bodyheight::rt::PublishRig(legs), mm::bodyheight::rt::SetTransformSource(reinterpret_cast<uintptr_t>(g_component));
    const float yaw = 0.7f, capX = -0.06f, capY = 0.04f;
    const auto world = [](double x, double y) { return 0.05 * x - 0.08 * y - 0.004; };
    const auto trace = [&](bool aLeft, bool aRight) {
        const bool hit[2] = {aLeft, aRight};
        float at[2][3], n[2][3];
        const double nz = 1.0 / std::sqrt(1.0 + 0.05 * 0.05 + 0.08 * 0.08);
        for (int s = 0; s < 2; ++s)
        {
            const Vec3 b = Turned(yaw, StateOf(o.plain, s).ball);
            at[s][0] = capX + b.x, at[s][1] = capY + b.y, at[s][2] = float(world(at[s][0], at[s][1]));
            n[s][0] = float(-0.05 * nz), n[s][1] = float(0.08 * nz), n[s][2] = float(nz);
        }
        gf::rt::PublishSamples(hit, at, n, capX, capY, 0.f, yaw, Now());
    };
    gf::rt::SetEnabled(true), gf::rt::PublishGate(true, false);
    Frame();
    Sleep(2);
    trace(true, true);
    Sleep(2);
    Frame();
    Under u;
    bool placed = gf::rt::g_underfoot.Read(u);
    double off = 0.0;
    for (int s = 0; s < 2; ++s)
    {
        const Vec3 b = StateOf(o.plain, s).ball, w = Turned(yaw, b); // drawn at the origin of the world with the same turn
        const Under::Foot& f = u.foot[s];
        off = std::max(off, std::fabs(f.h - (f.nx * (b.x - f.x) + f.ny * (b.y - f.y)) / f.nz - world(w.x, w.y)));
        placed = placed && f.known == 1;
    }
    Check(rigged && placed && off < 1e-4 && Status().find("ground=1/1") != std::string::npos,
          L + "traces of the capsule of the frame before lie where they were in the world (off by " + Num(100 * off, "%.4f") + " cm), in the frame that uses them");
    const auto ground = [&] { const std::string line = Status(); return line.substr(line.find("ground=") + 7, 3); };
    const auto next = [&] { Sleep(2), trace(true, true), Sleep(2), Frame(); return ground(); };
    trace(true, false), Sleep(2), Frame();
    const std::string oneFoot = ground();
    trace(true, true), Sleep(110), Frame();
    const std::string old = ground();
    const std::string fresh = next();
    gf::rt::PublishGate(true, false, true);
    const std::string platform = next();
    gf::rt::PublishGate(false, false);
    const std::string closed = next();
    gf::rt::PublishGate(true, false), Sleep(2), Frame();
    const std::string before = ground(); // the last traces are older than the moment the gate opened
    const std::string open = next();
    gf::rt::SetEnabled(false), Sleep(60), Frame();
    const std::string off_ = ground();
    gf::rt::SetEnabled(true);
    Frame();
    const std::string on = next();
    Check(oneFoot == "1/0" && old == "0/0" && fresh == "1/1" && platform == "0/0" && closed == "0/0" && before == "0/0" && open == "1/1" && off_ == "0/0" && on == "1/1",
          L + "no traced ground: a miss " + oneFoot + ", traces 0.11 s old " + old + ", on a moving platform " + platform + ", in the air " + closed + ", before the first trace after it " +
              before + ", the ground stage switched off " + off_);
    mm::bodyheight::rt::SetTransformSource(0);
    Frame();
    Check(ground() == "0/0" && gf::rt::g_underfoot.Read(u) && u.ticks == 0, L + "no place of the player: no traced ground");

    // the mapping itself: body metres, a missing or steep normal, a hit far from the capsule, a teleport
    gf::Samples smp;
    smp.ticks = 1, smp.capX = 10.f, smp.capY = 5.f;
    smp.foot[0] = {1, 0.2f, 0.1f, 7.11f, 0.f, 0.f, 0.f}, smp.foot[1] = {1, 0.1f, 0.3f, 7.22f, 0.6f, 0.f, 0.3f};
    const float drawn[3] = {10.f, 5.11f, 7.f}, far_[3] = {10.f, 5.6f, 7.f}, up[3] = {10.f, 5.f, 6.4f};
    const Under m = gf::rt::UnderfootOf(smp, drawn, true, 0.f, 1.1f, 9);
    Check(m.ticks == 9 && m.foot[0].known && m.foot[1].known && std::fabs(m.foot[0].h - 0.1f) < 1e-5f && std::fabs(m.foot[1].h - 0.2f) < 1e-5f && std::fabs(m.foot[0].x - 0.2f / 1.1f) < 1e-5f &&
              std::fabs(m.foot[0].y + 0.01f / 1.1f) < 1e-5f && m.foot[0].nz == 1.f && m.foot[1].nz == 1.f && m.foot[1].nx == 0.f,
          L + "traced ground in metres of the unscaled body; without a usable normal, or steeper than 60 deg, level");
    const Under gone = gf::rt::UnderfootOf(smp, far_, true, 0.f, 1.f, 9), above = gf::rt::UnderfootOf(smp, up, true, 0.f, 1.f, 9);
    Check(!gone.foot[0].known && !gone.foot[1].known && !above.foot[0].known && !above.foot[1].known, L + "after a teleport, or 0.7 m from the capsule: not the ground of this foot");
    gf::rt::PublishGate(false, false), gf::rt::SetEnabled(false);
    mm::bodyheight::rt::PublishRig({});
    g_traced = true;
    NewView();
    Frame();
}

// The three numbers of the shoes on their way to the toe: a standing foot that lies flat, one that is a little too deep, one with its tip low.
void Shoes(const std::string& L, const Owner& o)
{
    const FrameSpec game{.motion = false};
    g_traced = false;
    std::string got;
    bool same = true;
    double apart = 0.0;
    for (const auto& [flat, tip] : {std::pair{16.f, 1.9f}, std::pair{16.f, 0.6f}, std::pair{0.f, 0.f}})
    {
        Floor floors[2]; // the left foot flat, the right one so deep that the tip decides
        for (int s = 0; s < 2; ++s)
        {
            const ToeState z = StateOf(o.gamePlain, s);
            floors[s].hy = std::tan(z.pitch * st::kDegToRad), floors[s].c = 0.0;
            const double nz = 1.0 / std::sqrt(1.0 + floors[s].hy * floors[s].hy);
            floors[s].c = 0.01 * (StateOf(o.gamePlain, s, floors[s]).ballCm - st::kBodies[g_body].ballCm + (s ? 0.75 : -0.2)) / nz;
        }
        Wear(g_body, 12.f, flat, tip);
        NewView();
        const int64_t start = Now();
        while (double(Now() - start) < 0.7 * double(Hz()))
            PutGround(floors, Now()), Frame(game), Sleep(5);
        for (int s = 0; s < 2; ++s)
        {
            const double is = TurnOf(g_atFk, o.gamePlain, s), want = WantOf(StateOf(o.gamePlain, s, floors[s]), 12.0, true, flat, tip);
            same = same && std::fabs(is - want) < 0.05;
            apart = std::max(apart, std::fabs(want - WantOf(StateOf(o.gamePlain, s, floors[s]), 12.0, true)));
            got += " " + Num(is) + "/" + Num(want);
        }
    }
    Check(same && apart > 2.0, L + "shoes of 12 deg with flat angle and tip height 16/1.9, 16/0.6 and without, feet that stand (turn/wanted, deg):" + got);
    Wear(g_body, kShoes);
    g_traced = true;
    NewView();
    Frame();
}

// A vehicle seat: the ground stage is closed and the published pose stands elsewhere. The script traces the street under the drawn feet.
// The body sits 15 cm lower than the player's place, so nothing here can come from the level of the capsule.
void SinkPose(float aMetres) // the hips of the game's pose, straight down in the model
{
    static float held[3];
    const int32_t hips = Find(std::string("Hips"));
    float* const own = &g_fx.bones[size_t(hips) * 12];
    if (aMetres > 0.f)
    {
        Quat q{};
        std::vector<int32_t> way;
        for (int32_t i = g_fx.parents[size_t(hips)]; i >= 0; i = g_fx.parents[size_t(i)])
            way.push_back(i);
        for (size_t k = way.size(); k-- > 0;)
            q = mm::math::QuatMul(q, Rot(g_fx.bones, way[k]));
        const Vec3 d = mm::math::QuatRotate(mm::math::QuatInv(q), Vec3{0.f, 0.f, -aMetres});
        std::memcpy(held, own, 12);
        own[0] += d.x, own[1] += d.y, own[2] += d.z;
    }
    else
        std::memcpy(own, held, 12);
    for (size_t i = 0; i + 1 < g_main.pairs.size(); i += 2) // the game's mapping writes the same record
        if (int32_t(g_main.pairs[i + 1]) == hips)
            std::memcpy(&g_main.source[size_t(g_main.pairs[i]) * 12], own, 12);
}
void Seated(const std::string& L)
{
    namespace bs = mm::bodyscale;
    const FrameSpec seat{.motion = false, .permission = false}, foot{.motion = false};
    const uint64_t rig = reinterpret_cast<uint64_t>(g_metaRig);
    const float rest = st::kBodies[g_body].ballCm;
    g_traced = false;
    mm::bodyheight::LegRig legs;
    const bool rigged = legs.Init(CoreDb{});
    mm::bodyheight::rt::PublishRig(legs), mm::bodyheight::rt::SetTransformSource(reinterpret_cast<uintptr_t>(g_component));
    gf::rt::SetEnabled(true), gf::rt::PublishGate(false, false);
    SinkPose(0.15f);
    rt::OnDisarmed();
    const std::vector<float> plain = Frame(foot);
    rt::OnArmed(rig, g_fx.names, g_fx.parents);

    // the world of a frame: where and how the player is drawn, where the capsule was when the script traced, how long ago
    struct Scene
    {
        Vec3 at{12.f, -7.f, 3.f}, traceAt{12.f, -7.f, 3.f}, axis{1.f, 0.f, 0.f}; // axis, leanDeg: how the body leans with the vehicle
        float yaw = 0.7f, leanDeg = 0.f, size = 1.f, bias = 0.f;
        double age = 0.0;
        float aside = 0.f;    // m, a trace of the left foot so far beside the point asked for
        Floor street[2];      // as the drawn body sees it, under each foot
        Quat Rotation() const
        {
            const float h = 0.5f * leanDeg * st::kDegToRad, y = 0.5f * yaw;
            return mm::math::QuatMul(Quat{axis.x * std::sin(h), axis.y * std::sin(h), 0.f, std::cos(h)}, Quat{0.f, 0.f, std::sin(y), std::cos(y)});
        }
    };
    const auto under = [&](Scene& c, double aLeftCm, double aRightCm, double aFall = 0.0) { // the balls so far over their rest height above the street
        for (int s = 0; s < 2; ++s)
        {
            Floor& g = c.street[s];
            g = {0.0, aFall, 0.0};
            const double nz = 1.0 / std::sqrt(1.0 + aFall * aFall);
            g.c = 0.01 * (StateOf(plain, s, g).ballCm - rest - (s ? aRightCm : aLeftCm)) / nz;
        }
    };
    double beside = 0.0;
    bool heels = false, published = false;
    const auto script = [&](const Scene& c) { // the script's part of a frame; false = it is not asked to trace
        bs::SetArmed(c.size != 1.f), bs::g_applied.store(c.size), bs::g_heightOnly.store(c.size), bs::g_stepTicks.store(Now());
        gf::rt::SetBias(c.bias);
        mm::integ::PoseSnapshot pose = MotionPose(0.f, Now());
        pose.pose[0] += 0.4f;
        gf::rt::ProbeFromPose(pose.pose, pose.numBones, 1.0f / 60.0f);
        published = gf::rt::g_probe.valid && !gf::rt::g_probe.seat;
        if (!gf::rt::g_probe.valid || !gf::rt::GateOpen())
            return false;
        bool hit[2];
        float at[2][3], n[2][3], unused[2];
        const Quat q = c.Rotation();
        for (int s = 0; s < 2; ++s)
        {
            hit[s] = gf::rt::ProbePoint(s, c.traceAt.x, c.traceAt.y, c.yaw, at[s][0], at[s][1]);
            const Vec3 b = Turned(c.yaw, StateOf(plain, s).ball) * c.size;
            beside = std::max({beside, std::fabs(double(at[s][0] - c.traceAt.x - b.x)), std::fabs(double(at[s][1] - c.traceAt.y - b.y))});
            heels = heels || gf::rt::HeelPoint(s, unused[0], unused[1]);
            at[s][0] += s == 0 ? c.aside : 0.f;
            // the street of this foot in the world, straight under the point
            const Floor& g = c.street[s];
            const Vec3 on = c.at + mm::math::QuatRotate(q, Vec3{0.f, 0.f, float(g.c)} * c.size), up = mm::math::QuatRotate(q, mm::math::Vec3{float(-g.hx), float(-g.hy), 1.f} * float(1.0 / std::sqrt(1.0 + g.hx * g.hx + g.hy * g.hy)));
            at[s][2] = on.z - (up.x * (at[s][0] - on.x) + up.y * (at[s][1] - on.y)) / up.z + c.bias;
            n[s][0] = up.x, n[s][1] = up.y, n[s][2] = up.z;
        }
        gf::rt::PublishSamples(hit, at, n, c.traceAt.x, c.traceAt.y, c.traceAt.z, c.yaw, Now() - int64_t(c.age * double(Hz())));
        return true;
    };
    const auto ground = [&] { const std::string line = Status(); return line.substr(line.find("ground=") + 7, 3); };
    const auto once = [&](const Scene& c, const FrameSpec& aFrame) { Place(c.at, c.Rotation()), Frame(aFrame); return ground(); };
    const auto run = [&](const Scene& c, const FrameSpec& aFrame, bool aScript) { // a third of a second: the feet stand
        const int64_t t = Now();
        do
        {
            if (aScript)
                script(c);
            once(c, aFrame), Sleep(5);
        } while (double(Now() - t) < 0.33 * double(Hz()));
        return std::array<double, 2>{TurnOf(g_atFk, plain, 0), TurnOf(g_atFk, plain, 1)};
    };
    Scene still;
    for (int i = 0; i < 10; ++i)
        script(still); // whatever a seat before this one left is over
    const bool asked = script(still);
    vt::Abort();
    vt::SetVehicleCapture(true, rig), vt::SetMountTpp(true);
    under(still, -0.4, -1.0);
    const auto blind = run(still, seat, false);
    const auto counts = [&](const std::string& aWhat, const Scene& c, const FrameSpec& aFrame = {.motion = false, .permission = false}) {
        NewView();
        const auto turn = run(c, aFrame, true);
        const std::string traced = ground();
        double off = 0.0, gained = 0.0;
        std::string got;
        for (int s = 0; s < 2; ++s)
        {
            const double want = WantOf(StateOf(plain, s, c.street[s]), kShoes, true);
            off = std::max(off, std::fabs(turn[size_t(s)] - want)), gained = std::max(gained, std::fabs(want - blind[size_t(s)]));
            got += std::string(s ? ", right " : "left ") + Num(turn[size_t(s)]) + " deg (wanted " + Num(want) + ", without it " + Num(blind[size_t(s)]) + ")";
        }
        Check(rigged && traced == "1/1" && off < 0.06 && gained > 0.5, L + aWhat + ": " + got + ", traced " + traced);
        return turn;
    };
    const auto low = counts("seat, the street under the feet counts", still);
    Check(!asked && beside < 1e-4 && !heels, L + "seat: traced under the drawn balls (off by " + Num(100.0 * beside, "%.4f") + " cm), no heels; not before the seat");
    counts("... also with the camera's permission", still, foot);
    Scene c = still;
    c.size = 1.05f;
    under(c, -0.4, -1.0);
    counts("... for a taller V", c);
    Check(beside < 1e-4, L + "seat, taller V: traced under the drawn balls (off by " + Num(100.0 * beside, "%.4f") + " cm)");
    c = still, c.bias = 0.012f;
    counts("... with the traces 1.2 cm too high, as their calibration says", c);
    c = still, under(c, -0.4, -0.6, 0.1), c.traceAt = c.at + Vec3{0.09f, -0.07f, 0.01f};
    counts("... on a slope, V 11 cm further than the traces", c);
    c = still, c.traceAt.z += 1.4f * 0.04f, c.age = 0.04;
    counts("... while V sinks at 1.4 m/s on the way out, the traces 0.04 s old", c);
    c = still, c.leanDeg = 7.f;
    counts("... with the vehicle 7 deg nose up on a street that rises the same", c);
    c.axis = {0.6f, 0.8f, 0.f}, c.leanDeg = -9.f;
    counts("... with the vehicle 9 deg over to a side", c);

    // what is no ground of these feet
    c = still, under(c, 4.0, 2.5);
    NewView(); // high over the level the turn opens slowly: compared without that
    const auto peg = run(c, seat, true);
    const std::string one = ground();
    Check(one == "0/1" && std::fabs(peg[0] - blind[0]) < 0.05, L + "seat, one foot 4 cm over the street, the other 2.5: only that one has traced ground (" + one + "), the first " + Num(peg[0]) + " deg as without");
    script(still);
    const std::string again = once(still, seat);
    Sleep(110);
    const std::string old = once(still, seat);
    c = still, c.aside = 0.3f, script(c);
    const std::string elsewhere = once(still, seat);
    c = still, c.traceAt.z += 0.4f, script(c);
    const std::string other = once(still, seat);
    script(still), Place(still.at, Quat{0.f, 0.f, 0.f, 0.f}), Frame(seat);
    const std::string noTurn = ground();
    mm::bodyheight::rt::SetTransformSource(0), script(still);
    const std::string nowhere = once(still, seat);
    mm::bodyheight::rt::SetTransformSource(reinterpret_cast<uintptr_t>(g_component));
    gf::rt::SetEnabled(false);
    const bool off_ = script(still);
    const std::string disabled = once(still, seat);
    gf::rt::SetEnabled(true);
    Check(again == "1/1" && old == "0/0" && elsewhere == "0/1" && other == "0/0" && noTurn == "0/0" && nowhere == "0/0" && !off_ && disabled == "0/0",
          L + "seat, no traced ground: 0.11 s old " + old + ", 0.3 m beside the left foot " + elsewhere + ", a capsule 0.4 m higher " + other + ", a rotation of length 0 " + noTurn +
              ", no place of the player " + nowhere + ", the ground stage switched off " + disabled);
    script(still), once(still, seat), script(still);
    gf::rt::PublishGate(true, false); // V is back on foot for the ground stage, the traces are those of the seat
    const std::string open = once(still, seat);
    script(still);
    Check(open == "0/0" && published, L + "seat with the ground stage open: the traces of the seat do not count (" + open + "), the published feet are traced again");
    gf::rt::PublishGate(false, false);

    // a recording of the pose changes nothing
    {
        mm::bodytrace::Map map;
        map.rig = rig, map.rigCount = uint32_t(g_fx.names.size());
        for (uint32_t n = 0; n < mm::bodytrace::kMaxBones; ++n)
            map.index[n] = Find(std::string(mm::bodytrace::kNames[n]));
        run(still, seat, true);
        const bool armed = mm::bodytrace::g_capture.Arm(map, 1);
        script(still);
        const std::string recorded = once(still, seat);
        auto frame = std::make_unique<mm::bodytrace::Frame>();
        Check(armed && mm::bodytrace::g_capture.Pop(*frame) && recorded == "1/1" && std::fabs(TurnOf(g_atFk, plain, 1) - low[1]) < 0.05, L + "seat, a frame that is recorded: the same ground (" + recorded + ")");
    }
    // the way out: the vehicle is gone, the permission of the camera not there yet
    vt::SetMountTpp(false);
    script(still);
    const std::string left_ = once(still, seat);
    script(still);
    const std::string leftAgain = once(still, seat);
    Check(left_ == "1/1" && leftAgain == "1/1" && std::fabs(TurnOf(g_atFk, plain, 1) - low[1]) < 0.05, L + "seat left, before the camera's permission: the street still counts (" + left_ + ")");
    // on foot with the ground stage closed (a climb, the air): nothing changes, and the script is not asked any more
    vt::SetVehicleCapture(false, 0), vt::Abort();
    script(still);
    const std::string climb = once(still, foot);
    int left = 0;
    while (left < 20 && script(still))
        ++left;
    Check(climb == "0/0" && left <= 7, L + "on foot with the ground stage closed: traces of the seat do not count (" + climb + "), the script stops after " + std::to_string(left) + " frames");
    SinkPose(0.f), Place();
    bs::SetArmed(false), bs::g_applied.store(1.f), bs::g_heightOnly.store(1.f);
    gf::rt::SetBias(0.f), gf::rt::SetEnabled(false);
    mm::bodyheight::rt::PublishRig({}), mm::bodyheight::rt::SetTransformSource(0);
    g_traced = true;
    NewView();
    Frame();
}

Owner RunOwner(er::Owner aOwner, const fs::path& aWork)
{
    Owner o;
    const std::string L = aOwner == er::Owner::Mapping ? "early owner: " : "late owner: ";
    std::string why;
    Wear(g_body, 0.f), rt::SetOn(true);
    Check(Arm(aOwner, aWork) && er::CurrentOwner() == aOwner && Status().find("stage=ready") != std::string::npos, L + "armed, " + Status());

    // shoes that are found before the first frame of a view: at once
    Frames(0.05);
    Frame({.permission = false});
    Wear(g_body, kShoes);
    Sleep(50);
    const auto firstFrame = Frame();
    Wear(g_body, 0.f);
    Frames(0.3);
    CheckTurned(firstFrame, g_atFk, L + "shoes found 0.05 s before the first frame of a view: the whole turn in that frame");

    // no shoes that ask for a turn: as without the stage
    const uint64_t written0 = Written();
    o.plain = Frame();
    o.gamePlain = Frame({.motion = false});
    rt::OnDisarmed();
    const bool same = SameBits(o.plain, Frame()) && SameBits(o.gamePlain, Frame({.motion = false}));
    rt::OnArmed(reinterpret_cast<uint64_t>(g_metaRig), g_fx.names, g_fx.parents);
    Check(same && Written() == written0, L + "angle 0: every bit as without the stage, nothing written");
    Check(std::fabs(TurnOf(o.plain, o.gamePlain, 0) - kMotionToeDeg) < 0.05, L + "the motion pose brings toes of its own (" + Num(TurnOf(o.plain, o.gamePlain, 0)) + " deg)");

    // shoes: eased in, then the turn the pose of each toe allows
    Wear(g_body, kShoes);
    const double early = std::max(TurnOf(Frame(), o.plain, 0), TurnOf(g_atFk, o.plain, 1));
    Check(early < 2.0, L + "other shoes on the drawn body start from nothing (" + Num(early) + " deg in the first frame)");
    Frames(0.35);
    o.turned = g_atFk;
    const bool whole = Expected(o.turned, o.plain, why, &o.turn);
    Check(whole, L + "motion pose: " + why);
    Check(ShadowFollows(o.turned), L + "shadow toes = heel * turned toe");
    bool others = true, places = true;
    int changed = 0;
    for (size_t i = 0; i < g_fx.names.size(); ++i)
    {
        const float* a = &o.plain[i * 12];
        const float* b = &o.turned[i * 12];
        const bool mine = int32_t(i) == g_feet.toe[0] || int32_t(i) == g_feet.toe[1] || int32_t(i) == g_feet.shadow[0] || int32_t(i) == g_feet.shadow[1];
        if (std::memcmp(a, b, 48) == 0)
            continue;
        ++changed;
        if (mine)
            places = places && std::memcmp(a, b, 16) == 0 && std::memcmp(a + 8, b + 8, 16) == 0;
        else if (std::find(g_catalog.begin(), g_catalog.end(), g_fx.names[i]) == g_catalog.end())
            others = false;
    }
    Check(others && places, L + "only the toes turn, no place moves (" + std::to_string(changed) + " records differ, skin helpers included)");
    Frames(0.15, {.motion = false});
    o.gameTurned = g_atFk;
    CheckTurned(o.gameTurned, o.gamePlain, L + "game animation, with the shadow toes", ShadowFollows(o.gameTurned));

    // one buffer again and again
    for (int i = 0; i < 8; ++i)
        Frame({.motion = false, .fresh = false});
    Check(SameBits(g_atFk, o.gameTurned), L + "the same buffer nine times: one turn");
    rt::OnDisarmed(), rt::OnArmed(reinterpret_cast<uint64_t>(g_metaRig), g_fx.names, g_fx.parents);
    Check(SameBits(Frame({.motion = false, .fresh = false}), o.gameTurned), L + "the same buffer after a new arming: still one turn");

    // the recording of the pose
    {
        mm::bodytrace::Map map;
        map.rig = reinterpret_cast<uint64_t>(g_metaRig), map.rigCount = uint32_t(g_fx.names.size());
        int slot[2] = {-1, -1};
        for (uint32_t n = 0; n < mm::bodytrace::kMaxBones; ++n)
        {
            map.index[n] = Find(std::string(mm::bodytrace::kNames[n]));
            for (int s = 0; s < 2; ++s)
                if (map.index[n] == g_feet.toe[s])
                    slot[s] = int(n);
        }
        Frames(0.1);
        const bool armed = mm::bodytrace::g_capture.Arm(map, 1);
        Frame();
        auto frame = std::make_unique<mm::bodytrace::Frame>();
        const bool have = armed && slot[0] >= 0 && slot[1] >= 0 && mm::bodytrace::g_capture.Pop(*frame);
        bool held = have, before = have;
        for (int s = 0; have && s < 2; ++s)
        {
            held = held && std::memcmp(frame->stage[1][slot[s]], &g_atFk[size_t(g_feet.toe[s]) * 12], 48) == 0;
            before = before && std::memcmp(frame->stage[0][slot[s]] + 4, &g_atFk[size_t(g_feet.toe[s]) * 12 + 4], 16) != 0;
        }
        CheckTurned(g_atFk, o.plain, L + "a recording holds the toes as they are drawn", held && before);
    }

    // first person and back
    const std::vector<float> firstPerson = Frame({.permission = false});
    rt::OnDisarmed();
    const bool bare = SameBits(firstPerson, Frame({.permission = false}));
    rt::OnArmed(reinterpret_cast<uint64_t>(g_metaRig), g_fx.names, g_fx.parents);
    Check(bare, L + "first person: every bit as without the stage");
    NewView();
    CheckTurned(Frame(), o.plain, L + "back in third person, the first frame");
    Wear(g_body, 8.f);
    Frames(0.25);
    Frame({.permission = false});
    Wear(g_body, kShoes);
    NewView();
    CheckTurned(Frame(), o.plain, L + "other shoes put on in first person, the first frame of the next view");

    // a seat with the third-person body: no permission of the camera, only the vehicle's
    {
        vt::Abort();
        vt::SetVehicleCapture(true, reinterpret_cast<uint64_t>(g_metaRig)), vt::SetMountTpp(true);
        Frames(0.1, {.motion = false, .permission = false});
        CheckTurned(g_atFk, o.gamePlain, L + "seat");
        vt::SetMountTpp(false);
        Check(TurnOf(Frame({.motion = false, .permission = false}), o.gamePlain, 0) > 3.0, L + "seat left: the call before the camera's permission still belongs to it");
        Sleep(130); // two or three frames of a slow machine
        Check(TurnOf(Frame({.motion = false, .permission = false}), o.gamePlain, 0) > 3.0, L + "seat left for 0.13 s: still");
        Sleep(260);
        Check(TurnOf(Frame({.motion = false, .permission = false}), o.gamePlain, 0) == 0.0, L + "seat left for more than 0.25 s without the camera's permission: no turn");
        vt::SetVehicleCapture(false, 0), vt::Abort();
    }

    // the ragdoll owns the pose
    ragdoll::g_episode.Begin(0.0), ragdoll::g_episode.Tick(true, 0.1);
    Frames(0.1);
    CheckTurned(g_atFk, o.gamePlain, L + "ragdoll, with the shadow toes", ragdoll::GameOwned() && ShadowFollows(g_atFk));
    ragdoll::g_episode.Abort(5.0);

    Traced(L, o);
    Shoes(L, o);
    Seated(L);

    // an unknown body, another skeleton
    const std::vector<float> plainNow = [&] { rt::OnDisarmed(); return Frame(); }();
    rt::OnArmed(reinterpret_cast<uint64_t>(g_metaRig), g_fx.names, g_fx.parents);
    mm::integ::SetKnownBody(-1); // the game's own animations drive V: the motion pose, which names the body, is off
    NewView();
    const bool named = Expected(Frame(), plainNow, why);
    Wear(1 - g_body, 0.f);
    NewView();
    const std::vector<float> other = Frame();
    Wear(g_body, kShoes); // the angle is not new, the body is
    NewView();
    std::string again;
    const bool back = Expected(Frame(), plainNow, again);
    mm::integ::SetKnownBody(g_body);
    Check(named && back, L + "no body is reported: the body of the last angle, " + again);
    Check(TurnOf(other, plainNow, 0) == 0.0 && TurnOf(other, plainNow, 1) == 0.0, L + "... and that body's angle");
    auto names = g_fx.names;
    names[size_t(g_feet.heel[1])] ^= 1;
    const bool refused = !rt::OnArmed(reinterpret_cast<uint64_t>(g_metaRig), names, g_fx.parents);
    Check(refused && SameBits(Frame(), plainNow) && Status().find("stage=other-skeleton") != std::string::npos, L + "another skeleton: every bit as without the stage");
    rt::OnArmed(reinterpret_cast<uint64_t>(g_metaRig), g_fx.names, g_fx.parents);

    // the switch
    Frames(0.3);
    const bool wasOn = Expected(g_atFk, o.plain, why);
    Check(rt::SetOn(false) && !rt::SetOn(false) && !rt::On(), L + "switched off once");
    const double first = TurnOf(Frame(), o.plain, 0);
    Frames(0.25);
    const uint64_t written = Written();
    Check(wasOn && first > 0.5 * TurnOf(o.turned, o.plain, 0) && SameBits(g_atFk, o.plain), L + "switched off: eased out (" + Num(first) + " deg in the first frame), then every bit");
    Frames(0.05);
    rt::Stage(nullptr, g_metaRig, Now()); // looked at, it would end the stage
    Check(rt::Off() == rt::OffReason::None, L + "switched off: the pose is not even looked at");
    Check(Written() == written && Status().rfind("on=0 angle=", 0) == 0, L + "switched off: nothing written any more, " + Status());
    rt::SetOn(true);
    Frames(0.3);
    CheckTurned(g_atFk, o.plain, L + "switched on again");
    g_hot.armed.store(false);
    return o;
}

void Settings()
{
    using rt::Set;
    Check(Wear(1, 14.f) == Set::Changed && Wear(1, 14.f) == Set::Same && rt::ShoeOf(1).angle == 14.f && rt::ShoeOf(0).angle == 0.f, "angle: kept per body, the same again changes nothing");
    Check(Wear(0, 33.f) == Set::Changed && rt::ShoeOf(0).angle == 20.f && Wear(0, -2.f) == Set::Changed && rt::ShoeOf(0).angle == 0.f, "angle: kept between 0 and 20");
    Check(Wear(3, 14.f) == Set::Refused && Wear(-1, 14.f) == Set::Refused && Wear(1, NAN) == Set::Refused &&
              Wear(1, INFINITY) == Set::Refused && rt::ShoeOf(1).angle == 14.f, "angle: another body or no number is refused, nothing changes");
    const auto is = [](float aAngle, float aFlat, float aTip) { const st::Shoe s = rt::ShoeOf(0); return s.angle == aAngle && s.flat == aFlat && s.tipCm == aTip; };
    Check(Wear(0, 12.f, 16.f, 1.5f) == Set::Changed && is(12.f, 16.f, 1.5f) && Wear(0, 12.f, 16.f, 1.5f) == Set::Same && Wear(0, 12.f, 16.f, 1.4f) == Set::Changed && is(12.f, 16.f, 1.4f) &&
              Wear(0, 12.f, 15.f, 1.4f) == Set::Changed && is(12.f, 15.f, 1.4f), "flat angle and tip height: kept with the angle, a change of one of them is a change");
    Check(Wear(0, 12.f, 9.f, -1.f) == Set::Changed && is(12.f, 12.f, 0.f) && Wear(0, 12.f, 25.f, 1.f) == Set::Changed && is(12.f, 20.f, 1.f), "flat angle: at least the angle, at most 20; no tip under the ground");
    Check(Wear(0, 12.f, NAN, 1.f) == Set::Refused && Wear(0, 12.f, 14.f, INFINITY) == Set::Refused && is(12.f, 20.f, 1.f) && Wear(0, 0.f) == Set::Changed && is(0.f, 0.f, 0.f),
          "flat angle or tip height no number: refused, nothing changes");
    Check(rt::On(), "on by default");
    Check(Status().rfind("on=1 angle=0.00/14.00 flat=0.00/14.00 tip=0.00/0.00 body=-1 stage=not-armed turn=0.0/0.0 pitch=0.0/0.0 ball=0.00/0.00 ground=0/0 written=0 refused=0", 0) == 0,
          "status before arming: " + Status());
    Wear(1, 0.f);
}

// The other stages of the drawn body around the turn: bone lengths and the first copy to the shadow skeleton before it, width, depth, waist,
// the second copy and the height at Root after it. The turn is the same, the shadow toe hangs on its heel with place and size, and both
// recordings hold the toe as it is drawn.
void Together(er::Owner aOwner, const fs::path& aWork)
{
    namespace bs = mm::bodyscale;
    namespace bf = mm::bodyfigure;
    namespace bt = mm::bodytrace;
    namespace sh = bodyshaperuntime;
    const uint64_t rig = reinterpret_cast<uint64_t>(g_metaRig);
    const std::string L = aOwner == er::Owner::Mapping ? "early owner, " : "late owner, ";
    Wear(g_body, 0.f), rt::SetOn(true);
    bool ok = Arm(aOwner, aWork);
    bf::g_meshReady.store(br::MeshLengthsArmed());
    ok = bodylengthsruntime::OnArmed(rig, g_fx.names, g_fx.parents) && ok;
    ok = sh::OnArmed(rig, g_fx.names, g_fx.parents) == mm::bodyshape::RigStatus::Ready && ok;
    bs::SetArmed(true);
    Check(ok, L + "lengths and figure armed");
    bs::Driver height;
    sh::Stepper shape;
    bf::Driver figure;
    float size = 1.f;
    bool slim = false;
    const auto step = [&] {
        bf::g_own.store(slim);
        height.Reset(), shape.Reset(), figure.Reset();
        height.Step({true, false, false, size}, 0.016f);
        const float length = shape.Step(height, true, g_body, true, 0.016f);
        bs::g_heightOnly.store(height.Factor()), bs::g_applied.store(bs::WithLength(height.Factor(), length)), bs::g_stepTicks.store(Now());
        figure.Step({slim, true, false, false, g_body}, 0.016f);
    };
    const auto run = [&](double aSeconds) {
        const int64_t t = Now();
        do
            step(), Frame(), Sleep(5);
        while (double(Now() - t) < aSeconds * double(Hz()));
        step();
        return Frame();
    };
    const auto place = [&](const std::vector<float>& b, int s) { // the shadow toe against heel * toe: place, turn and size
        const float *h = &b[size_t(g_feet.heel[s]) * 12], *t = &b[size_t(g_feet.toe[s]) * 12], *x = &b[size_t(g_feet.shadow[s]) * 12];
        const Vec3 p = Vec3{h[0], h[1], h[2]} + mm::math::QuatRotate(Quat{h[4], h[5], h[6], h[7]}, Vec3{h[8] * t[0], h[9] * t[1], h[10] * t[2]});
        const Quat q = mm::math::QuatMul(Quat{h[4], h[5], h[6], h[7]}, Quat{t[4], t[5], t[6], t[7]});
        double d = 0;
        for (const double v : {x[0] - p.x, x[1] - p.y, x[2] - p.z, x[4] - q.x, x[5] - q.y, x[6] - q.z, x[7] - q.w, x[8] - h[8] * t[8], x[9] - h[9] * t[9], x[10] - h[10] * t[10]})
            d = std::max(d, std::fabs(double(v)));
        return d;
    };
    const auto own = [&](size_t i) {
        const int32_t k = int32_t(i);
        return k == g_feet.toe[0] || k == g_feet.toe[1] || k == g_feet.shadow[0] || k == g_feet.shadow[1] || std::find(g_catalog.begin(), g_catalog.end(), g_fx.names[i]) != g_catalog.end();
    };
    double ref[2] = {};
    for (const auto& [name, tall] : {std::pair{"the game's body", 1.f}, std::pair{"figure and height x1.056", 1.056f}})
    {
        size = tall, slim = tall != 1.f;
        Wear(g_body, 0.f);
        const std::vector<float> plain = run(0.5);
        Wear(g_body, kShoes);
        const std::vector<float> turned = run(0.35);
        std::string why;
        bool others = true;
        for (size_t i = 0; i < g_fx.names.size(); ++i)
            others = others && (own(i) || std::memcmp(&plain[i * 12], &turned[i * 12], 48) == 0);
        double is[2] = {TurnOf(turned, plain, 0), TurnOf(turned, plain, 1)};
        if (!slim)
            ref[0] = is[0], ref[1] = is[1];
        Check(others && is[0] > 3.0 && is[1] > 3.0 && std::fabs(is[0] - ref[0]) < 0.02 && std::fabs(is[1] - ref[1]) < 0.02,
              L + name + ": the same turn, nothing else moves (" + Num(is[0]) + "/" + Num(is[1]) + " deg)");
        if (slim)
            Check(turned[size_t(Find(std::string("Root"))) * 12 + 8] > 1.04f && place(turned, 0) < 1e-5 && place(turned, 1) < 1e-5, L + name + ": the shadow toe hangs on its heel, place, turn and size");
        bt::Map map;
        map.rig = rig, map.rigCount = uint32_t(g_fx.names.size());
        int slot[2] = {-1, -1};
        for (uint32_t n = 0; n < bt::kMaxBones; ++n)
        {
            map.index[n] = Find(std::string(bt::kNames[n]));
            for (int s = 0; s < 2; ++s)
                if (map.index[n] == g_feet.toe[s])
                    slot[s] = int(n);
        }
        auto first = std::make_unique<bt::Frame>();
        auto second = std::make_unique<bt::PostHelperFrame>();
        bt::g_postHelperCapture.Cancel();
        while (bt::g_postHelperCapture.Pop(*second))
        {
        }
        bool held = slot[0] >= 0 && slot[1] >= 0 && bt::g_capture.Arm(map, 1) && bt::g_postHelperCapture.Arm(map, 2);
        step(), Frame();
        held = held && bt::g_capture.Pop(*first);
        int records = 0;
        for (int s = 0; held && s < 2; ++s)
            held = std::memcmp(first->stage[1][slot[s]], &g_atFk[size_t(g_feet.toe[s]) * 12], 48) == 0;
        while (held && bt::g_postHelperCapture.Pop(*second))
            for (int s = (++records, 0); s < 2; ++s)
                held = held && std::memcmp(second->local[slot[s]], &g_atFk[size_t(g_feet.toe[s]) * 12], 48) == 0;
        Check(held && records > 0, L + name + ": both recordings hold the toes as they are drawn");
    }
    bs::SetArmed(false), bf::g_own.store(false);
    g_hot.armed.store(false);
}

// Time of the stage alone on the pose thread; printed, a slow machine is no failure.
void Cost()
{
    g_bones = g_fx.bones;
    const auto run = [&](const char* aWhat) {
        double best = 1e9;
        for (int round = 0; round < 20; ++round)
        {
            constexpr int kCalls = 2000;
            PutGround(g_floor, Now());
            const int64_t t = Now();
            for (int i = 0; i < kCalls; ++i)
                rt::Stage(g_desc, g_metaRig, Now());
            best = std::min(best, double(Now() - t) * 1e6 / double(Hz()) / kCalls);
        }
        std::printf("cost: %s %.3f us per call (clock reading included)\n", aWhat, best);
    };
    g_hot.perspectiveWrite.Publish(true, Now());
    run("turning both toes");
    Wear(g_body, 0.f);
    Frames(0.25);
    run("nothing to do");
    Wear(g_body, kShoes);
}

void Fault(const fs::path& aWork)
{
    const uint64_t rig = reinterpret_cast<uint64_t>(g_metaRig);
    Check(Arm(er::Owner::Mapping, aWork), "fault: armed");
    Frames(0.3);
    const std::vector<float> before = g_atFk;
    const size_t bytes = g_fx.bones.size() * 4;
    auto* page = static_cast<float*>(VirtualAlloc(nullptr, bytes, MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE));
    std::memcpy(page, g_fx.bones.data(), bytes);
    DWORD old = 0;
    VirtualProtect(page, bytes, PAGE_READONLY, &old);
    alignas(16) uint8_t desc[0x40];
    std::memcpy(desc, g_desc, sizeof desc);
    Put<float*>(desc, 0x00, page);
    g_hot.mmActive.store(false);
    g_hot.perspectiveWrite.Publish(true, Now());
    g_mmPose.Publish(MotionPose(0.f, Now()));
    FkDetour(desc, g_metaRig);
    Check(rt::Off() == rt::OffReason::Exception && !g_hot.fault.load() && Status().find("stage=off-after-exception") != std::string::npos,
          "fault: only this stage is off");
    std::string line;
    fr::PrintPending([&](const char* s) { line = s; }, fr::g_soleTurnSlot, "the sole turn stage is");
    Check(line.find("the sole turn stage is off for this session") != std::string::npos && line.find("(sole turn)") != std::string::npos &&
              fr::g_slot.state.load() == fr::kEmpty, "fault: reported in its own line (" + line + ")");
    Check(rt::OnArmed(rig, g_fx.names, g_fx.parents) && rt::Off() == rt::OffReason::Exception, "fault: a new rig does not switch it on again");
    const std::vector<float>& next = Frame();
    Check(TurnOf(before, next, 0) > 3.0 && std::fabs(TurnOf(next, g_fx.bones, 0) - kMotionToeDeg) < 0.05, "fault: the next frame has the motion pose without a turn");
    VirtualFree(page, 0, MEM_RELEASE);
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::printf("usage: SoleTurnFrameTest <helper fixture dir> woman|man\n");
        return 2;
    }
    const std::string body = argv[2];
    g_body = body == "man" ? 1 : 0;
    Check(LoadFixture(argv[1]), body + ": fixture and bundle load");
    if (g_failures)
        return 1;
    const fs::path work = fs::temp_directory_path() / ("utpp_sole_turn_frame_test_" + std::to_string(GetCurrentProcessId()));
    fs::create_directories(work / "skin_helpers" / body);
    std::ofstream(work / "skin_helpers" / "mode.txt", std::ios::binary) << "APPLY\n";
    std::ofstream(work / "skin_helpers" / body / "program.ir", std::ios::binary) << g_fx.program;
    std::ofstream(work / "skin_helpers" / body / "binding.dat", std::ios::binary) << g_fx.binding;
    const auto builtin = er::BuiltinHelperCatalog();
    g_catalog.assign(builtin.begin(), builtin.end());
    const char* sides[2] = {"Left", "Right"};
    bool found = true;
    for (int s = 0; s < 2; ++s)
    {
        g_feet.heel[s] = Find(std::string(sides[s]) + "Heel"), g_feet.toe[s] = Find(std::string(sides[s]) + "ToeBase");
        g_feet.shadow[s] = Find(std::string("shadow_") + sides[s] + "ToeBase");
        found = found && g_feet.heel[s] >= 0 && g_feet.toe[s] >= 0 && g_feet.shadow[s] >= 0;
    }
    Check(found && br::Load(work.wstring()) && BuildJobs(), body + ": feet, bundle and jobs on the recorded rig");
    if (!g_failures)
    {
        *MappingOriginalSlot() = &FakeMapping;
        *FkOriginalSlot() = &FakeFk;
        gf::rt::SetEnabled(false); // its own frames switch it on; elsewhere the frame brings the ground
        for (int s = 0; s < 2; ++s)
            g_floor[s].c = 0.01 * (StateOf(g_fx.bones, s).ballCm - st::kBodies[g_body].ballCm - 0.6);
        Settings();
        mm::integ::SetKnownBody(g_body);
        const Owner early = RunOwner(er::Owner::Mapping, work), late = RunOwner(er::Owner::FK, work);
        double apart = 0;
        for (int s = 0; s < 2; ++s)
            apart = std::max({apart, Apart(Rot(early.turned, g_feet.toe[s]), Rot(late.turned, g_feet.toe[s])), Apart(Rot(early.gameTurned, g_feet.toe[s]), Rot(late.gameTurned, g_feet.toe[s])),
                              Apart(Rot(early.turned, g_feet.shadow[s]), Rot(late.turned, g_feet.shadow[s]))});
        Check(apart < 0.06 && std::fabs(early.turn[0] - late.turn[0]) < 0.001 && std::fabs(early.turn[1] - late.turn[1]) < 0.001,
              "the same turn under both owners (" + Num(early.turn[0], "%.4f") + "/" + Num(early.turn[1], "%.4f") + " and " + Num(late.turn[0], "%.4f") + "/" + Num(late.turn[1], "%.4f") + " deg)");
        g_hot.armed.store(true);
        Cost();
        Together(er::Owner::Mapping, work), Together(er::Owner::FK, work);
        Fault(work);
    }
    std::error_code ec;
    fs::remove_all(work, ec);
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

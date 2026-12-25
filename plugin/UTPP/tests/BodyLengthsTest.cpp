// Late bone lengths (src/mm/BodyLengths.hpp) on recorded and synthetic poses of both bodies: every share, every way a hand holds something,
// the give-way of arms and trunk, the width floor, the refusals and the helper gate. The kinematics of the check are its own, in double.
// usage: BodyLengthsTest <woman fixture> <man fixture>
#include "../src/mm/BodyLengths.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <string>
#include <vector>

namespace bl = utpp::mm::bodylengths;
namespace bf = utpp::mm::bodyfigure;
using utpp::mm::integ::CNameHash;

namespace
{
int g_pass = 0, g_fail = 0;
void Check(bool aOk, const std::string& aWhat, const std::string& aDetail = "")
{
    aOk ? ++g_pass : ++g_fail;
    if (!aOk || aDetail.size())
        std::printf("%s %s%s%s\n", aOk ? "PASS" : "FAIL", aWhat.c_str(), aDetail.empty() ? "" : " | ", aDetail.c_str());
}
std::string Text(const char* aFormat, double a, double b = 0, double c = 0, double d = 0, double e = 0)
{
    char s[300];
    std::snprintf(s, sizeof s, aFormat, a, b, c, d, e);
    return s;
}
// The largest value of many, with the place it came from.
struct Worst
{
    double value = 0;
    std::string at;
    void Take(double aValue, const std::string& aAt)
    {
        if (!(aValue <= value)) // also not a number
            value = aValue, at = aAt;
    }
    void Limit(const std::string& aWhat, double aLimit, const char* aUnit) const
    {
        Check(value <= aLimit, aWhat, Text("largest %.5f, limit %.4g ", value, aLimit) + aUnit + (at.empty() ? "" : " (" + at + ")"));
    }
};

// ---------------------------------------------------------------- geometry in double
struct V
{
    double x = 0, y = 0, z = 0;
};
struct Q
{
    double x = 0, y = 0, z = 0, w = 1;
};
V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V operator*(V a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double Dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
double Len(V a) { return std::sqrt(Dot(a, a)); }
V Cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
Q Mul(Q a, Q b)
{
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
Q Unit(Q a)
{
    const double n = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w);
    return {a.x / n, a.y / n, a.z / n, a.w / n};
}
V Turn(Q q, V v)
{
    const V u{q.x, q.y, q.z}, t = Cross(u, v) * 2.0;
    return v + t * q.w + Cross(u, t);
}
double Degrees(Q a, Q b)
{
    const Q d = Mul({-a.x, -a.y, -a.z, a.w}, b);
    return 2.0 * std::atan2(std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z), std::fabs(d.w)) * 57.29577951308232;
}
double DegreesBetween(V a, V b) { return std::atan2(Len(Cross(a, b)), Dot(a, b)) * 57.29577951308232; }

// ---------------------------------------------------------------- rigs and poses
using Pose = std::vector<float>; // 12 floats per bone
struct Named
{
    std::string name;
    Pose pose;
};
struct Rig
{
    int body = 0;
    std::vector<uint64_t> hashes;
    std::vector<int16_t> parents;
    bl::Bones bones;
    std::vector<Named> poses;
    uint32_t Count() const { return uint32_t(hashes.size()); }
    const Pose& Of(const char* aName) const
    {
        for (const Named& p : poses)
            if (p.name == aName)
                return p.pose;
        std::printf("FAIL the fixture has no frame %s\n", aName);
        std::exit(1);
    }
};
bool Load(const std::string& aDir, int aBody, Rig& aRig)
{
    std::ifstream in(aDir + "/frames.txt");
    std::string tag, label, hash, name;
    int version = 0, n = 0;
    if (!(in >> tag >> version >> tag >> n))
        return false;
    aRig.body = aBody;
    aRig.hashes.resize(n), aRig.parents.resize(n);
    for (int i = 0; i < n; ++i)
    {
        int idx = 0, parent = 0;
        in >> tag >> idx >> hash >> parent >> name;
        aRig.hashes[i] = std::strtoull(hash.c_str(), nullptr, 16), aRig.parents[i] = int16_t(parent);
    }
    Pose still(size_t(n) * 12, 1.0f); // bones without a record; the fourth floats carry a mark
    for (int i = 0; i < n; ++i)
    {
        const float r[8] = {0.01f, 0.02f, 0.03f, 7.25f, 0, 0, 0, 1};
        std::memcpy(&still[size_t(i) * 12], r, sizeof r);
    }
    while (in >> tag)
        if (tag == "FRAME")
        {
            int count = 0;
            in >> label >> count;
            aRig.poses.push_back({label, still});
        }
        else if (tag == "R")
        {
            int idx = 0;
            in >> idx;
            for (int i = 0; i < 12; ++i)
                in >> aRig.poses.back().pose[size_t(idx) * 12 + i];
        }
    aRig.bones = bl::FindBones(aRig.hashes, aRig.parents);
    return !aRig.poses.empty();
}
float* R(Pose& p, int aBone) { return &p[size_t(aBone) * 12]; }
const float* R(const Pose& p, int aBone) { return &p[size_t(aBone) * 12]; }
V PosOf(const float* r) { return {r[0], r[1], r[2]}; }
Q RotOf(const float* r) { return Unit({r[4], r[5], r[6], r[7]}); }
double LengthOf(const Pose& p, int aBone) { return Len(PosOf(R(p, aBone))); }
void SetLength(Pose& p, int aBone, double aLength)
{
    const double f = aLength / LengthOf(p, aBone);
    for (int i = 0; i < 3; ++i)
        R(p, aBone)[i] = float(R(p, aBone)[i] * f);
}

// The places of a pose in the frame of the hips' parent. The hips may stand anywhere: a uniform Root scale stays out of the lengths.
struct Placed
{
    V joint[2], elbow[2], hand[2], neck, barrel;
    Q foreRot[2], handRot[2], chest;
    double Joints() const { return Len(joint[0] - joint[1]); }
};
Placed Place(const Pose& p, const bl::Bones& b)
{
    Placed o;
    V at = PosOf(R(p, b.hips));
    Q q = RotOf(R(p, b.hips));
    const auto down = [&](int aBone, V& aAt, Q& aQ) { aAt = aAt + Turn(aQ, PosOf(R(p, aBone))), aQ = Unit(Mul(aQ, RotOf(R(p, aBone)))); };
    for (int i = 0; i < 4; ++i)
        down(b.spine[i], at, q);
    o.chest = q;
    o.neck = at + Turn(q, PosOf(R(p, b.neck)));
    for (int s = 0; s < 2; ++s)
    {
        V a = at;
        Q r = q;
        down(b.root[s], a, r);
        down(b.arm[s], a, r), o.joint[s] = a;
        down(b.fore[s], a, r), o.elbow[s] = a, o.foreRot[s] = r;
        down(b.hand[s], a, r), o.hand[s] = a, o.handRot[s] = r;
        if (s == 1)
            o.barrel = Turn(Mul(r, RotOf(R(p, b.weaponRight))), {0, 1, 0});
    }
    return o;
}

// ---------------------------------------------------------------- the stage
bf::Shares Shares(int aBody, float aArm = 1, float aTrunk = 1, float aShoulderCm = 0, float aLongArms = 0)
{
    return {aArm, aTrunk, aLongArms, aShoulderCm, aBody};
}
bl::Hands Hold(float aLong, float aPistol, float aTwo, float aLedgeL = 0, float aLedgeR = 0) { return {aLong, aPistol, aTwo, {aLedgeL, aLedgeR}}; }
struct Run
{
    Pose pose;
    bl::Result result;
};
Run Go(const Rig& aRig, const Pose& aPose, const bf::Shares& aShares, const bl::Hands& aHands = {}, float aGate = 1, bl::Memory* aMemory = nullptr,
       float aDt = 1 / 60.0f)
{
    Run r{aPose, {}};
    bl::Memory fresh;
    bl::Apply(r.pose.data(), aRig.Count(), aRig.bones, aShares, aGate, aHands, aDt, aMemory ? *aMemory : fresh, r.result);
    return r;
}
bool Same(const Pose& a, const Pose& b) { return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * 4) == 0; }

// The pose with the lengths of `rig` (0) .. the mesh (1).
Pose Mix(const Rig& aRig, Pose p, double aShare)
{
    const bl::Bones& b = aRig.bones;
    const auto at = [&](float aA, float aB) { return aA + (aB - aA) * aShare; };
    for (int i = 0; i < 4; ++i)
        SetLength(p, b.spine[i], at(bl::kRig.spine[i], bl::kWoman.spine[i]));
    SetLength(p, b.neck, at(bl::kRig.neck, bl::kWoman.neck));
    for (int s = 0; s < 2; ++s)
    {
        const auto &g = bl::kRig.root[s], &w = bl::kWoman.root[s];
        float* r = R(p, b.root[s]);
        r[0] = float(at(g.x, w.x)), r[1] = float(at(g.y, w.y)), r[2] = float(at(g.z, w.z));
        SetLength(p, b.arm[s], at(bl::kRig.arm[s], bl::kWoman.arm[s]));
        SetLength(p, b.fore[s], at(bl::kRig.fore[s], bl::kWoman.fore[s]));
        SetLength(p, b.hand[s], at(bl::kRig.hand[s], bl::kWoman.hand[s]));
    }
    return p;
}
float Rnd() // -1 .. 1, the same sequence in every run
{
    static uint32_t s = 2463534242u;
    s ^= s << 13, s ^= s >> 17, s ^= s << 5;
    return float(s % 20001u) / 10000.0f - 1.0f;
}
void TurnBone(Pose& p, int aBone, V aAxis, double aDegrees)
{
    const double h = aDegrees / 57.29577951308232 / 2, n = std::max(1e-9, Len(aAxis));
    const V u = aAxis * (std::sin(h) / n);
    const Q q = Unit(Mul(RotOf(R(p, aBone)), {u.x, u.y, u.z, std::cos(h)}));
    float* r = R(p, aBone);
    r[4] = float(q.x), r[5] = float(q.y), r[6] = float(q.z), r[7] = float(q.w);
}
// Opens the elbow until the hand is aShare of the arm away from the joint: the forearm turns in the plane of the arm.
void Reach(Pose& p, const bl::Bones& b, int aSide, double aShare)
{
    const V hand = PosOf(R(p, b.hand[aSide]));
    const Q fore = RotOf(R(p, b.fore[aSide]));
    const V upper = PosOf(R(p, b.fore[aSide])), lower = Turn(fore, hand); // in the frame of the upper arm
    const double a = Len(upper), f = Len(lower), d = aShare * (a + f);
    const double now = DegreesBetween(upper, lower), want = std::acos(std::clamp((d * d - a * a - f * f) / (2 * a * f), -1.0, 1.0)) * 57.29577951308232;
    V axis = Cross(upper, lower);
    if (Len(axis) < 1e-6)
        axis = {0, 0, -1};
    TurnBone(p, b.fore[aSide], Turn({-fore.x, -fore.y, -fore.z, fore.w}, axis), want - now);
}

const std::vector<std::pair<std::string, bl::Hands>>& Grips()
{
    static const std::vector<std::pair<std::string, bl::Hands>> grips = {
        {"long gun, two hands", Hold(1, 0, 1)}, {"long gun, one hand", Hold(1, 0, 0)}, {"pistol, one hand", Hold(0, 1, 0)},
        {"pistol, two hands", Hold(0, 1, 1)},   {"gun change", Hold(0.4f, 0.6f, 1)},   {"another two-handed weapon", Hold(0, 0, 1)},
    };
    return grips;
}

// ---------------------------------------------------------------- the recorded car exit: the clip pulls her shoulders together
struct Record
{
    const char* bone;
    float t[3], q[4];
};
constexpr Record kCarExit[] = {
    {"Hips", {-0.035735f, 0.102285f, 0.086473f}, {-0.697318f, 0.286014f, -0.549908f, 0.359924f}},
    {"Spine", {0.086011f, 0, 0}, {0.007052f, -0.001728f, -0.209416f, 0.977800f}},
    {"Spine1", {0.064980f, 0, 0}, {0.008359f, 0.014079f, -0.075519f, 0.997010f}},
    {"Spine2", {0.089455f, 0, 0}, {0.007616f, 0.016217f, -0.094535f, 0.995360f}},
    {"Spine3", {0.124029f, 0, 0}, {0.005291f, 0.012127f, -0.249383f, 0.968315f}},
    {"Neck", {0.174462f, 0, 0}, {-0.005273f, 0.006849f, -0.184576f, 0.982780f}},
    {"LeftShoulder", {0.118838f, -0.073750f, -0.021460f}, {-0.114117f, -0.672096f, -0.088161f, -0.726286f}},
    {"LeftArm", {0.174225f, 0, 0}, {-0.243674f, 0.790218f, -0.215010f, 0.519566f}},
    {"LeftForeArm", {0.290435f, 0, 0}, {-0.000032f, -0.000023f, -0.690121f, 0.723694f}},
    {"LeftHand", {0.275284f, 0, 0}, {-0.430008f, -0.337979f, -0.268592f, -0.792919f}},
    {"RightShoulder", {0.199695f, -0.039750f, -0.156276f}, {-0.704821f, -0.091183f, 0.702059f, 0.045009f}},
    {"RightArm", {-0.174198f, 0, 0}, {-0.073887f, 0.113393f, -0.230503f, 0.963614f}},
    {"RightForeArm", {-0.290435f, 0, 0}, {-0.000032f, -0.000024f, -0.609511f, 0.792778f}},
    {"RightHand", {-0.275284f, 0, 0}, {-0.202947f, 0.297238f, 0.149580f, -0.920917f}},
};
Pose CarExit(const Rig& aRig)
{
    Pose p = aRig.Of("stand_unarmed.s1");
    for (const Record& r : kCarExit)
    {
        const auto at = std::find(aRig.hashes.begin(), aRig.hashes.end(), CNameHash(r.bone));
        float* o = R(p, int(at - aRig.hashes.begin()));
        std::memcpy(o, r.t, sizeof r.t), std::memcpy(o + 4, r.q, sizeof r.q);
    }
    return p;
}

// ---------------------------------------------------------------- tests
void TestBones(const Rig& w, const Rig& m)
{
    Check(w.bones.ok && m.bones.ok, "the bones of both rigs are found");
    const auto refused = [&](const std::function<void(Rig&)>& aChange) {
        Rig r = w;
        aChange(r);
        return !bl::FindBones(r.hashes, r.parents).ok;
    };
    const bl::Bones& b = w.bones;
    bool missing = true, parent = true;
    for (const int bone : {b.hips, b.spine[0], b.spine[3], b.neck, b.root[0], b.root[1], b.arm[0], b.fore[1], b.hand[0], b.hand[1], b.weaponRight})
    {
        missing = missing && refused([&](Rig& r) { r.hashes[size_t(bone)] = 1; });
        parent = parent && refused([&](Rig& r) { r.parents[size_t(bone)] = int16_t(b.weaponRight + 1); });
    }
    Check(missing, "a missing bone refuses the rig");
    Check(parent, "a bone on another parent refuses the rig");
    Check(refused([&](Rig& r) { r.hashes.back() = CNameHash("LeftArm"); }), "a name that exists twice refuses the rig");
    Check(refused([&](Rig& r) { r.parents.pop_back(); }) && refused([](Rig& r) { r.hashes.clear(), r.parents.clear(); }), "broken tables refuse the rig");

    bool fit = true;
    for (const Rig* r : {&w, &m})
        for (const Named& p : r->poses)
            fit = fit && bl::LengthsFit(p.pose.data(), r->Count(), r->bones, r->body);
    Check(fit, "every recorded pose has forearms and hands of its body");
    Pose p = w.Of("stand_unarmed.s1");
    SetLength(p, b.fore[0], 0.33);
    const Placed at = Place(p, b);
    const V left = Turn({-at.handRot[1].x, -at.handRot[1].y, -at.handRot[1].z, at.handRot[1].w}, at.hand[0] - at.hand[1]);
    const auto got = bl::LeftHandInRight(p.data(), w.Count(), b), nothing = bl::LeftHandInRight(nullptr, w.Count(), b);
    Check(Len(V{got.x, got.y, got.z} - left) < 1e-5 && nothing.x == 1.0f, "the left hand in the frame of the right one", Text("%.1f cm apart", 100 * Len(left)));
    Check(!bl::LengthsFit(p.data(), w.Count(), b, 0) && !bl::LengthsFit(w.poses[0].pose.data(), w.Count(), b, -1) &&
              !bl::LengthsFit(nullptr, w.Count(), b, 0) && !bl::LengthsFit(w.poses[0].pose.data(), b.count - 1, b, 0) &&
              bl::LengthsFit(w.poses[0].pose.data(), b.count, b, 0),
          "another arm length, an unknown body and a short record list do not fit");
}

void TestLengths(const Rig& w)
{
    const bl::Bones& b = w.bones;
    Worst length, root, direction, twice;
    bool rotations = true, others = true, scales = true, all = true;
    size_t bones = 0;
    std::vector<Named> in;
    for (const Named& n : w.poses)
        if (n.name.ends_with(".s1"))
        {
            for (const double s : {0.0, 0.3, 0.5, 0.8, 1.0})
                in.push_back({n.name + Text(" mix %.1f", s), Mix(w, n.pose, s)});
            Pose drop = Mix(w, n.pose, 0);
            SetLength(drop, b.neck, 0.1545), SetLength(drop, b.arm[0], 0.1495), SetLength(drop, b.arm[1], 0.1493);
            in.push_back({n.name + " with the older figure", drop});
            in.push_back({n.name + " as recorded", n.pose});
        }
    for (const Named& n : in)
    {
        const Run r = Go(w, n.pose, Shares(0));
        all = all && !r.result.refused && (r.result.written || n.name.ends_with("1.0"));
        for (int i = 0; i < 4; ++i)
            length.Take(100 * std::fabs(LengthOf(r.pose, b.spine[i]) - bl::kWoman.spine[i]), n.name + " spine");
        length.Take(100 * std::fabs(LengthOf(r.pose, b.neck) - bl::kWoman.neck), n.name + " neck");
        for (int s = 0; s < 2; ++s)
        {
            length.Take(100 * std::fabs(LengthOf(r.pose, b.arm[s]) - bl::kWoman.arm[s]), n.name + " clavicle");
            length.Take(100 * std::fabs(LengthOf(r.pose, b.fore[s]) - bl::kWoman.fore[s]), n.name + " forearm");
            length.Take(100 * std::fabs(LengthOf(r.pose, b.hand[s]) - bl::kWoman.hand[s]), n.name + " hand");
            if (!n.name.ends_with("recorded"))
                root.Take(100 * Len(PosOf(R(r.pose, b.root[s])) - V{bl::kWoman.root[s].x, bl::kWoman.root[s].y, bl::kWoman.root[s].z}), n.name);
        }
        size_t changed = 0;
        for (int i = 0; i < int(w.Count()); ++i)
        {
            const float *o = R(n.pose, i), *a = R(r.pose, i);
            const bool mine = i == b.neck || std::count(b.spine, b.spine + 4, i) || std::count(b.root, b.root + 2, i) || std::count(b.arm, b.arm + 2, i) ||
                              std::count(b.fore, b.fore + 2, i) || std::count(b.hand, b.hand + 2, i);
            const bool moved = std::memcmp(o, a, 12) != 0;
            changed += moved;
            others = others && (mine || !moved);
            rotations = rotations && std::memcmp(o + 3, a + 3, 20) == 0; // free hands: no rotation at all
            scales = scales && std::memcmp(o + 8, a + 8, 16) == 0;
            if (moved && !std::count(b.root, b.root + 2, i))
                direction.Take(DegreesBetween(PosOf(o), PosOf(a)), n.name);
        }
        bones = std::max(bones, changed);
        const Run again = Go(w, r.pose, Shares(0));
        if (!Same(again.pose, r.pose) || again.result.written)
            twice.Take(1, n.name);
    }
    Check(all, Text("%.0f poses with the skeleton's, the mesh's and mixed lengths are taken", double(in.size())));
    length.Limit("every length is the mesh's", 0.01, "cm");
    root.Limit("the clavicle roots are the mesh's", 0.01, "cm");
    direction.Limit("the bones keep their directions", 0.01, "deg");
    Check(rotations && scales && others && bones <= 13, "free hands: translations of these bones only", Text("%.0f bones", double(bones)));
    twice.Limit("a second run changes no byte", 0, "poses");

    // a deliberate stretch keeps the part beyond 12 %; a clip that moves the clavicle root keeps its way beyond 2 cm
    Pose p = Mix(w, w.Of("stand_unarmed.s1"), 0);
    SetLength(p, b.spine[1], bl::kWoman.spine[1] * 1.12 + 0.01);
    SetLength(p, b.neck, bl::kWoman.neck * 0.88 - 0.005);
    float* r = R(p, b.root[1]);
    r[2] += 0.05f;
    const Run o = Go(w, p, Shares(0));
    const V rest = PosOf(R(o.pose, b.root[1])) - V{bl::kWoman.root[1].x, bl::kWoman.root[1].y, bl::kWoman.root[1].z};
    Check(std::fabs(LengthOf(o.pose, b.spine[1]) - bl::kWoman.spine[1] - 0.01) < 1e-5 && std::fabs(LengthOf(o.pose, b.neck) - bl::kWoman.neck + 0.005) < 1e-5,
          "a stretch beyond the band keeps its extra part");
    Check(std::fabs(Len(rest) - 0.03) < 0.001, "a clip that moves the clavicle root by 5 cm keeps 3 cm of it", Text("%.2f cm", 100 * Len(rest)));
    Worst step;
    double before = 0;
    for (int i = 0; i <= 800; ++i) // over both edges of the band and of the root rule
    {
        Pose q = Mix(w, w.Of("stand_unarmed.s1"), 0);
        SetLength(q, b.arm[0], 0.10 + i * 0.0001), R(q, b.root[0])[1] += (i - 400) * 0.0001f;
        const double now = Place(Go(w, q, Shares(0)).pose, b).Joints();
        if (i)
            step.Take(100 * std::fabs(now - before), Text("step %.0f", i));
        before = now;
    }
    step.Limit("the rule is continuous (0.01 cm steps of a clavicle and its root)", 0.03, "cm");
}

void TestNothing(const Rig& w, const Rig& m)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    bool same = true;
    const auto still = [&](const Rig& r, const bf::Shares& s, float aGate, bl::Hands h = Hold(1, 0, 1)) {
        for (const Named& p : r.poses)
        {
            const Run o = Go(r, p.pose, s, h, aGate);
            same = same && Same(o.pose, p.pose) && !o.result.written && !o.result.refused;
        }
    };
    still(w, Shares(0, 0, 0), 1), still(w, Shares(0, 0, 0, 3), 1), still(w, Shares(0), 0), still(w, Shares(0, nan, nan), 1), still(w, Shares(0), nan);
    Check(same, "woman: no share, no gate -> no byte");
    same = true;
    still(m, Shares(1), 1), still(m, Shares(1, 1, 0, 2), 1), still(m, Shares(1, 1, 1, 2), 0), still(m, Shares(1, 1, 1, nan), 1);
    Check(same, "man: slider 0, no share, no gate -> no byte");
    same = true;
    still(w, Shares(-1), 1), still(w, Shares(2), 1), still(m, Shares(-1, 1, 1, 2), 1);
    Check(same, "unknown body -> no byte");
}

void TestShares(const Rig& w)
{
    const bl::Bones& b = w.bones;
    const Pose p = Mix(w, w.Of("stand_unarmed.s1"), 0);
    const auto longArms = [&](const Pose& o) {
        bool ok = true;
        for (int s = 0; s < 2; ++s)
            ok = ok && std::fabs(LengthOf(o, b.fore[s]) - 0.2904) < 1e-4 && std::fabs(LengthOf(o, b.hand[s]) - 0.2753) < 1e-4;
        return ok;
    };
    const auto trunkSame = [&](const Pose& o) {
        bool ok = std::memcmp(R(o, b.neck), R(p, b.neck), 48) == 0;
        for (int i = 0; i < 4; ++i)
            ok = ok && std::memcmp(R(o, b.spine[i]), R(p, b.spine[i]), 48) == 0;
        for (int s = 0; s < 2; ++s)
            ok = ok && std::memcmp(R(o, b.root[s]), R(p, b.root[s]), 48) == 0;
        return ok;
    };
    const Run cyber = Go(w, p, Shares(0, 1, 1, 0, 1)), half = Go(w, p, Shares(0, 1, 1, 0, 0.5f)), seat = Go(w, p, Shares(0, 1, 0));
    Check(cyber.result.written && longArms(cyber.pose) && std::fabs(LengthOf(cyber.pose, b.neck) - bl::kWoman.neck) < 1e-5,
          "arm cyberware keeps the long forearms and hands, the trunk is hers");
    Check(std::fabs(LengthOf(half.pose, b.fore[0]) - 0.5 * (bl::kRig.fore[0] + bl::kWoman.fore[0])) < 1e-5, "half way to the long arms");
    const auto hers = [&](const Pose& o) {
        bool ok = true;
        for (int s = 0; s < 2; ++s)
            ok = ok && std::fabs(LengthOf(o, b.arm[s]) - bl::kWoman.arm[s]) < 1e-5 && std::fabs(LengthOf(o, b.fore[s]) - bl::kWoman.fore[s]) < 1e-5 &&
                 std::fabs(LengthOf(o, b.hand[s]) - bl::kWoman.hand[s]) < 1e-5;
        return ok;
    };
    Check(seat.result.written && trunkSame(seat.pose) && hers(seat.pose) && Len(Place(seat.pose, b).neck - Place(p, b).neck) == 0,
          "in a vehicle clavicles, forearms and hands have her lengths, the trunk stays");
    Pose clip = p;
    for (int s = 0; s < 2; ++s)
        SetLength(clip, b.arm[s], bl::kWoman.arm[s]), SetLength(clip, b.fore[s], bl::kWoman.fore[s]), SetLength(clip, b.hand[s], bl::kWoman.hand[s]);
    const Run sat = Go(w, clip, Shares(0, 1, 0));
    Check(!sat.result.written && Same(sat.pose, clip), "a seat clip with her clavicles and arms is left alone");
    bool stays = true;
    for (int i = 0; i <= 20; ++i) // the trunk goes at the start of a ride and comes back at its end
        stays = stays && hers(Go(w, p, Shares(0, 1, i / 20.0f)).pose);
    Check(stays, "her clavicles have their length while the trunk's share comes and goes");
    const Pose exit = CarExit(w); // the clip pulls the shoulders together, the clavicles still have the skeleton's length
    const Run out = Go(w, exit, Shares(0, 1, 0));
    const double from = 100 * Place(exit, b).Joints(), to = 100 * Place(out.pose, b).Joints();
    Check(out.result.written && !out.result.refused && to >= std::min(from, 24.0) - 0.01 && std::fabs(100 * out.result.jointsAfter - to) < 0.01,
          "in a vehicle the width floor holds", Text("%.2f -> %.2f cm", from, to));

    bool waits = true;
    for (const bl::Hands& hands : {Hold(0, 0, 0, 1, 0), Hold(0, 0, 0, 0, 1)})
    {
        const Pose o = Go(w, p, Shares(0, 1, 0), hands).pose;
        for (int s = 0; s < 2; ++s)
            waits = waits && std::fabs(LengthOf(o, b.arm[s]) - LengthOf(p, b.arm[s])) < 1e-5;
    }
    Check(waits, "without the trunk's share the clavicles wait for a hand on an obstacle, as for a gun");

    Worst way, joints;
    Placed last = Place(p, b);
    const Placed first = last, end = Place(Go(w, p, Shares(0)).pose, b);
    for (int i = 1; i <= 100; ++i) // the gate and both shares: straight ways, no jump
    {
        const Placed now = Place(Go(w, p, Shares(0), {}, i / 100.0f).pose, b), too = Place(Go(w, p, Shares(0, i / 100.0f, i / 100.0f)).pose, b);
        for (int s = 0; s < 2; ++s)
            way.Take(100 * Len(now.hand[s] - last.hand[s]), Text("%.2f", i / 100.0)), joints.Take(100 * Len(now.joint[s] - (first.joint[s] + (end.joint[s] - first.joint[s]) * (i / 100.0))), Text("%.2f", i / 100.0)),
                joints.Take(100 * Len(now.hand[s] - too.hand[s]), "share against gate");
        last = now;
    }
    way.Limit("one hundredth of a share moves a free hand", 0.12, "cm");
    joints.Limit("the shoulder joints go straight from the old to the new place", 0.001, "cm");
}

void TestSlider(const Rig& aRig)
{
    const char* who = aRig.body ? "man" : "woman";
    const bl::Bones& b = aRig.bones;
    const float low = bf::kShoulderCm[aRig.body][0], high = bf::kShoulderCm[aRig.body][1];
    Worst error, asked;
    double sum = 0;
    int n = 0;
    for (const Named& f : aRig.poses)
    {
        if (!f.name.ends_with(".s1"))
            continue;
        const Pose p = aRig.body ? f.pose : Mix(aRig, f.pose, 0);
        const double zero = Place(Go(aRig, p, Shares(aRig.body)).pose, b).Joints();
        double last = 0;
        for (float cm = low; cm <= high + 0.01f; cm += 1.0f)
        {
            const Placed o = Place(Go(aRig, p, Shares(aRig.body, 1, 1, cm)).pose, b);
            if (cm > low)
            {
                // one step = one centimetre of the joints, for clavicles that stand as the median clavicle does
                const V across = (o.joint[0] - o.joint[1]) * (1 / o.Joints());
                double cosine = 0;
                for (int s = 0; s < 2; ++s)
                {
                    const Pose& q = p;
                    const V way = Turn(Mul(o.chest, RotOf(R(q, b.root[s]))), PosOf(R(q, b.arm[s])));
                    cosine += std::fabs(Dot(way, across)) / Len(way) / 2;
                }
                error.Take(std::fabs(100 * (o.Joints() - last) - cosine / 0.91), f.name + Text(" at %+.0f cm", cm));
            }
            asked.Take(std::fabs(100 * (o.Joints() - zero) - cm), f.name + Text(" at %+.0f cm", cm));
            last = o.Joints();
        }
        sum += 100 * (Place(Go(aRig, p, Shares(aRig.body, 1, 1, high)).pose, b).Joints() - zero) / high, ++n;
    }
    error.Limit(std::string(who) + ": a centimetre of the slider moves the shoulder joints by one", 0.05, "cm from the clavicle's own angle");
    Check(std::fabs(sum / n - 1) < 0.12, std::string(who) + ": over the recorded poses", Text("%.3f cm for a centimetre, farthest %.2f cm at the ends", sum / n, asked.value));
}

// Twist of a hand against its forearm along the forearm, degrees.
double Twist(const Placed& aP, int aSide)
{
    const Q& f = aP.foreRot[aSide];
    const Q back{-f.x, -f.y, -f.z, f.w}, h = Mul(back, aP.handRot[aSide]);
    const V fore = Turn(back, aP.hand[aSide] - aP.elbow[aSide]);
    return 2 * std::atan2(std::fabs(Dot({h.x, h.y, h.z}, fore)) / Len(fore), std::fabs(1.0 * h.w)) * 57.29577951308232;
}
void TurnWrist(Pose& p, const bl::Bones& b, int aSide, double aDegrees)
{
    const Placed a = Place(p, b);
    const Q& h = a.handRot[aSide];
    TurnBone(p, b.hand[aSide], Turn({-h.x, -h.y, -h.z, h.w}, a.hand[aSide] - a.elbow[aSide]), aDegrees);
}
// The furthest her left hand may stay on a long gun without the gun coming back: a hundredth short of the most length the arm can get, or as far as it
// is in the pose. The most length is her own, the one of the pose or the one of the skeleton.
double LongestArm(const Pose& aPose, const bl::Bones& b)
{
    return std::max({1.0 * bl::kWoman.fore[0] + bl::kWoman.hand[0], 1.0 * bl::kRig.fore[0] + bl::kRig.hand[0], 1.0 * LengthOf(aPose, b.fore[0]) + LengthOf(aPose, b.hand[0])});
}
double FurthestHand(const Pose& aPose, const bl::Bones& b, const Placed& aPlaced)
{
    const double longest = LongestArm(aPose, b);
    return std::max(0.99 * longest, std::min(Len(aPlaced.hand[0] - aPlaced.joint[0]), bl::kReachable * longest));
}

void TestGrips(const Rig& aRig, float aShoulderCm)
{
    const bl::Bones& b = aRig.bones;
    const std::string who = std::string(aRig.body ? "man" : "woman") + Text(" %+.0f cm", aShoulderCm);
    Worst across, turn, pair, miss, along, free, rotation, before;
    bool written = true, plain = true;
    for (const Named& f : aRig.poses)
    {
        if (!f.name.ends_with(".s1") && aRig.body == 0)
            continue;
        const Pose p = aRig.body ? f.pose : Mix(aRig, f.pose, 0);
        const Placed a = Place(p, b);
        for (const auto& [name, hands] : Grips())
        {
            const std::string at = f.name + ", " + name;
            const Run r = Go(aRig, p, Shares(aRig.body, 1, 1, aShoulderCm), hands);
            const Placed o = Place(r.pose, b);
            written = written && r.result.written;
            const V way = o.hand[1] - a.hand[1];
            const double k = Dot(way, a.barrel);
            const bool gun = hands.longGun + hands.pistol > 0;
            across.Take(gun ? 100 * Len(way - a.barrel * k) : 0, at);
            turn.Take(DegreesBetween(a.barrel, o.barrel), at);
            for (int s = 0; s < 2; ++s)
                miss.Take(100 * r.result.missM[s], at), rotation.Take(Degrees(a.handRot[s], o.handRot[s]) * (s == 1 || hands.two > 0), at);
            if (hands.two > 0)
                pair.Take(100 * Len((o.hand[0] - o.hand[1]) - (a.hand[0] - a.hand[1])), at);
            else
                for (const int bone : {b.arm[0], b.fore[0], b.hand[0]})
                    plain = plain && std::memcmp(R(r.pose, bone) + 4, R(p, bone) + 4, 16) == 0;
            along.Take(gun ? 100 * std::fabs(k - r.result.gunAlongM) : 0, at);
            if (hands.longGun == 1 && aRig.body == 0)
            {
                // as far as the shoulder, less the way back for a left arm that is too short with all the length it can get (TestSupport)
                const V v = a.hand[0] + a.barrel * Dot(o.joint[1] - a.joint[1], a.barrel) - o.joint[0];
                const double radius = FurthestHand(p, b, a), over = Dot(v, v) - radius * radius, ahead = Dot(v, a.barrel);
                const double back = over > 0 ? hands.two * std::max(0.0, ahead - std::sqrt(std::max(0.0, ahead * ahead - over))) : 0;
                free.Take(100 * std::fabs(k + back - Dot(o.joint[1] - a.joint[1], a.barrel)), at);
            }
            if (r.result.trunkBack > 0 || r.result.armBack[0] > 0 || r.result.armBack[1] > 0)
                continue; // the next run would shorten these arms again: one run per pose
            const Run again = Go(aRig, r.pose, Shares(aRig.body, 1, 1, aRig.body ? 0.0f : aShoulderCm), hands);
            const Placed t = Place(again.pose, b);
            for (int s = 0; s < 2; ++s)
                before.Take(100 * Len(t.hand[s] - o.hand[s]), at), before.Take(100 * Len(t.joint[s] - o.joint[s]), at);
        }
    }
    Check(written && plain, who + ": guns are carried, a free left hand gets no rotation");
    across.Limit(who + ": the gun stays on the line of its barrel", 0.01, "cm");
    turn.Limit(who + ": the barrel keeps its direction", 0.01, "deg");
    rotation.Limit(who + ": held hands keep their rotation", 0.01, "deg");
    pair.Limit(who + ": the other hand keeps its place on the gun", 0.01, "cm");
    miss.Limit(who + ": both hands reach", 0.01, "cm");
    along.Limit(who + ": the reported way of the gun", 0.01, "cm");
    free.Limit(who + ": a long gun goes as far as the shoulder, along the barrel, less what the left arm needs", 0.01, "cm");
    if (aShoulderCm == 0)
        before.Limit(who + ": a second run moves no hand and no joint", 0.01, "cm");
}

// A hand that goes away from the body step by step until the arm is straight, held: arm length and trunk give way without a jump.
void TestGiveWay(const Rig& w)
{
    const bl::Bones& b = w.bones;
    struct Case
    {
        const char* name;
        bl::Hands hands;
        int side;
        bool pull; // the shoulder has to go toward the mesh's place away from the hand
    };
    for (const Case& c : {Case{"left hand on a ledge", Hold(0, 0, 0, 1, 0), 0, true}, Case{"both hands on a ledge", Hold(0, 0, 0, 1, 1), 1, true},
                          Case{"left hand on a long gun", Hold(1, 0, 1), 0, false}, Case{"left hand on a pistol", Hold(0, 1, 1), 0, false},
                          Case{"half a hold", Hold(0.5f, 0, 0.5f, 0.3f, 0), 0, false}})
    {
        Worst joints, hands, length, miss, back, elbow;
        bool gaveArm = false, gaveTrunk = false;
        Placed last, lastIn;
        bl::Result was;
        constexpr int kSteps = 1200;
        for (int i = 0; i <= kSteps; ++i)
        {
            Pose p = Mix(w, w.Of("aim_stand.s1"), 0);
            // the arm to the side and up: the ledge of a climb
            if (c.pull)
                for (int s = 0; s < 2; ++s)
                    TurnBone(p, b.arm[s], {0, 0, 1}, 25);
            Reach(p, b, c.side, 0.80 + 0.1999 * i / kSteps);
            const Placed a = Place(p, b);
            const Run r = Go(w, p, Shares(0), c.hands);
            const Placed o = Place(r.pose, b);
            const std::string at = Text("arm %.4f", 0.80 + 0.1999 * i / kSteps);
            for (int s = 0; s < 2; ++s)
                if (c.hands.ledge[s] == 1.0f)
                    miss.Take(100 * Len(o.hand[s] - a.hand[s]), at);
                else
                    miss.Take(100 * r.result.missM[s], at);
            if (i)
                for (int s = 0; s < 2; ++s)
                    joints.Take(100 * Len(o.joint[s] - last.joint[s]), at), hands.Take(100 * Len((o.hand[s] - last.hand[s]) - (a.hand[s] - lastIn.hand[s])), at),
                        length.Take(100 * std::fabs(r.result.armBack[s] - was.armBack[s]), at);
            // the elbow comes in while the arm goes straight; an arm that has all its length back goes straight before the trunk gives way
            if (i && r.result.trunkBack == 0 && r.result.armBack[c.side] < (0.565718 / 0.527492 - 1) - 1e-4)
                elbow.Take(Len((o.elbow[c.side] - o.joint[c.side]) - (last.elbow[c.side] - last.joint[c.side])) /
                               std::max(1e-6, Len(a.hand[c.side] - lastIn.hand[c.side])), at);
            back.Take(r.result.trunkBack, at);
            gaveArm = gaveArm || r.result.armBack[c.side] > 0, gaveTrunk = gaveTrunk || r.result.trunkBack > 0;
            last = o, lastIn = a, was = r.result;
        }
        const std::string name = std::string("give-way, ") + c.name;
        if (c.hands.ledge[0] == 1.0f || c.hands.two == 1.0f) // half a hold is no contact
            miss.Limit(name + ": contact", 0.01, "cm");
        joints.Limit(name + ": step of a joint", 0.12, "cm");
        hands.Limit(name + ": step of a hand against the pose", 0.12, "cm");
        length.Limit(name + ": step of the arm length", 0.12, "%");
        elbow.Limit(name + ": way of the elbow for a centimetre of the hand", 1.0, "cm");
        Check(gaveArm, name + ": the arm gets length back", Text("trunk back at most %.2f", back.value) + (gaveTrunk ? "" : ", never needed"));
    }
    // the weight of a hold and the slider, over the same arm
    Worst weight, contact;
    for (const bool ledge : {false, true})
    {
        Placed last;
        for (int i = 0; i <= 500; ++i)
        {
            Pose p = Mix(w, w.Of("aim_stand.s1"), 0);
            Reach(p, b, 0, 0.985);
            const float x = i / 500.0f;
            const Run r = Go(w, p, Shares(0), ledge ? Hold(0, 0, 0, x, x) : Hold(x, 0, x));
            const Placed o = Place(r.pose, b);
            for (int s = 0; s < 2 && r.result.trunkBack == 0; ++s) // the trunk gives way by the weight
                contact.Take(100 * r.result.missM[s], Text(ledge ? "ledge %.3f" : "gun %.3f", x));
            for (int s = 0; i && s < 2; ++s)
                weight.Take(100 * std::max(Len(o.hand[s] - last.hand[s]), Len(o.joint[s] - last.joint[s])), Text(ledge ? "ledge %.3f" : "gun %.3f", x));
            last = o;
        }
    }
    weight.Limit("a hold that comes and goes: step of a hand or a joint for 0.002 of the weight", 0.10, "cm");
    contact.Limit("a hold that comes and goes: the hand is where this weight wants it", 0.01, "cm");

    // the trunk returns at most 6 shares per second, and at once to a new hold
    Pose far = Mix(w, w.Of("aim_stand.s1"), 0);
    for (int s = 0; s < 2; ++s)
        TurnBone(far, b.arm[s], {0, 0, 1}, 25), Reach(far, b, s, 0.9999);
    bl::Memory memory;
    const Run held = Go(w, far, Shares(0), Hold(0, 0, 0, 1, 1), 1, &memory);
    const Run freed = Go(w, far, Shares(0), {}, 1, &memory, 1 / 60.0f);
    const Run later = Go(w, far, Shares(0), {}, 1, &memory, 0.1f), done = Go(w, far, Shares(0), {}, 1, &memory, 0.1f);
    Check(held.result.trunkBack > 0.15f && std::fabs(held.result.trunkBack - freed.result.trunkBack - 0.1f) < 1e-4f && later.result.trunkBack == std::max(0.0f, freed.result.trunkBack - 0.6f) &&
              done.result.trunkBack == 0,
          "the trunk returns at 6 shares per second", Text("%.2f, then %.2f, then %.2f", held.result.trunkBack, freed.result.trunkBack, later.result.trunkBack));
    // a hold that begins while the body is drawn: the trunk gives way at most 12 shares per second; the first pose of a view has it at once
    bl::Memory drawn;
    float was = Go(w, far, Shares(0), {}, 1, &drawn).result.trunkBack, most = 0;
    int poses = 0;
    for (; was < held.result.trunkBack - 1e-4f && poses < 60; ++poses)
    {
        const float now = Go(w, far, Shares(0), Hold(0, 0, 0, 1, 1), 1, &drawn, 0.01f).result.trunkBack;
        most = std::max(most, now - was), was = now;
    }
    Check(most <= 0.12f + 1e-4f && poses == int(std::ceil(held.result.trunkBack / 0.12f - 1e-3f)), "the trunk gives way at 12 shares per second",
          Text("%.2f at once in the first pose of a view, else %.0f poses of 10 ms, at most %.3f in one", held.result.trunkBack, poses, most));
}

// The left arm of the female body on a long gun: it gets all its length before the gun comes back for it, and with the muzzle down its elbow
// stays beside the chest as far as the wrist can turn.
void TestSupport(const Rig& w)
{
    const bl::Bones& b = w.bones;
    Worst step, back, same, reaches;
    Placed lastIn;
    double lastWay = 0, length = 0;
    for (int i = 0; i <= 600; ++i)
    {
        Pose p = Mix(w, w.Of("aim_stand.s1"), 0);
        const double share = 0.80 + 0.1999 * i / 600;
        Reach(p, b, 0, share);
        const std::string at = Text("arm %.4f", share);
        const Placed a = Place(p, b);
        const Run r = Go(w, p, Shares(0), Hold(1, 0, 1));
        const Placed o = Place(r.pose, b);
        const double way = 100 * (Dot(o.joint[1] - a.joint[1], a.barrel) - r.result.gunAlongM); // back from where the shoulder takes it
        back.Take(way, at);
        // without the way back this arm would have to be `need` long
        const double need = Len(a.hand[0] + a.barrel * Dot(o.joint[1] - a.joint[1], a.barrel) - o.joint[0]);
        if (need < FurthestHand(p, b, a))
            same.Take(std::fabs(way), at);
        length = std::max(length, 1.0 * r.result.armBack[0]);
        reaches.Take(100 * r.result.missM[0], at);
        if (i)
            step.Take(std::fabs(way - lastWay) - 100 * Len(a.hand[0] - lastIn.hand[0]), at);
        lastIn = a, lastWay = way;
    }
    same.Limit("long gun: no way back for a left arm that has length left", 0.001, "cm");
    back.Limit("long gun: back along the barrel", 3.001, "cm");
    Check(back.value > 1.0 && length > 0.04, "long gun: the left arm gets all its length, then the gun comes back", Text("%.2f cm, length %.3f of the arm", back.value, length));
    reaches.Limit("long gun: the left hand stays on it", 0.01, "cm");
    step.Limit("long gun: the way back is continuous", 0.02, "cm more than the hand of the pose");

    // the left arm goes from bent to nearly straight and back within one frame each: the arm gets length and the gun stays with the shoulder.
    // For an arm that goes straight at once the gun comes back, as far as the hand needs it to stay on the gun.
    for (const bool straightArm : {false, true})
    {
        bl::Memory memory;
        Worst jump, reach;
        double was = 0, most = 0;
        for (int i = 0; i < 80; ++i)
        {
            Pose p = Mix(w, w.Of("aim_stand.s1"), 0);
            Reach(p, b, 0, i >= 20 && i < 50 ? (straightArm ? 0.9999 : 0.95) : 0.85);
            const Placed a = Place(p, b);
            const Run r = Go(w, p, Shares(0), Hold(1, 0, 1), 1, &memory);
            const Placed o = Place(r.pose, b);
            const double way = 100 * (Dot(o.joint[1] - a.joint[1], a.barrel) - r.result.gunAlongM);
            if (Len(o.hand[0] - o.joint[0]) < 0.9999 * LongestArm(p, b)) // an arm with all its length: the gun has to follow the hand
                jump.Take(std::fabs(way - was), Text("frame %.0f", double(i)));
            reach.Take(100 * std::max(r.result.missM[0], r.result.missM[1]), Text("frame %.0f", double(i)));
            most = std::max(most, way), was = way;
        }
        const std::string who = straightArm ? "long gun, the left arm straight at once: " : "long gun, the left arm nearly straight at once: ";
        jump.Limit(who + "way of the gun in a frame of 1/60 s while the arm has length left", 0.51, "cm");
        reach.Limit(who + "both hands stay on it", 0.01, "cm");
        Check((straightArm ? most > 1.0 : most < 0.001) && was < 0.001, who + (straightArm ? "it comes back, and forward again" : "it stays with the shoulder"),
              Text("%.2f cm, at the end %.3f", most, was));
    }

    // Both arms turned up about the axis across the chest: the barrel goes from steeply down to above level. The wrist not twisted, and twisted
    // as far as a grip can take it to either side.
    for (const double wrist : {0.0, 90.0, -90.0})
    {
        Worst turn, slide, twist;
        double level = 0, down = 0, before = 0, steep = 0;
        for (int i = 0; i <= 500; ++i)
        {
            Pose p = Mix(w, w.Of("aim_stand.s1"), 0);
            Reach(p, b, 0, 0.85);
            const double posed = Twist(Place(p, b), 0);
            TurnWrist(p, b, 0, posed);
            if (Twist(Place(p, b), 0) > 1)
                TurnWrist(p, b, 0, -2 * posed);
            TurnWrist(p, b, 0, wrist);
            const Placed still = Place(p, b);
            for (int s = 0; s < 2; ++s)
            {
                const Q q = Mul(Mul(still.chest, RotOf(R(p, b.root[s]))), RotOf(R(p, b.arm[s])));
                TurnBone(p, b.arm[s], Turn({-q.x, -q.y, -q.z, q.w}, still.joint[0] - still.joint[1]), -i * 0.1);
            }
            const Placed a = Place(p, b);
            const Placed o = Place(Go(w, p, Shares(0), Hold(1, 0, 1)).pose, b);
            const V up = a.neck - (PosOf(R(p, b.hips)));
            const double pitch = Dot(a.barrel, up) / Len(up);
            const V across = (o.joint[0] - o.joint[1]) * (1 / o.Joints());
            // how far the elbow stands outward of the line from the joint to the hand, against the pose
            const auto outward = [&](const Placed& q) {
                const V line = (q.hand[0] - q.joint[0]) * (1 / Len(q.hand[0] - q.joint[0])), e = q.elbow[0] - q.joint[0];
                return 100 * Dot(e - line * Dot(e, line), across);
            };
            const double x = outward(o) - outward(a);
            if (pitch > 0)
                level = std::max(level, std::fabs(x));
            if (pitch < -0.45)
                down = std::max(down, x), steep = std::min(steep, pitch);
            if (i)
                turn.Take(std::fabs(x - before), Text("%.1f deg", i * 0.1));
            twist.Take(Twist(o, 0), Text("%.1f deg", i * 0.1));
            slide.Take(100 * Len((o.hand[0] - o.hand[1]) - (a.hand[0] - a.hand[1])), Text("%.1f deg", i * 0.1));
            before = x;
        }
        if (wrist == 0)
            Check(level < 1.0 && down > 1.0, "long gun: the left elbow goes outward with the muzzle down only", Text("level %.2f cm, down %.2f cm at %.2f", level, down, steep));
        twist.Limit(Text("long gun: ... the wrist, twisted by %+.0f deg in the pose, is twisted no further than it may", wrist), 95.1, "deg");
        turn.Limit("long gun: ... continuous (0.1 deg steps of both arms)", 0.05, "cm");
        slide.Limit("long gun: ... with both hands on the gun", 0.01, "cm");
    }
}

void TestLedge(const Rig& w, const Rig& m)
{
    for (const Rig* r : {&w, &m})
    {
        Worst miss, rotation;
        for (const Named& f : r->poses)
            for (const auto& hands : {Hold(0, 0, 0, 1, 0), Hold(0, 0, 0, 0, 1), Hold(0, 0, 0, 1, 1), Hold(1, 0, 1, 1, 1)})
                for (const float cm : {bf::kShoulderCm[r->body][0], 1.0f, bf::kShoulderCm[r->body][1]})
                {
                    const Pose p = r->body ? f.pose : Mix(*r, f.pose, 0);
                    const Placed a = Place(p, r->bones), o = Place(Go(*r, p, Shares(r->body, 1, 1, cm), hands).pose, r->bones);
                    for (int s = 0; s < 2; ++s)
                        if (hands.ledge[s] > 0)
                            miss.Take(100 * Len(o.hand[s] - a.hand[s]), f.name), rotation.Take(Degrees(o.handRot[s], a.handRot[s]), f.name);
                }
        const std::string who = r->body ? "man" : "woman";
        miss.Limit(who + ": a hand on an obstacle keeps its place", 0.1, "cm");
        rotation.Limit(who + ": ... and its rotation", 0.01, "deg");
    }
}

void TestFloor(const Rig& w)
{
    const bl::Bones& b = w.bones;
    const Pose exit = CarExit(w);
    const Run r = Go(w, exit, Shares(0));
    const double before = 100 * Place(exit, b).Joints(), after = 100 * Place(r.pose, b).Joints();
    Check(std::fabs(before - 21.9) < 0.1, "the recorded car exit has its shoulder joints at 21.9 cm", Text("%.2f", before));
    Check(r.result.written && after >= std::min(before, 24.0) - 0.01, "car exit: the joints do not come closer than they were", Text("%.2f -> %.2f cm", before, after));
    Check(std::fabs(LengthOf(r.pose, b.neck) - bl::kWoman.neck) < 1e-4 && std::fabs(LengthOf(r.pose, b.fore[0]) - bl::kWoman.fore[0]) < 1e-5,
          "car exit: the other lengths are hers");
    // clavicles that turn forward step by step
    Worst step, low;
    double last = 0;
    for (int i = 0; i <= 700; ++i)
    {
        Pose p = Mix(w, w.Of("stand_unarmed.s1"), 0);
        const V up = Turn({-Place(p, b).chest.x, -Place(p, b).chest.y, -Place(p, b).chest.z, Place(p, b).chest.w}, {0, 0, 1});
        for (int s = 0; s < 2; ++s)
        {
            const Q root = RotOf(R(p, b.root[s]));
            TurnBone(p, b.root[s], Turn({-root.x, -root.y, -root.z, root.w}, up), (s ? 1 : -1) * i * 0.1);
        }
        const double was = 100 * Place(p, b).Joints(), now = 100 * Place(Go(w, p, Shares(0)).pose, b).Joints();
        low.Take(std::min(was, 24.0) - now, Text("%.1f deg", i * 0.1));
        if (i)
            step.Take(std::fabs(now - last), Text("%.1f deg", i * 0.1));
        last = now;
    }
    low.Limit("the joints stay 24 cm apart, or as close as they were", 0.01, "cm below");
    step.Limit("the floor is continuous (0.1 deg steps of both clavicles)", 0.12, "cm");
}

void TestRefusals(const Rig& w)
{
    const bl::Bones& b = w.bones;
    const Pose good = Mix(w, w.Of("aim_walk.s1"), 0);
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    int kept = 0, asked = 0;
    const auto refuse = [&](const std::string& aWhat, const std::function<void(Pose&)>& aChange) {
        Pose p = good;
        aChange(p);
        const Run r = Go(w, p, Shares(0), Hold(1, 0, 1));
        ++asked;
        if (r.result.refused && !r.result.written && Same(r.pose, p))
            ++kept;
        else
            Check(false, "refused without a write: " + aWhat);
    };
    for (const int bone : {b.hips, b.spine[0], b.spine[3], b.neck, b.root[0], b.arm[1], b.fore[0], b.hand[1]})
    {
        for (int i = 8; i < 11; ++i)
            refuse("a scale", [&](Pose& p) { R(p, bone)[i] = 1.01f; });
        refuse("not a number", [&](Pose& p) { R(p, bone)[1] = nan; });
        refuse("an infinite rotation", [&](Pose& p) { R(p, bone)[6] = inf; });
        refuse("no rotation", [&](Pose& p) { R(p, bone)[4] = R(p, bone)[5] = R(p, bone)[6] = R(p, bone)[7] = 0; });
    }
    for (const int bone : {b.arm[0], b.fore[1], b.hand[0], b.neck, b.spine[2]})
    {
        refuse("a length 45 % too short", [&](Pose& p) { SetLength(p, bone, 0.55 * std::min(LengthOf(p, bone), LengthOf(Mix(w, p, 1), bone))); });
        refuse("a length far too long", [&](Pose& p) { SetLength(p, bone, 0.45); });
    }
    refuse("a clavicle root far away", [&](Pose& p) { R(p, b.root[0])[0] = 0.5f; });
    refuse("an uneven Root scale", [&](Pose& p) { R(p, b.top)[9] = 1.05f; });
    Check(kept == asked, "poses of another shape are left alone", Text("%.0f of %.0f", kept, asked));
    Pose tall = good;
    R(tall, b.top)[8] = R(tall, b.top)[9] = R(tall, b.top)[10] = 1.06f;
    Check(Go(w, tall, Shares(0)).result.written, "an even Root scale is allowed");
    Pose p = good;
    bl::Memory memory;
    bl::Result r;
    bl::Bones none;
    bl::Apply(p.data(), w.Count(), none, Shares(0), 1, {}, 0.02f, memory, r);
    bool ok = r.refused && !r.written;
    bl::Apply(p.data(), b.count - 1, b, Shares(0), 1, {}, 0.02f, memory, r);
    ok = ok && r.refused && !r.written;
    bl::Apply(nullptr, w.Count(), b, Shares(0), 1, {}, 0.02f, memory, r);
    Check(ok && r.refused && Same(p, good), "no bones, a short list and no records are refused");
}

void TestMan(const Rig& m)
{
    const bl::Bones& b = m.bones;
    Worst clavicle, back;
    bool others = true;
    for (const Named& f : m.poses)
        for (const float cm : {-4.0f, -1.0f, 2.0f})
        {
            const Run r = Go(m, f.pose, Shares(1, 1, 1, cm), Hold(1, 0, 1)), loose = Go(m, f.pose, Shares(1, 1, 1, cm));
            for (int s = 0; s < 2 && f.name.ends_with(".s1"); ++s) // the game's own poses are at the width floor
                clavicle.Take(100 * std::fabs(LengthOf(loose.pose, b.arm[s]) - LengthOf(f.pose, b.arm[s]) - cm / 200 / 0.91), f.name);
            for (int i = 0; i < int(m.Count()); ++i)
                if (i != b.arm[0] && i != b.arm[1])
                    others = others && std::memcmp(R(r.pose, i), R(f.pose, i), 12) == 0;
        }
    clavicle.Limit("man: the slider is a change of the clavicle length", 0.001, "cm");
    Check(others, "man: no other length changes");
    // a gun in both hands with an arm that is nearly straight: the gun comes back, then the slider gives way
    Worst step, miss, reach;
    double far = 0, give = 0;
    for (const float cm : {-4.0f, 2.0f})
        for (const auto& hands : {Hold(1, 0, 1), Hold(0, 1, 1)})
            for (int side = 0; side < 2; ++side)
            {
                double last = 0;
                V lastHand;
                for (int i = 0; i <= 400; ++i)
                {
                    Pose p = m.Of("aim_stand.s1");
                    const double arm = 0.92 + 0.0799 * i / 400;
                    Reach(p, b, side, arm);
                    const std::string at = Text("%+.0f cm, arm %.0f, %.4f", cm, side, arm);
                    const Placed a = Place(p, b);
                    const Run r = Go(m, p, Shares(1, 1, 1, cm), hands);
                    const Placed o = Place(r.pose, b);
                    // his arm lengths stay: long guns and pistols go with the shoulder alike
                    const double k = 100 * (r.result.gunAlongM - Dot(o.joint[1] - a.joint[1], a.barrel));
                    far = std::min(far, k), give = std::max(give, double(r.result.trunkBack));
                    reach.Take(-k, at);
                    for (int s = 0; s < 2; ++s)
                        miss.Take(100 * r.result.missM[s], at);
                    if (i)
                        step.Take(std::fabs(k - last) - 100 * Len(a.hand[side] - lastHand), at); // the pose itself moves
                    last = k, lastHand = a.hand[side];
                }
            }
    Check(far < -0.1, "man: the gun comes back along the barrel", Text("%.2f cm, slider given back %.2f", far, give));
    reach.Limit("man: ... at most 4 cm", 4.001, "cm");
    miss.Limit("man: both hands reach", 0.01, "cm");
    step.Limit("man: the way back is continuous", 0.12, "cm more than the hand of the pose");
}

void TestGate()
{
    using H = bl::Helpers;
    constexpr float dt = 1 / 60.0f;
    const auto run = [](bl::Gate& g, H h, float aSeconds) {
        float x = g.Share();
        for (float t = 0; t < aSeconds - 1e-4f; t += dt)
            x = g.Step(h, dt);
        return x;
    };
    bl::Gate g;
    Check(g.Step(H::Waiting, 0) == 1.0f && g.Step(H::Ready, dt) == 1.0f && !g.Fell(), "gate: the first pose of a view has the full share, its helpers come from it");
    Check(g.Step(H::Waiting, dt) == 1.0f && g.Step(H::Ready, dt) == 1.0f && !g.Fell(), "gate: one refused frame keeps the share");
    float x = run(g, H::Waiting, 0.09f);
    int fell = 0;
    const float before = x;
    for (int i = 0; i < 4; ++i)
        x = g.Step(H::Waiting, dt), fell += g.Fell();
    Check(before == 1.0f && x < 1.0f && x > 0.8f && fell == 1, "gate: after 0.1 s it lets go, counted once", Text("%.3f", x));
    Check(run(g, H::Waiting, 0.45f) == 0.0f, "gate: ... within 0.4 s");
    const float up = g.Step(H::Ready, dt);
    Check(up > 0.0f && up < 0.02f && run(g, H::Ready, 0.42f) == 1.0f, "gate: it comes back within 0.4 s");
    Check(run(g, H::Quick, 0.04f) == 0.0f, "gate: a ragdoll closes it within 0.033 s");
    run(g, H::Ready, 0.5f);
    Check(run(g, H::No, 0.2f) > 0.4f && run(g, H::No, 0.25f) == 0.0f, "gate: any other answer closes it within 0.4 s");
    run(g, H::Ready, 0.5f);
    Check(g.Step(H::Closed, dt) == 0.0f && g.Step(H::Waiting, dt) == 1.0f && g.Step(H::Ready, dt) == 1.0f, "gate: first person closes and opens it at once");
    g.Restart();
    const float first = g.Step(H::Waiting, 0);
    run(g, H::Waiting, 0.6f);
    const float none = g.Share();
    x = g.Step(H::Ready, dt);
    Check(first == 1.0f && none == 0.0f && x > 0.0f && x < 0.02f, "gate: helpers that come late are faded in", Text("%.4f", x));
    g.Restart();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    Check(g.Step(H::Waiting, nan) == 1.0f && g.Step(H::Ready, nan) == 1.0f, "gate: a broken time step does nothing");
}

void TestCombine()
{
    bl::HandInputs in;
    in.motion = 1, in.longGun = 0.7f, in.pistol = 0.6f, in.two = 0.9f, in.ledge[1] = 0.5f, in.handDistance = 0.1f;
    bl::Hands h = bl::Combine(in);
    Check(h.longGun == 0.7f && std::fabs(h.pistol - 0.3f) < 1e-6f && h.two == 0.9f && h.ledge[0] == 0 && h.ledge[1] == 0.5f, "hands: the motion pose at its full share");
    in = {};
    in.motion = 1, in.longGun = 1, in.two = 1, in.handDistance = 0.35f;
    const float grip = bl::Combine(in).two;
    in.handDistance = 0.55f;
    const float way = bl::Combine(in).two;
    in.handDistance = 0.80f;
    h = bl::Combine(in);
    Check(grip == 1 && std::fabs(way - 0.5f) < 1e-5f && h.two == 0 && h.longGun == 1, "hands: a left hand far from the gun does not hold it, whatever the motion pose says");
    in = {};
    in.gameTwo = 1, in.handDistance = 0.1f, in.gameLongGun = 1;
    h = bl::Combine(in);
    Check(h.longGun == 1 && h.pistol == 0 && h.two == 1 && h.ledge[0] == 0, "hands: the game's pose with a long gun and a left hand on it");
    in.gameLongGun = 0, in.gamePistol = 1, in.gameTwo = 0;
    h = bl::Combine(in);
    Check(h.longGun == 0 && h.pistol == 1 && h.two == 0, "hands: ... with a pistol and a free left hand");
    in = {};
    in.motion = 0.25f, in.longGun = 1, in.two = 1, in.gamePistol = 1, in.ledge[0] = 1, in.handDistance = 0.1f;
    h = bl::Combine(in);
    Check(h.longGun == 0.25f && h.pistol == 0.75f && h.two == 0.25f && h.ledge[0] == 0.25f, "hands: a mix of both poses");
    in.motion = std::numeric_limits<float>::quiet_NaN(), in.longGun = in.motion, in.gameTwo = in.motion, in.handDistance = 1;
    h = bl::Combine(in);
    Check(h.longGun == 0 && h.pistol == 1 && h.two == 0, "hands: broken weights count as none");

    // arms the motion pose lends to a reload or a strike of the game
    const auto lent = [](float aLent, float aLongGun, float aPistol, float aDistance, float aHang = 0) {
        bl::HandInputs i;
        i.lent = aLent, i.gameLongGun = aLongGun, i.gamePistol = aPistol, i.handDistance = aDistance, i.gameHang = aHang;
        return bl::Combine(i);
    };
    Check(lent(1, 1, 0, 0.35f).two == 1 && lent(1, 1, 0, 0.39f).two == 1 && lent(1, 1, 0, 0.80f).two == 0,
          "hands: in a strike the left hand belongs to a long gun as wide as the motion set holds it");
    Check(lent(0, 1, 0, 0.35f).two == 0 && lent(1, 0, 1, 0.35f).two == 0 && lent(1, 0, 1, 0.25f).two == 0, "hands: ... not in the game's own pose, not on a pistol");
    Check(lent(1, 0, 1, 0.80f, 1).ledge[0] == 1 && lent(1, 1, 0, 0.80f, 0.5f).ledge[0] == 0.5f, "hands: a hanging left arm keeps its place in a reload");
    Check(lent(1, 0, 0, 0.80f, 1).ledge[0] == 0 && lent(0, 0, 1, 0.80f, 1).ledge[0] == 0 && lent(1, 1, 0, 0.35f, 1).ledge[0] == 0,
          "hands: ... not without a gun, not in the game's own pose, not on the gun");
    in = {};
    in.lent = 1, in.gameLongGun = 1, in.handDistance = 0.30f, in.gameHang = 1, in.gameOpen = 0.5f;
    h = bl::Combine(in);
    Check(h.two == 0.5f && h.ledge[0] == 0 && h.longGun == 1, "hands: a folded arm holds less, and does not hang instead");
    in.lent = 0, in.gameTwo = 1;
    Check(bl::Combine(in).two == 1, "hands: ... only where a reload or a strike has the arms");
    in = {};
    in.motion = 0.75f, in.lent = 1, in.longGun = 1, in.two = 1, in.gameLongGun = 1, in.handDistance = 0.35f;
    h = bl::Combine(in);
    Check(h.longGun == 1 && h.two == 1 && h.elbow == 0.75f, "hands: the motion pose and the arms it lends are one whole, the elbow turn is for its own share");
}

// The game's own pose takes over and gives back: no weapon comes to the hands or leaves them in one picture.
void TestGameHands(const Rig& w)
{
    constexpr float dt = 1 / 60.0f;
    const bl::Bones& b = w.bones;
    Pose p = Mix(w, w.Of("stand_unarmed.s1"), 0);
    Reach(p, b, 0, 0.90), Reach(p, b, 1, 0.90);
    enum Weapon { None, Long, Pistol };
    struct Way
    {
        const char* name;
        Weapon first, meanwhile, after;
        int back; // picture in which the motion pose has the later weapon
    };
    // the motion pose comes back from picture 10 on, within 0.25 s; the later weapon is in its hand at once
    for (const Way& way : {Way{"a long gun was put away", Long, None, None, 99}, Way{"a pistol was put away", Pistol, None, None, 99},
                           Way{"a long gun was drawn", None, Long, Long, 10}, Way{"a pistol was drawn", None, Pistol, Pistol, 10},
                           Way{"another gun was drawn", Long, Pistol, Pistol, 10}})
    {
        bl::GameHands game;
        bl::Memory memory;
        Worst hand, elbow;
        Placed last;
        for (int i = 0; i < 50; ++i)
        {
            const Weapon now = i < 10 ? way.first : i < way.back ? way.meanwhile : way.after;
            bl::HandInputs in;
            in.motion = bl::detail::Smooth((i - 9) / 15.0f);
            in.longGun = i >= way.back && now == Long, in.pistol = i >= way.back && now == Pistol;
            game.Step(bl::PlaceOfHands(p.data(), w.Count(), b), now == Long, now == Pistol, false, false, i ? dt : 0.0f, in);
            const Run r = Go(w, p, Shares(0), bl::Combine(in), 1, &memory, i ? dt : 0.0f);
            const Placed at = Place(r.pose, b);
            for (int s = 0; i && s < 2; ++s)
                hand.Take(100 * Len(at.hand[s] - last.hand[s]), Text("picture %.0f", i)), elbow.Take(100 * Len(at.elbow[s] - last.elbow[s]), Text("picture %.0f", i));
            last = at;
        }
        hand.Limit(std::string("the motion pose comes back, ") + way.name + ": hands in one picture", 1.0, "cm");
        elbow.Limit(std::string("the motion pose comes back, ") + way.name + ": elbows in one picture", 1.5, "cm");
    }

    // a shot takes the arms from the motion pose in one picture and gives them back in one
    for (const Weapon gun : {Long, Pistol})
    {
        const std::string what = gun == Long ? "a long gun" : "a pistol";
        bl::GameHands game;
        bl::Memory memory;
        Worst hand, elbow;
        Placed last;
        float two = 1;
        int poses = 0;
        for (int i = 0; i < 100; ++i)
        {
            const bool lent = i >= 30 && i < 60;
            bl::HandInputs in;
            in.motion = lent ? 0.0f : 1.0f, in.lent = 1 - in.motion, in.longGun = gun == Long, in.pistol = gun == Pistol, in.two = gun == Long;
            bl::HandPlace place = bl::PlaceOfHands(p.data(), w.Count(), b);
            if (gun == Long)
                place.left = {0.30f, 0, 0};
            game.Step(place, gun == Long, gun == Pistol, false, false, i ? dt : 0.0f, in);
            const bl::Hands hands = bl::Combine(in);
            two = std::min(two, hands.two), poses += lent && hands.ledge[0] < 1;
            const Placed at = Place(Go(w, p, Shares(0), hands, 1, &memory, i ? dt : 0.0f).pose, b);
            for (int s = 0; i && s < 2; ++s)
                hand.Take(100 * Len(at.hand[s] - last.hand[s]), Text("picture %.0f", i)), elbow.Take(100 * Len(at.elbow[s] - last.elbow[s]), Text("picture %.0f", i));
            last = at;
        }
        hand.Limit("the arms change hands in one picture, " + what + ": hands in one picture", 1.5, "cm");
        elbow.Limit("the arms change hands in one picture, " + what + ": elbows in one picture", 1.8, "cm");
        if (gun == Long)
            Check(two > 0.999f, "... the left hand holds the long gun throughout", Text("least %.3f", two));
        else
            Check(poses >= 5 && poses <= 6, "... the hanging arm is held after 0.1 s", Text("%.0f pictures", poses));
    }
    {
        // the usual fades of a reload and a strike are slower: they pass as they are, and so does the first pose
        bl::GameHands game;
        float off = 0;
        for (int i = 0; i <= 20; ++i)
        {
            const float upper = 1 - bl::detail::Clamp01((i - 2) / 7.2f); // 0.12 s
            bl::HandInputs in;
            in.motion = 0.8f * upper, in.lent = 0.8f * (1 - upper);
            const float want = in.lent;
            game.Step({{0.6f, 0, 0}, 0}, true, false, false, true, i ? dt : 0.0f, in);
            off = std::max({off, std::fabs(in.lent - want), std::fabs(in.motion + in.lent - 0.8f)});
        }
        bl::GameHands fresh;
        bl::HandInputs in;
        in.lent = 1;
        fresh.Step({{0.6f, 0, 0}, 0}, true, false, false, true, 0, in);
        Check(off < 1e-5f && in.lent == 1 && in.motion == 0, "the fade of a reload passes as it is, and the first pose too", Text("%.6f", off));
    }

    // a gun with the muzzle down: the left elbow goes out for the motion pose, in a reload or a strike it stays in the plane of the clip
    Worst out, hand;
    for (const Named& f : w.poses)
    {
        bl::Hands own = Hold(1, 0, 1), lent = own;
        lent.elbow = 0;
        const Placed a = Place(Go(w, Mix(w, f.pose, 0), Shares(0), own).pose, b), z = Place(Go(w, Mix(w, f.pose, 0), Shares(0), lent).pose, b);
        out.Take(100 * Len(a.elbow[0] - z.elbow[0]), f.name), hand.Take(100 * Len(a.hand[0] - z.hand[0]), f.name);
    }
    Check(out.value > 1 && hand.value < 0.01, "the elbow turn is left out for lent arms, the hand stays", Text("elbow %.2f cm, hand %.4f cm", out.value, hand.value));

    const auto step = [&](bl::GameHands& g, bool aVehicle, float aDt) {
        bl::HandInputs in;
        g.Step({{0.6f, 0, 0}, 0}, true, false, aVehicle, false, aDt, in);
        return in.gameLongGun;
    };
    bl::GameHands g;
    const float first = step(g, false, 0);
    float seat = first, most = 0, begin = 0;
    int poses = 0;
    for (; poses < 60 && seat > 0; ++poses)
    {
        const float now = step(g, true, dt);
        begin = poses ? begin : seat - now;
        most = std::max(most, seat - now), seat = now;
    }
    Check(first == 1 && poses >= 17 && poses <= 19 && most < 0.1f, "a vehicle takes the gun out of the hands within 0.3 s", Text("%.0f poses, step %.3f", poses, most));
    float pistol = 0, hangs = 0;
    {
        bl::GameHands h;
        bl::HandInputs in;
        h.Step({{0.6f, 0, 0}, 0}, false, false, false, false, 0, in), h.Step({{0.6f, 0, 0}, 1}, false, true, false, false, dt, in);
        pistol = in.gamePistol, hangs = in.gameHang;
    }
    Check(begin > 0 && begin < 0.02f && pistol > 0 && pistol < 0.02f && hangs > 0 && hangs < 0.02f, "... and every change of the hands starts gently",
          Text("long gun %.4f, pistol %.4f", begin, pistol) + Text(", hanging arm %.4f", hangs));
    for (int i = 0; i < 20; ++i)
        seat = step(g, false, dt);
    bl::GameHands sat;
    Check(seat == 1 && step(sat, true, 0) == 0, "... it is back on foot, and not there when the view opens in the seat");

    // the left hand in a reload of the game: at a pocket, on its way to the gun, on the gun
    const auto hang = [&](double aReach, double aSwing) {
        Pose q = p;
        Reach(q, b, 0, aReach);
        const Q r = Place(q, b).chest;
        TurnBone(q, b.root[0], Turn({-r.x, -r.y, -r.z, r.w}, {1, 0, 0}), aSwing);
        return bl::PlaceOfHands(q.data(), w.Count(), b).hang;
    };
    Check(hang(0.90, 0) == 1 && hang(0.985, 0) == 0, "a bent arm beside the trunk hangs, a straight one is clear of the waist", Text("%.2f, %.2f", hang(0.90, 0), hang(0.985, 0)));
    Check(hang(0.90, 90) == 0 && bl::PlaceOfHands(nullptr, 0, b).hang == 0, "an arm held out does not hang", Text("%.2f", hang(0.90, 90)));
    {
        bl::HandInputs in;
        bl::GameHands h;
        h.Step({{0.6f, 0, 0}, 0}, false, true, false, true, 0, in);
        float rise = 0, was = 0;
        for (int i = 0; i < 20; ++i)
            h.Step({{0.6f, 0, 0}, 1}, false, true, false, true, dt, in), rise = std::max(rise, in.gameHang - was), was = in.gameHang;
        Check(was == 1 && rise < 0.1f, "the place of a hanging arm is taken over within 0.3 s", Text("step %.3f", rise));
        in.lent = 1;
        const Run held = Go(w, p, Shares(0), bl::Combine(in)), loose = Go(w, p, Shares(0), Hold(0, 1, 0));
        const double at = 100 * Len(Place(held.pose, b).hand[0] - Place(p, b).hand[0]), off = 100 * Len(Place(loose.pose, b).hand[0] - Place(p, b).hand[0]);
        Check(at < 0.05 && off > 2, "the drawn hand of a hanging arm is where the reload has it", Text("%.2f cm, %.2f cm when it follows the arm", at, off));
    }
    {
        bl::HandInputs in;
        bl::GameHands moving, guard;
        moving.Step({{0.5f, 0, 0}, 0}, false, true, false, true, 0, in), guard.Step({{0.5f, 0, 0}, 0}, false, true, false, false, 0, in);
        float reload = 0, strike = 0, early = 0;
        for (int i = 0; i < 12; ++i) // 2 m/s beside the gun, as a hand that brings a magazine
        {
            const utpp::mm::math::Vec3 at{i % 2 ? 0.15f : 0.183f, 0, 0};
            moving.Step({at, 0}, false, true, false, true, dt, in), reload = in.gameTwo;
            early = i ? early : reload;
            guard.Step({at, 0}, false, true, false, false, dt, in), strike = in.gameTwo;
        }
        Check(reload == 1 && strike == 0, "in a reload a hand that moves beside the gun belongs to it, elsewhere it does not", Text("%.2f, %.2f", reload, strike));
        Check(early > 0.1f && early < 0.2f, "... within a few pictures, not in one", Text("%.2f after the first", early));
    }
}

// The left hand of the game's own pose: on the weapon, or on its way past it.
// A reload folds the left arm in front of the chest and takes it out again in a few pictures. The shoulder joint that comes in turns the
// short line to a hand that is held there by far more than a long one, and the elbow with it: the hold gives way while the arm is folded.
void TestFold(const Rig& w)
{
    constexpr float dt = 1 / 60.0f;
    constexpr double kLimit = 2.1; // cm an elbow may go further in one picture than in the clip
    const bl::Bones& b = w.bones;
    Worst rule, rigid, folded, unfolded;
    for (const Named& f : w.poses)
        for (const bool gives : {false, true})
        {
            bl::GameHands game;
            bl::Memory memory;
            Placed was, clip;
            for (int i = 0; i <= 12; ++i)
            {
                const double share = 0.60 - 0.40 * bl::detail::Smooth((i <= 6 ? i : 12 - i) / 6.0f);
                Pose p = Mix(w, f.pose, 0);
                Reach(p, b, 0, share);
                bl::HandPlace place = bl::PlaceOfHands(p.data(), w.Count(), b);
                place.left = {0.30f, 0, 0}; // near the gun throughout
                if (!gives)
                    place.open = 1;
                bl::HandInputs in;
                in.lent = 1;
                game.Step(place, true, false, false, true, i ? dt : 0.0f, in);
                const Placed c = Place(p, b), o = Place(Go(w, p, Shares(0), bl::Combine(in), 1, &memory, i ? dt : 0.0f).pose, b);
                const std::string at = f.name + Text(", picture %.0f", i);
                if (i)
                    (gives ? rule : rigid).Take(100 * (Len(o.elbow[0] - was.elbow[0]) - Len(c.elbow[0] - clip.elbow[0])), at);
                if (gives)
                    (share >= 0.40 ? unfolded : folded).Take(100 * Len((o.hand[0] - o.hand[1]) - (c.hand[0] - c.hand[1])), at);
                was = o, clip = c;
            }
        }
    rule.Limit("a reload folds the left arm: the elbow against the clip in one picture", kLimit, "cm");
    Check(rigid.value > 1.3 * kLimit, "... where a rigid hold would swing it", Text("%.2f cm, limit %.2f", rigid.value, kLimit));
    unfolded.Limit("... an unfolded arm keeps its hand on the gun", 0.01, "cm");
    folded.Limit("... a folded one gives way by no more than its line to the shoulder needs", 4.0, "cm");
}
void TestGrip()
{
    constexpr float dt = 1 / 60.0f;
    bl::Grip g;
    Check(g.Step({0.15f, 0, 0}, 0) == 1.0f, "grip: a hand that is on the weapon in the first pose holds it");
    bool stays = true;
    for (int i = 0; i < 60; ++i) // it lives a little: 4 mm to and fro
        stays = stays && g.Step({0.15f + (i % 2 ? 0.004f : 0.0f), 0, 0}, dt) == 1.0f;
    Check(stays, "grip: ... as long as it rests there");
    Check(std::fabs(g.Step({0.30f, 0, 0}, dt) - 0.5f) < 1e-5f && g.Step({0.36f, 0, 0}, dt) == 0.0f, "grip: it ends between 25 and 35 cm");
    // a guard swings the free hand past the weapon hand at 1.5 .. 9 m/s
    Worst swing;
    for (const float speed : {1.5f, 3.0f, 9.0f})
    {
        bl::Grip f;
        f.Step({0.6f, 0.1f, 0}, 0);
        for (float x = 0.6f; x > -0.6f; x -= speed * dt)
            swing.Take(f.Step({x, 0.1f, 0}, dt), Text("%.1f m/s", speed));
    }
    swing.Limit("grip: a hand that swings past holds nothing", 0, "of the weight");
    int poses = 0;
    float step = 0, was = 0;
    bl::Grip f;
    f.Step({0.6f, 0, 0}, 0), f.Step({0.15f, 0, 0}, dt);
    for (float x = 0; x < 1.0f && poses < 100; ++poses)
        x = f.Step({0.15f, 0, 0}, dt), step = std::max(step, x - was), was = x;
    Check(poses >= 17 && poses <= 19 && step < 0.06f, "grip: a hand that comes to rest there holds it after 0.3 s", Text("%.0f poses", poses));
}

// Random arms, shares, lengths and holds: whatever comes in, the result is finite, held hands reach and nothing but these bones changes.
void TestRandom(const Rig& w, const Rig& m)
{
    int written = 0, refused = 0, broken = 0, pairs = 0, slips = 0;
    Worst miss, narrow, across, slip;
    for (int i = 0; i < 20000; ++i)
    {
        const Rig& r = i & 1 ? m : w;
        const bl::Bones& b = r.bones;
        Pose p = r.poses[size_t(i / 2) % r.poses.size()].pose;
        if (!r.body && i % 3)
            p = Mix(r, p, 0.5 + 0.5 * Rnd());
        for (int s = 0; s < 2; ++s)
        {
            TurnBone(p, b.root[s], {Rnd(), Rnd(), Rnd()}, 15 * Rnd());
            TurnBone(p, b.arm[s], {Rnd(), Rnd(), Rnd()}, 90 * Rnd());
            Reach(p, b, s, 0.70 + 0.2999 * std::fabs(Rnd()));
        }
        const auto share = [] { return std::clamp(1.4f * std::fabs(Rnd()), 0.0f, 1.0f); };
        const float gun = share(), part = share();
        const bl::Hands h = i % 4 == 0 ? bl::Hands{} : i % 4 == 1 ? Hold(1, 0, 1) : i % 4 == 2 ? Hold(gun * part, gun * (1 - part), share()) : Hold(0, 0, 0, share(), share());
        const float cm = Rnd() * 4;
        const Run o = Go(r, p, Shares(r.body, share(), share(), cm, i % 5 ? 0.0f : share()), h, share());
        written += o.result.written, refused += o.result.refused;
        const Placed a = Place(p, b), z = Place(o.pose, b);
        for (const float x : o.pose)
            broken += !std::isfinite(x);
        narrow.Take(std::min(100 * a.Joints(), 24.0) - 100 * z.Joints(), Text("pose %.0f", i));
        for (int s = 0; s < 2; ++s)
            if ((s ? std::max(h.longGun + h.pistol, h.ledge[1]) : std::max(h.two, h.ledge[0])) >= 0.9999f)
            {
                // the left hand on a right hand that rides its arm: nothing in the trunk can bring the two together when both arms are straight
                const bool rides = s == 0 && h.longGun + h.pistol < 0.9999f && h.ledge[0] < 0.9999f;
                (rides ? slip : miss).Take(100 * o.result.missM[s], Text("pose %.0f", i));
                pairs += rides, slips += rides && o.result.missM[s] > 0.001f;
            }
        if (h.longGun == 1.0f && o.result.written)
        {
            const V way = z.hand[1] - a.hand[1];
            across.Take(100 * Len(way - a.barrel * Dot(way, a.barrel)), Text("pose %.0f", i));
        }
    }
    Check(broken == 0 && refused == 0 && written > 15000, "20000 random poses: all finite, none refused", Text("%.0f written", written));
    miss.Limit("random poses: a held hand reaches", 0.1, "cm");
    slip.Limit("random poses: a left hand on a right one that rides its arm", 1.0, Text("cm; %.0f of %.0f above 0.1 cm", slips, pairs).c_str());
    across.Limit("random poses: the gun stays on its line", 0.1, "cm");
    narrow.Limit("random poses: the width floor", 0.02, "cm below");
}

void Cost(const Rig& w, const Rig& m)
{
    for (const Rig* r : {&w, &m})
        for (const auto& [name, hands] : {std::pair<const char*, bl::Hands>{"free hands", {}}, {"long gun, two hands", Hold(1, 0, 1)}, {"both hands on a ledge, stretched", Hold(0, 0, 0, 1, 1)}})
        {
            Pose p = r->body ? r->Of("aim_stand.s1") : Mix(*r, r->Of("aim_stand.s1"), 0);
            if (hands.ledge[0] > 0)
                for (int s = 0; s < 2; ++s)
                    TurnBone(p, r->bones.arm[s], {0, 0, 1}, 25), Reach(p, r->bones, s, 0.9999);
            std::vector<double> t;
            Pose work = p;
            bl::Memory memory;
            bl::Result result;
            const bf::Shares shares = Shares(r->body, 1, 1, 2);
            constexpr int kBatch = 8; // the clock counts in tenths of a microsecond
            for (int i = 0; i < 4000; ++i)
            {
                double sum = 0;
                for (int k = 0; k < kBatch; ++k)
                {
                    std::memcpy(work.data(), p.data(), p.size() * 4);
                    const auto t0 = std::chrono::steady_clock::now();
                    bl::Apply(work.data(), r->Count(), r->bones, shares, 1, hands, 1 / 60.0f, memory, result);
                    sum += std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
                }
                t.push_back(sum / kBatch);
            }
            std::sort(t.begin(), t.end());
            std::printf("COST %s, %s | p50 %.2f us, p99 %.2f us a call\n", r->body ? "man" : "woman", name, t[t.size() / 2], t[t.size() * 99 / 100]);
        }
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 3)
        return std::printf("usage: BodyLengthsTest <woman fixture> <man fixture>\n"), 2;
    Rig w, m;
    if (!Load(argv[1], 0, w) || !Load(argv[2], 1, m))
        return std::printf("FAIL the fixtures cannot be read\n"), 1;
    TestBones(w, m);
    if (!w.bones.ok || !m.bones.ok)
        return 1;
    TestLengths(w);
    TestNothing(w, m);
    TestShares(w);
    TestSlider(w);
    TestSlider(m);
    for (const float cm : {0.0f, bf::kShoulderCm[0][0], bf::kShoulderCm[0][1]})
        TestGrips(w, cm);
    for (const float cm : {bf::kShoulderCm[1][0], bf::kShoulderCm[1][1]})
        TestGrips(m, cm);
    TestLedge(w, m);
    TestGiveWay(w);
    TestSupport(w);
    TestFloor(w);
    TestRefusals(w);
    TestMan(m);
    TestGate();
    TestCombine();
    TestGrip();
    TestGameHands(w);
    TestFold(w);
    TestRandom(w, m);
    Cost(w, m);
    std::printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

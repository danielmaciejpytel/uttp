// Body shape stage (src/mm/BodyShape.hpp, src/BodyShapeRuntime.hpp) on the recorded merged rigs of both bodies and their cyberware layouts:
// a total of 0 touches nothing; hands (with the gun bones), feet and head (with the eyes) keep their place, rotation and size at the base
// figure, at every slider end and combination, in standing, walking, aiming, crouching, running and stretched poses; the skin helpers take
// their bone's scale into their own axes on top of a live scale; the body length makes V taller and not wider; every way to the game's shape;
// the first frames of a session; the base figure switched on and off; rigs that do not fit are refused.
// The kinematics rule used for the check: S = Sp s, P = Pp + Rp (Sp t), R = Rp r.
// usage: BodyShapeTest <woman fixture> <man fixture> [reference values]
#include "../src/BodyShapeRuntime.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace bsh = utpp::mm::bodyshape;
namespace bs = utpp::mm::bodyscale;
namespace rt = utpp::bodyshaperuntime;
namespace fig = utpp::mm::bodyfigure;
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
std::string Text(const char* aFormat, double a, double b = 0, double c = 0, double d = 0)
{
    char s[256];
    std::snprintf(s, sizeof s, aFormat, a, b, c, d);
    return s;
}

// ---------------------------------------------------------------- rigs and poses
struct Rig
{
    std::string name;
    int body = 0;
    std::vector<uint64_t> hashes;
    std::vector<int16_t> parents;
    int Find(const char* aName) const
    {
        const auto at = std::find(hashes.begin(), hashes.end(), CNameHash(aName));
        return at == hashes.end() ? -1 : int(at - hashes.begin());
    }
};
using Pose = std::vector<float>; // 12 floats per bone
struct Named
{
    std::string name;
    Pose pose;
};

float Rnd() // -1 .. 1, the same sequence in every run
{
    static uint32_t s = 2463534242u;
    s ^= s << 13, s ^= s >> 17, s ^= s << 5;
    return float(s % 20001u) / 10000.0f - 1.0f;
}
// Bones without a record in the fixture: an own offset and rotation, so that a wrong compensation shows. The fourth floats carry a mark.
void Fill(float* r)
{
    r[0] = 0.05f * Rnd(), r[1] = 0.05f * Rnd(), r[2] = 0.05f * Rnd(), r[3] = 7.25f;
    float n = 0;
    for (int i = 4; i < 8; ++i)
        r[i] = Rnd() + (i == 7 ? 1.5f : 0.0f), n += r[i] * r[i];
    for (int i = 4; i < 8; ++i)
        r[i] /= std::sqrt(n);
    r[8] = r[9] = r[10] = r[11] = 1.0f;
}
// The base layout with the projectile launcher: the left wrist muscles hang under groups of their own, the launcher's parts under the twist
// helpers of the left forearm, and a second set of hand bones under the forearm itself.
Rig Launcher(const Rig& aBase)
{
    std::vector<std::pair<uint64_t, uint64_t>> bones; // name, name of the parent (0 = none)
    for (size_t i = 0; i < aBase.hashes.size(); ++i)
        bones.push_back({aBase.hashes[i], aBase.parents[i] < 0 ? 0 : aBase.hashes[size_t(aBase.parents[i])]});
    for (const auto& [name, parent] : {std::pair{"launcher_base", "l_Wrist_0_JNT"}, {"main_left_plate", "l_Wrist_0_JNT"}, {"launcher_ammo_base", "launcher_base"},
                                       {"up_wrist_left_plate", "l_Wrist_2_JNT"}, {"l_wrist_A_mscl_Offset_GRP", "l_Wrist_2_JNT"},
                                       {"l_wrist_B_mscl_Offset_GRP", "l_Wrist_2_JNT"}, {"l_wrist_C_mscl_Offset_GRP", "l_Wrist_2_JNT"},
                                       {"l_Wrist_2_JNT_setup", "LeftForeArm"}, {"LeftHand_setup", "LeftForeArm"}, {"WeaponLeft_setup", "LeftHand_setup"}})
        bones.push_back({CNameHash(name), CNameHash(parent)});
    for (const char* muscle : {"l_wrist_A_mscl", "l_wrist_B_mscl", "l_wrist_C_mscl"})
        for (auto& [name, parent] : bones)
            if (name == CNameHash((std::string(muscle) + "_JNT").c_str()))
                parent = CNameHash((std::string(muscle) + "_Offset_GRP").c_str());
    Rig r;
    r.name = aBase.name + " launcher";
    r.body = aBase.body;
    std::map<uint64_t, int> at;
    while (r.hashes.size() < bones.size()) // a parent comes before its child
    {
        const size_t before = r.hashes.size();
        for (const auto& [name, parent] : bones)
            if (!at.count(name) && (parent == 0 || at.count(parent)))
            {
                at[name] = int(r.hashes.size());
                r.parents.push_back(parent == 0 ? int16_t(-1) : int16_t(at[parent]));
                r.hashes.push_back(name);
            }
        if (r.hashes.size() == before)
            return {};
    }
    return r;
}
bool Load(const std::string& aDir, int aBody, std::vector<Rig>& aRigs, std::vector<std::vector<Named>>& aPoses)
{
    std::ifstream in(aDir + "/frames.txt");
    std::string tag, label, hash, name;
    int version = 0, n = 0;
    if (!(in >> tag >> version >> tag >> n))
        return false;
    Rig rig;
    rig.name = aBody ? "man" : "woman";
    rig.body = aBody;
    rig.hashes.resize(n), rig.parents.resize(n);
    for (int i = 0; i < n; ++i)
    {
        int idx = 0, parent = 0;
        in >> tag >> idx >> hash >> parent >> name;
        rig.hashes[i] = std::strtoull(hash.c_str(), nullptr, 16), rig.parents[i] = int16_t(parent);
    }
    std::vector<Named> poses;
    std::vector<float> filler(size_t(n) * 12);
    for (int i = 0; i < n; ++i)
        Fill(&filler[size_t(i) * 12]);
    bool take = false;
    while (in >> tag)
        if (tag == "FRAME")
        {
            int count = 0;
            in >> label >> count;
            take = label.size() > 3 && label.compare(label.size() - 3, 3, ".s1") == 0;
            if (take)
                poses.push_back({label.substr(0, label.size() - 3), filler});
        }
        else if (tag == "R")
        {
            int idx = 0;
            in >> idx;
            float v[12];
            for (float& x : v)
                in >> x;
            if (take && idx < n)
                std::memcpy(&poses.back().pose[size_t(idx) * 12], v, sizeof v);
        }
    aRigs.push_back(rig);
    aPoses.push_back(poses);
    const auto add = [&](const Rig& r) { // the recorded poses on another layout of the same body
        std::map<uint64_t, int> at;
        for (int i = 0; i < n; ++i)
            at[rig.hashes[i]] = i;
        std::vector<Named> own;
        std::vector<float> fill(r.hashes.size() * 12);
        for (size_t i = 0; i < r.hashes.size(); ++i)
            Fill(&fill[i * 12]);
        for (const Named& p : poses)
        {
            own.push_back({p.name, fill});
            for (size_t i = 0; i < r.hashes.size(); ++i)
                if (const auto b = at.find(r.hashes[i]); b != at.end())
                    std::memcpy(&own.back().pose[i * 12], &p.pose[size_t(b->second) * 12], 48);
        }
        aRigs.push_back(r);
        aPoses.push_back(own);
    };
    for (const char* layout : {"strong_arms", "mantis_blades"}) // {"hashes": ["..."], "parents": [..]}
    {
        std::ifstream f(aDir + "/rigs/" + layout + ".json");
        if (!f)
            continue;
        std::stringstream all;
        all << f.rdbuf();
        const std::string s = all.str();
        Rig r;
        r.name = rig.name + " " + layout;
        r.body = aBody;
        const size_t split = s.find("\"parents\"");
        for (size_t p = s.find('[') + 1; p < split && s[p] != ']'; ++p)
            if (s[p] == '"')
                r.hashes.push_back(std::strtoull(s.c_str() + p + 1, nullptr, 16)), p = s.find('"', p + 1);
        for (const char* p = std::strchr(s.c_str() + split, '['); p && *p != ']';)
        {
            char* end = nullptr;
            r.parents.push_back(int16_t(std::strtol(p + 1, &end, 10)));
            p = std::strpbrk(end, ",]");
        }
        add(r);
    }
    add(Launcher(rig));
    return !poses.empty();
}
// Local rotation of a bone turned about one of its own axes (0 X along, 1 Y, 2 Z), degrees.
void Bend(const Rig& aRig, Pose& aPose, const char* aBone, int aAxis, float aDeg)
{
    float* q = &aPose[size_t(aRig.Find(aBone)) * 12 + 4];
    const float h = aDeg * 0.00872664626f;
    bsh::detail::Q4 turn{0, 0, 0, std::cos(h)};
    (aAxis == 0 ? turn.x : aAxis == 1 ? turn.y : turn.z) = std::sin(h);
    const auto r = bsh::detail::Normalized(bsh::detail::Mul({q[0], q[1], q[2], q[3]}, turn));
    q[0] = r.x, q[1] = r.y, q[2] = r.z, q[3] = r.w;
}
// Poses far from the recorded ones, made from the first recorded frame.
void AddMade(const Rig& aRig, std::vector<Named>& aPoses)
{
    const Pose base = aPoses.front().pose;
    const auto make = [&](const char* aName, std::initializer_list<std::tuple<const char*, int, float>> aBends) {
        Pose p = base;
        for (const auto& [bone, axis, deg] : aBends)
            Bend(aRig, p, bone, axis, deg);
        aPoses.push_back({aName, p});
    };
    make("deep crouch", {{"LeftUpLeg", 2, 95.f}, {"LeftLeg", 2, -125.f}, {"LeftFoot", 2, 35.f}, {"RightUpLeg", 2, 80.f}, {"RightLeg", 2, -130.f},
                         {"RightFoot", 2, 40.f}, {"Spine", 2, 20.f}, {"Spine2", 2, 15.f}, {"Hips", 1, 25.f}});
    make("running", {{"LeftUpLeg", 2, 70.f}, {"LeftLeg", 2, -80.f}, {"RightUpLeg", 2, -35.f}, {"RightLeg", 2, -60.f}, {"LeftArm", 1, 40.f},
                     {"LeftForeArm", 1, 80.f}, {"RightArm", 1, -40.f}, {"RightForeArm", 1, 85.f}, {"Spine2", 0, 12.f}});
    make("arms on a gun", {{"LeftArm", 2, 60.f}, {"LeftForeArm", 1, 70.f}, {"RightArm", 2, 50.f}, {"RightForeArm", 1, 95.f}, {"LeftShoulder", 1, 12.f},
                           {"RightShoulder", 1, -12.f}, {"Spine3", 0, 20.f}, {"Neck", 0, -20.f}});
    for (int k = 0; k < 8; ++k) // anything: every bone of the body turned by up to 60 degrees
    {
        Pose p = base;
        for (const bsh::Core& c : bsh::kCore)
            for (int a = 0; a < 3; ++a)
                Bend(aRig, p, c.name, a, 35.0f * Rnd());
        aPoses.push_back({"turned " + std::to_string(k), p});
    }
}

// ---------------------------------------------------------------- the kinematics, in double precision
using D3 = std::array<double, 3>;
using D4 = std::array<double, 4>;
D4 Mul(const D4& a, const D4& b)
{
    return {a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
            a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]};
}
D4 Unit(const D4& q)
{
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}
D3 Turn(const D4& q, const D3& v)
{
    const D3 t{2 * (q[1] * v[2] - q[2] * v[1]), 2 * (q[2] * v[0] - q[0] * v[2]), 2 * (q[0] * v[1] - q[1] * v[0])};
    return {v[0] + q[3] * t[0] + q[1] * t[2] - q[2] * t[1], v[1] + q[3] * t[1] + q[2] * t[0] - q[0] * t[2],
            v[2] + q[3] * t[2] + q[0] * t[1] - q[1] * t[0]};
}
struct Bone
{
    D3 p{}, s{};
    D4 r{};
};
std::vector<Bone> Kinematics(const Rig& aRig, const Pose& aPose, double aRoot = 1.0)
{
    std::vector<Bone> m(aRig.hashes.size());
    for (size_t i = 0; i < m.size(); ++i)
    {
        const float* r = &aPose[i * 12];
        const int up = aRig.parents[i];
        const D4 q = Unit({r[4], r[5], r[6], r[7]});
        if (up < 0)
        {
            m[i] = {{r[0], r[1], r[2]}, {r[8] * aRoot, r[9] * aRoot, r[10] * aRoot}, q};
            continue;
        }
        const Bone& u = m[size_t(up)];
        const D3 way = Turn(u.r, {u.s[0] * r[0], u.s[1] * r[1], u.s[2] * r[2]});
        m[i] = {{u.p[0] + way[0], u.p[1] + way[1], u.p[2] + way[2]}, {u.s[0] * r[8], u.s[1] * r[9], u.s[2] * r[10]}, Unit(Mul(u.r, q))};
    }
    return m;
}
double Far(const D3& a, const D3& b) { return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2])); }
double Off(const D3& a, const D3& b) { return std::max({std::fabs(a[0] - b[0]), std::fabs(a[1] - b[1]), std::fabs(a[2] - b[2])}); }
double Deg(const D4& a, const D4& b)
{
    const D4 d = Mul({-a[0], -a[1], -a[2], a[3]}, b);
    return 2.0 * std::atan2(std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]), std::fabs(d[3])) * 57.29577951308232;
}

const bsh::Sliders kNone{}, kGame{-bsh::kBaseFigure.width, -bsh::kBaseFigure.depth, -bsh::kBaseFigure.waist, 0}; // kGame: on the base, the game's body
std::vector<bsh::Sliders> Ends() // totals: the base figure, every slider end alone with and without it, all corner combinations
{
    std::vector<bsh::Sliders> v = {bsh::kBaseFigure, {3, 3, 0, 3}, {-3, -3, 0, -3}}; // the last two: nothing but the length is left
    const bsh::Ranges &r = bsh::kSliderRanges, &t = bsh::kTotals;
    for (const bool base : {false, true})
        for (const bsh::Sliders& s : {bsh::Sliders{r.width.min}, {r.width.max}, {0, r.depth.min}, {0, r.depth.max}, {0, 0, r.waist.min}, {0, 0, r.waist.max}, {0, 0, 0, r.length.min}, {0, 0, 0, r.length.max}})
            v.push_back(bsh::Total(s, base));
    for (const float w : {t.width.min, t.width.max})
        for (const float d : {t.depth.min, t.depth.max})
            for (const float s : {t.waist.min, 0.f, t.waist.max})
                for (const float l : {t.length.min, 0.f, t.length.max})
                    v.push_back({w, d, s, l});
    return v;
}

// ---------------------------------------------------------------- checks
void Settings()
{
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    Check(rt::SetSliders({1, 2, 3, 1}, {-1, -2, -3, -1}), "eight finite values are taken");
    Check(rt::SlidersOf(0) == bsh::Sliders{1, 2, 3, 1} && rt::SlidersOf(1) == bsh::Sliders{-1, -2, -3, -1} && rt::SlidersOf(-1) == kNone &&
              rt::SlidersOf(2) == kNone,
          "each body has its own sliders, an unknown body none");
    bool refused = true;
    for (int i = 0; i < 8; ++i)
        for (const float bad : {nan, inf, -inf})
        {
            float v[8] = {};
            v[i] = bad;
            refused = refused && !rt::SetSliders({v[0], v[1], v[2], v[3]}, {v[4], v[5], v[6], v[7]});
        }
    Check(refused && rt::SlidersOf(0) == bsh::Sliders{1, 2, 3, 1}, "a value that is not a number is refused and changes nothing");
    rt::SetSliders({-50, 50, -50, 50}, {50, -50, 50, -50});
    const bsh::Sliders first = rt::SlidersOf(0), second = rt::SlidersOf(1);
    rt::SetSliders({50, -50, 50, -50}, {-50, 50, -50, 50});
    Check(first == bsh::Sliders{-4, 12, -4, 3} && second == bsh::Sliders{12, -6, 14, -3} && rt::SlidersOf(0) == second && rt::SlidersOf(1) == first,
          "one range for both bodies: width -4 .. 12, depth -6 .. 12, waist -4 .. 14, length -3 .. 3");
    rt::SetSliders(kNone, kNone);

    // the base figure and what a slider means on it
    Check(!fig::g_own.load(), "the switch of the base figure starts off");
    const bsh::Factors game = bsh::FactorsOf(bsh::Total(kGame, true), 1);
    Check(bsh::Total(kNone, true) == bsh::kBaseFigure && bsh::Total(kNone, false) == kNone && bsh::Total(kGame, true) == kNone &&
              bsh::Total({-1, 2, -3, 1}, true) == bsh::Sliders{-7, -4, -11, 1} && bsh::Total({-1, 2, -3, 1}, false) == bsh::Sliders{-1, 2, -3, 1},
          "total = base figure + slider; the opposite of the base is exactly the game's body");
    Check(game.Neutral() && game.length == 1.0f, "... with factors of exactly 1");
    const bsh::Factors base = bsh::FactorsOf(bsh::kBaseFigure, 1);
    Check(std::fabs(base.width - 0.94f) < 1e-6f && std::fabs(base.depth - 0.94f) < 1e-6f && std::fabs(base.waistWidth - 0.92f) < 1e-6f &&
              std::fabs(base.waistDepth - 0.952f) < 1e-6f && base.length == 1.0f,
          "the base figure is drawn in full", Text("width %.4f, depth %.4f, at the waist %.4f and %.4f", base.width, base.depth, base.width * base.waistWidth, base.depth * base.waistDepth));

    Check(bsh::FactorsOf(kNone, 1).Neutral() && bsh::FactorsOf(kNone, 1).length == 1.0f && bsh::FactorsOf({-6, 6, -8, 3}, 0).Neutral() &&
              bsh::FactorsOf({-6, 6, -8, 3}, 0).length == 1.0f,
          "sliders at 0 and weight 0: exactly 1");
    const auto near = [](float a, float b) { return std::fabs(a - b) < 1e-6f; };
    const auto full = [&](const bsh::Sliders& s) {
        const bsh::Factors f = bsh::FactorsOf(s, 1);
        return near(f.length, 1 + s.length / 100) && near(f.width * f.length, 1 + s.width / 100) && near(f.depth * f.length, 1 + s.depth / 100) &&
               near(f.waistWidth, 1 + s.waist / 100) && near(f.waistDepth, 1 + s.waist * 0.006f);
    };
    int positions = 0, short_ = 0;
    const bsh::Ranges& all = bsh::kSliderRanges;
    for (const bool on : {false, true})
        for (int slider = 0; slider < 4; ++slider)
        {
            const bsh::Range r[4] = {all.width, all.depth, all.waist, all.length};
            for (float p = r[slider].min; p <= r[slider].max; p += 0.5f, ++positions)
            {
                float v[4] = {};
                v[slider] = p;
                short_ += !full(bsh::Total({v[0], v[1], v[2], v[3]}, on));
            }
        }
    Check(short_ == 0 && positions > 100, "every position of every slider alone gives its full value, with and without the base figure",
          Text("%.0f positions, %.0f short", positions, short_));
    Check(bsh::FactorsOf({6, 0, 0, 0}, 1).depth == 1.0f && bsh::FactorsOf({0, 0, 6, 0}, 1).width == 1.0f, "a slider alone leaves the other axes at exactly 1");
    float low = 2, high = 0, waistLow = 2, waistHigh = 0;
    for (const bsh::Sliders& s : Ends())
    {
        const bsh::Factors f = bsh::FactorsOf(s, 1);
        low = std::min({low, f.width, f.depth}), high = std::max({high, f.width, f.depth});
        waistLow = std::min({waistLow, f.width * f.waistWidth, f.depth * f.waistDepth});
        waistHigh = std::max({waistHigh, f.width * f.waistWidth, f.depth * f.waistDepth});
    }
    Check(low > 1 - bsh::kTrunkLimits.narrower.outer && high < 1 + bsh::kTrunkLimits.wider.outer && waistLow > 1 - bsh::kWaistLimits.narrower.outer &&
              waistHigh < 1 + bsh::kWaistLimits.wider.outer && high < 1.09f && waistHigh < 1.13f && waistLow >= 0.79f,
          "combined ends stay inside the common limit", Text("trunk %.4f .. %.4f, waist %.4f .. %.4f", low, high, waistLow, waistHigh));
    for (const bsh::Limits& limits : {bsh::kTrunkLimits, bsh::kWaistLimits})
    {
        float prev = 0, step = 0;
        bool rising = true;
        for (int i = 0; i <= 3500; ++i)
        {
            const float y = bsh::SoftLimit(0.5f + 0.0002f * float(i), limits);
            if (i)
                rising = rising && y >= prev, step = std::max(step, y - prev);
            prev = y;
        }
        Check(rising && step < 0.000201f, "the limit has no step and never turns back");
    }
}

void Neutral(const Rig& aRig, const std::vector<Named>& aPoses, const bsh::Plan& aPlan)
{
    // an address that cannot be read: any access would end the test
    Check(bsh::Apply(reinterpret_cast<float*>(uintptr_t(16)), aPlan.bones, aPlan, bsh::FactorsOf(kNone, 1), aRig.body) == bsh::Result::Neutral &&
              bsh::Apply(reinterpret_cast<float*>(uintptr_t(16)), aPlan.bones, aPlan, bsh::FactorsOf({6, 6, 6, 3}, 0), aRig.body) == bsh::Result::Neutral &&
              bsh::Apply(reinterpret_cast<float*>(uintptr_t(16)), aPlan.bones, aPlan, bsh::FactorsOf(bsh::Total(kGame, true), 1), aRig.body) == bsh::Result::Neutral,
          aRig.name + ": neutral reads no record");
    bool same = true;
    for (const Named& p : aPoses)
    {
        Pose q = p.pose;
        bsh::Apply(q.data(), aPlan.bones, aPlan, {}, aRig.body);
        same = same && std::memcmp(q.data(), p.pose.data(), q.size() * 4) == 0;
    }
    Check(same, aRig.name + ": neutral leaves every byte");
}

void Shapes(const Rig& aRig, const std::vector<Named>& aPoses, const bsh::Plan& aPlan)
{
    const int count = int(aRig.hashes.size());
    // what every bone belongs to: under an end bone, a held bone or its children
    std::vector<int> end(count, -1), held(count, -1);
    std::vector<bool> planned(count, false), under(count, false);
    for (int s = 0; s < bsh::kSegments; ++s)
    {
        planned[aPlan.core[s]] = true;
        if (bsh::IsEnd(s))
            end[aPlan.core[s]] = aPlan.core[s];
    }
    for (const int16_t h : aPlan.helper)
        planned[h] = true;
    for (int i = 0; i < aPlan.held; ++i)
        planned[aPlan.heldBone[i]] = true, held[aPlan.heldBone[i]] = aPlan.heldParent[i];
    for (int i = 0; i < count; ++i)
        if (const int up = aRig.parents[i]; up >= 0)
        {
            end[i] = end[i] >= 0 ? end[i] : end[up];
            under[i] = under[up] || held[up] >= 0;
        }
    bool gunAndEyes = true;
    for (const char* n : {"WeaponLeft", "WeaponRight", "LeftEye", "RightEye"})
        gunAndEyes = gunAndEyes && aRig.Find(n) >= 0 && end[size_t(aRig.Find(n))] >= 0;
    double limbs = 0, place = 0, turn = 0, size = 0, chest = 0, heldSize = 0, scale = 0, helper = 0, joint = 0, elbow = 0, length = 0, wide = 0, tall = 0;
    bool written = true, untouched = true, root = true;
    int runs = 0;
    std::vector<int> live;
    for (const char* n : {"l_elbow_bend_A_mscl_JNT", "l_elbow_bend_B_mscl_JNT", "r_elbow_bend_A_mscl_JNT", "r_elbow_bend_B_mscl_JNT"})
        live.push_back(aRig.Find(n));
    for (const Named& p : aPoses)
        for (const bsh::Sliders& s : Ends())
        {
            Pose in = p.pose;
            for (size_t k = 0; k < live.size(); ++k) // a live scale of the game on the elbow helpers
                in[size_t(live[k]) * 12 + 8] *= 1.2f, in[size_t(live[k]) * 12 + 9] *= 0.9f, in[size_t(live[k]) * 12 + 10] *= 1.05f;
            Pose out = in;
            const bsh::Factors f = bsh::FactorsOf(s, 1);
            written = written && bsh::Apply(out.data(), uint32_t(count), aPlan, f, aRig.body) == bsh::Result::Written;
            ++runs;
            const double height = runs % 3 == 0 ? 1.0 : runs % 3 == 1 ? 1.0556 : 0.9444, big = height * f.length;
            const auto a = Kinematics(aRig, in, height), b = Kinematics(aRig, out, big);
            const D3 zero = a[size_t(aRig.parents[aPlan.core[0]])].p;
            const auto grown = [&](const D3& v) { return D3{zero[0] + (v[0] - zero[0]) * f.length, zero[1] + (v[1] - zero[1]) * f.length, zero[2] + (v[2] - zero[2]) * f.length}; };
            for (int i = 0; i < count; ++i)
            {
                if (end[i] >= 0)
                {
                    place = std::max(place, Far(b[i].p, grown(a[i].p)));
                    turn = std::max(turn, Deg(a[i].r, b[i].r));
                    const D3 want{a[i].s[0] * f.length, a[i].s[1] * f.length, a[i].s[2] * f.length};
                    size = std::max(size, Off(b[i].s, want));
                }
                else if (held[i] >= 0 || under[i])
                {
                    const D3 want{a[i].s[0] * f.length, a[i].s[1] * f.length, a[i].s[2] * f.length};
                    heldSize = std::max(heldSize, Off(b[i].s, want));
                    if (held[i] == bsh::kSpine3)
                        chest = std::max(chest, Far(b[i].p, grown(a[i].p)));
                }
                if (!planned[i])
                    untouched = untouched && std::memcmp(&in[size_t(i) * 12], &out[size_t(i) * 12], 48) == 0;
                else
                    untouched = untouched && in[size_t(i) * 12 + 3] == out[size_t(i) * 12 + 3] && in[size_t(i) * 12 + 11] == out[size_t(i) * 12 + 11];
                if (aRig.parents[i] < 0)
                    root = root && std::memcmp(&in[size_t(i) * 12], &out[size_t(i) * 12], 48) == 0;
            }
            // the trunk's scale, in the bone's own axes whatever way it is turned
            const auto seg = [&](int k) -> const Bone& { return b[size_t(aPlan.core[k])]; };
            const auto was = [&](int k) -> const Bone& { return a[size_t(aPlan.core[k])]; };
            for (const int k : {int(bsh::kHips), int(bsh::kSpine3)})
                scale = std::max(scale, Off(seg(k).s, {big, big * f.depth, big * f.width}));
            scale = std::max(scale, Off(seg(bsh::kSpine1).s, {big, big * f.depth * f.waistDepth, big * f.width * f.waistWidth}));
            // the thickness of every other segment (the table at the top of BodyShape.hpp)
            const double g = std::sqrt(double(f.width) * f.depth);
            const auto half = [](double x) { return 1 + (x - 1) / 2; };
            const auto thick = [&](int k, double d, double w) { limbs = std::max({limbs, std::fabs(seg(k).s[1] / (big * d) - 1), std::fabs(seg(k).s[2] / (big * w) - 1)}); };
            thick(bsh::kSpine, f.depth * (1 + (f.waistDepth - 1) * 0.8), f.width * (1 + (f.waistWidth - 1) * 0.8));
            thick(bsh::kSpine2, f.depth * f.waistDepth, f.width * f.waistWidth);
            for (const int k : {int(bsh::kNeck), int(bsh::kNeck1), int(bsh::kLCalf), int(bsh::kRCalf)})
                thick(k, half(f.depth), half(f.width));
            for (const int k : {int(bsh::kLThigh), int(bsh::kRThigh)})
                thick(k, f.depth, f.width);
            for (const int k : {int(bsh::kLClavicle), int(bsh::kRClavicle), int(bsh::kLUpperArm), int(bsh::kRUpperArm)})
                thick(k, g, g);
            for (const int k : {int(bsh::kLForearm), int(bsh::kRForearm)})
                thick(k, half(g), half(g));
            // shoulder and hip joints: the trunk's scale on their place in the chest / hips
            for (const auto& [owner, j] : {std::pair{int(bsh::kSpine3), int(bsh::kLUpperArm)}, {int(bsh::kSpine3), int(bsh::kRUpperArm)}, {int(bsh::kHips), int(bsh::kLThigh)}, {int(bsh::kHips), int(bsh::kRThigh)}})
            {
                const auto local = [](const Bone& o, const Bone& c) { return Turn({-o.r[0], -o.r[1], -o.r[2], o.r[3]}, {c.p[0] - o.p[0], c.p[1] - o.p[1], c.p[2] - o.p[2]}); };
                const D3 x = local(was(owner), was(j)), y = local(seg(owner), seg(j));
                joint = std::max(joint, Off(y, {x[0] * f.length, x[1] * f.length * f.depth, x[2] * f.length * f.width}));
                elbow = std::max(elbow, Deg(was(j + 1).r, seg(j + 1).r));
                length = std::max(length, std::fabs(seg(j).s[0] / big - 1));
            }
            // skin helpers: the wanted scale in their own axes, on the live one
            for (int h = 0; h < bsh::kHelpers; ++h)
            {
                const Bone& bone = seg(bsh::HelperSegment(h));
                const D3 c{bone.s[0] / big, bone.s[1] / big, bone.s[2] / big};
                D3 want = c;
                if (h >= bsh::kAlignedCount)
                    for (int r = 0; r < 3; ++r)
                    {
                        const float* m = bsh::kTurnedHelpers[h - bsh::kAlignedCount].share[aRig.body] + r * 3;
                        want[r] = 1 + m[0] * (c[0] - 1) + m[1] * (c[1] - 1) + m[2] * (c[2] - 1);
                    }
                const Bone &x = a[size_t(aPlan.helper[h])], &y = b[size_t(aPlan.helper[h])];
                for (int r = 0; r < 3; ++r)
                    want[r] *= x.s[r] * f.length;
                helper = std::max(helper, Off(y.s, want));
            }
            if (s.width == 0 && s.depth == 0 && s.waist == 0) // the length alone
            {
                const double l = 1 + s.length / 100;
                wide = std::max({wide, std::fabs(seg(bsh::kSpine3).s[2] / height - 1), std::fabs(seg(bsh::kSpine3).s[1] / height - 1), std::fabs(seg(bsh::kHips).s[2] / height - 1)});
                for (const int k : {int(bsh::kHips), int(bsh::kLHand), int(bsh::kRHand), int(bsh::kHead)})
                    tall = std::max(tall, std::fabs((seg(k).p[2] - zero[2]) - l * (was(k).p[2] - zero[2])));
            }
        }
    const std::string n = aRig.name + ": ";
    Check(written && runs > 0, n + "every combination is written", Text("%.0f poses", runs));
    Check(gunAndEyes, n + "the gun bones and the eyes are among the bones under hands and head");
    Check(place * 100 < 0.01 && turn < 0.02, n + "hands, feet, head and all under them keep place and rotation", Text("%.6f cm, %.5f deg", place * 100, turn));
    Check(size < 1e-5 && heldSize < 1e-5, n + "... and their size, like everything else that is held", Text("%.1e, held %.1e", size, heldSize));
    Check(chest * 100 < 0.01, n + "the hand control chain under the chest stays in place", Text("%.6f cm", chest * 100));
    Check(scale < 1e-5, n + "trunk and waist have the wanted scale in their own axes", Text("%.1e", scale));
    Check(limbs < 1e-5, n + "waist, neck and limbs have the wanted thickness", Text("%.1e", limbs));
    Check(joint * 100 < 0.01, n + "shoulder and hip joints move with the trunk", Text("%.6f cm", joint * 100));
    Check(helper < 1e-5, n + "skin helpers take the scale into their own axes, a live scale stays", Text("%.1e", helper));
    Check(untouched && root, n + "Root, the fourth floats and bones outside the plan stay byte for byte");
    Check(length < 0.08 && elbow < 9, n + "limbs stay near their length and bend at the ends of the range", Text("length %.2f %%, elbow / knee %.2f deg", length * 100, elbow));
    Check(wide < 1e-5 && tall * 100 < 0.01, n + "body length: heights grow, widths stay", Text("width %.1e, height %.6f cm", wide, tall * 100));

    // the whole body turned: the local records are the same, only Hips differs (no shear, no world axis in the stage)
    {
        const bsh::Factors f = bsh::FactorsOf({-6, 4, -5, 2}, 1);
        Pose one = aPoses.front().pose, two = one;
        Bend(aRig, two, "Hips", 0, 40), Bend(aRig, two, "Hips", 1, 65), Bend(aRig, two, "Hips", 2, -30);
        const Pose before = two;
        bsh::Apply(one.data(), uint32_t(count), aPlan, f, aRig.body), bsh::Apply(two.data(), uint32_t(count), aPlan, f, aRig.body);
        const size_t hips = size_t(aPlan.core[0]) * 12;
        const bool kept = std::memcmp(&two[hips], &before[hips], 32) == 0;
        std::memcpy(&two[hips], &one[hips], 48);
        Check(kept && std::memcmp(one.data(), two.data(), one.size() * 4) == 0, n + "the same shape whatever way the body is turned");
    }
    // 1000 frames in one buffer that the game fills again
    {
        const bsh::Factors f = bsh::FactorsOf({-4, 5, -6, 3}, 1);
        Pose first = aPoses.front().pose, work;
        bsh::Apply(first.data(), uint32_t(count), aPlan, f, aRig.body);
        bool same = true;
        for (int i = 0; i < 1000; ++i)
        {
            work = aPoses.front().pose;
            bsh::Apply(work.data(), uint32_t(count), aPlan, f, aRig.body);
            same = same && std::memcmp(work.data(), first.data(), work.size() * 4) == 0;
        }
        Check(same, n + "1000 frames: nothing adds up");
    }
    // a spine off its own axis and other bone lengths: still exact
    {
        Pose in = aPoses.front().pose;
        in[size_t(aPlan.core[bsh::kSpine1]) * 12 + 1] = 0.02f, in[size_t(aPlan.core[bsh::kSpine3]) * 12 + 2] = -0.015f;
        for (const int k : {int(bsh::kLUpperArm), int(bsh::kRForearm), int(bsh::kLHand), int(bsh::kLCalf), int(bsh::kRFoot), int(bsh::kSpine2)})
            in[size_t(aPlan.core[k]) * 12] *= 0.86f, in[size_t(aPlan.core[k]) * 12 + 1] += 0.004f;
        Pose out = in;
        bsh::Apply(out.data(), uint32_t(count), aPlan, bsh::FactorsOf({-12, 6, -16, 0}, 1), aRig.body);
        const auto a = Kinematics(aRig, in), b = Kinematics(aRig, out);
        double far = 0;
        for (int i = 0; i < count; ++i)
            if (end[i] >= 0 || held[i] == bsh::kSpine3)
                far = std::max(far, Far(a[i].p, b[i].p));
        Check(far * 100 < 0.01, n + "other bone lengths and bones off their axis: the ends stay", Text("%.6f cm", far * 100));
    }
    // broken poses
    {
        const float nan = std::numeric_limits<float>::quiet_NaN();
        const bsh::Factors f = bsh::FactorsOf({-4, 5, -6, 3}, 1);
        bool ok = true;
        for (const auto& [bone, field, value] : {std::tuple{int(aPlan.core[bsh::kLForearm]), 5, nan}, {int(aPlan.core[bsh::kSpine3]), 0, nan},
                                                 {int(aPlan.helper[40]), 9, nan}, {int(aPlan.heldBone[3]), 1, nan}, {int(aPlan.core[bsh::kSpine]), 8, 0.0f}})
        {
            Pose in = aPoses.front().pose;
            in[size_t(bone) * 12 + size_t(field)] = value;
            const Pose before = in;
            ok = ok && bsh::Apply(in.data(), uint32_t(count), aPlan, f, aRig.body) == bsh::Result::BadRecord && std::memcmp(in.data(), before.data(), in.size() * 4) == 0;
        }
        Check(ok, n + "a broken record refuses the whole pose, nothing is written");
        Pose in = aPoses.front().pose;
        Check(bsh::Apply(in.data(), uint32_t(count) - 1, aPlan, f, aRig.body) == bsh::Result::NotReady && bsh::Apply(nullptr, uint32_t(count), aPlan, f, aRig.body) == bsh::Result::NotReady &&
                  bsh::Apply(in.data(), uint32_t(count), aPlan, f, -1) == bsh::Result::NotReady && in == aPoses.front().pose,
              n + "another bone count, no records, an unknown body: nothing");
    }
}

void Rigs(const Rig& aRig)
{
    using S = bsh::RigStatus;
    const std::string n = aRig.name + ": ";
    const auto with = [&](const char* aName, uint64_t aHash) {
        Rig r = aRig;
        r.hashes[size_t(r.Find(aName))] = aHash;
        return bsh::Resolve(r.hashes, r.parents);
    };
    Check(with("Spine2", 1).status == S::MissingBone && with("l_SHL_0_JNT", 1).status == S::MissingBone, n + "a missing bone or helper refuses the rig");
    const bsh::Plan gone = with("r_calf_0_JNT", 1);
    Check(gone.detail >= bsh::kSegments && std::string(bsh::HelperName(gone.detail - bsh::kSegments)) == "r_calf_0_JNT" && gone.held == 0, n + "... and names it");
    Check(with("Root", CNameHash("Neck")).status == S::DoubleBone, n + "a name that is there twice refuses the rig");
    Rig r = aRig;
    r.parents[size_t(r.Find("LeftForeArm"))] = int16_t(r.Find("LeftShoulder"));
    Check(bsh::Resolve(r.hashes, r.parents).status == S::WrongParent, n + "another parent in the body's chain refuses the rig");
    r = aRig;
    r.parents[size_t(r.Find("l_triceps_mscl_JNT"))] = int16_t(r.Find("Spine3"));
    Check(bsh::Resolve(r.hashes, r.parents).status == S::HelperElsewhere, n + "a helper under another bone refuses the rig");
    Check(bsh::Resolve(std::span(aRig.hashes).first(294), std::span(aRig.parents).first(294)).status == S::TooSmall &&
              bsh::Resolve({}, {}).status == S::BadTable && bsh::Resolve(aRig.hashes, std::span(aRig.parents).first(619 - 1)).status == S::BadTable,
          n + "a loading rig and broken tables are refused");
}

// The frame state: the ways to the game's shape are the height factor's own, length and width never part. Without the base figure.
void Ways()
{
    fig::g_own.store(false);
    const bsh::Sliders sl{-6, 4, -8, 3};
    rt::SetSliders(sl, kNone);
    rt::g_usable.store(true);
    for (const int fps : {30, 60, 144})
    {
        const float dt = 1.0f / float(fps);
        const std::string n = std::to_string(fps) + " fps: ";
        bs::Driver h;
        rt::Stepper s;
        double part = 0, jump = 0, prev = 0;
        const auto step = [&](const bs::Inputs& in, int aBody = 0, bool aOn = true) {
            const bool was = h.Shown();
            h.Step(in, dt);
            const float l = s.Step(h, !was || !h.Shown(), aBody, aOn, dt);
            if (rt::Active())
            {
                rt::State st;
                rt::g_state.Read(st);
                part = std::max(part, double(std::fabs(st.root - bs::WithLength(h.Factor(), l))));
                part = std::max(part, double(std::fabs(st.factors.length - l)));
            }
            const double now = rt::Active() ? l : 1.0;
            jump = std::max(jump, std::fabs(now - prev)), prev = now;
            return l;
        };
        const float size = bs::FactorOf(0, 10.0f);
        const bs::Inputs hidden{false, false, false, size}, foot{true, false, false, size}, car{true, true, false, size}, doll{true, true, true, size};
        Check(step(hidden) == 1.0f && !rt::Active(), n + "first person: the game's shape");
        Check(std::fabs(step(foot) - 1.03f) < 1e-6f && rt::Active(), n + "the view opens with V's own shape at once");
        rt::State st;
        rt::g_state.Read(st);
        Check(std::fabs(st.root - size * 1.03f) < 1e-6f && std::fabs(st.factors.depth - 1.04f / 1.03f) < 1e-6f && st.body == 0, n + "one state holds width, depth, body and Root factor");
        prev = 1.03, jump = 0;
        int k = 0;
        while (rt::Active() && k < 1000)
            step(car), ++k;
        Check(std::fabs(float(k) * dt - bs::kRestSeconds) < 1.6f * dt && jump < 0.03 * 1.6 * dt / bs::kRestSeconds, n + "a vehicle: a smooth way of 0.4 s", Text("%.3f s, largest step %.5f", k * dt, jump));
        for (int i = 0; i < fps; ++i)
            step(foot);
        Check(std::fabs(prev - 1.03) < 1e-6, n + "... and back");
        for (k = 0; rt::Active() && k < 1000; ++k)
            step(doll);
        Check(float(k) * dt <= bs::kQuickRestSeconds + dt, n + "a ragdoll: at the latest after 0.033 s", Text("%.3f s", k * dt));
        for (int i = 0; i < fps; ++i)
            step(foot);
        step(hidden);
        Check(!rt::Active() && prev == 1.0, n + "first person: at once");
        step(foot);
        // moved sliders
        rt::SetSliders({6, 4, -8, -3}, kNone);
        prev = 1.03, jump = 0;
        step(foot);
        Check(prev > 1.015, n + "a moved slider does not snap");
        for (k = 1; std::fabs(prev - 0.97) > 1e-6 && k < 1000; ++k)
            step(foot);
        Check(std::fabs(float(k) * dt - bsh::kEaseSeconds) < 1.6f * dt && jump < 0.06 * 1.6 * dt / bsh::kEaseSeconds, n + "... it eases in 0.25 s", Text("%.3f s", k * dt));
        for (int i = 0; i < fps; ++i)
            step(foot, -1);
        Check(!rt::Active(), n + "an unknown body: the game's shape");
        for (int i = 0; i < fps; ++i)
            step(foot, 0, false);
        Check(!rt::Active(), n + "the game's own animations: the game's shape");
        for (int i = 0; i < fps; ++i)
            step(foot);
        rt::g_usable.store(false);
        Check(step(foot) == 1.0f && !rt::Active(), n + "a rig that does not fit: no shape and no length");
        rt::g_usable.store(true);
        Check(part == 0.0, n + "length, width and Root factor belong to one step in every frame");
        s.Reset();
        Check(!rt::Active(), n + "reset");
        rt::SetSliders(sl, kNone);
    }
    // all sliders at 0: the height factor bit for bit
    rt::SetSliders(kNone, kNone);
    bs::Driver a, b;
    rt::Stepper s;
    bool same = true, idle = true;
    for (int i = 0; i < 400; ++i)
    {
        const bs::Inputs in{i > 5 && i != 300, i > 60 && i < 120, i > 200, i > 30 ? bs::FactorOf(1, 7.5f) : 1.0f};
        const bool was = b.Shown();
        a.Step(in, 0.0137f), b.Step(in, 0.0137f);
        const float f = bs::WithLength(b.Factor(), s.Step(b, !was || !b.Shown(), 1, true, 0.0137f));
        same = same && std::memcmp(&f, &static_cast<const float&>(a.Factor()), 4) == 0;
        idle = idle && !rt::Active();
    }
    Check(same && idle, "sliders at 0: the height factor is bit-identical and the stage never wakes");
    rt::g_usable.store(false);
}

// The base figure in the frame state: the order of a session, the switch, the ways to the game's shape, the game's width on the sliders.
void Base()
{
    const auto drawn = [] { // the factors the pose thread takes, none when the stage sleeps
        rt::State st;
        if (rt::Active())
            rt::g_state.Read(st);
        return rt::Active() ? st.factors : bsh::Factors{};
    };
    const auto is = [](const bsh::Factors& a, const bsh::Factors& b) {
        return std::max({std::fabs(a.width - b.width), std::fabs(a.depth - b.depth), std::fabs(a.waistWidth - b.waistWidth), std::fabs(a.waistDepth - b.waistDepth), std::fabs(a.length - b.length)}) < 1e-6f;
    };
    const bsh::Factors base = bsh::FactorsOf(bsh::kBaseFigure, 1), none{};
    for (const int fps : {30, 60, 144})
    {
        const float dt = 1.0f / float(fps);
        const std::string n = "base figure, " + std::to_string(fps) + " fps: ";
        const bs::Inputs hidden{}, foot{true, false, false, 1.0f}, car{true, true, false, 1.0f};
        bs::Driver h;
        rt::Stepper s;
        const auto step = [&](const bs::Inputs& in, int aBody) {
            const bool was = h.Shown();
            h.Step(in, dt);
            s.Step(h, !was || !h.Shown(), aBody, true, dt);
            return drawn();
        };
        const auto fresh = [&] { h = {}, s = {}, fig::g_own.store(false), rt::SetSliders(kNone, kNone), rt::g_usable.store(false), rt::g_active.store(false); };
        // a session: nothing sent, the settings, the rig, the body, the view
        fresh();
        bool game = true;
        for (int i = 0; i < fps; ++i)
            game = game && step(hidden, -1).Neutral();
        fig::g_own.store(true);
        for (int i = 0; i < fps; ++i)
            game = game && step(hidden, -1).Neutral();
        rt::g_usable.store(true);
        for (int i = 0; i < fps; ++i)
            game = game && step(hidden, i > fps / 2 ? 0 : -1).Neutral();
        const bsh::Factors first = step(foot, 0);
        bool steady = true;
        for (int i = 0; i < fps; ++i)
            steady = steady && is(step(foot, 0), first);
        Check(game && is(first, base) && steady, n + "the first frame of a session has the final width", Text("width %.4f, depth %.4f, waist %.4f and %.4f", first.width, first.depth, first.waistWidth, first.waistDepth));
        // the body, the rig or both known only after the view
        fresh();
        fig::g_own.store(true), rt::g_usable.store(true);
        for (int i = 0; i < fps; ++i)
            game = game && step(foot, -1).Neutral();
        bool late = is(step(foot, 1), base);
        rt::g_usable.store(false);
        for (int i = 0; i < fps; ++i)
            game = game && step(foot, 1).Neutral();
        rt::g_usable.store(true);
        late = late && is(step(foot, 1), base);
        rt::SetSliders(kNone, {6, 6, 8, 0});
        for (int i = 0; i < fps; ++i)
            step(foot, 1);
        late = late && is(step(foot, 0), base) && step(foot, 1).Neutral();
        Check(game && late, n + "a body or a rig that is known later, or another body: the final width at once");
        // the switch
        fresh();
        fig::g_own.store(true), rt::g_usable.store(true);
        step(foot, 0);
        for (const bool on : {false, true})
        {
            fig::g_own.store(on);
            const bsh::Factors to = on ? base : none;
            float jump = 0, prev = drawn().width;
            int k = 0;
            for (; k == 0 || (!is(drawn(), to) && k < 1000); ++k)
            {
                const float now = step(foot, 0).width;
                jump = std::max(jump, std::fabs(now - prev)), prev = now;
            }
            Check(std::fabs(float(k) * dt - bsh::kEaseSeconds) < 1.6f * dt && jump < 0.06f * 1.6f * dt / bsh::kEaseSeconds, n + (on ? "... and on again" : "switched off it eases to the game's body in 0.25 s"),
                  Text("%.3f s, largest step %.5f", k * dt, jump));
        }
        // the ways to the game's shape
        int k = 0;
        for (; rt::Active() && k < 1000; ++k)
            step(car, 0);
        Check(std::fabs(float(k) * dt - bs::kRestSeconds) < 1.6f * dt, n + "a vehicle: the game's body after 0.4 s", Text("%.3f s", k * dt));
        for (int i = 0; i < fps; ++i)
            step(foot, 0);
        const bool back = is(drawn(), base);
        Check(back && step(hidden, 0).Neutral() && !rt::Active() && is(step(foot, 0), base), n + "... and back; first person and back at once");
        step(hidden, 0);
        fig::g_own.store(false), rt::SetSliders({-3, 0, 0, 0}, kNone);
        const bool own = is(step(foot, 0), bsh::FactorsOf({-3, 0, 0, 0}, 1));
        step(hidden, 0);
        fig::g_own.store(true), rt::SetSliders(kNone, kNone);
        Check(own && is(step(foot, 0), base), n + "changed in first person: the view opens with the new width at once");
        // the game's width on the sliders
        rt::SetSliders(kGame, kGame);
        for (k = 0; rt::Active() && k < 1000; ++k)
            step(foot, 0);
        Check(std::fabs(float(k) * dt - bsh::kEaseSeconds) < 1.6f * dt, n + "sliders at the opposite of the base: the stage sleeps again", Text("%.3f s", k * dt));
    }
    // the same for every frame of a session with that setting: the height factor bit for bit, nothing written
    for (const bool on : {false, true})
    {
        fig::g_own.store(on), rt::g_usable.store(true), rt::g_active.store(false);
        rt::SetSliders(on ? kGame : kNone, on ? kGame : kNone);
        bs::Driver a, b;
        rt::Stepper s;
        bool same = true, idle = true;
        for (int i = 0; i < 400; ++i)
        {
            const bs::Inputs in{i > 5 && i != 300, i > 60 && i < 120, i > 200, i > 30 ? bs::FactorOf(1, 7.5f) : 1.0f};
            const bool was = b.Shown();
            a.Step(in, 0.0137f), b.Step(in, 0.0137f);
            const float f = bs::WithLength(b.Factor(), s.Step(b, !was || !b.Shown(), i % 2, true, 0.0137f));
            same = same && std::memcmp(&f, &static_cast<const float&>(a.Factor()), 4) == 0;
            idle = idle && !rt::Active();
        }
        Check(same && idle, on ? "base figure on, sliders at +6, +6, +8: bit for bit the game's body" : "base figure off, sliders at 0: bit for bit the game's body");
    }
    // wider and deeper by the same per cent as longer, the game's waist: width and depth against the length are 1, only the length is left
    for (const bool on : {false, true})
    {
        fig::g_own.store(on), rt::g_usable.store(true);
        const bsh::Sliders zero = on ? kGame : kNone;
        int positions = 0, lost = 0;
        double apart = 0;
        for (float p = bsh::kSliderRanges.length.min; p <= bsh::kSliderRanges.length.max; p += 0.5f)
        {
            if (p == 0.0f)
                continue;
            bs::Driver h;
            rt::Stepper s;
            float used = 1.0f;
            const auto step = [&](const bs::Inputs& in) { // the length the camera and the feet use against the one the body is drawn with
                const bool was = h.Shown();
                h.Step(in, 0.016f);
                used = bs::WithLength(h.Factor(), s.Step(h, !was || !h.Shown(), 0, true, 0.016f));
                rt::State st;
                rt::g_state.Read(st);
                const double off = std::fabs(double(used) - double(rt::Active() ? st.root : h.Factor()));
                apart = std::max(apart, off);
                return off == 0.0;
            };
            const bs::Inputs foot{true, false, false, 1.0f}, car{true, true, false, 1.0f};
            rt::SetSliders(zero, kNone);
            bool same = step(foot);
            rt::SetSliders({zero.width + p, zero.depth + p, zero.waist, p}, kNone);
            for (int i = 0; i < 30; ++i) // the slider on its way, then at rest
                same = step(foot) && same;
            same = same && rt::Active() && std::fabs(used - 1.0f - p / 100) < 1e-6f;
            for (int i = 0; i < 40; ++i)
                same = step(car) && same;
            ++positions, lost += !same;
        }
        Check(positions == 12 && lost == 0 && !rt::Active(), on ? "... and with the base figure" : "a body that only grows is drawn with the length that the camera and the feet use",
              Text("%.0f of %.0f positions lose it, up to %.2f %%", lost, positions, apart * 100));
    }
    fig::g_own.store(false), rt::g_usable.store(false), rt::SetSliders(kNone, kNone);
}

// Values of an independent implementation (poses of both bodies in motion, crouching and with weapons).
void Reference(const char* aFile, const std::vector<Rig>& aRigs, const std::vector<std::vector<Named>>& aPoses)
{
    std::ifstream in(aFile);
    std::string tag, body, what, name;
    double place = 0, turn = 0, scale = 0, helper = 0;
    int poses = 0;
    if (!(in >> tag))
        return Check(false, "reference values can be read");
    while (in && tag == "POSE")
    {
        int frame = 0;
        bsh::Factors f;
        in >> body >> what >> frame >> f.width >> f.depth >> f.waistWidth >> f.waistDepth;
        size_t r = 0;
        while (aRigs[r].name != body)
            ++r;
        const Rig& rig = aRigs[r];
        Pose p = aPoses[r].front().pose;
        struct Want { int bone; Bone b; bool helper; };
        std::vector<Want> want;
        while (in >> tag && tag != "POSE")
        {
            in >> name;
            const int i = rig.Find(name.c_str());
            if (tag == "I")
            {
                float* x = &p[size_t(i) * 12];
                in >> x[0] >> x[1] >> x[2] >> x[4] >> x[5] >> x[6] >> x[7];
                x[8] = x[9] = x[10] = 1;
            }
            else
            {
                Want w{i, {}, tag == "H"};
                if (tag == "X")
                    in >> w.b.p[0] >> w.b.p[1] >> w.b.p[2] >> w.b.r[0] >> w.b.r[1] >> w.b.r[2] >> w.b.r[3];
                in >> w.b.s[0] >> w.b.s[1] >> w.b.s[2];
                want.push_back(w);
            }
        }
        for (const Want& w : want) // no live scale in the reference
            if (w.helper)
                p[size_t(w.bone) * 12 + 8] = p[size_t(w.bone) * 12 + 9] = p[size_t(w.bone) * 12 + 10] = 1;
        const bsh::Plan plan = bsh::Resolve(rig.hashes, rig.parents);
        if (bsh::Apply(p.data(), plan.bones, plan, f, rig.body) != bsh::Result::Written)
            return Check(false, "reference pose is written");
        const auto m = Kinematics(rig, p);
        for (const Want& w : want)
            if (w.helper)
                helper = std::max(helper, Off(m[size_t(w.bone)].s, w.b.s));
            else
            {
                place = std::max(place, Far(m[size_t(w.bone)].p, w.b.p)), turn = std::max(turn, Deg(m[size_t(w.bone)].r, w.b.r));
                scale = std::max(scale, Off(m[size_t(w.bone)].s, w.b.s));
            }
        ++poses;
    }
    Check(poses > 0 && place * 100 < 0.01 && turn < 0.02 && scale < 1e-4 && helper < 1.5e-3, "the independent implementation gives the same bodies",
          std::to_string(poses) + Text(" poses: %.6f cm, %.5f deg, scale %.1e, helpers %.1e", place * 100, turn, scale, helper));
}

void Cost(const Rig& aRig, const Pose& aPose, const bsh::Plan& aPlan)
{
    const bsh::Factors f = bsh::FactorsOf({-8, 5, -11, 3}, 1);
    std::vector<double> us;
    Pose work = aPose;
    for (int i = 0; i < 20000; ++i)
    {
        std::memcpy(work.data(), aPose.data(), work.size() * 4);
        const auto t0 = std::chrono::steady_clock::now();
        bsh::Apply(work.data(), aPlan.bones, aPlan, f, aRig.body);
        us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
    }
    std::sort(us.begin(), us.end());
    std::printf("INFO %s: cost of one pose p50 %.2f us, p99 %.2f us, max %.2f us\n", aRig.name.c_str(), us[us.size() / 2], us[us.size() * 99 / 100], us.back());
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 3)
        return std::puts("usage: BodyShapeTest <woman fixture> <man fixture> [reference values]"), 2;
    std::vector<Rig> rigs;
    std::vector<std::vector<Named>> poses;
    if (!Load(argv[1], 0, rigs, poses) || !Load(argv[2], 1, rigs, poses))
        return std::puts("FAIL fixture files"), 1;
    Settings();
    for (size_t i = 0; i < rigs.size(); ++i)
    {
        const bsh::Plan plan = bsh::Resolve(rigs[i].hashes, rigs[i].parents);
        Check(plan.status == bsh::RigStatus::Ready, rigs[i].name + ": the rig is accepted", bsh::kRigStatusNames[uint32_t(plan.status)] + Text(", %.0f bones, %.0f held", double(plan.bones), plan.held));
        if (plan.status != bsh::RigStatus::Ready)
            continue;
        AddMade(rigs[i], poses[i]);
        Neutral(rigs[i], poses[i], plan);
        Shapes(rigs[i], poses[i], plan);
        Rigs(rigs[i]);
        Cost(rigs[i], poses[i].front().pose, plan);
    }
    Ways();
    Base();
    if (argc > 3)
        Reference(argv[3], rigs, poses);
    std::printf("body shape: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

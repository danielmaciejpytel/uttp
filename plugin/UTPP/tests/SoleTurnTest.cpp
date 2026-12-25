// Soles of the drawn body on the ground (src/mm/SoleTurn.hpp) on synthetic poses of both bodies: the law on known poses, the toes really
// going down on both feet, the speed limits, a foot that stands, the larger angle of a flat one, the tips of high and low shoes, each foot on
// ground of its own, the level that stands in for ground nobody traced, the ground of a vehicle seat, the easing of another angle, and
// everything that must not change.
// Bones above the toe carry arbitrary rotations: the pose of the toe is read through the whole chain. UTPP_SOLE_TURN_MUTATION takes one rule
// away; the test has to report it with a [FAIL] line.
#include "../src/mm/SoleTurn.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

using namespace utpp::mm;
namespace st = utpp::mm::soleturn;
using math::Quat;
using math::Vec3;

namespace
{
int g_checks = 0, g_failures = 0;
void Check(bool aOk, const std::string& aWhat)
{
    ++g_checks;
    if (!aOk)
        ++g_failures;
    if (!aOk || aWhat.rfind("  ", 0) != 0)
        std::printf("[%s] %s\n", aOk ? "PASS" : "FAIL", aWhat.c_str());
}
std::string Num(double v)
{
    char b[32];
    std::snprintf(b, sizeof b, "%.3f", v);
    return b;
}
void Near(double aGot, double aWant, double aTol, const std::string& aWhat)
{
    Check(std::fabs(aGot - aWant) <= aTol, aWhat + ": " + Num(aGot) + " (wanted " + Num(aWant) + ")");
}

// ---- the skeleton: the bones on the way to both toes, two others and the shadow feet
struct Skeleton
{
    std::vector<std::string> names;
    std::vector<int16_t> parents;
    int Add(const char* aName, int aParent)
    {
        names.push_back(aName);
        parents.push_back(static_cast<int16_t>(aParent));
        return static_cast<int>(names.size()) - 1;
    }
    std::vector<uint64_t> Hashes() const
    {
        std::vector<uint64_t> h;
        for (const auto& n : names)
            h.push_back(integ::CNameHash(n));
        return h;
    }
};
Skeleton MakeSkeleton(bool aShadow = true)
{
    Skeleton s;
    const int root = s.Add("Root", -1), hips = s.Add("Hips", root);
    s.Add("Spine", hips);
    const int shadowHips = aShadow ? s.Add("shadow_Hips", root) : -1;
    for (const char* side : {"Left", "Right"})
    {
        const std::string n = side;
        const int up = s.Add((n + "UpLeg").c_str(), hips), leg = s.Add((n + "Leg").c_str(), up), foot = s.Add((n + "Foot").c_str(), leg);
        const int heel = s.Add((n + "Heel").c_str(), foot);
        s.Add((n + "ToeBase").c_str(), heel);
        if (aShadow)
        {
            const int shadowFoot = s.Add(("shadow_" + n + "Foot").c_str(), shadowHips);
            s.Add(("shadow_" + n + "ToeBase").c_str(), shadowFoot);
        }
    }
    s.Add("Head", 2);
    return s;
}

// ---- poses
Quat About(Vec3 aAxis, float aDeg)
{
    const float h = 0.5f * aDeg * st::kDegToRad;
    return {aAxis.x * std::sin(h), aAxis.y * std::sin(h), aAxis.z * std::sin(h), std::cos(h)};
}
// Rotation that takes the unit frame x, y, z to a, b, c (right-handed, orthonormal), through the matrix.
Quat FromAxes(Vec3 a, Vec3 b, Vec3 c)
{
    const float t = a.x + b.y + c.z;
    Quat q;
    if (t > 0.0f)
    {
        const float s = 2.0f * std::sqrt(t + 1.0f);
        q = {(b.z - c.y) / s, (c.x - a.z) / s, (a.y - b.x) / s, 0.25f * s};
    }
    else if (a.x > b.y && a.x > c.z)
    {
        const float s = 2.0f * std::sqrt(1.0f + a.x - b.y - c.z);
        q = {0.25f * s, (b.x + a.y) / s, (c.x + a.z) / s, (b.z - c.y) / s};
    }
    else if (b.y > c.z)
    {
        const float s = 2.0f * std::sqrt(1.0f + b.y - a.x - c.z);
        q = {(b.x + a.y) / s, 0.25f * s, (c.y + b.z) / s, (c.x - a.z) / s};
    }
    else
    {
        const float s = 2.0f * std::sqrt(1.0f + c.z - a.x - b.y);
        q = {(c.x + a.z) / s, (c.y + b.z) / s, 0.25f * s, (a.y - b.x) / s};
    }
    return math::QuatNormalize(q);
}
Vec3 AheadOf(int aBody, int aSide)
{
    const float s = aSide == 0 ? 1.0f : -1.0f;
    return {s * st::kBodies[aBody].ahead, s * st::kBodies[aBody].aside, 0.0f};
}
// The toe of a foot standing flat and looking along +y: its forward axis on +y, its own z on +x (as on both recorded skeletons).
Quat RestToe(int aBody, int aSide)
{
    const Vec3 f = AheadOf(aBody, aSide), z{0.0f, 0.0f, 1.0f}, u = math::Cross(z, f); // toe frame: forward, across, up
    // columns of world <- toe: x = f.x * Y + u.x * Z, ...
    const Vec3 Y{0.0f, 1.0f, 0.0f}, Z{0.0f, 0.0f, 1.0f}, X{1.0f, 0.0f, 0.0f};
    return FromAxes(Y * f.x + Z * u.x, Y * f.y + Z * u.y, X);
}
struct FootPose
{
    float pitch = 0.0f, rollSine = 0.0f, ballCm = -1.0f; // tip up +, deg; cm over the ground along its normal (-1 = rest height)
};
struct Ground
{
    Quat tilt{};      // up -> normal
    Vec3 at{};        // a point of the plane
};
struct Pose
{
    Skeleton skeleton;
    st::Bones bones;
    std::vector<float> records;
    int body = 1;
    uint32_t Count() const { return static_cast<uint32_t>(records.size() / 12); }
    float* Record(int aBone) { return records.data() + static_cast<size_t>(aBone) * 12; }
};
void SetRotation(float* aRecord, const Quat& q) { aRecord[4] = q.x, aRecord[5] = q.y, aRecord[6] = q.z, aRecord[7] = q.w; }

// Both feet of a body in the given poses on the given ground; every other bone keeps a rotation and place of its own.
Pose MakePose(int aBody, const FootPose& aLeft, const FootPose& aRight, const Ground& aGround = {}, bool aShadow = true)
{
    Pose p;
    p.body = aBody;
    p.skeleton = MakeSkeleton(aShadow);
    p.bones = st::FindBones(p.skeleton.Hashes(), p.skeleton.parents);
    p.records.assign(p.skeleton.names.size() * 12, 0.0f);
    for (size_t i = 0; i < p.skeleton.names.size(); ++i)
    {
        float* r = p.Record(static_cast<int>(i));
        const float k = static_cast<float>(i);
        r[0] = 0.03f * k, r[1] = 0.01f * k - 0.05f, r[2] = 0.02f, r[3] = 0.25f * k; // the fourth number is the game's own
        SetRotation(r, math::QuatNormalize(Quat{std::sin(k), std::cos(2.0f * k), std::sin(3.0f * k + 1.0f), 1.0f}));
        r[8] = r[9] = r[10] = 1.0f, r[11] = 0.5f * k;
    }
    for (int s = 0; s < 2; ++s)
    {
        const FootPose& f = s == 0 ? aLeft : aRight;
        const float roll = std::asin(f.rollSine) / st::kDegToRad;
        const Quat toe = math::QuatMul(aGround.tilt, math::QuatMul(About({1, 0, 0}, f.pitch), math::QuatMul(About({0, 1, 0}, roll), RestToe(aBody, s))));
        const float over = 0.01f * (f.ballCm < 0.0f ? st::kBodies[aBody].ballCm : f.ballCm);
        const Vec3 ball = aGround.at + math::QuatRotate(aGround.tilt, Vec3{s == 0 ? -0.1f : 0.1f, s == 0 ? 0.1f : -0.2f, over});
        // model pose of the heel, then the local record of the toe
        st::Toe parent;
        for (int i = 0; i + 1 < p.bones.depth[s]; ++i)
        {
            const float* r = p.Record(p.bones.chain[s][i]);
            parent.ball = parent.ball + math::QuatRotate(parent.rot, Vec3{r[0], r[1], r[2]});
            parent.rot = math::QuatNormalize(math::QuatMul(parent.rot, Quat{r[4], r[5], r[6], r[7]}));
        }
        const Vec3 local = math::QuatRotate(math::QuatInv(parent.rot), ball - parent.ball);
        float* r = p.Record(p.bones.Toe(s));
        r[0] = local.x, r[1] = local.y, r[2] = local.z;
        SetRotation(r, math::QuatNormalize(math::QuatMul(math::QuatInv(parent.rot), toe)));
    }
    return p;
}
// Pitch of a drawn toe against a normal, read independently of the code under test (double, through matrices).
double DrawnPitch(Pose& p, int aSide, Vec3 aNormal = {0, 0, 1})
{
    double m[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for (int i = 0; i < p.bones.depth[aSide]; ++i)
    {
        const float* r = p.Record(p.bones.chain[aSide][i]);
        const double x = r[4], y = r[5], z = r[6], w = r[7];
        const double q[3][3] = {{1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)},
                                {2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)},
                                {2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)}};
        double o[3][3] = {};
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b)
                for (int c = 0; c < 3; ++c)
                    o[a][b] += m[a][c] * q[c][b];
        std::memcpy(m, o, sizeof m);
    }
    const Vec3 f = AheadOf(p.body, aSide);
    double up = 0;
    const double n[3] = {aNormal.x, aNormal.y, aNormal.z}, v[3] = {f.x, f.y, f.z};
    for (int a = 0; a < 3; ++a)
        for (int b = 0; b < 3; ++b)
            up += n[a] * m[a][b] * v[b];
    return std::asin(std::clamp(up, -1.0, 1.0)) * 180.0 / 3.14159265358979;
}
const st::Plane kLevel[2] = {{.known = 1}, {.known = 1}}; // traced: the ground is the level of the capsule
const char* const kBodyName[2] = {"woman", "man"};
const char* const kFoot[2] = {"left", "right"};

st::Result Draw(Pose& p, const st::Shoe& aShoe, const st::Plane* aPlanes, float aDt, st::Memory& aMemory)
{
    return st::Apply(p.records.data(), p.Count(), p.bones, p.body, aShoe, aPlanes, aDt, aMemory);
}
// Shoes with one angle whose tip height is not known.
st::Result Draw(Pose& p, float aAngle, const st::Plane* aPlanes, float aDt, st::Memory& aMemory) { return Draw(p, st::Shoe{aAngle}, aPlanes, aDt, aMemory); }
// The turn a first pose of a view gets on both feet.
template <class Shoes>
std::array<float, 2> First(int aBody, const FootPose& aFoot, const Shoes& aAngle, const st::Plane* aPlanes = kLevel, const Ground& aGround = {})
{
    Pose p = MakePose(aBody, aFoot, aFoot, aGround);
    st::Memory m;
    Draw(p, aAngle, aPlanes, 0.0f, m);
    return {m.turn[0], m.turn[1]};
}
bool SameBits(const std::vector<float>& a, const std::vector<float>& b) { return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * 4) == 0; }

void TestBones()
{
    const Skeleton good = MakeSkeleton();
    const st::Bones b = st::FindBones(good.Hashes(), good.parents);
    Check(b.ok && b.depth[0] == 7 && b.depth[1] == 7 && good.names[size_t(b.Toe(0))] == "LeftToeBase" && good.names[size_t(b.Heel(1))] == "RightHeel" &&
              good.names[size_t(b.shadow[1])] == "shadow_RightToeBase" && b.chain[0][0] == 0,
          "bones: both toes, seven bones deep, with their shadow toes");
    const st::Bones plain = st::FindBones(MakeSkeleton(false).Hashes(), MakeSkeleton(false).parents);
    Check(plain.ok && plain.shadow[0] == -1 && plain.shadow[1] == -1, "bones: a skeleton without a shadow skeleton is fine");
    const auto refused = [&](const char* aWhat, auto aChange) {
        Skeleton s = MakeSkeleton();
        aChange(s);
        Check(!st::FindBones(s.Hashes(), s.parents).ok, std::string("bones refused: ") + aWhat);
    };
    const auto at = [&](const char* aName) { return size_t(std::find(good.names.begin(), good.names.end(), aName) - good.names.begin()); };
    refused("no right toe", [&](Skeleton& s) { s.names[at("RightToeBase")] = "Other"; });
    refused("no left heel", [&](Skeleton& s) { s.names[at("LeftHeel")] = "Other"; });
    refused("a toe twice", [&](Skeleton& s) { s.names[at("Head")] = "LeftToeBase"; });
    refused("the toe hangs on the foot", [&](Skeleton& s) { s.parents[at("LeftToeBase")] = int16_t(at("LeftFoot")); });
    refused("the shadow toe hangs on the shadow hips", [&](Skeleton& s) { s.parents[at("shadow_LeftToeBase")] = int16_t(at("shadow_Hips")); });
    refused("a circle above the hips", [&](Skeleton& s) { s.parents[0] = int16_t(at("LeftHeel")); });
    refused("as many parents as names", [&](Skeleton& s) { s.parents.pop_back(); });
}

void TestLaw()
{
    struct Row
    {
        int body;
        float angle, pitch, ballOffCm, roll, want;
    };
    // man: check values worked out by hand from the law for a foot that has just come down (9.9645 deg per cm, 7 cm per unit of the roll,
    // no more after 1.2 cm until the tip takes over: 8.1851 deg per cm, 2.5 cm per unit of the roll, 0.1 cm free); woman: her axes and her
    // height of the ball. A toe held up by more than half a degree pays for a ball that is too low, never for more than the angle of the
    // shoes; a foot on its edge high over the ground has no sole to lay down.
    const Row rows[] = {{1, 14, 0, 0, 0, 14.00f},      {1, 14, -5, 0, 0, 9.00f},      {1, 14, 10, 0, 0, 14.00f},     {1, 14, 0, -0.5f, 0, 9.02f},
                        {1, 14, 0, 0, 0.1f, 7.02f},    {1, 14, -5, -0.5f, 0, 4.02f},  {1, 14, -20, 0, 0, 0.00f},     {1, 14, 0, 3.0f, 0, 14.00f},
                        {1, 14, 0, -1.3f, 0, 2.04f},   {1, 14, 0, -1.5f, 0, 2.04f},   {1, 14, 0, -1.6f, 0, 1.72f},   {1, 20, 0, -2.0f, 0, 4.45f},
                        {1, 14, 0, -0.9f, 0.3f, 1.31f}, {1, 10.75f, -5, 0, 0, 5.75f}, {1, 14, 0.8f, -0.5f, 0, 9.32f}, {1, 14, 3, -0.5f, 0, 11.52f},
                        {1, 14, 8, -0.5f, 0, 14.00f},  {1, 14, 8, -1.5f, 0, 9.54f},   {1, 14, 0, 9.0f, 0.6f, 14.00f}, {1, 14, 0, 9.0f, 0.725f, 7.00f}, {1, 14, 0, 9.0f, 0.86f, 0.00f},
                        {0, 10, 0, 0, 0, 10.00f},      {0, 10, -4, 0, 0, 6.00f},      {0, 10, 12, 0, 0, 10.00f},     {0, 10, 0, -0.5f, 0, 5.02f},
                        {0, 10, 0, 0, 0.1f, 3.02f},    {0, 10, -15, 0, 0, 0.00f},     {0, 10, 4, -0.5f, 0, 8.52f},   {0, 10, 0, 9.0f, 0.725f, 5.00f}};
    for (const Row& r : rows)
    {
        const FootPose f{r.pitch, r.roll, st::kBodies[r.body].ballCm + r.ballOffCm};
        const auto got = First(r.body, f, r.angle);
        for (int s = 0; s < 2; ++s)
            Near(got[size_t(s)], r.want, 0.02, std::string("law, ") + kBodyName[r.body] + " " + kFoot[s] + ", shoes " + Num(r.angle) + ", pitch " + Num(r.pitch) +
                                                   ", ball " + Num(r.ballOffCm) + " cm off, roll " + Num(r.roll));
    }
    // the drawn toe: down by the whole angle on both feet of both bodies
    for (int body = 0; body < 2; ++body)
        for (int s = 0; s < 2; ++s)
        {
            Pose p = MakePose(body, {}, {});
            st::Memory m;
            const double before = DrawnPitch(p, s);
            Draw(p, 14.0f, kLevel, 0.0f, m);
            Check(std::fabs(before) < 0.01, std::string("drawn, ") + kBodyName[body] + " " + kFoot[s] + ": flat before (" + Num(before) + " deg)");
            Near(DrawnPitch(p, s), -14.0, 0.02, std::string("drawn, ") + kBodyName[body] + " " + kFoot[s] + ": pitch after a turn of 14 with the foot flat");
        }
}

void TestSlope()
{
    for (int body = 0; body < 2; ++body)
        for (const Vec3 axis : {Vec3{1, 0, 0}, Vec3{0, 1, 0}, Vec3{-0.6f, 0.8f, 0}})
        {
            Ground g;
            g.tilt = About(axis, 10.0f);
            g.at = {0.3f, -0.2f, 0.07f};
            const Vec3 n = math::QuatRotate(g.tilt, Vec3{0, 0, 1});
            st::Plane plane;
            plane.known = 1, plane.nx = n.x, plane.ny = n.y, plane.nz = n.z;
            // given at another point of the same plane than the ball
            plane.x = 0.9f, plane.y = 0.4f;
            plane.h = g.at.z - (n.x * (plane.x - g.at.x) + n.y * (plane.y - g.at.y)) / n.z;
            const st::Plane planes[2] = {plane, plane};
            const std::string where = std::string("slope of 10 deg about ") + Num(axis.x) + "/" + Num(axis.y) + ", " + kBodyName[body] + ": ";
            const auto flat = First(body, {}, 14.0f, planes, g);
            Check(std::fabs(flat[0] - 14.0f) < 0.02f && std::fabs(flat[1] - 14.0f) < 0.02f,
                  where + "a foot flat on it gets the whole angle (" + Num(flat[0]) + "/" + Num(flat[1]) + ")");
            const auto low = First(body, {0.0f, 0.0f, st::kBodies[body].ballCm - 0.5f}, 14.0f, planes, g);
            Check(std::fabs(low[0] - 9.02f) < 0.02f && std::fabs(low[1] - 9.02f) < 0.02f,
                  where + "half a cm too deep takes the same back as on the level (" + Num(low[0]) + "/" + Num(low[1]) + ")");
            Pose p = MakePose(body, {}, {}, g);
            st::Memory m;
            Draw(p, 14.0f, planes, 0.0f, m);
            Near(DrawnPitch(p, 0, n), -14.0, 0.02, where + "left pitch against the slope after the turn");
        }
    // half the share of a plane: half its height, the normal in between
    st::Plane plane;
    plane.known = 1, plane.h = 0.04f, plane.ny = -0.6f, plane.nz = 0.8f;
    const st::Ground half = st::GroundUnder(plane, Vec3{}, 0.5f), whole = st::GroundUnder(plane, Vec3{}, 1.0f), none = st::GroundUnder(plane, Vec3{}, 0.0f);
    Check(std::fabs(half.height - 0.02f) < 1e-6f && std::fabs(-half.n.y / half.n.z - 0.3f / 0.9f) < 1e-5f, "half the share of a plane: half its height, the normal in between");
    Check(std::fabs(whole.height - 0.04f) < 1e-6f && std::fabs(-whole.n.y / whole.n.z - 0.75f) < 1e-5f && none.height == 0.0f && none.n.z == 1.0f,
          "the whole share: the plane itself; none: the level of the capsule");
    st::Plane bad = plane;
    bad.known = 0;
    Check(!st::Known(bad) && st::GroundUnder(bad, Vec3{}, 1.0f).height == 0.0f, "a foot without a trace has no plane");
    bad = plane, bad.nz = 0.0f;
    Check(!st::Known(bad) && st::GroundUnder(bad, Vec3{}, 1.0f).height == 0.0f, "a plane that stands upright is not used");
    bad = plane, bad.h = std::numeric_limits<float>::quiet_NaN();
    Check(!st::Known(bad) && st::GroundUnder(bad, Vec3{}, 1.0f).height == 0.0f, "a plane that is not finite is not used");
}

// Ground nobody traced: the level of the capsule as a guess.
void TestGuess()
{
    const float dt = 1.0f / 60.0f, rest = st::kBodies[1].ballCm;
    const auto over = [&](float aCm, float aPitch = 0.0f) { return FootPose{aPitch, 0.0f, rest + aCm}; };
    // ballCm of a FootPose below 0 means the rest height: what lies under the level goes there with the ground
    const auto guess = [&](float aCm) {
        Ground g;
        g.at.z = 0.01f * aCm;
        return First(1, {}, 14.0f, nullptr, g)[0];
    };
    Near(First(1, over(-1.0f), 14.0f, nullptr)[0], 4.04, 0.02, "no trace: a ball 1 cm under its rest height over the level counts as over traced ground");
    Near(First(1, over(-0.3f, -6.0f), 14.0f, nullptr)[1], 5.01, 0.02, "no trace: a toe that points down and a ball a little too low");
    Near(guess(-2.9f), 0.0, 0.001, "no trace: 2.9 cm under the level, no turn");
    Near(guess(-5.7f), 9.42, 0.03, "no trace: 5.7 cm under the level it hardly says anything");
    Near(guess(-6.1f), 14.0, 0.001, "no trace: 6.1 cm under the level it says nothing");
    Near(guess(-60.0f), 14.0, 0.001, "no trace: far under the level it says nothing");

    // what the guess takes back comes with a limit, a toe that points down takes it back at once
    const auto then = [&](const FootPose& aNext, const st::Plane* aPlanes) {
        st::Memory m;
        Pose p = MakePose(1, {}, {});
        Draw(p, 14.0f, aPlanes, dt, m);
        std::array<float, 3> turn{};
        for (float& x : turn)
            p = MakePose(1, aNext, aNext), Draw(p, 14.0f, aPlanes, dt, m), x = m.turn[0];
        return turn;
    };
    const auto low = then(over(-1.9f), nullptr);
    Check(std::fabs(low[0] - 9.0f) < 0.02f && std::fabs(low[1] - 4.0f) < 0.02f && low[2] == 0.0f,
          "no trace: a ball that is suddenly too low takes back 5 deg a frame (" + Num(low[0]) + ", " + Num(low[1]) + ", " + Num(low[2]) + ")");
    Check(then(over(-1.9f), kLevel)[0] == 0.0f, "the same over traced ground: at once");
    // traced ground far over the ball is no ground this foot comes down on: the turn goes with the same limit
    st::Memory walk;
    const st::Plane block[2] = {{.known = 1, .h = 0.12f}, {.known = 1, .h = 0.09f}};
    std::array<float, 3> away{}, close{};
    Pose flat = MakePose(1, {}, {});
    for (int i = 0; i < 12; ++i) // both feet stand
        flat = MakePose(1, {}, {}), Draw(flat, 14.0f, kLevel, dt, walk);
    for (int i = 0; i < 3; ++i)
        flat = MakePose(1, {}, {}), Draw(flat, 14.0f, block, dt, walk), away[size_t(i)] = walk.turn[0], close[size_t(i)] = walk.turn[1];
    Check(std::fabs(away[0] - 9.0f) < 0.02f && std::fabs(away[1] - 4.0f) < 0.02f && away[2] == 0.0f,
          "traced ground 12 cm over the ball takes back 5 deg a frame (" + Num(away[0]) + ", " + Num(away[1]) + ", " + Num(away[2]) + ")");
    Check(close[0] == 0.0f, "9 cm over the ball: at once");
    Check(then({-20.0f, 0.0f, -1.0f}, nullptr)[0] == 0.0f, "no trace: a toe that points down takes the turn back at once");

    // on a slope the trace is lost and found: the ground turns into the level, never in one frame, and is there again at once
    Ground slope;
    slope.tilt = About({1, 0, 0}, -10.0f); // down ahead
    slope.at = math::QuatRotate(slope.tilt, Vec3{0.1f, -0.1f, 0.0f}); // the left ball stands over the middle of the capsule
    const Vec3 n = math::QuatRotate(slope.tilt, Vec3{0, 0, 1});
    const st::Plane plane{.known = 1, .nx = n.x, .ny = n.y, .nz = n.z}, planes[2] = {plane, plane};
    st::Memory m;
    Pose p = MakePose(1, {}, {}, slope);
    const std::vector<float> fresh = p.records;
    Draw(p, 14.0f, planes, dt, m);
    Near(m.turn[0], 14.0, 0.02, "slope of 10 deg, traced: the whole angle");
    float turn[8] = {14.0f}, most = 0.0f;
    for (int i = 1; i < 8; ++i)
    {
        p.records = fresh;
        Draw(p, 14.0f, nullptr, dt, m);
        turn[i] = m.turn[0], most = std::max(most, turn[i - 1] - turn[i]);
    }
    Check(most > 0.5f && most < 2.2f, "the trace is lost: at most " + Num(most) + " deg a frame");
    Check(m.groundShare[0] == 0.0f && std::fabs(turn[7] - 3.7f) < 0.2f, "lost for 0.12 s: the toe points down against the level (" + Num(turn[7]) + " deg left)");
    p.records = fresh;
    Draw(p, 14.0f, planes, dt, m);
    Check(m.groundShare[0] == 1.0f && std::fabs(m.turn[0] - turn[7] - 2.5f) < 0.02f, "the trace is back: it counts at once, the turn opens at its speed");
    const st::Plane one[2] = {plane, {}};
    st::Memory apart;
    p.records = fresh;
    Draw(p, 14.0f, one, dt, apart);
    Check(apart.groundShare[0] == 1.0f && apart.groundShare[1] == 0.0f, "one foot traced, the other not");
}

// Each foot has its own ground, each body its own numbers.
void TestApart()
{
    const st::Body woman = st::kBodies[0], man = st::kBodies[1];
    Check(woman.ahead == 0.9954f && woman.aside == 0.0954f && woman.ballCm == 1.76f && man.ahead == 0.9998f && man.aside == 0.0202f && man.ballCm == 2.32f,
          "bodies: axis and height of the ball of the woman and the man"); // written out: every other check takes them from the header
    for (int body = 0; body < 2; ++body)
    {
        const std::string who = std::string(kBodyName[body]) + ": ";
        const float rest = st::kBodies[body].ballCm;
        for (int up = 0; up < 2; ++up) // one foot on a step of 10 cm, the other 0.5 cm too deep
        {
            FootPose f[2] = {{0.0f, 0.0f, rest - 0.5f}, {0.0f, 0.0f, rest - 0.5f}};
            f[up].ballCm = rest + 10.0f;
            st::Plane planes[2] = {kLevel[0], kLevel[1]};
            planes[up].h = 0.1f;
            Pose p = MakePose(body, f[0], f[1]);
            st::Memory m;
            Draw(p, 14.0f, planes, 0.0f, m);
            Near(m.turn[up], 14.0, 0.02, who + kFoot[up] + " foot on a step, that foot");
            Near(m.turn[1 - up], 9.02, 0.02, who + kFoot[up] + " foot on a step, the other foot");
            // ... and the step goes away while the view runs
            f[up].ballCm = rest;
            planes[up].h = 0.0f;
            for (int i = 0; i < 12; ++i)
                p = MakePose(body, f[0], f[1]), Draw(p, 14.0f, planes, 1.0f / 60.0f, m);
            Near(m.turn[up], 14.0, 0.02, who + kFoot[up] + " foot down again: the ground of now counts");
        }
        for (const float roll : {-0.1f, 0.1f})
        {
            Near(First(body, {0.0f, roll, rest}, 14.0f)[0], 7.02, 0.02, who + "on the edge, roll " + Num(roll));
            Near(First(body, {0.0f, roll, rest + 1.0f}, 14.0f)[1], 14.0, 0.02, who + "on the edge but 1 cm over the ground, roll " + Num(roll));
        }
    }
}

void TestSpeed()
{
    const FootPose flat{}, down{-20.0f, 0.0f, -1.0f};
    for (const int fps : {30, 60, 144})
    {
        const float dt = 1.0f / float(fps);
        st::Memory m;
        Pose p = MakePose(1, down, down);
        Draw(p, 14.0f, kLevel, dt, m);
        Check(m.turn[0] == 0.0f && m.turn[1] == 0.0f, "  toes far down: no turn");
        float last = 0.0f, most = 0.0f;
        int frames = 0;
        while (m.turn[0] < 13.99f && frames < 100)
        {
            p = MakePose(1, flat, flat);
            Draw(p, 14.0f, kLevel, dt, m);
            most = std::max(most, m.turn[0] - last);
            last = m.turn[0];
            ++frames;
        }
        const float per60 = most / (dt * 60.0f), seconds = float(frames) * dt;
        Check(per60 <= 2.501f, "opening at " + std::to_string(fps) + " fps: at most 2.5 deg per 1/60 s (" + Num(per60) + ")");
        Check(seconds >= 0.092f && seconds <= 0.094f + dt, "opening at " + std::to_string(fps) + " fps: 14 deg in " + Num(seconds) + " s");
        p = MakePose(1, down, flat);
        Draw(p, 14.0f, kLevel, dt, m);
        const float left = std::max(last - 1800.0f * dt, 0.0f); // 30 deg per 1/60 s: more than any shoe turns
        Check(std::fabs(m.turn[0] - left) < 0.01f && m.turn[1] > 13.9f, "closing at " + std::to_string(fps) + " fps: at most 30 deg per 1/60 s, and only on the foot that points down (" + Num(m.turn[0]) + " deg left)");
        p = MakePose(1, down, flat);
        Draw(p, 14.0f, kLevel, dt, m);
        Check(m.turn[0] == 0.0f, "closing at " + std::to_string(fps) + " fps: whole after two frames");
    }
    // high over the ground the turn hardly opens: nothing to take back at the landing
    for (int body = 0; body < 2; ++body)
        for (const auto& [over, want] : {std::pair{0.9f, 2.5f}, std::pair{2.0f, 1.25f}, std::pair{3.1f, 0.125f}, std::pair{40.0f, 0.125f}})
        {
            const FootPose air{0.0f, 0.0f, st::kBodies[body].ballCm + over};
            st::Memory m;
            Pose p = MakePose(body, down, down);
            Draw(p, 14.0f, kLevel, 1.0f / 60.0f, m);
            p = MakePose(body, air, air);
            Draw(p, 14.0f, kLevel, 1.0f / 60.0f, m);
            Near(m.turn[0], want, 0.01, std::string("opening, ") + kBodyName[body] + ", ball " + Num(over) + " cm over its rest height, one frame");
        }
    st::Memory m;
    Pose p = MakePose(1, down, down);
    Draw(p, 20.0f, kLevel, 0.01f, m);
    p = MakePose(1, flat, flat);
    Draw(p, 20.0f, kLevel, 5.0f, m);
    Near(m.turn[0], 15.0, 0.02, "a long frame counts as 0.1 s");
    // a view starts with the turn it needs
    m.started = false;
    p = MakePose(1, flat, flat);
    Draw(p, 20.0f, kLevel, 0.01f, m);
    Near(m.turn[0], 20.0, 0.02, "the start of a view has the whole turn at once");
}

// A foot that stands keeps more of its turn than one that lands, and gives it back calmly.
void TestStanding()
{
    struct Row { float pitch, ballOffCm, roll, landing, standing; };
    // by hand: 57.2958 / 8.5 deg per cm once it stands, the line of the tip as before; a toe held up may turn a degree more
    const Row rows[] = {{0, -0.3f, 0, 11.01f, 11.98f}, {0, -0.5f, 0, 9.02f, 10.63f}, {0, -0.9f, 0, 5.03f, 7.45f}, {0, -1.5f, 0, 2.04f, 2.54f}, {0, 0, 0.1f, 7.02f, 9.28f},
                        {3, 0, 0, 14.00f, 15.00f}, {3, -0.5f, 0, 11.52f, 13.13f}, {-5, 0, 0, 9.00f, 9.00f}, {0, 0.6f, 0.2f, 6.03f, 6.03f},
                        {15, 0.4f, 0.7506f, 7.00f, 7.50f}}; // on its edge with the toe held up: half of the angle, half of the degree more
    for (int body = 0; body < 2; ++body)
        for (const int fps : {25, 60, 144})
            for (const Row& r : rows)
            {
                const FootPose f{r.pitch, r.roll, st::kBodies[body].ballCm + r.ballOffCm};
                st::Memory m;
                std::array<float, 2> turn{};
                for (int i = 0; i <= fps / 4; ++i)
                {
                    Pose p = MakePose(body, f, f);
                    Draw(p, 14.0f, kLevel, 1.0f / float(fps), m);
                    turn[i ? 1 : 0] = m.turn[1];
                }
                Check(std::fabs(turn[0] - r.landing) < 0.02f && std::fabs(turn[1] - r.standing) < 0.02f,
                      std::string("standing, ") + kBodyName[body] + ", " + std::to_string(fps) + " fps, pitch " + Num(r.pitch) + ", ball " + Num(r.ballOffCm) + " cm off, roll " +
                          Num(r.roll) + ": " + Num(turn[0]) + " -> " + Num(turn[1]) + " (wanted " + Num(r.landing) + " -> " + Num(r.standing) + ")");
            }

    // the ball goes down under a foot: from the ground calmly, from the air at once
    const float rest = st::kBodies[1].ballCm;
    for (const st::Plane* planes : {static_cast<const st::Plane*>(kLevel), static_cast<const st::Plane*>(nullptr)})
        for (const int fps : {25, 60, 144})
        {
            const float dt = 1.0f / float(fps);
            const std::string where = std::string(planes ? "traced, " : "no trace, ") + std::to_string(fps) + " fps: ";
            const auto after = [&](float aBeforeCm, float aSunkCm) {
                st::Memory m;
                for (int i = 0; i < fps / 3; ++i)
                {
                    Pose p = MakePose(1, {0.0f, 0.0f, rest + aBeforeCm}, {});
                    Draw(p, 14.0f, planes, dt, m);
                }
                std::vector<float> turn{m.turn[0]};
                for (int i = 0; i < fps / 5; ++i)
                {
                    Pose p = MakePose(1, {0.0f, 0.0f, rest - aSunkCm}, {});
                    Draw(p, 14.0f, planes, dt, m), turn.push_back(m.turn[0]);
                }
                return turn;
            };
            const auto calm = after(0.0f, 0.4f), deep = after(0.0f, 1.0f), air = after(4.0f, 0.4f);
            float most = 0.0f;
            for (size_t i = 1; i < calm.size(); ++i)
                most = std::max(most, calm[i - 1] - calm[i]);
            Check(calm[0] > 13.99f && most <= 100.0f * dt + 0.01f && std::fabs(calm.back() - 11.30f) < 0.02f,
                  where + "a standing foot goes 0.4 cm down, at most 100 deg/s (" + Num(most) + " deg a frame, ends at " + Num(calm.back()) + ")");
            const float step = 100.0f * dt, first = 14.0f - std::max(7.37f - 3.0f, std::min(step, 7.37f));
            const bool guessed = !planes && 14.0f - first > 300.0f * dt; // the limit of a guess is the smaller step here
            Check(std::fabs(deep[1] - (guessed ? 14.0f - 300.0f * dt : first)) < 0.02f && std::fabs(deep.back() - 6.63f) < 0.02f,
                  where + "1 cm down: never more than 3 deg behind (" + Num(deep[1]) + " after a frame, ends at " + Num(deep.back()) + ")");
            const float landing = 14.0f - 0.4f * 57.2958f / (5.75f + 2.75f * dt / 0.15f); // on the ground for one frame
            Check(air[0] > 13.99f && std::fabs(air[1] - (planes ? std::max(landing, air[0] - 1800.0f * dt) : std::max(landing, 14.0f - 300.0f * dt))) < 0.02f,
                  where + "a foot from the air lands with what it needs (" + Num(air[1]) + " deg after a frame)");
        }
}

// How long a foot has been on the ground is known per foot, ends on ground far over it and does not begin anew when the pose lifts the ball
// for a moment.
void TestStandingTime()
{
    const float rest = st::kBodies[1].ballCm;
    const FootPose flat{}, air{0.0f, 0.0f, rest + 6.0f}, low{0.0f, 0.0f, rest - 0.5f};
    for (int s = 0; s < 2; ++s) // this foot lands beside one that stands
    {
        st::Memory m;
        Pose p;
        for (int i = 0; i < 20; ++i)
            p = s == 0 ? MakePose(1, air, low) : MakePose(1, low, air), Draw(p, 14.0f, kLevel, 1.0f / 60.0f, m);
        p = MakePose(1, low, low), Draw(p, 14.0f, kLevel, 1.0f / 60.0f, m);
        // by hand: on the ground for one frame, 57.2958 * 0.5 cm / (5.75 + 2.75 / 9) cm
        Check(std::fabs(m.turn[s] - 9.27f) < 0.02f && std::fabs(m.turn[1 - s] - 10.63f) < 0.02f,
              std::string(kFoot[s]) + " foot lands 0.5 cm too deep beside one that stands so: " + Num(m.turn[s]) + " and " + Num(m.turn[1 - s]) + " deg (wanted 9.27 and 10.63)");
    }
    st::Memory deep;
    const st::Plane block[2] = {{.known = 1, .h = 0.12f}, {.known = 1, .h = 0.09f}};
    Pose p;
    for (int i = 0; i < 20; ++i)
        p = MakePose(1, {}, {}), Draw(p, 14.0f, block, 1.0f / 60.0f, deep);
    Check(deep.stood[0] == 0.0f && deep.stood[1] == st::kStandSeconds, "ground 12 cm over the ball: this foot does not stand on it; 9 cm over the ball it does");
    for (const int fps : {25, 60, 144})
    {
        const float dt = 1.0f / float(fps);
        const FootPose down{0.0f, 0.2f, rest + 0.45f}, up{0.0f, 0.2f, rest + 0.55f};
        st::Memory m;
        for (int i = 0; i < fps / 3; ++i)
            p = MakePose(1, down, down), Draw(p, 14.0f, kLevel, dt, m);
        const float before = m.turn[0];
        p = MakePose(1, up, up), Draw(p, 14.0f, kLevel, dt, m);
        // by hand: 57.2958 * 0.85 cm / 8.5 cm, the lever goes back by 2.75 cm in 0.15 s
        const float want = 14.0f - 57.2958f * 0.85f / (8.5f - 2.75f * dt / 0.15f);
        Check(std::fabs(before - 7.60f) < 0.02f && std::fabs(m.turn[0] - want) < 0.02f,
              std::to_string(fps) + " fps: the ball of a standing foot rises over 0.5 cm by a millimetre: " + Num(before) + " -> " + Num(m.turn[0]) + " deg (wanted " + Num(want) + ")");
        for (int i = 0; i < fps / 3; ++i)
            p = MakePose(1, up, up), Draw(p, 14.0f, kLevel, dt, m);
        Near(m.turn[0], 5.53, 0.02, std::to_string(fps) + " fps: ... and stays there: as if it had just come down");
    }
}

// The angle for a foot that stands flat, beside the one for every other foot on the ground.
void TestFlat()
{
    const st::Shoe shoe{12.0f, 16.0f, 1.9f};
    struct Row { float pitch, ballOffCm, roll, landing, standing; };
    // by hand: landing with 12 deg; standing 12 + 4 * (1 - taken / 3) - taken with 6.7407 deg per cm; nothing more from 3 deg on
    const Row rows[] = {{0, 0, 0, 12.00f, 16.00f},     {0, 0.3f, 0, 12.00f, 16.00f}, {3, 0, 0, 12.00f, 17.00f},     {0, -0.2f, 0, 10.01f, 12.85f},
                        {-1.5f, 0, 0, 10.50f, 12.50f}, {-1, -0.2f, 0, 9.01f, 10.52f}, {0, -0.5f, 0, 7.02f, 8.63f},  {-5, 0, 0, 7.00f, 7.00f},
                        {0, 0, 0.05f, 8.51f, 10.49f},  {0, 2.0f, 0, 12.00f, 12.00f}};
    for (int body = 0; body < 2; ++body)
        for (const int fps : {25, 60, 144})
            for (const Row& r : rows)
            {
                const FootPose f{r.pitch, r.roll, st::kBodies[body].ballCm + r.ballOffCm};
                st::Memory m;
                std::array<float, 2> turn{};
                for (int i = 0; i <= fps / 2; ++i)
                {
                    Pose p = MakePose(body, f, f);
                    Draw(p, shoe, kLevel, 1.0f / float(fps), m);
                    turn[i ? 1 : 0] = m.turn[1];
                }
                Check(std::fabs(turn[0] - r.landing) < 0.02f && std::fabs(turn[1] - r.standing) < 0.02f,
                      std::string("flat angle 16 beside 12, ") + kBodyName[body] + ", " + std::to_string(fps) + " fps, pitch " + Num(r.pitch) + ", ball " + Num(r.ballOffCm) + " cm off, roll " +
                          Num(r.roll) + ": " + Num(turn[0]) + " -> " + Num(turn[1]) + " (wanted " + Num(r.landing) + " -> " + Num(r.standing) + ")");
            }
    // it comes and goes calmly
    for (const int fps : {25, 60, 144})
    {
        const float dt = 1.0f / float(fps), rest = st::kBodies[1].ballCm;
        st::Memory m;
        Pose p;
        float last = 0.0f, opening = 0.0f, closing = 0.0f;
        for (int i = 0; i <= fps; ++i)
        {
            const bool deep = i > fps / 2; // 0.6 cm: 4.04 deg taken back, no flat foot any more
            p = MakePose(1, deep ? FootPose{0.0f, 0.0f, rest - 0.6f} : FootPose{}, {});
            Draw(p, shoe, kLevel, dt, m);
            (deep ? closing : opening) = std::max(deep ? closing : opening, i ? std::fabs(m.flat[0] - last) : 0.0f);
            last = m.flat[0];
        }
        Check(opening <= 15.0f * dt + 1e-4f && closing <= 60.0f * dt + 1e-4f && last == 0.0f && m.flat[1] == 4.0f && std::fabs(m.turn[0] - 7.96f) < 0.02f,
              std::to_string(fps) + " fps: the 4 deg more come at 15 deg/s and go at 60 deg/s (" + Num(opening) + " and " + Num(closing) + " deg a frame), then the plain angle counts (" + Num(m.turn[0]) + ")");
    }
    st::Memory low;
    Pose p = MakePose(1, {}, {});
    for (int i = 0; i < 60; ++i)
        p = MakePose(1, {}, {}), Draw(p, st::Shoe{12.0f, 7.0f, 1.9f}, kLevel, 1.0f / 60.0f, low);
    Near(low.turn[0], 12.0, 0.02, "a flat angle under the other one counts as the other one");
}

// A tip that lies on the ground after the turn is not pushed into it when the ball goes deeper, whatever the shoe looks like.
void TestTip()
{
    struct Row { st::Shoe shoe; float ballOffCm, roll, want; };
    // by hand for a foot that has just come down: angle / (tip height - 0.1) deg per cm after the first 0.1 cm, against 9.9645 of the sole
    const Row rows[] = {{{15.25f, 15.25f, 1.14f}, -0.5f, 0, 9.38f}, {{15.25f, 15.25f, 1.14f}, -1.0f, 0, 2.05f}, {{15.25f, 15.25f, 1.14f}, -1.14f, 0, 0.00f},
                        {{14.0f, 14.0f, 1.8f}, -0.9f, 0, 5.03f},    {{14.0f, 14.0f, 1.8f}, -1.5f, 0, 2.04f},    {{14.0f, 14.0f, 1.8f}, -1.7f, 0, 0.82f},
                        {{20.0f, 20.0f, 1.0f}, -0.2f, 0.1f, 11.03f}, {{10.0f, 10.0f, 0.3f}, -0.3f, 0, 3.33f},   {{10.0f, 10.0f, 0.3f}, -0.4f, 0, 0.00f}};
    for (const Row& r : rows)
        Near(First(1, {0.0f, r.roll, st::kBodies[1].ballCm + r.ballOffCm}, r.shoe)[0], r.want, 0.02,
             "tip " + Num(r.shoe.tipCm) + " cm high, shoe " + Num(r.shoe.angle) + ": ball " + Num(r.ballOffCm) + " cm off, roll " + Num(r.roll));
    // drawn: how much deeper the turn pushes the tip than it is without one, for tips 3.5 .. 8 cm in front of the ball
    for (const float ahead : {3.5f, 4.2f, 5.5f, 7.0f, 8.0f})
        for (const float angle : {6.0f, 11.0f, 15.0f, 20.0f})
        {
            const float tip = ahead * std::sin(angle * st::kDegToRad);
            float most = 0.0f, up = 0.0f;
            for (float off = 0.0f; off < 2.3f; off += 0.05f)
            {
                st::Memory m;
                const FootPose f{0.0f, 0.0f, st::kBodies[1].ballCm - off};
                for (int i = 0; i < 40; ++i)
                {
                    Pose p = MakePose(1, f, f);
                    Draw(p, st::Shoe{angle, angle, tip}, kLevel, 1.0f / 60.0f, m);
                }
                const float now = ahead * std::sin((angle - m.turn[0]) * st::kDegToRad) - off; // height of the turned tip
                most = std::max(most, std::max(-now, 0.0f) - std::max(off - tip, 0.0f)), up = std::max(up, now);
            }
            Check(most < 0.12f && up < 0.35f, "tip " + Num(ahead) + " cm ahead of the ball, shoe " + Num(angle) + ", standing 0 .. 2.3 cm too deep: pushed in by at most " + Num(most) +
                                                   " cm, never more than " + Num(up) + " cm in the air");
        }
    // other shoes with another tip: the way there is eased, shoes put on over none start with their own
    const float dt = 1.0f / 60.0f;
    const FootPose deep{0.0f, 0.0f, st::kBodies[1].ballCm - 1.0f};
    const st::Shoe low{14.0f, 14.0f, 1.0f}, high{14.0f, 14.0f, 2.0f};
    st::Memory m;
    Pose p;
    const auto run = [&](const st::Shoe& aShoe, int aFrames) {
        float most = 0.0f;
        for (int i = 0; i < aFrames; ++i)
        {
            const float last = m.turn[0];
            p = MakePose(1, deep, deep), Draw(p, aShoe, kLevel, dt, m), most = std::max(most, std::fabs(m.turn[0] - last));
        }
        return most;
    };
    run(high, 30);
    const float before = m.turn[0], step = run(low, 20), after = m.turn[0];
    Check(std::fabs(before - 7.26f) < 0.02f && std::fabs(after - 0.0f) < 0.02f && step < 1.0f,
          "other shoes, the same angle, a lower tip: " + Num(before) + " -> " + Num(after) + " deg, at most " + Num(step) + " a frame");
    run(st::Shoe{}, 20);
    m.started = true;
    run(low, 1);
    const float first = m.tip.now;
    Check(std::fabs(first - 14.0f / 0.9f) < 0.01f && m.angle.now < 2.0f, "shoes put on over none: their own tip counts from the first frame, the angle is eased in");
}

// Ground handed over in a vehicle seat: 15 cm under the level of the capsule.
void TestReach()
{
    const float dt = 1.0f / 60.0f, rest = st::kBodies[1].ballCm;
    Ground street;
    street.at.z = -0.15f;
    const st::Plane seat[2] = {{.known = 1, .h = -0.15f, .reachCm = 3.0f}, {.known = 1, .h = -0.15f, .reachCm = 3.0f}};
    const auto at = [&](float aOverCm, float aPitch = 0.0f) { return MakePose(1, {aPitch, 0.0f, rest + aOverCm}, {aPitch, 0.0f, rest + aOverCm}, street); };
    const auto first = [&](float aOverCm, const st::Plane* aPlanes) {
        st::Memory m;
        Pose p = at(aOverCm);
        const st::Result r = Draw(p, 14.0f, aPlanes, 0.0f, m);
        return std::pair<float, bool>{m.turn[0], r.traced[0]};
    };
    const auto low = first(-0.9f, seat), blind = first(-0.9f, nullptr), peg = first(4.0f, seat), near = first(2.9f, seat);
    Check(std::fabs(low.first - 5.03f) < 0.02f && low.second && blind.first > 13.99f && !blind.second,
          "seat: a foot 0.9 cm too deep in the street takes the turn back (" + Num(low.first) + " deg, without the traced street " + Num(blind.first) + ")");
    Check(near.second && !peg.second && peg.first > 13.99f, "seat: 2.9 cm over the street it is the ground of the foot, 4 cm over it not");
    const auto deep = [&](float aUnderCm) { // the whole foot so far under the street
        Ground g;
        g.at.z = street.at.z - 0.01f * aUnderCm;
        st::Memory m;
        Pose p = MakePose(1, {}, {}, g);
        const st::Result r = Draw(p, 14.0f, seat, 0.0f, m);
        return std::pair<float, bool>{m.turn[0], r.traced[0]};
    };
    const auto under = deep(12.0f), still = deep(9.0f);
    Check(!under.second && under.first > 13.99f && still.second && still.first == 0.0f, "seat: a foot 12 cm under the street has nothing to do with it, 9 cm under it has");
    // a street that falls 1 : 5, given 30 cm further down than the ball: its height there says nothing about the ball
    {
        const float fall = 0.2f, nz = 1.0f / std::sqrt(1.0f + fall * fall);
        st::Plane down[2];
        for (int s = 0; s < 2; ++s)
        {
            const float x = s == 0 ? -0.1f : 0.1f, y = s == 0 ? 0.1f : -0.2f; // of the ball
            down[s] = {.known = 1, .x = x, .y = y + 0.3f, .h = -0.15f - 0.3f * fall, .nx = 0.0f, .ny = fall * nz, .nz = nz, .reachCm = 3.0f};
        }
        const auto over = first(2.0f, down);
        for (st::Plane& q : down)
            q.y -= 0.6f, q.h += 0.6f * fall; // the same street, given 30 cm further up
        const auto same = first(2.0f, down), away = first(4.0f, down);
        Check(over.second && same.second && !away.second, "seat: on a sloping street the height under the ball counts, wherever the street was traced");
    }
    // on the vehicle the turn opens at full speed
    st::Memory m;
    Pose p = at(4.0f, -20.0f);
    Draw(p, 14.0f, seat, dt, m);
    p = at(4.0f);
    Draw(p, 14.0f, seat, dt, m);
    Near(m.turn[0], 2.5, 0.01, "seat: a foot on the vehicle opens as without traced ground");
    // a foot leaves the street: its ground is gone at once, no moment between street and capsule level
    st::Memory rise;
    for (int i = 0; i < 20; ++i)
        p = at(0.0f), Draw(p, 14.0f, seat, dt, rise);
    float least = rise.turn[0];
    for (int i = 0; i < 12; ++i)
        p = at(2.8f + 0.4f * float(i)), Draw(p, 14.0f, seat, dt, rise), least = std::min(least, rise.turn[0]);
    Check(least > 13.99f && rise.groundShare[0] == 0.0f, "seat: a foot leaves the street without a dip (" + Num(least) + " deg)");
}

void TestEase()
{
    const float dt = 1.0f / 60.0f;
    st::Memory m;
    Pose p = MakePose(1, {}, {});
    const std::vector<float> fresh = p.records;
    Draw(p, 0.0f, kLevel, dt, m);
    Check(SameBits(p.records, fresh) && !m.kept[0].any, "no angle: every bit stays");
    const auto run = [&](float aAngle, float aFrom, const char* aWhat) {
        float last = aFrom, most = 0.0f, half = 0.0f, almost = 0.0f;
        for (int i = 1; i <= 13; ++i)
        {
            p.records = fresh;
            Draw(p, aAngle, kLevel, dt, m);
            most = std::max(most, std::fabs(m.turn[0] - last));
            last = m.turn[0];
            if (i == 6)
                half = last;
            if (i == 11)
                almost = last;
        }
        const float whole = std::fabs(aAngle - aFrom);
        Check(most <= whole / 12.0f + 0.02f && std::fabs(half - 0.5f * (aAngle + aFrom)) < 0.05f && std::fabs(almost - aAngle) > 0.02f * whole &&
                  std::fabs(last - aAngle) < 0.02f,
              std::string("other shoes, ") + aWhat + ": eased over 0.2 s (largest step " + Num(most) + ", after 0.1 s " + Num(half) + ", end " + Num(last) + ")");
    };
    run(14.0f, 0.0f, "0 -> 14");
    run(5.0f, 14.0f, "14 -> 5");
    run(12.0f, 5.0f, "5 -> 12");
    run(0.0f, 12.0f, "switched off");
    p.records = fresh;
    const st::Result r = Draw(p, 0.0f, kLevel, dt, m);
    Check(SameBits(p.records, fresh) && !r.written && m.angle.now == 0.0f && m.turn[0] == 0.0f && !m.kept[0].any && !m.kept[1].any,
          "switched off for 0.2 s: every bit stays again");
    m.started = false;
    p.records = fresh;
    Draw(p, 14.0f, kLevel, dt, m);
    Near(m.turn[0], 14.0, 0.02, "another angle at the start of a view: at once");
}

void TestUntouched()
{
    for (const bool shadow : {true, false})
        for (int body = 0; body < 2; ++body)
        {
            Pose p = MakePose(body, {-3.0f, 0.02f, -1.0f}, {}, {}, shadow);
            const std::vector<float> before = p.records;
            st::Memory m;
            Draw(p, 14.0f, kLevel, 0.0f, m);
            bool others = true, places = true, turned = true;
            for (int i = 0; i < int(p.Count()); ++i)
            {
                const float* a = &before[size_t(i) * 12];
                const float* b = p.Record(i);
                const bool mine = i == p.bones.Toe(0) || i == p.bones.Toe(1) || (shadow && (i == p.bones.shadow[0] || i == p.bones.shadow[1]));
                places = places && std::memcmp(a, b, 16) == 0 && std::memcmp(a + 8, b + 8, 16) == 0;
                (mine ? turned : others) = (mine ? turned : others) && (std::memcmp(a + 4, b + 4, 16) != 0) == mine;
            }
            const std::string who = std::string(kBodyName[body]) + (shadow ? "" : " without a shadow skeleton") + ": ";
            Check(places, who + "every position and scale keeps its bits");
            Check(others && turned, who + "only the toes" + (shadow ? " and the shadow toes" : "") + " turn");
            for (int s = 0; shadow && s < 2; ++s)
            {
                const float* q = p.Record(p.bones.shadow[s]) + 4;
                const float* h = p.Record(p.bones.Heel(s)) + 4;
                const float* t = p.Record(p.bones.Toe(s)) + 4;
                const Quat want = math::QuatMul(Quat{h[0], h[1], h[2], h[3]}, Quat{t[0], t[1], t[2], t[3]});
                Check(std::fabs(std::fabs(math::QuatDot(want, Quat{q[0], q[1], q[2], q[3]})) - 1.0f) < 1e-5f && std::memcmp(q, &want, 16) == 0,
                      who + kFoot[s] + " shadow toe = heel * turned toe");
            }
        }
    // nothing to do: no bit changes
    Pose p = MakePose(1, {-30.0f, 0.0f, -1.0f}, {-14.5f, 0.0f, -1.0f});
    const std::vector<float> before = p.records;
    st::Memory m;
    st::Result r = Draw(p, 14.0f, kLevel, 0.0f, m);
    Check(SameBits(before, p.records) && !r.written && !r.refused, "toes that point further down than the shoe turns: every bit stays");
    // not a pose of this skeleton
    const auto refused = [&](const char* aWhat, auto aChange) {
        Pose q = MakePose(1, {}, {});
        aChange(q);
        const std::vector<float> was = q.records;
        st::Memory fresh;
        const st::Result out = Draw(q, 14.0f, kLevel, 0.0f, fresh);
        Check(out.refused && !out.written && SameBits(was, q.records), std::string("refused, no bit changes: ") + aWhat);
    };
    refused("a rotation that is not finite", [](Pose& q) { q.Record(q.bones.Heel(1))[5] = std::numeric_limits<float>::quiet_NaN(); });
    refused("a rotation of length 0", [](Pose& q) { std::memset(q.Record(q.bones.chain[0][2]) + 4, 0, 16); });
    refused("a rotation of length 1.1", [](Pose& q) { for (int i = 4; i < 8; ++i) q.Record(q.bones.Toe(0))[i] *= 1.1f; });
    refused("a place that is not finite", [](Pose& q) { q.Record(1)[2] = std::numeric_limits<float>::infinity(); });
    refused("too few records", [](Pose& q) { q.records.resize(size_t(q.bones.Toe(1)) * 12); });
    refused("a body that is not known", [](Pose& q) { q.body = -1; });
}

void TestTwice()
{
    const float dt = 1.0f / 60.0f;
    Pose p = MakePose(1, {-3.0f, 0.0f, -1.0f}, {});
    const std::vector<float> fresh = p.records;
    st::Memory m;
    Draw(p, 14.0f, kLevel, 0.0f, m);
    const std::vector<float> once = p.records;
    Draw(p, 14.0f, kLevel, 0.0f, m);
    Check(SameBits(once, p.records), "one buffer seen twice: one turn");
    for (int i = 0; i < 30; ++i)
        Draw(p, 14.0f, kLevel, dt, m);
    Check(SameBits(once, p.records), "one buffer seen thirty frames long: one turn");
    // the shoes change while the pose stands still: as if the pose came fresh
    for (int i = 0; i < 15; ++i)
        Draw(p, 6.0f, kLevel, dt, m);
    Pose q = MakePose(1, {-3.0f, 0.0f, -1.0f}, {});
    st::Memory n;
    Draw(q, 6.0f, kLevel, 0.0f, n);
    Check(SameBits(q.records, p.records), "one buffer, other shoes: the same as a fresh pose with them");
    // a view that starts on a buffer still holding the last turn (the game stood still in between)
    m.started = false;
    Draw(p, 14.0f, kLevel, 0.0f, m);
    Check(SameBits(once, p.records), "one buffer at the start of the next view: one turn");
    for (int i = 0; i < 15; ++i)
        Draw(p, 0.0f, kLevel, dt, m);
    Check(SameBits(fresh, p.records), "one buffer, switched off: every bit is back");
}
} // namespace

int main()
{
    TestBones();
    TestLaw();
    TestSlope();
    TestGuess();
    TestApart();
    TestSpeed();
    TestStanding();
    TestStandingTime();
    TestFlat();
    TestTip();
    TestReach();
    TestEase();
    TestUntouched();
    TestTwice();
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures ? 1 : 0;
}

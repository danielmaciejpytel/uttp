// Body height of the third-person player (src/mm/BodyScale.hpp): the Root record carries the factor only between Begin and End, the
// centimetres of both bodies, the way to the game's size and back at every frame rate, and the world <-> body conversions of the ground
// feet stage (the drawn feet stand on the same ground at every height).
#include "../src/mm/BodyScale.hpp"
#include "../src/mm/GroundFeet.hpp"
#include "../src/mm/GroundFeetRuntime.hpp"

#include <cstdio>
#include <cstring>
#include <iterator>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

using namespace utpp::mm;
using namespace utpp::mm::bodyscale;

static int g_fail = 0;
static void Check(bool aOk, const char* aWhat)
{
    std::printf("%s %s\n", aOk ? "PASS" : "FAIL", aWhat);
    g_fail += aOk ? 0 : 1;
}

static void RootRecord()
{
    const float unit[12] = {0, 0, 0, 1, 0, 0, 0, 1, 1, 1, 1, 0};
    float root[12];
    std::memcpy(root, unit, sizeof(root));
    RootWrite w;
    Check(w.Begin(root, 1.05f) && root[8] == 1.05f && root[9] == 1.05f && root[10] == 1.05f, "Begin writes one uniform factor");
    Check(std::memcmp(root, unit, 8 * sizeof(float)) == 0 && root[11] == unit[11], "position, rotation and padding stay");
    w.End();
    Check(std::memcmp(root, unit, sizeof(root)) == 0, "End restores the record bit for bit");
    root[8] = 1.5f;
    w.End();
    Check(root[8] == 1.5f, "a second End writes nothing");
    std::memcpy(root, unit, sizeof(root));
    Check(!w.Begin(root, 1.0f) && std::memcmp(root, unit, sizeof(root)) == 0, "factor 1 writes nothing");
    Check(!w.Begin(nullptr, 1.05f), "no record: refused");
    root[8] = root[9] = root[10] = 0.98f;
    Check(w.Begin(root, 1.05f) && std::fabs(root[9] - 0.98f * 1.05f) < 1e-6f, "a scale of the game is multiplied");
    w.End();
    Check(root[8] == 0.98f && root[10] == 0.98f, "... and comes back");
    root[8] = 0.0f;
    Check(!w.Begin(root, 1.05f), "a hidden (zero) Root is left alone");
    std::memcpy(root, unit, sizeof(root));
    root[1] = std::numeric_limits<float>::quiet_NaN();
    Check(!w.Begin(root, 1.05f), "a broken record is refused");
}

static void Centimetres()
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    Check(std::fabs((FactorOf(1, 10.0f) - 1.0f) * kStandingCm[1] - 10.0f) < 1e-3f && std::fabs((FactorOf(0, -10.0f) - 1.0f) * kStandingCm[0] + 10.0f) < 1e-3f,
          "10 cm on the slider are 10 cm on the body");
    Check(FactorOf(0, 0.0f) == 1.0f && FactorOf(-1, 10.0f) == 1.0f && FactorOf(2, 10.0f) == 1.0f && FactorOf(1, nan) == 1.0f,
          "0 cm, an unknown body and a broken value are the game's size");
    Check(FactorOf(1, 50.0f) == FactorOf(1, kMaxCm), "the range is bounded");
    // cm against the game's height at -10, 0 and 10 of the sliders, female and male
    const float sent[2][3] = {{-2.5f, 7.5f, 17.5f}, {0.0f, 10.0f, 20.0f}};
    for (int k = 0; k < 3; ++k)
    {
        const bool taken = SetHeights(sent[0][k], sent[1][k]);
        const float f = (SizeOf(0) - 1.0f) * kStandingCm[0], m = (SizeOf(1) - 1.0f) * kStandingCm[1];
        std::printf("  slider %d: %+.2f / %+.2f cm, factors %.4f / %.4f\n", (k - 1) * 10, f, m, SizeOf(0), SizeOf(1));
        Check(taken && std::fabs(f - sent[0][k]) < 1e-3f && std::fabs(m - sent[1][k]) < 1e-3f, "the sliders reach their height on both bodies, nothing is cut off");
    }
    Check(SetHeights(-10.0f, 10.0f) && SizeOf(0) < 1.0f && SizeOf(1) > 1.0f && SizeOf(-1) == 1.0f, "each body has its own height");
    Check(!SetHeights(nan, 0.0f) && SizeOf(0) < 1.0f, "a broken pair is refused and changes nothing");
    SetHeights(0.0f, 0.0f);
    g_applied.store(1.05f);
    Check(Applied() == 1.0f, "not armed: every conversion sees the game's size");
    SetArmed(true);
    Check(Applied() == 1.05f, "armed: the stepped factor");
    SetArmed(false);
    g_applied.store(1.0f);
}

// The body length on the factor and the weight the body shape fades with.
static void Length()
{
    Check(WithLength(1.0371f, 1.0f) == 1.0371f && WithLength(1.0f, 1.0f) == 1.0f, "no body length: the same factor, bit for bit");
    Check(std::fabs(WithLength(1.05f, 1.03f) - 1.05f * 1.03f) < 1e-7f, "the body length multiplies the height factor");
    g_applied.store(1.08f);
    g_heightOnly.store(1.05f);
    Check(Applied() == 1.0f && AppliedHeightOnly() == 1.0f, "not armed: neither of them");
    SetArmed(true);
    Check(Applied() == 1.08f && AppliedHeightOnly() == 1.05f, "armed: the conversions see both, a pose without the shape only the height");
    SetArmed(false);
    g_applied.store(1.0f);
    g_heightOnly.store(1.0f);
    Driver d;
    Check(d.Weight() == 0.0f && !d.Shown(), "nothing shown yet: weight 0");
    d.Step({true, false, false, 1.0f}, 0.016f);
    Check(d.Weight() == 1.0f && d.Shown(), "the open view: weight 1, also at height 0");
    float prev = 1.0f;
    bool falls = true;
    for (int i = 0; i < 30; ++i)
    {
        d.Step({true, true, false, 1.0f}, 0.016f);
        falls = falls && d.Weight() <= prev;
        prev = d.Weight();
    }
    Check(falls && prev == 0.0f, "a vehicle: the weight falls to 0");
    d.Step({true, false, false, 1.0f}, 1.0f);
    d.Step({false, false, false, 1.0f}, 0.016f);
    Check(d.Weight() == 0.0f && !d.Shown(), "first person: weight 0 at once");
}

// 10 and 20 cm above the game's height, 20 cm with the longest body
static void Ways(const float size)
{
    for (const int fps : {30, 60, 144})
    {
        const float dt = 1.0f / static_cast<float>(fps);
        Driver d;
        Check(d.Step({false, false, false, size}, dt) == 1.0f, "first person: the game's size");
        Check(d.Step({true, false, false, size}, dt) == size, "the third-person view opens at V's own size");
        float prev = size, step = 0.0f, t = 0.0f;
        while (d.Factor() != 1.0f && t < 2.0f)
        {
            const float v = d.Step({true, true, false, size}, dt);
            step = std::fmax(step, prev - v);
            prev = v;
            t += dt;
        }
        Check(t <= kRestSeconds + 2.0f * dt && step <= 1.5f * (size - 1.0f) * dt / kRestSeconds + 1e-5f, "vehicle: a smooth way to the game's size");
        for (int i = 0; i < fps; ++i)
            prev = d.Step({true, false, false, size}, dt);
        Check(prev == size, "on foot again: V's own size");
        t = 0.0f;
        while (d.Factor() != 1.0f && t < 2.0f)
            d.Step({true, true, true, size}, dt), t += dt;
        Check(t <= kQuickRestSeconds + 2.0f * dt, "ragdoll: the game's size within the quick way");
        Check(fps < 60 || t <= 0.0505f, "ragdoll: the game's size before the engine asks for the pose again");
        Driver v;
        Check(v.Step({true, true, false, size}, dt) == 1.0f, "the view opens inside a vehicle: the game's size");
        Driver m;
        m.Step({true, false, false, 1.0f}, dt);
        prev = 1.0f, step = 0.0f;
        for (int i = 0; i < fps; ++i)
        {
            const float f = m.Step({true, false, false, size}, dt);
            step = std::fmax(step, f - prev);
            prev = f;
        }
        Check(prev == size && step <= kSizePerSecond * dt + 1e-5f, "a moved slider: a limited rate");
        Check(m.Step({true, false, false, size}, std::numeric_limits<float>::quiet_NaN()) == size, "a broken time step changes nothing");
    }
}

struct LegDb
{
    std::vector<std::string> names{"Root", "Hips", "LeftUpLeg", "LeftLeg", "LeftFoot", "LeftToeBase", "RightUpLeg", "RightLeg", "RightFoot", "RightToeBase"};
    std::vector<int32_t> parents{-1, 0, 1, 2, 3, 4, 1, 6, 7, 8};
    bool Loaded() const { return true; }
    uint32_t NumBones() const { return uint32_t(names.size()); }
    int32_t BoneParent(uint32_t b) const { return parents[b]; }
    std::string_view BoneName(uint32_t b) const { return names[b]; }
};
static std::vector<float> Stride(float aBendDeg, float aSwingDeg)
{
    std::vector<float> p(10 * 7, 0.0f);
    auto set = [&](int b, math::Vec3 t, float deg) {
        const math::Quat q = legik::AxisAngle({1, 0, 0}, deg * math::kPi / 180.f);
        const float v[7] = {t.x, t.y, t.z, q.x, q.y, q.z, q.w};
        std::memcpy(&p[size_t(b) * 7], v, sizeof(v));
    };
    set(0, {0, 0, 0}, 0);
    set(1, {0, 0, .95f}, 0);
    for (int s = 0; s < 2; ++s)
    {
        const int u = s == 0 ? 2 : 6;
        const float sw = s == 0 ? aSwingDeg : -aSwingDeg;
        set(u, {s == 0 ? .1f : -.1f, 0, -.05f}, aBendDeg + sw);
        set(u + 1, {0, 0, -.44f}, -2 * aBendDeg);
        set(u + 2, {0, 0, -.43f}, aBendDeg - sw);
        set(u + 3, {0, .13f, -.05f}, 0);
    }
    return p;
}

// The published stage (trace points -> samples -> plan -> pose) on a slope and a step: the drawn balls keep the same distance to the ground
// at every height, and the trace points lie under the drawn feet.
static void GroundFeet()
{
    namespace gf = groundfeet;
    LegDb db;
    bodyheight::LegRig rig;
    rig.Init(db);
    const auto slope = [](float, float y) { return 0.2f * y; };
    const auto step = [](float x, float) { return x > 0.0f ? 0.12f : 0.0f; };
    for (int ground = 0; ground < 2; ++ground)
    {
        constexpr float kSizes[] = {1.0f, 0.944f, 1.056f, 1.111f, 1.144f}; // the last two: the upper ends of the sliders, with the longest body
        constexpr int kCount = int(std::size(kSizes));
        float gap[kCount][2] = {};
        bool probes = true;
        for (int k = 0; k < kCount; ++k)
        {
            const float s = kSizes[k];
            g_applied.store(s);
            SetArmed(true);
            bodyheight::rt::PublishRig(rig);
            gf::rt::SetEnabled(true);
            const std::vector<float> pose = Stride(14.0f, 12.0f);
            gf::PoseFrame f;
            gf::Gather(rig, pose.data(), rig.numBones, f);
            gf::rt::g_probe = gf::rt::Probe{}; // no lead from the other size
            gf::rt::ProbeFromPose(pose.data(), rig.numBones);
            for (int side = 0; side < 2; ++side)
            {
                float wx = 0, wy = 0;
                probes = probes && gf::rt::ProbePoint(side, 3.0f, -2.0f, 0.0f, wx, wy) &&
                    std::hypot(wx - 3.0f - s * f.leg[side].ball.x, wy + 2.0f - s * f.leg[side].ball.y) < 1e-4f;
            }
            gf::Stage stage;
            std::vector<float> out;
            for (int i = 0; i < 120; ++i)
            {
                gf::Samples smp;
                smp.ticks = 1;
                for (int side = 0; side < 2; ++side)
                {
                    const float x = s * f.leg[side].ball.x, y = s * f.leg[side].ball.y;
                    const math::Vec3 n = legik::Norm(math::Vec3{0.0f, ground == 0 ? -0.2f : 0.0f, 1.0f});
                    smp.foot[side] = gf::FootSample{1u, x, y, ground == 0 ? slope(x, y) : step(x, y), n.x, n.y, n.z};
                }
                const float drawn[3] = {0.0f, 0.0f, 0.0f};
                gf::Plan plan = stage.Step(1.0f / 60.0f, &smp, true, false, drawn, true, 0.0f, rig, pose.data(), rig.numBones, s);
                if (s != 1.0f)
                    plan = gf::PlanToBody(plan, s);
                out = pose;
                gf::Apply(gf::Config{}, rig, out.data(), rig.numBones, plan, 0.0f);
            }
            gf::PoseFrame after;
            gf::Gather(rig, out.data(), rig.numBones, after);
            for (int side = 0; side < 2; ++side)
            {
                const math::Vec3 b = after.leg[side].ball * s;
                gap[k][side] = b.z - (ground == 0 ? slope(b.x, b.y) : step(b.x, b.y)) - s * f.leg[side].ball.z;
            }
            gf::rt::SetEnabled(false);
        }
        std::printf("  %s: drawn ball above the ground, L / R (cm):", ground == 0 ? "slope" : "step");
        bool same = true;
        for (int k = 0; k < kCount; ++k)
        {
            std::printf(" %.3f: %.2f %.2f", kSizes[k], gap[k][0] * 100, gap[k][1] * 100);
            for (int side = 0; side < 2; ++side)
                same = same && std::fabs(gap[k][side] - gap[0][side]) < 0.004f;
        }
        std::printf("\n");
        Check(probes, "the trace points lie under the drawn feet");
        Check(same, ground == 0 ? "slope: the drawn feet stand on the ground at every height" : "step: the drawn feet stand on the ground at every height");
    }
    SetArmed(false);
    g_applied.store(1.0f);
}

int main()
{
    RootRecord();
    Centimetres();
    Length();
    for (const float size : {1.055f, 1.1106f, 1.1439f})
        Ways(size);
    GroundFeet();
    std::printf("body scale: %d failures\n", g_fail);
    return g_fail ? 1 : 0;
}

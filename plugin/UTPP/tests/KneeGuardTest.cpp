// Knee guard (src/mm/KneeGuard.hpp): knee measure (direction, trust), rigid leg turn (ankle and foot kept), the after-swivel limit,
// the rate limit against the source pose, reset, the animation-thread stage clamp and degenerate input.
#include "../src/mm/KneeGuard.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

using namespace utpp::mm;
using namespace utpp::mm::kneeguard;

namespace
{
int g_fail = 0;
void Check(bool aOk, const char* aWhat, double aValue = 0.0)
{
    if (!aOk)
    {
        ++g_fail;
        std::printf("FAIL %s (%.4f)\n", aWhat, aValue);
    }
}
constexpr float kDeg = 0.017453293f;

// bones: 0 pelvis (root), 1..3 left UpLeg / Leg / Foot, 4..6 right UpLeg / Leg / Foot. Pelvis at 1 m, +Y forward, knees 6 cm forward.
LegRig MakeRig()
{
    LegRig r;
    r.numBones = 7;
    r.pelvis = 0;
    r.pathLen = 1;
    r.path[0] = 0;
    r.chain[0][0] = 1, r.chain[0][1] = 2, r.chain[0][2] = 3;
    r.chain[1][0] = 4, r.chain[1][1] = 5, r.chain[1][2] = 6;
    return r;
}
std::vector<float> MakePose(float aKneeForward = 0.06f)
{
    std::vector<float> p(7 * 7, 0.0f);
    auto set = [&](int b, float x, float y, float z) {
        float* v = p.data() + b * 7;
        v[0] = x, v[1] = y, v[2] = z, v[3] = 0, v[4] = 0, v[5] = 0, v[6] = 1;
    };
    set(0, 0.0f, 0.0f, 1.0f);
    set(1, -0.1f, 0.0f, 0.0f);
    set(2, 0.0f, aKneeForward, -0.45f);
    set(3, 0.0f, -aKneeForward, -0.45f);
    set(4, 0.1f, 0.0f, 0.0f);
    set(5, 0.0f, aKneeForward, -0.45f);
    set(6, 0.0f, -aKneeForward, -0.45f);
    return p;
}
struct Model
{
    math::Vec3 p[7];
    math::Quat q[7];
};
Model Fk(const std::vector<float>& aPose)
{
    static const int kParent[7] = {-1, 0, 1, 2, 0, 4, 5};
    Model m;
    for (int b = 0; b < 7; ++b)
    {
        const float* v = aPose.data() + b * 7;
        const math::Vec3 t{v[0], v[1], v[2]};
        const math::Quat q{v[3], v[4], v[5], v[6]};
        if (kParent[b] < 0)
            m.p[b] = t, m.q[b] = q;
        else
            m.p[b] = m.p[kParent[b]] + math::QuatRotate(m.q[kParent[b]], t), m.q[b] = math::QuatMul(m.q[kParent[b]], q);
    }
    return m;
}
float Dist(math::Vec3 a, math::Vec3 b)
{
    const math::Vec3 d = a - b;
    return std::sqrt(math::Dot(d, d));
}
float QuatAngle(math::Quat a, math::Quat b)
{
    const float d = std::fabs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w);
    return 2.0f * std::acos(std::fmin(1.0f, d));
}
float KneeAngle(const LegRig& r, const std::vector<float>& p, int s)
{
    LegKnee k[2];
    Measure(r, p.data(), k);
    return k[s].angle;
}
} // namespace

int main()
{
    const LegRig rig = MakeRig();

    // measure: knees straight forward = 0, fully trusted
    {
        const std::vector<float> p = MakePose();
        LegKnee k[2];
        Measure(rig, p.data(), k);
        Check(k[0].ok && k[1].ok, "measure: both legs measured");
        Check(std::fabs(k[0].angle) < 1e-4f && std::fabs(k[1].angle) < 1e-4f, "measure: forward knee = 0", k[1].angle);
        Check(k[0].trust > 0.999f && k[1].trust > 0.999f, "measure: 6 cm knee offset, small bend = full trust", k[1].trust);
    }
    // measure: a nearly straight leg is not trusted
    {
        const std::vector<float> p = MakePose(0.01f);
        LegKnee k[2];
        Measure(rig, p.data(), k);
        Check(k[1].trust == 0.0f, "measure: 1 cm knee offset = no trust", k[1].trust);
    }
    // rigid turn: the measured angle follows, ankle position and foot model rotation are kept, the other leg is untouched
    {
        std::vector<float> p = MakePose();
        const Model before = Fk(p);
        Check(RotateLeg(rig, p.data(), 1, 20.0f * kDeg), "rotate: done");
        const Model after = Fk(p);
        Check(std::fabs(std::fabs(KneeAngle(rig, p, 1)) - 20.0f * kDeg) < 1e-3f, "rotate: knee angle 20 deg", KneeAngle(rig, p, 1) / kDeg);
        Check(Dist(before.p[6], after.p[6]) < 1e-5f, "rotate: ankle kept", Dist(before.p[6], after.p[6]));
        Check(QuatAngle(before.q[6], after.q[6]) < 1e-3f, "rotate: foot model rotation kept", QuatAngle(before.q[6], after.q[6]));
        Check(Dist(before.p[5], after.p[5]) > 0.01f, "rotate: knee moved", Dist(before.p[5], after.p[5]));
        Check(std::fabs(Dist(after.p[4], after.p[5]) - Dist(before.p[4], before.p[5])) < 1e-5f, "rotate: thigh length kept");
        Check(Dist(before.p[2], after.p[2]) < 1e-6f, "rotate: other leg untouched");
    }
    // (a) after-swivel limit: a 30 deg turn added after the swivel is held at 12 deg; the ankle stays
    {
        KneeGuard g;
        const std::vector<float> src = MakePose(), sw = MakePose();
        std::vector<float> p = MakePose();
        RotateLeg(rig, p.data(), 1, 30.0f * kDeg);
        const Model before = Fk(p);
        g.Apply(rig, src.data(), sw.data(), p.data(), 1.0f / 60.0f);
        const float a = KneeAngle(rig, p, 1) / kDeg;
        Check(std::fabs(std::fabs(a) - 12.0f) < 0.05f, "after-swivel: held at 12 deg", a);
        Check(Dist(before.p[6], Fk(p).p[6]) < 1e-5f, "after-swivel: ankle kept");
        Check(g.Diag().afterClamps == 1, "after-swivel: counted", double(g.Diag().afterClamps));
    }
    // (a) within the limit: the pose is not touched (bit for bit)
    {
        KneeGuard g;
        const std::vector<float> src = MakePose(), sw = MakePose();
        std::vector<float> p = MakePose();
        RotateLeg(rig, p.data(), 1, 8.0f * kDeg);
        const std::vector<float> keep = p;
        g.Apply(rig, src.data(), sw.data(), p.data(), 1.0f / 60.0f);
        Check(p == keep, "after-swivel: 8 deg left alone");
        Check(g.Diag().afterClamps == 0 && g.Diag().rateClamps == 0, "after-swivel: nothing counted");
    }
    // the swivel's own share is not limited by (a)
    {
        KneeGuard g;
        const std::vector<float> src = MakePose();
        std::vector<float> sw = MakePose();
        RotateLeg(rig, sw.data(), 1, 30.0f * kDeg);
        std::vector<float> p = sw;
        g.Apply(rig, src.data(), sw.data(), p.data(), 1.0f / 60.0f);
        Check(p == sw, "swivel share: 30 deg of swivel kept on the first update");
    }
    // (b) rate: the added rotation may change by at most 240 deg/s; a reset drops the held value
    {
        KneeGuard g;
        const std::vector<float> src = MakePose();
        std::vector<float> p0 = MakePose();
        g.Apply(rig, src.data(), src.data(), p0.data(), 1.0f / 60.0f); // added = 0
        std::vector<float> sw = MakePose();
        RotateLeg(rig, sw.data(), 1, 30.0f * kDeg);
        std::vector<float> p = sw;
        g.Apply(rig, src.data(), sw.data(), p.data(), 1.0f / 60.0f);
        const float a = KneeAngle(rig, p, 1) / kDeg;
        Check(std::fabs(std::fabs(a) - 4.0f) < 0.05f, "rate: 30 deg jump in one 1/60 s step held at 4 deg", a);
        Check(g.Diag().rateClamps == 1, "rate: counted", double(g.Diag().rateClamps));
        // the next update continues from the held value
        std::vector<float> p2 = sw;
        g.Apply(rig, src.data(), sw.data(), p2.data(), 1.0f / 60.0f);
        Check(std::fabs(std::fabs(KneeAngle(rig, p2, 1) / kDeg) - 8.0f) < 0.05f, "rate: next step 8 deg", KneeAngle(rig, p2, 1) / kDeg);
        g.Reset();
        std::vector<float> p3 = sw;
        g.Apply(rig, src.data(), sw.data(), p3.data(), 1.0f / 60.0f);
        Check(p3 == sw, "rate: after Reset the pose is taken as it is");
    }
    // an untrusted leg is never turned and drops the held rate value
    {
        KneeGuard g;
        const std::vector<float> src = MakePose(0.01f), sw = MakePose(0.01f);
        std::vector<float> p = MakePose(0.01f);
        RotateLeg(rig, p.data(), 1, 40.0f * kDeg);
        const std::vector<float> keep = p;
        g.Apply(rig, src.data(), sw.data(), p.data(), 1.0f / 60.0f);
        Check(p == keep, "untrusted: straight leg left alone");
    }
    // config validation
    {
        KneeGuard g;
        Config c;
        c.maxAfterSwivel = std::nanf("");
        Check(!g.SetConfig(c), "config: NaN refused");
        Check(std::fabs(g.GetConfig().maxAfterSwivel - 12.0f * kDeg) < 1e-6f, "config: previous kept");
        c = Config{};
        c.maxRate = 0.0f;
        Check(!g.SetConfig(c), "config: zero rate refused");
    }
    // animation-thread stage clamp: 30 deg added by the stage -> 12 deg; 8 deg untouched
    {
        const std::vector<float> before = MakePose();
        LegKnee kb[2];
        Measure(rig, before.data(), kb);
        std::vector<float> p = before;
        RotateLeg(rig, p.data(), 0, -30.0f * kDeg);
        const uint64_t c0 = g_stageClamps.load();
        Check(ClampStage(rig, kb, p.data(), 12.0f * kDeg), "stage: clamped");
        Check(std::fabs(std::fabs(KneeAngle(rig, p, 0) / kDeg) - 12.0f) < 0.05f, "stage: held at 12 deg", KneeAngle(rig, p, 0) / kDeg);
        Check(g_stageClamps.load() == c0 + 1, "stage: counted");
        std::vector<float> q = before;
        RotateLeg(rig, q.data(), 0, 8.0f * kDeg);
        const std::vector<float> keep = q;
        Check(!ClampStage(rig, kb, q.data(), 12.0f * kDeg) && q == keep, "stage: 8 deg left alone");
    }
    // degenerate input: invalid rig, null pose, NaN pose -> no change, no crash
    {
        KneeGuard g;
        const std::vector<float> src = MakePose();
        std::vector<float> p = MakePose();
        g.Apply(LegRig{}, src.data(), src.data(), p.data(), 1.0f / 60.0f);
        Check(p == src, "degenerate: invalid rig");
        g.Apply(rig, nullptr, src.data(), p.data(), 1.0f / 60.0f);
        Check(p == src, "degenerate: null source");
        std::vector<float> n = MakePose();
        n[5 * 7 + 1] = std::nanf("");
        const std::vector<float> s2 = MakePose();
        g.Apply(rig, s2.data(), s2.data(), n.data(), 1.0f / 60.0f);
        Check(std::isnan(n[5 * 7 + 1]) && n[4 * 7 + 3] == 0.0f && n[4 * 7 + 6] == 1.0f, "degenerate: NaN pose leg left alone");
        Check(!RotateLeg(rig, p.data(), 1, std::nanf("")), "degenerate: NaN angle refused");
    }

    if (g_fail)
    {
        std::printf("KneeGuardTest: %d FAIL\n", g_fail);
        return 1;
    }
    std::printf("KneeGuardTest: all passed\n");
    return 0;
}

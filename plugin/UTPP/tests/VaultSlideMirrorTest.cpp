// Offline test of src/mm/VaultSlideMirror.hpp (vault slide side: full-body mirror of the game's pose across V's sagittal plane) on the
// real rigs: names, parents and rest pose from the motion databases of both bodies.
// Usage: utpp_slide_mirror_test <woman.utppmm> <man.utppmm>
//  1) bone names: side tokens and mate names;
//  2) the mirror builds on both rest poses (pairs, residues printed) and the rest pose maps to itself;
//  3) mirror(mirror(p)) == p on random poses;
//  4) a pose with the left leg raised becomes the pose with the right leg raised (feet heights, reflected positions);
//  5) weight 0 is bit-identical, bones outside the mirrored set are never touched, the fade rises / falls in 0.1 s;
//  6) fail closed: a missing mirror bone or an asymmetric rest pose gives no mirror and Apply does nothing;
//  7) the side decision: wanted leg side from the vehicle front / blocked side, both signs; item in hand / option off;
//  8) the runtime build in GAME bone order (unmapped slots first, shuffled bones, game parents) matches the database order, and a
//     mirrored bone above the slot limit fails closed;
//  9) rt::FkPass on a game bone buffer: weight 0 leaves every byte as it was, weight 1 writes only the mirrored bones' p / q;
// 10) rt::Feed: option Game, no decision, measured side same / opposite / ambiguous, the latch holds (no flip-flop), item in hand,
//     fade in / out within 0.1 s.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <algorithm>
#include <random>
#include <string>
#include <vector>

#include "../src/mm/MotionDatabase.hpp"
#include "../src/mm/VaultSlideMirror.hpp"

using namespace utpp::mm;
namespace sm = utpp::mm::slidemirror;

static int g_pass = 0, g_fail = 0;
static void Check(bool aOk, const std::string& aWhat)
{
    if (aOk)
        ++g_pass;
    else
    {
        ++g_fail;
        std::printf("FAIL: %s\n", aWhat.c_str());
    }
}

struct RigData
{
    std::vector<std::string> names;
    std::vector<int32_t> par;
    std::vector<BoneTransform> rest;
};
static sm::Mirror BuildOf(const RigData& aR, const std::vector<BoneTransform>& aRest)
{
    return sm::Build(static_cast<uint32_t>(aR.names.size()), [&](uint32_t i) { return std::string_view(aR.names[i]); },
                     [&](uint32_t i) { return aR.par[i]; }, [&](uint32_t i) { return &aRest[i]; });
}
static math::Quat AxisAngle(math::Vec3 aAxis, float aRad)
{
    const float l = std::sqrt(math::Dot(aAxis, aAxis));
    const float s = std::sin(0.5f * aRad) / (l > 0 ? l : 1.0f);
    return math::QuatNormalize(math::Quat{aAxis.x * s, aAxis.y * s, aAxis.z * s, std::cos(0.5f * aRad)});
}
static double QuatAngleDeg(const math::Quat& a, const math::Quat& b)
{
    // relative rotation conj(a) * b in double; atan2 keeps small angles exact (acos of the dot loses them in float noise)
    const double ax = -a.x, ay = -a.y, az = -a.z, aw = a.w, bx = b.x, by = b.y, bz = b.z, bw = b.w;
    const double w = aw * bw - ax * bx - ay * by - az * bz;
    const double x = aw * bx + ax * bw + ay * bz - az * by;
    const double y = aw * by - ax * bz + ay * bw + az * bx;
    const double z = aw * bz + ax * by - ay * bx + az * bw;
    return 2.0 * std::atan2(std::sqrt(x * x + y * y + z * z), std::fabs(w)) * 180.0 / 3.14159265358979323846;
}
// model positions in the root frame (relative to the parent of Hips)
static std::vector<sm::V3d> ModelPos(const sm::Mirror& aM, const std::vector<BoneTransform>& aPose)
{
    std::vector<sm::Xd> x(aPose.size());
    std::vector<sm::V3d> p(aPose.size());
    for (uint32_t k = 0; k < aM.mirrored; ++k)
    {
        const int i = aM.order[k];
        const sm::Xd l = sm::FromBone(aPose[i]);
        x[i] = i == aM.hips ? l : sm::Compose(x[aM.parent[i]], l);
        p[i] = x[i].t;
    }
    return p;
}
static int Find(const RigData& aR, const char* aName)
{
    for (size_t i = 0; i < aR.names.size(); ++i)
        if (aR.names[i] == aName)
            return static_cast<int>(i);
    return -1;
}

static void TestGameOrder(const RigData& aR, const sm::Mirror& aDbMirror, const char* aTag);

static void TestNames()
{
    std::string m;
    Check(sm::SideOfName("LeftUpLeg", m) == 1 && m == "RightUpLeg", "names: LeftUpLeg");
    Check(sm::SideOfName("RightHandThumb1", m) == -1 && m == "LeftHandThumb1", "names: RightHandThumb1");
    Check(sm::SideOfName("l_eye", m) == 1 && m == "r_eye", "names: l_eye");
    Check(sm::SideOfName("arm_l_ik", m) == 1 && m == "arm_r_ik", "names: arm_l_ik");
    Check(sm::SideOfName("leg_r", m) == -1 && m == "leg_l", "names: leg_r");
    Check(sm::SideOfName("arm_left_ik_offset", m) == 1 && m == "arm_right_ik_offset", "names: arm_left_ik_offset");
    Check(sm::SideOfName("Spine3", m) == 0 && m == "Spine3", "names: Spine3 is a centre bone");
    Check(sm::SideOfName("Hips", m) == 0, "names: Hips is a centre bone");
}

static void TestRig(const char* aDb, uint64_t aHash, const char* aTag)
{
    auto db = std::make_unique<motion::MotionDatabase>();
    std::string err;
    const bool dbOk = db->LoadFromFile(aDb, aHash, err);
    Check(dbOk, std::string(aTag) + ": load " + aDb + (dbOk ? "" : " (" + err + ")"));
    if (!dbOk)
        return;
    RigData r;
    const uint32_t n = db->NumBones();
    for (uint32_t i = 0; i < n; ++i)
    {
        r.names.emplace_back(db->BoneName(i));
        r.par.push_back(db->BoneParent(i));
        const auto& rr = db->RigRest(i);
        r.rest.push_back(BoneTransform{math::Vec3{rr.px, rr.py, rr.pz}, math::QuatNormalize(math::Quat{rr.qx, rr.qy, rr.qz, rr.qw})});
    }
    // 2) build
    const sm::Mirror mir = BuildOf(r, r.rest);
    std::printf("[%s] bones=%u mirrored=%u pairs=%u hips=%d frame=%d asym=%.5f offset=%.2f mm lateral=(%.3f %.3f %.3f) ok=%d %s\n", aTag, n,
                mir.mirrored, mir.pairs, mir.hips, mir.frame, mir.restAsymmetry, mir.restOffsetM * 1000.0, mir.lateral[0], mir.lateral[1],
                mir.lateral[2], mir.ok ? 1 : 0, mir.why);
    Check(mir.ok, std::string(aTag) + ": mirror builds on the rest pose");
    if (!mir.ok)
        return;
    std::string centre;
    for (uint32_t k = 0; k < mir.mirrored; ++k)
        if (mir.mate[mir.order[k]] == mir.order[k])
            centre += " " + r.names[mir.order[k]];
    std::printf("[%s] centre bones:%s\n", aTag, centre.c_str());
    const int hips = Find(r, "Hips"), root = mir.frame;
    Check(mir.mate[Find(r, "LeftUpLeg")] == Find(r, "RightUpLeg") && mir.mate[Find(r, "RightHand")] == Find(r, "LeftHand"),
          std::string(aTag) + ": leg and hand pairs");
    Check(hips >= 0 && mir.mate[hips] == hips && (root < 0 || mir.mate[root] < 0), std::string(aTag) + ": Hips centre, root not mirrored");
    {
        std::vector<BoneTransform> p = r.rest;
        sm::Apply(mir, p.data(), 1.0f);
        double worstDeg = 0.0, worstMm = 0.0;
        for (uint32_t i = 0; i < n; ++i)
        {
            worstDeg = std::fmax(worstDeg, QuatAngleDeg(p[i].q, r.rest[i].q));
            const math::Vec3 d = p[i].p - r.rest[i].p;
            worstMm = std::fmax(worstMm, 1000.0 * std::sqrt(math::Dot(d, d)));
        }
        std::printf("[%s] rest -> mirror: %.3f deg, %.3f mm\n", aTag, worstDeg, worstMm);
        Check(worstDeg <= 2.0 && worstMm <= 20.0, std::string(aTag) + ": the rest pose maps to itself");
    }
    // 3) involution on random poses
    std::mt19937 rng(1234);
    std::uniform_real_distribution<float> u(-1.0f, 1.0f);
    double invDeg = 0.0, invMm = 0.0;
    for (int trial = 0; trial < 20; ++trial)
    {
        std::vector<BoneTransform> p = r.rest;
        for (uint32_t i = 0; i < n; ++i)
            p[i].q = math::QuatNormalize(math::QuatMul(p[i].q, AxisAngle({u(rng), u(rng), u(rng)}, 0.6f * u(rng))));
        p[hips].p = p[hips].p + math::Vec3{0.2f * u(rng), 0.2f * u(rng), 0.1f * u(rng)};
        std::vector<BoneTransform> q = p;
        sm::Apply(mir, q.data(), 1.0f);
        sm::Apply(mir, q.data(), 1.0f);
        for (uint32_t i = 0; i < n; ++i)
        {
            invDeg = std::fmax(invDeg, QuatAngleDeg(p[i].q, q[i].q));
            const math::Vec3 d = p[i].p - q[i].p;
            invMm = std::fmax(invMm, 1000.0 * std::sqrt(math::Dot(d, d)));
        }
    }
    std::printf("[%s] mirror(mirror(p)) - p: %.5f deg, %.5f mm\n", aTag, invDeg, invMm);
    Check(invDeg <= 0.01 && invMm <= 0.01, std::string(aTag) + ": mirror(mirror(p)) == p");
    // a symmetric pose maps to itself: p + mirror(p) blended half way is symmetric up to the blend; use mirror(p) vs p for a symmetric
    // edit (both upper legs bent forward by the same mirrored rotation)
    {
        const int lu = Find(r, "LeftUpLeg"), ru = Find(r, "RightUpLeg"), lf = Find(r, "LeftFoot"), rf = Find(r, "RightFoot");
        // 4) left leg raised: bend the left upper leg until its foot rises
        std::vector<BoneTransform> p = r.rest;
        const std::vector<sm::V3d> m0 = ModelPos(mir, p);
        const sm::V3d lat{mir.lateral[0], mir.lateral[1], mir.lateral[2]};
        float bestRise = 0.0f;
        math::Quat best = p[lu].q;
        for (int ax = 0; ax < 3; ++ax)
            for (float sgn : {-1.0f, 1.0f})
            {
                std::vector<BoneTransform> t = r.rest;
                math::Vec3 a{0, 0, 0};
                (&a.x)[ax] = sgn;
                t[lu].q = math::QuatNormalize(math::QuatMul(t[lu].q, AxisAngle(a, 1.2f)));
                const std::vector<sm::V3d> mt = ModelPos(mir, t);
                // up = the direction from the feet to the hips at rest
                sm::V3d up = sm::Sub(m0[hips], sm::Scale(sm::Add(m0[lf], m0[rf]), 0.5));
                const double ul = std::sqrt(sm::Dot(up, up));
                up = sm::Scale(up, 1.0 / ul);
                const float rise = static_cast<float>(sm::Dot(sm::Sub(mt[lf], m0[lf]), up));
                if (rise > bestRise)
                    bestRise = rise, best = t[lu].q;
            }
        p[lu].q = best;
        std::vector<BoneTransform> q = p;
        sm::Apply(mir, q.data(), 1.0f);
        const std::vector<sm::V3d> mp = ModelPos(mir, p), mq = ModelPos(mir, q);
        sm::V3d up = sm::Sub(m0[hips], sm::Scale(sm::Add(m0[lf], m0[rf]), 0.5));
        up = sm::Scale(up, 1.0 / std::sqrt(sm::Dot(up, up)));
        const double hl = sm::Dot(mp[lf], up), hr = sm::Dot(mp[rf], up), ql = sm::Dot(mq[lf], up), qr = sm::Dot(mq[rf], up);
        auto refl = [&](sm::V3d x) { return sm::Sub(x, sm::Scale(lat, 2.0 * (sm::Dot(x, lat) - mir.planeD))); };
        const sm::V3d e = sm::Sub(mq[rf], refl(mp[lf]));
        const double errMm = 1000.0 * std::sqrt(sm::Dot(e, e));
        std::printf("[%s] left leg raised %.1f cm: feet before L %.3f R %.3f, after L %.3f R %.3f; right foot vs reflected left %.3f mm\n", aTag,
                    bestRise * 100.0f, hl, hr, ql, qr, errMm);
        Check(bestRise > 0.2f && hl > hr + 0.15 && qr > ql + 0.15 && std::fabs(qr - hl) < 0.002 && errMm <= 1.0,
              std::string(aTag) + ": left leg raised becomes right leg raised");
        float latP = 0.0f, latQ = 0.0f;
        Check(sm::LegLateral(mir, p.data(), latP) && sm::LegLateral(mir, q.data(), latQ) && std::fabs(latP + latQ) < 0.002f,
              std::string(aTag) + ": the measured leg side flips with the mirror");
        // a symmetric pose (the same lateral-reflected bend on both legs) maps to itself
        std::vector<BoneTransform> s = q;
        s[lu] = p[lu];
        s[ru] = q[ru];
        std::vector<BoneTransform> s2 = s;
        sm::Apply(mir, s2.data(), 1.0f);
        double symDeg = 0.0;
        for (uint32_t i = 0; i < n; ++i)
            symDeg = std::fmax(symDeg, QuatAngleDeg(s[i].q, s2[i].q));
        std::printf("[%s] symmetric pose -> mirror: %.3f deg\n", aTag, symDeg);
        Check(symDeg <= 2.0, std::string(aTag) + ": a symmetric pose maps to itself");
        // 5) weight 0 and untouched bones
        std::vector<BoneTransform> w0 = p;
        Check(!sm::Apply(mir, w0.data(), 0.0f) && std::memcmp(w0.data(), p.data(), sizeof(BoneTransform) * n) == 0,
              std::string(aTag) + ": weight 0 is bit-identical");
        bool outside = true;
        for (uint32_t i = 0; i < n; ++i)
            if (mir.mate[i] < 0)
                outside = outside && std::memcmp(&q[i], &p[i], sizeof(BoneTransform)) == 0;
        Check(outside, std::string(aTag) + ": bones outside the mirrored set (Root, Trajectory) are not touched");
    }
    // 6) fail closed
    {
        RigData bad = r;
        bad.names[Find(r, "RightFoot")] = "RightFootX";
        const sm::Mirror m2 = BuildOf(bad, bad.rest);
        std::vector<BoneTransform> p = r.rest;
        Check(!m2.ok && !sm::Apply(m2, p.data(), 1.0f), std::string(aTag) + ": a bone without its mirror bone gives no mirror (" + m2.why + ")");
        std::vector<BoneTransform> rest2 = r.rest;
        const int la = Find(r, "LeftArm");
        rest2[la].q = math::QuatNormalize(math::QuatMul(rest2[la].q, AxisAngle({0, 0, 1}, 0.35f)));
        const sm::Mirror m3 = BuildOf(r, rest2);
        Check(!m3.ok && !sm::Apply(m3, p.data(), 1.0f), std::string(aTag) + ": an asymmetric rest pose gives no mirror (" + m3.why + ")");
        RigData noHips = r;
        noHips.names[Find(r, "Hips")] = "";
        Check(!BuildOf(noHips, noHips.rest).ok, std::string(aTag) + ": no Hips gives no mirror");
    }
    TestGameOrder(r, mir, aTag);
}

// 8) + 9): the runtime path. aExtra unmapped slots come first, then the database bones in a shuffled order (game parents remapped).
// aLast: names placed at the end of the game order (to push them above the slot limit).
struct GameRig
{
    std::vector<int32_t> gameOfDb;  // database bone -> game slot
    std::vector<int32_t> dbOfGame;  // game slot -> database bone (-1 unmapped)
    std::vector<int32_t> parent;    // game parents
};
static GameRig MakeGameRig(const RigData& aR, uint32_t aExtra, const std::vector<std::string>& aLast, uint32_t aSeed)
{
    const uint32_t n = static_cast<uint32_t>(aR.names.size());
    std::vector<int32_t> order;
    for (uint32_t j = 0; j < n; ++j)
    {
        bool last = false;
        for (const auto& l : aLast)
            last = last || aR.names[j] == l;
        if (!last)
            order.push_back(static_cast<int32_t>(j));
    }
    std::mt19937 rng(aSeed);
    std::shuffle(order.begin(), order.end(), rng);
    for (const auto& l : aLast)
        for (uint32_t j = 0; j < n; ++j)
            if (aR.names[j] == l)
                order.push_back(static_cast<int32_t>(j));
    GameRig g;
    g.gameOfDb.assign(n, -1);
    g.dbOfGame.assign(aExtra + n, -1);
    g.parent.assign(aExtra + n, -1);
    for (uint32_t e = 1; e < aExtra; ++e)
        g.parent[e] = static_cast<int32_t>(e - 1); // a chain of unmapped bones
    for (uint32_t k = 0; k < n; ++k)
    {
        g.gameOfDb[order[k]] = static_cast<int32_t>(aExtra + k);
        g.dbOfGame[aExtra + k] = order[k];
    }
    for (uint32_t j = 0; j < n; ++j)
        g.parent[g.gameOfDb[j]] = aR.par[j] >= 0 ? g.gameOfDb[aR.par[j]] : -1;
    return g;
}
static sm::Mirror BuildGame(const RigData& aR, const GameRig& aG, int32_t* aMaxIndex = nullptr, uint32_t* aBeyond = nullptr)
{
    return sm::BuildGameOrder(
        static_cast<uint32_t>(aG.parent.size()), aG.gameOfDb.data(), static_cast<uint32_t>(aR.names.size()),
        [&](uint32_t j) { return std::string_view(aR.names[j]); }, [&](uint32_t j) { return aR.rest[j]; },
        [&](uint32_t g) { return aG.parent[g]; }, aMaxIndex, aBeyond);
}
static bool HasName(const RigData& aR, const char* aName) { return Find(aR, aName) >= 0; }

static void TestGameOrder(const RigData& aR, const sm::Mirror& aDbMirror, const char* aTag)
{
    const uint32_t n = static_cast<uint32_t>(aR.names.size());
    const GameRig g = MakeGameRig(aR, 7, {}, 99);
    int32_t maxIndex = -1;
    uint32_t beyond = 0;
    const sm::Mirror gm = BuildGame(aR, g, &maxIndex, &beyond);
    Check(gm.ok && gm.pairs == aDbMirror.pairs && gm.mirrored == aDbMirror.mirrored && beyond == 0 && maxIndex == static_cast<int32_t>(6 + n),
          std::string(aTag) + ": game-order build (unmapped slots first, shuffled) " + gm.why);
    if (!gm.ok)
        return;
    std::mt19937 rng(77);
    std::uniform_real_distribution<float> u(-1.0f, 1.0f);
    double worstDeg = 0.0, worstMm = 0.0;
    for (int trial = 0; trial < 10; ++trial)
    {
        std::vector<BoneTransform> p = aR.rest;
        for (uint32_t i = 0; i < n; ++i)
            p[i].q = math::QuatNormalize(math::QuatMul(p[i].q, AxisAngle({u(rng), u(rng), u(rng)}, 0.6f * u(rng))));
        std::vector<BoneTransform> dbOut(n), gp(g.parent.size()), gOut(g.parent.size());
        for (uint32_t s = 0; s < gp.size(); ++s)
            gp[s] = g.dbOfGame[s] >= 0 ? p[g.dbOfGame[s]] : BoneTransform{math::Vec3{0.1f * s, 0, 0}, math::Quat{0, 0, 0, 1}};
        const bool a = sm::MirroredLocals(aDbMirror, p.data(), dbOut.data());
        const bool b = sm::MirroredLocals(gm, gp.data(), gOut.data());
        Check(a && b, std::string(aTag) + ": game-order mirror runs");
        for (uint32_t j = 0; j < n; ++j)
        {
            const BoneTransform& x = dbOut[j];
            const BoneTransform& y = gOut[g.gameOfDb[j]];
            worstDeg = std::fmax(worstDeg, QuatAngleDeg(x.q, y.q));
            const math::Vec3 d = x.p - y.p;
            worstMm = std::fmax(worstMm, 1000.0 * std::sqrt(math::Dot(d, d)));
        }
        bool extraSame = true;
        for (uint32_t s = 0; s < 7; ++s)
            extraSame = extraSame && std::memcmp(&gOut[s], &gp[s], sizeof(BoneTransform)) == 0;
        Check(extraSame, std::string(aTag) + ": unmapped game slots are not touched");
    }
    std::printf("[%s] game order vs database order: %.6f deg, %.6f mm\n", aTag, worstDeg, worstMm);
    Check(worstDeg <= 1e-3 && worstMm <= 1e-3, std::string(aTag) + ": the game-order mirror equals the database-order mirror");

    // above the slot limit: one sided bone, a whole pair, and (when present) bones that are not under Hips
    const uint32_t extra = sm::kMaxBones - (n - 1); // the last database bone lands on slot kMaxBones
    {
        const GameRig g1 = MakeGameRig(aR, extra, {"LeftFoot"}, 5);
        uint32_t b1 = 0;
        const sm::Mirror m1 = BuildGame(aR, g1, nullptr, &b1);
        Check(!m1.ok && b1 == 1, std::string(aTag) + ": a sided bone above the slot limit fails closed (" + m1.why + ")");
        const GameRig g2 = MakeGameRig(aR, extra + 1, {"LeftFoot", "RightFoot"}, 5);
        uint32_t b2 = 0;
        const sm::Mirror m2 = BuildGame(aR, g2, nullptr, &b2);
        Check(!m2.ok && b2 == 2, std::string(aTag) + ": a bone pair above the slot limit fails closed (" + m2.why + ")");
        const GameRig g3 = MakeGameRig(aR, extra, {"Spine3"}, 5);
        const sm::Mirror m3 = BuildGame(aR, g3);
        Check(!m3.ok, std::string(aTag) + ": a centre bone under Hips above the slot limit fails closed (" + m3.why + ")");
        if (HasName(aR, "Trajectory"))
        {
            const GameRig g4 = MakeGameRig(aR, extra, {"Trajectory"}, 5);
            uint32_t b4 = 0;
            const sm::Mirror m4 = BuildGame(aR, g4, nullptr, &b4);
            Check(m4.ok && b4 == 1, std::string(aTag) + ": a bone outside Hips above the slot limit is ignored " + m4.why);
        }
    }

    // 9) FkPass on a game bone buffer (stride 48 bytes: p in floats 0..2, q in floats 4..7)
    {
        namespace rt = sm::rt;
        const uint32_t slots = static_cast<uint32_t>(g.parent.size());
        std::vector<float> buf(slots * 12);
        std::vector<BoneTransform> p = aR.rest;
        const int lu = Find(aR, "LeftUpLeg");
        p[lu].q = math::QuatNormalize(math::QuatMul(p[lu].q, AxisAngle({1, 0, 0}, 0.8f)));
        for (uint32_t s = 0; s < slots; ++s)
        {
            float* r = &buf[s * 12];
            const BoneTransform b = g.dbOfGame[s] >= 0 ? p[g.dbOfGame[s]] : BoneTransform{math::Vec3{0.3f, 0.2f, 0.1f}, math::Quat{0, 0, 0, 1}};
            r[0] = b.p.x, r[1] = b.p.y, r[2] = b.p.z, r[3] = 123.0f;
            r[4] = b.q.x, r[5] = b.q.y, r[6] = b.q.z, r[7] = b.q.w;
            for (int k = 8; k < 12; ++k)
                r[k] = 456.0f + k;
        }
        int rigTag = 0;
        rt::PublishRig(gm, &rigTag);
        const std::vector<float> orig = buf;
        rt::Snap snap;
        snap.active = true;
        snap.weight = 0.0f;
        rt::g_legTicks.store(0);
        const bool w0 = rt::FkPass(reinterpret_cast<uint8_t*>(buf.data()), slots, &rigTag, snap, 1000, true);
        Check(!w0 && std::memcmp(buf.data(), orig.data(), buf.size() * sizeof(float)) == 0 && rt::g_legTicks.load() == 1000,
              std::string(aTag) + ": FkPass with weight 0 measures and leaves the bones bit-identical");
        snap.weight = 1.0f;
        Check(!rt::FkPass(reinterpret_cast<uint8_t*>(buf.data()), slots, &rigTag, snap, 1001, false) &&
                  std::memcmp(buf.data(), orig.data(), buf.size() * sizeof(float)) == 0,
              std::string(aTag) + ": FkPass without the perspective permission writes nothing");
        int otherRig = 0;
        Check(!rt::FkPass(reinterpret_cast<uint8_t*>(buf.data()), slots, &otherRig, snap, 1002, true) &&
                  std::memcmp(buf.data(), orig.data(), buf.size() * sizeof(float)) == 0,
              std::string(aTag) + ": FkPass on another rig writes nothing");
        const bool w1 = rt::FkPass(reinterpret_cast<uint8_t*>(buf.data()), slots, &rigTag, snap, 1003, true);
        bool onlyMirrored = true, padding = true, changed = false;
        for (uint32_t s = 0; s < slots; ++s)
        {
            const bool same = std::memcmp(&buf[s * 12], &orig[s * 12], 12 * sizeof(float)) == 0;
            changed = changed || !same;
            if (!same && gm.mate[s] < 0)
                onlyMirrored = false;
            padding = padding && buf[s * 12 + 3] == 123.0f;
            for (int k = 8; k < 12; ++k)
                padding = padding && buf[s * 12 + k] == 456.0f + k;
        }
        Check(w1 && changed && onlyMirrored && padding, std::string(aTag) + ": FkPass with weight 1 writes only p / q of mirrored bones");
        rt::PublishRig(sm::Mirror{}, nullptr);
    }
}

static void TestFade()
{
    sm::Fade f;
    float w = 0.0f;
    for (int i = 0; i < 3; ++i)
        w = f.Step(1.0f / 60.0f, true, false);
    Check(w > 0.0f && w < 1.0f, "fade: rising after 3 frames");
    for (int i = 0; i < 4; ++i)
        w = f.Step(1.0f / 60.0f, true, false);
    Check(w == 1.0f, "fade: full after 0.1 s");
    for (int i = 0; i < 10; ++i)
        w = f.Step(1.0f / 60.0f, false, true);
    Check(w == 1.0f, "fade: held while the legs are out");
    for (int i = 0; i < 7; ++i)
        w = f.Step(1.0f / 60.0f, false, false);
    Check(w == 0.0f, "fade: zero 0.1 s after the release");
    sm::Fade g;
    Check(g.Step(1.0f / 60.0f, false, true) == 0.0f, "fade: a hold never starts the mirror");
}

static void TestDecision()
{
    sm::DecisionInput in;
    in.mode = sm::Mode::Game;
    Check(sm::Decide(in).want == 0, "decision: option Game has no wanted side");
    in.mode = sm::Mode::Auto;
    // static: vault along +y; V's left = -x, V's right = +x
    in.obstacleKind = 0;
    in.vaultDir[0] = 0, in.vaultDir[1] = 1;
    in.haveProbe = true;
    in.blockedRight = true, in.blockedLeft = false;
    Check(sm::Decide(in).want == 1, "decision: right blocked, left free -> legs left");
    in.blockedRight = false, in.blockedLeft = true;
    Check(sm::Decide(in).want == -1, "decision: left blocked, right free -> legs right");
    in.blockedRight = true;
    Check(sm::Decide(in).want == 0, "decision: both sides blocked -> no wanted side");
    in.blockedRight = false, in.blockedLeft = false;
    Check(sm::Decide(in).want == 0, "decision: both sides free -> no wanted side");
    in.haveProbe = false;
    Check(sm::Decide(in).want == 0, "decision: no probe -> no wanted side");
    // vehicle: car facing +x (front at +x). Vault along +y: V's right = +x = front -> legs right
    in.obstacleKind = 1;
    in.haveVehicle = true;
    in.vehicleForward[0] = 1, in.vehicleForward[1] = 0;
    Check(sm::Decide(in).want == -1, "decision: vehicle front on V's right -> legs right");
    // from the other side (vault along -y): V's left = +x = front -> legs left
    in.vaultDir[1] = -1;
    Check(sm::Decide(in).want == 1, "decision: vehicle front on V's left -> legs left");
    // vault along the car (over the front): no side is the front
    in.vaultDir[0] = 1, in.vaultDir[1] = 0;
    Check(sm::Decide(in).want == 0, "decision: vault along the vehicle -> no wanted side");
    in.vaultDir[0] = 0, in.vaultDir[1] = -1;
    in.itemInHand = true;
    Check(sm::Decide(in).want == 0, "decision: item in hand -> no wanted side");
    in.itemInHand = false;
    in.haveVehicle = false;
    Check(sm::Decide(in).want == 0, "decision: vehicle without its axis -> no wanted side");
    // encoding
    namespace rt = sm::rt;
    Check(rt::WantOf(rt::EncodeDecision(1)) == 1 && rt::WantOf(rt::EncodeDecision(-1)) == -1 && rt::EncodeDecision(0) == rt::kDecisionKeep &&
              rt::WantOf(rt::kDecisionNone) == 0,
          "decision: encoding of the wanted side");
}

// 10) rt::Feed. Ticks: 1000 per second, 16 per feed (about 60 Hz). The FK side's measurement is simulated by writing g_legLatM /
// g_legTicks as FkPass does.
namespace feedsim
{
namespace rt = sm::rt;
constexpr int64_t kTps = 1000;
constexpr float kDt = 1.0f / 60.0f;
int64_t g_now = 100000;
void Reset(sm::Mode aMode, int32_t aDecision)
{
    rt::g_st = rt::State{};
    rt::g_weight.store(0.0f);
    rt::g_window.store(false);
    rt::g_legLatM.store(0.0f);
    rt::g_legTicks.store(0);
    rt::g_mode.store(static_cast<int32_t>(aMode));
    rt::SetDecision(aDecision);
    g_now += 100000;
}
utpp::mm::vaulttorso::GateInput Gate(bool aRelease, int aDetail = 9, bool aWeapon = false)
{
    utpp::mm::vaulttorso::GateInput g;
    g.travRelease = aRelease;
    g.psmDetail = aDetail;
    g.weaponDrawn = aWeapon;
    return g;
}
rt::FeedOut Step(const utpp::mm::vaulttorso::GateInput& aGate, bool aMeasure = false, float aLat = 0.0f)
{
    g_now += 16;
    if (aMeasure)
    {
        rt::g_legLatM.store(aLat);
        rt::g_legTicks.store(g_now);
    }
    return rt::Feed(aGate, kDt, g_now, kTps);
}
} // namespace feedsim

static void TestFeed()
{
    using namespace feedsim;
    namespace rt = sm::rt;
    // option Game: no window, weight 0, even with a decision and a decisive opposite measurement
    {
        Reset(sm::Mode::Game, rt::kDecisionLeft);
        bool any = false;
        for (int i = 0; i < 20; ++i)
        {
            const rt::FeedOut o = Step(Gate(true), true, -0.3f);
            any = any || o.weight > 0.0f || o.edge != 0 || rt::g_window.load();
        }
        Check(!any && !rt::Snapshot(g_now, kTps).active, "feed: option Game -> no window, weight 0");
    }
    // Auto without a decision: window (measurement) but never a weight
    {
        Reset(sm::Mode::Auto, rt::kDecisionNone);
        float maxW = 0.0f;
        const rt::FeedOut first = Step(Gate(true));
        for (int i = 0; i < 20; ++i)
            maxW = std::fmax(maxW, Step(Gate(true), true, -0.3f).weight);
        Check(first.edge == 1 && rt::Snapshot(g_now, kTps).active && maxW == 0.0f, "feed: Auto without a decision -> window, no weight");
    }
    // decision "keep" (no wanted side)
    {
        Reset(sm::Mode::Auto, rt::kDecisionKeep);
        float maxW = 0.0f;
        for (int i = 0; i < 20; ++i)
            maxW = std::fmax(maxW, Step(Gate(true), true, -0.3f).weight);
        Check(maxW == 0.0f && rt::g_st.latch == rt::Latch::NoSide, "feed: no wanted side -> no weight");
    }
    // wanted left, measured right (opposite) -> mirror within 0.1 s, held when the measurement crosses, out within 0.1 s after release
    {
        Reset(sm::Mode::Auto, rt::kDecisionLeft);
        Step(Gate(true)); // window opens; no measurement of this window yet
        const rt::FeedOut l = Step(Gate(true), true, -0.15f);
        Check(l.latched && l.latch == rt::Latch::Mirror && l.want == 1 && l.measuredM < 0.0f, "feed: measured opposite to wanted -> mirror");
        float w = l.weight;
        for (int i = 0; i < 6; ++i)
            w = Step(Gate(true), true, -0.15f).weight;
        Check(w == 1.0f, "feed: mirror weight 1 within 0.1 s");
        const rt::Snap s = rt::Snapshot(g_now, kTps);
        Check(s.active && s.Writing() && s.weight == 1.0f, "feed: snapshot carries the weight");
        bool held = true;
        for (int i = 0; i < 10; ++i)
        {
            const rt::FeedOut o = Step(Gate(true), true, 0.25f); // the game's pose crosses to the wanted side: no flip-flop
            held = held && o.weight == 1.0f && o.latch == rt::Latch::Mirror && !o.latched;
        }
        Check(held, "feed: the mirror latch holds for the rest of the release");
        rt::FeedOut o;
        for (int i = 0; i < 7; ++i)
            o = Step(Gate(false, 1), true, 0.0f); // released, legs under the hips: no hold
        Check(o.weight == 0.0f && !rt::Snapshot(g_now, kTps).Writing(), "feed: weight 0 within 0.1 s after the release");
        bool off = o.edge == -1;
        for (int i = 0; i < 3 && !off; ++i)
            off = Step(Gate(false, 1)).edge == -1;
        Check(off || !rt::g_window.load(), "feed: the window closes after the fade");
    }
    // wanted left, measured left (same) -> keep, and the latch holds when the measurement crosses
    {
        Reset(sm::Mode::Auto, rt::kDecisionLeft);
        Step(Gate(true));
        const rt::FeedOut l = Step(Gate(true), true, 0.15f);
        float maxW = l.weight;
        for (int i = 0; i < 15; ++i)
            maxW = std::fmax(maxW, Step(Gate(true), true, -0.25f).weight);
        Check(l.latched && l.latch == rt::Latch::Keep && maxW == 0.0f && rt::g_st.latch == rt::Latch::Keep,
              "feed: measured same as wanted -> no mirror, latch holds");
    }
    // wanted right, measured left -> mirror (the other sign)
    {
        Reset(sm::Mode::Auto, rt::kDecisionRight);
        Step(Gate(true));
        const rt::FeedOut l = Step(Gate(true), true, 0.2f);
        Check(l.latched && l.latch == rt::Latch::Mirror && l.want == -1, "feed: wanted right, measured left -> mirror");
    }
    // ambiguous measurement (below the threshold) -> no mirror
    {
        Reset(sm::Mode::Auto, rt::kDecisionLeft);
        Step(Gate(true));
        float maxW = 0.0f;
        for (int i = 0; i < 20; ++i)
            maxW = std::fmax(maxW, Step(Gate(true), true, -0.05f).weight);
        Check(maxW == 0.0f && rt::g_st.latch == rt::Latch::Pending, "feed: ambiguous measured side -> no mirror");
    }
    // a measurement older than the window never latches
    {
        Reset(sm::Mode::Auto, rt::kDecisionLeft);
        rt::g_legLatM.store(-0.3f);
        rt::g_legTicks.store(g_now + 8); // taken before the first feed of the window
        Step(Gate(true));
        const rt::FeedOut o = Step(Gate(true));
        Check(!o.latched && o.weight == 0.0f, "feed: a measurement from before the window does not latch");
    }
    // item in hand: never mirrored; drawn during the mirror: out at once
    {
        Reset(sm::Mode::Auto, rt::kDecisionLeft);
        Step(Gate(true, 9, true));
        float maxW = 0.0f;
        for (int i = 0; i < 10; ++i)
            maxW = std::fmax(maxW, Step(Gate(true, 9, true), true, -0.3f).weight);
        Check(maxW == 0.0f && rt::g_st.latch == rt::Latch::Item, "feed: item in hand -> no mirror");
        Reset(sm::Mode::Auto, rt::kDecisionLeft);
        Step(Gate(true));
        for (int i = 0; i < 8; ++i)
            Step(Gate(true), true, -0.3f);
        const rt::FeedOut d = Step(Gate(true, 9, true), true, -0.3f);
        rt::FeedOut o = d;
        for (int i = 0; i < 6; ++i)
            o = Step(Gate(true, 9, true), true, -0.3f);
        Check(d.latched && d.latch == rt::Latch::Item && d.weight < 1.0f && o.weight == 0.0f, "feed: an item drawn during the mirror ends it");
    }
    Reset(sm::Mode::Game, rt::kDecisionNone);
}

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::printf("usage: utpp_slide_mirror_test <woman.utppmm> <man.utppmm>\n");
        return 2;
    }
    TestNames();
    TestRig(argv[1], motion::kRigIdentityWoman, "woman");
    TestRig(argv[2], motion::kRigIdentityMan, "man");
    TestFade();
    TestDecision();
    TestFeed();
    std::printf("slide mirror test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}

// Bone lengths of the host pose (src/mm/HostBodyLengths.hpp). The table is the rest pose of the shipped body databases; on the real host and
// motion driver V's bones keep their length while the fists, a throw or a carried body hand the pose to the host and back, also before the
// body's database is loaded; planted feet of a walking host pose hold as well as with the database's own skeleton.
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main
#include "../src/mm/HostBodyLengths.hpp"
#include "../src/mm/StanceGuard.hpp"

#include <map>
namespace hl = utpp::mm::hostlengths;
namespace
{
constexpr float kDt = 1.0f / 60.0f;

struct Names // the bone names as HostLengths::Init reads them
{
    std::vector<std::string> n;
    uint32_t NumBones() const { return static_cast<uint32_t>(n.size()); }
    std::string_view BoneName(uint32_t i) const { return n[i]; }
};

motionhost::FeedInput Feed(float aSpeed)
{
    motionhost::FeedInput f;
    f.tppActive = true;
    f.locoState = mm::integ::kLocoStand;
    f.haveAir = f.onGround = true;
    f.psmBlock = mm::integ::kPsmWeaponKnown;
    f.dt = kDt;
    f.velWorld[1] = aSpeed;
    f.move[1] = aSpeed > 0.0f ? (aSpeed > 2.5f ? 1.0f : 0.5f) : 0.0f;
    f.haveTarget = aSpeed > 0.0f;
    return f;
}

float Length(const mm::integ::PoseSnapshot& aS, int aBone)
{
    const float* p = &aS.pose[size_t(aBone) * 7];
    return std::sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2]);
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 4)
    {
        std::puts("usage HostBodyLengthsTest <driver-data> <basedb full> <woman|man>");
        return 2;
    }
    const std::string bodyName = argv[3];
    const int body = bodyName == "man" ? 1 : 0;
    Rig rig;
    std::unique_ptr<mm::motion::MotionDatabase> db;
    utpp::mm::Database base;
    std::string err;
    if (!RigFromDb(DataPaths(argv[1], bodyName.c_str()).files.db, rig, &db) || !base.LoadFromFile(argv[2], motionhost::kExpectedRigHash, err) || base.NumBones() != db->NumBones())
    {
        std::printf("FAIL the databases open | %s\n", err.c_str());
        return 3;
    }
    const auto table = hl::TableOf(body);
    std::map<std::string, int> at;
    Names names;
    for (uint32_t b = 0; b < db->NumBones(); ++b)
        names.n.emplace_back(db->BoneName(b)), at[names.n.back()] = static_cast<int>(b);

    // ---- the table against the shipped files
    {
        float worst = 0;
        int missing = 0, differs = 0;
        for (const hl::Offset& o : table)
        {
            const auto& r = db->RigRest(static_cast<uint32_t>(at.at(std::string(o.bone))));
            worst = std::max({worst, std::fabs(r.px - o.p[0]), std::fabs(r.py - o.p[1]), std::fabs(r.pz - o.p[2])});
        }
        for (uint32_t b = 3; b < db->NumBones(); ++b) // from the Hips' children on
        {
            const auto& r = db->RigRest(b);
            const float* h = &base.Pose(0)[size_t(b) * 7]; // the host clips carry one skeleton and no translation tracks
            if (std::max({std::fabs(r.px - h[0]), std::fabs(r.py - h[1]), std::fabs(r.pz - h[2])}) <= 1.0e-5f || names.n[b] == "Hips")
                continue;
            ++differs;
            const bool listed = std::any_of(table.begin(), table.end(), [&](const hl::Offset& o) { return o.bone == names.n[b]; });
            missing += listed ? 0 : 1;
            if (!listed)
                std::printf("INFO not in the table: %s\n", names.n[b].c_str());
        }
        char d[160];
        std::snprintf(d, sizeof d, "worst %.8f m; %d bones differ, %d not listed, table %zu", worst, differs, missing, table.size());
        Check(worst < 1.0e-6f, "the table is the rest pose of the body database", d);
        Check(missing == 0 && differs > 0, "every bone that differs is in the table", d);
    }
    // ---- the pure function on the rest pose of the host database
    {
        hl::HostLengths stage;
        Check(stage.Init(names), "the bones are found");
        std::vector<utpp::mm::BoneTransform> in(db->NumBones());
        for (uint32_t b = 0; b < base.NumBones(); ++b)
        {
            const float* h = &base.Pose(0)[size_t(b) * 7];
            in[b].p = {h[0], h[1], h[2]};
            in[b].q = {0.1f * static_cast<float>(b % 7), 0.2f, 0.0f, 0.97f};
        }
        const int hips = at["Hips"];
        in[size_t(hips)].p = {0.04f, -0.02f, 0.95f};
        const auto out = stage.Apply(in, body);
        bool rot = out.size() == in.size(), other = rot;
        for (size_t b = 0; b < in.size() && rot; ++b)
        {
            const std::string& n = names.n[b];
            if (body != 0 || (n != "LeftFoot" && n != "RightFoot" && n != "LeftToeBase" && n != "RightToeBase"))
                rot = rot && std::memcmp(&in[b].q, &out[b].q, sizeof in[b].q) == 0;
            const bool listed = std::any_of(table.begin(), table.end(), [&](const hl::Offset& o) { return o.bone == names.n[b]; });
            if (!listed && static_cast<int>(b) != hips)
                other = other && std::memcmp(&in[b].p, &out[b].p, sizeof in[b].p) == 0;
        }
        const float ratio = out[size_t(hips)].p.z / 0.95f;
        Check(rot && other, "rotations (but the female feet) and the other bones stay bit for bit");
        Check(body == 1 ? std::fabs(ratio - 0.9643f) < 5.0e-4f && std::fabs(out[size_t(hips)].p.x - 0.04f * ratio) < 1.0e-6f : ratio == 1.0f,
              "the hips follow the leg length", std::to_string(ratio));
        const std::vector<utpp::mm::BoneTransform> once(out.begin(), out.end());
        const auto twice = stage.Apply(once, body);
        bool same = true;
        for (size_t b = 0; b < once.size(); ++b)
            same = same && std::memcmp(&twice[b].p, &once[b].p, sizeof once[b].p) == 0;
        Check(same, "a second call moves no joint");
        // the feet of a standing host clip rest like the body's own: ankle to ball, the ball's height, the toes' direction
        {
            uint32_t frame = 0;
            for (const auto& c : base.Clips())
                if (std::string_view(base.ClipName(uint32_t(&c - base.Clips().data()))) == "M_Neutral_Stand_Idle_Loop")
                    frame = c.firstFrame + 5;
            std::vector<utpp::mm::BoneTransform> stand(db->NumBones());
            for (uint32_t b = 0; b < base.NumBones(); ++b)
            {
                const auto h = base.Pose(frame);
                stand[b].p = {h[size_t(b) * 7], h[size_t(b) * 7 + 1], h[size_t(b) * 7 + 2]};
                stand[b].q = {h[size_t(b) * 7 + 3], h[size_t(b) * 7 + 4], h[size_t(b) * 7 + 5], h[size_t(b) * 7 + 6]};
            }
            const auto model = [&](std::span<const utpp::mm::BoneTransform> aPose, const char* aBone) {
                utpp::mm::BoneTransform m;
                for (int b = at.at(aBone); b >= 0; b = db->BoneParent(uint32_t(b)))
                    m.p = aPose[size_t(b)].p + utpp::mm::math::QuatRotate(aPose[size_t(b)].q, m.p), m.q = utpp::mm::math::QuatMul(aPose[size_t(b)].q, m.q);
                return m;
            };
            std::vector<utpp::mm::BoneTransform> rest(db->NumBones());
            for (uint32_t b = 0; b < db->NumBones(); ++b)
            {
                const auto& r = db->RigRest(b);
                rest[b].p = {r.px, r.py, r.pz}, rest[b].q = {r.qx, r.qy, r.qz, r.qw};
            }
            const auto shown = stage.Apply(stand, body);
            const auto pitch = [](utpp::mm::math::Vec3 d) { return std::atan2(d.z, std::hypot(d.x, d.y)) * 57.29578f; };
            for (const char* side : {"Left", "Right"})
            {
                const std::string foot = std::string(side) + "Foot", toe = std::string(side) + "ToeBase";
                const auto f = model(shown, foot.c_str()), t = model(shown, toe.c_str()), t0 = model(stand, toe.c_str());
                const float want = pitch(model(rest, toe.c_str()).p - model(rest, foot.c_str()).p), got = pitch(t.p - f.p);
                const float turn = 2.0f * std::acos(std::fmin(1.0f, std::fabs(utpp::mm::math::QuatDot(t.q, t0.q)))) * 57.29578f;
                char d[160];
                std::snprintf(d, sizeof d, "pitch %.1f, rest %.1f deg; ball %.1f cm, rest %.1f; toe turned %.2f deg", got, want, t.p.z * 100.0f,
                              model(rest, toe.c_str()).p.z * 100.0f, turn);
                Check(std::fabs(got - want) < 3.0f && std::fabs(t.p.z - model(rest, toe.c_str()).p.z) < 0.02f && turn < 0.1f,
                      std::string(side) + " foot of the standing host clip rests like the body's", d);
            }
        }
        utpp::mm::StanceGuard guard;
        const float lo = guard.FootLevelLo(), hi = guard.FootLevelHi();
        guard.SetFootRest(hl::FootRestDeg(body));
        Check(body == 1 ? guard.FootLevelLo() == lo && guard.FootLevelHi() == hi
                        : std::fabs(guard.FootLevelLo() - 0.206f) < 1.0e-3f && std::fabs(guard.FootLevelHi() - 0.644f) < 1.0e-3f,
              "a level foot is measured from the body's resting foot");
        guard.SetFootRest(hl::FootRestDeg(-1));
        Check(guard.FootLevelLo() == lo && guard.FootLevelHi() == hi, "an unknown body: the limits of the source clips");
        Check(stage.Apply(in, -1).data() == in.data(), "an unknown body: the pose as it is");
        Names cut = names;
        cut.n[size_t(at["Neck1"])] = "other";
        hl::HostLengths none;
        Check(!none.Init(cut) && none.Apply(in, body).data() == in.data(), "a missing bone: the pose as it is");
    }

    // ---- the real host and driver
    g_baseDb = std::wstring(argv[2], argv[2] + std::strlen(argv[2]));
    motiondriver::SetPathsOverride(body, DataPaths(argv[1], bodyName.c_str()));
    motiondriver::SetRigBody(body);
    motiondriver::SetOverlayInputs(0, 0, false, false);
    const motionhost::MotionHooks hooks{&WStep, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &WFrame, &motiondriver::OwnsTraversal};
    motionhost::SetMotionHooks(&hooks);
    Check(ResetBase(rig), "real host initialized");
    const auto worstOf = [&](std::string& aWorst) { // largest error of a listed length, m
        float w = 0;
        for (const hl::Offset& o : table)
        {
            const float want = std::sqrt(o.p[0] * o.p[0] + o.p[1] * o.p[1] + o.p[2] * o.p[2]);
            const float e = std::fabs(Length(g_read, at[std::string(o.bone)]) - want);
            if (e > w)
                w = e, aWorst = std::string(o.bone);
        }
        return w;
    };
    const auto run = [&](const char* aWhat, float aSpeed, bool aNeedDriver) {
        float worst = 0;
        std::string bone;
        int host = 0, driver = 0;
        for (int i = 0; i < 240; ++i)
        {
            motiondriver::SetOverlayInputs(0, 0, i >= 90 && i < 180, false); // released: fists, a throw, a carried body
            motionhost::Feed(Feed(i < 20 ? 0.0f : aSpeed));
            if (!ReadPublished() || g_read.weight <= 0.0f || i < 30)
                continue;
            (g_read.source == mm::integ::kPoseSourceDriver ? driver : host) += 1;
            if (body == 0 && (i < 120 || i >= 180) && aNeedDriver)
                continue; // the driver shapes the female neck and shoulders itself: only the host's own frames count
            std::string b;
            const float e = worstOf(b);
            if (e > worst)
                worst = e, bone = b;
        }
        motiondriver::SetOverlayInputs(0, 0, false, false);
        char d[200];
        std::snprintf(d, sizeof d, "worst %.4f m (%s), %d host and %d driver frames", worst, bone.c_str(), host, driver);
        Check(host > 60 && (driver > 60) == aNeedDriver, std::string(aWhat) + ": fixture", d);
        Check(worst < 5.0e-4f, std::string(aWhat) + ": V keeps the bone lengths", d);
    };
    motiondriver::SetEnabled(false);
    run("before the body's database", 0.0f, false);
    motiondriver::SetEnabled(true);
    motiondriver::Step({}, 0, kDt);
    motiondriver::WaitLoader();
    run("standing, released and back", 0.0f, true);
    run("walking, released and back", 1.9f, true);
    run("running, released and back", 3.85f, true);

    // ---- the switch to the host and back on V standing: the neck, the head and the shoulders do not jump
    {
        const char* bones[] = {"Neck", "Neck1", "Head", "LeftArm", "RightArm"};
        float prev[5][3] = {}, step = 0, span = 0, first[5][3] = {};
        bool have = false;
        std::string at1, at2;
        for (int i = 0; i < 400; ++i)
        {
            motiondriver::SetOverlayInputs(0, 0, i >= 200 && i < 300, false);
            motionhost::Feed(Feed(0.0f));
            if (!ReadPublished() || i < 190)
                continue;
            for (int b = 0; b < 5; ++b)
            {
                float m[3];
                if (!ModelPos(g_read, rig, at[bones[b]], m))
                    continue;
                const auto dist = [&](const float* q) { return std::sqrt((m[0] - q[0]) * (m[0] - q[0]) + (m[1] - q[1]) * (m[1] - q[1]) + (m[2] - q[2]) * (m[2] - q[2])); };
                if (have && dist(prev[b]) > step)
                    step = dist(prev[b]), at1 = bones[b];
                if (!have)
                    std::memcpy(first[b], m, sizeof m);
                else if (dist(first[b]) > span)
                    span = dist(first[b]), at2 = bones[b];
                std::memcpy(prev[b], m, sizeof m);
            }
            have = true;
        }
        motiondriver::SetOverlayInputs(0, 0, false, false);
        std::printf("INFO %s standing switch: largest step %.2f cm in a frame (%s), largest way %.2f cm (%s)\n", bodyName.c_str(), step * 100, at1.c_str(),
                    span * 100, at2.c_str());
    }

    // ---- planted feet of the host pose: the lengths act before the foot lock and the clip runs at the pace of V's legs. Both runs are out of
    // step, so each is measured on its own: the slowest 0.15 s of the toe in the world in every step, the middle of its stance.
    for (const float speed : {1.9f, 3.85f})
    {
        struct Toe
        {
            bool ok = false;
            double x = 0, y = 0, z = 0;
        };
        const auto track = [&](int aBody) {
            motiondriver::SetRigBody(aBody);
            ResetBase(rig);
            motionhost::SetOffsetRoot(true);
            motionhost::SetFootLock(true);
            motiondriver::SetEnabled(false);
            const int toe[2] = {at["LeftToeBase"], at["RightToeBase"]};
            std::vector<std::array<Toe, 2>> out(720);
            double y = 0;
            for (int i = 0; i < 720; ++i)
            {
                const auto f = Feed(i < 20 ? 0.0f : speed);
                motionhost::Feed(f);
                y += f.velWorld[1] * kDt;
                float m[3];
                for (int s = 0; s < 2 && ReadPublished(); ++s)
                    if (ModelPos(g_read, rig, toe[s], m))
                        out[size_t(i)][size_t(s)] = {true, m[0], m[1] + y, m[2]};
            }
            return out;
        };
        const auto stance = [&](const std::vector<std::array<Toe, 2>>& t, int& aSteps) { // cm/s, mean over the steps of both feet
            double sum = 0;
            aSteps = 0;
            for (size_t s = 0; s < 2; ++s)
            {
                std::vector<double> way(t.size(), 0.0); // path of the toe in the world up to a frame
                for (size_t i = 1; i < t.size(); ++i)
                    way[i] = way[i - 1] + std::hypot(t[i][s].x - t[i - 1][s].x, t[i][s].y - t[i - 1][s].y);
                constexpr size_t kWin = 9;
                const auto v = [&](size_t i) { return 100.0 * (way[i] - way[i - kWin]) / (kWin * kDt); };
                double best = 1e9;
                bool slow = false;
                for (size_t i = 120 + kWin; i < t.size(); ++i)
                {
                    const double x = v(i);
                    if (x < 50.0 * speed) // slower than half of V: a stance
                        best = slow ? std::fmin(best, x) : x, slow = true;
                    else if (slow)
                        sum += best, ++aSteps, slow = false;
                }
            }
            return aSteps ? sum / aSteps : 1e9;
        };
        int steps[2] = {};
        const double own = stance(track(-1), steps[0]), fixed = stance(track(body), steps[1]);
        char d[160];
        std::snprintf(d, sizeof d, "toe in a stance %.2f cm/s in %d steps, with the database's own skeleton %.2f cm/s in %d", fixed, steps[1], own, steps[0]);
        std::printf("INFO %s %.2f m/s: %s\n", bodyName.c_str(), speed, d);
        Check(steps[0] > 12 && steps[1] > 12 && fixed <= own + 2.0, "planted feet of the host pose hold", d);
    }
    motiondriver::SetEnabled(false);
    motionhost::SetMotionHooks(nullptr);
    motiondriver::Shutdown();
    std::printf("%s host body lengths (%s): %d passed, %d failed\n", g_fail ? "FAILED" : "PASS", bodyName.c_str(), g_pass, g_fail);
    return g_fail ? 1 : 0;
}

// Body height (src/mm/BodyScale.hpp) through the real host and motion driver: V walks, jogs, sprints and strafes (aiming) on a steady stick at
// -10, 0 and +10 cm against the game's height and at the heights of the slider at -10, 0 and 10 (kSliderCm). The drawn planted foot (factor x
// published pose) must hold its place in the world at each about as well as at the game's height; at the game's height the published poses
// are the ones of a run without the feature, bit for bit. Control: with the conversions off (the body drawn larger, the host told nothing) the
// same measure finds the slide. A height changed during a walk grows into the pose without a jump, climbs and vaults keep their contact with
// the obstacle. Vehicle and ragdoll feeds lead to the game's size.
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main
#include "BodyHeightSliders.hpp"
#include "../src/BodyShapeRuntime.hpp"
#include "../src/mm/BodyScale.hpp"
#include "../src/mm/ClavicleAngle.hpp"
#include "../src/mm/GroundFeetRuntime.hpp"
#include "../src/mm/SupportGrip.hpp"
#include "../src/mm/TraversalContact.hpp"
namespace utpp::motionhost { void SetGroundFeet(bool aOn); }
namespace bs = utpp::mm::bodyscale;
namespace
{
struct Case
{
    const char* name;
    float speed, dirDeg; // m/s, travel direction against the facing
    float stick;         // deflection
    bool aim;            // a drawn rifle, aiming ahead
    bool longGun = false; // ... posed as a long gun at the shoulder
};
struct Out
{
    bool ok = false;
    double slideCm = 0, travelM = 0;
    int planted = 0;
    float stride = 0; // steps per second
    double rate = 0;  // mean play rate
    double factorStep = 0, boneStepCm = 0; // largest change of the factor and largest way of a drawn joint about V in one frame
    uint64_t hash = 1469598103934665603ull;
};
constexpr float kDt = 1.0f / 60.0f;
// Centimetres against the game's height at -10, 0 and 10 of the height slider, female / male.
constexpr const auto& kSliderCm = heightsliders::kSentCm;
// The menu defaults of the release that act on the legs.
void DriverOptionShipped()
{
    motiondriver::SetLean(true);
    motiondriver::SetLeanHead(true);
    motiondriver::SetLeanParams(0.2f, 0.2f);
    motiondriver::SetSlide(true);
    motiondriver::SetOrientWarp(true);
    motiondriver::SetStrideWarp(true);
    motiondriver::SetStickSpeedMode(1);
    motiondriver::SetPelvisYawTrim(2.0f);
    motiondriver::SetHeadLead(true);
    motiondriver::SetWalkSpeed(1.9f);
    motiondriver::SetMinAnalogWalk(0.82f);
    motionhost::SetFirmFeet(true);
    motionhost::SetFootYawLock(true);
}

// aFeature false = the kinematics never draw a height; aMoveTo = the height set halfway through the steady part.
Out Run(const Rig& aRig, const mm::motion::MotionDatabase& aDb, const int (&aToe)[2], const Case& c, int aBody, float aCm, float aDrawn,
        bool aFeature = true, const float* aMoveTo = nullptr)
{
    Out out;
    if (!ResetBase(aRig))
        return out;
    motionhost::SetOffsetRoot(true);
    motionhost::SetHoldPose(true);
    DriverOptionShipped();
    motiondriver::SetEnabled(true);
    bs::SetArmed(aFeature);
    bs::SetHeights(aBody == 0 ? aCm : 0.0f, aBody == 1 ? aCm : 0.0f);
    std::vector<std::array<float, 3>> joints(aRig.parents.size());
    std::vector<bool> body(aRig.parents.size(), false); // the hips and everything on them (parents come first)
    for (size_t b = 0; b < body.size(); ++b)
        body[b] = aDb.BoneName(static_cast<uint32_t>(b)) == "Hips" || (aRig.parents[b] >= 0 && body[static_cast<size_t>(aRig.parents[b])]);
    float drawnAt = 0.0f; // factor of the joints above, 0 = none yet
    motionhost::FeedInput f;
    f.tppActive = true;
    f.locoState = mm::integ::kLocoStand;
    f.haveAir = f.onGround = true;
    f.psmBlock = mm::integ::kPsmWeaponKnown | (c.aim ? mm::integ::kPsmWeaponDrawn | (uint32_t(6 + 1) << 13) : 0u);
    motiondriver::SetOverlayInputs(c.longGun ? 1 : c.aim ? 3 : 0, c.longGun ? 2 : c.aim ? 1 : 0, false, false);
    f.dt = kDt;
    double x = 0, y = 0, prev[2][2] = {};
    bool was[2] = {false, false};
    int steps = 0, frames = 0;
    const float a = c.dirDeg * mm::integ::kDegToRad;
    for (int i = 0; i < 720; ++i)
    {
        const bool moving = i >= 30;
        const float v = moving ? std::fmin(c.speed, 6.0f * static_cast<float>(i - 30) * kDt) : 0.0f;
        f.velWorld[0] = -std::sin(a) * v;
        f.velWorld[1] = std::cos(a) * v;
        f.move[0] = moving ? -std::sin(a) * c.stick : 0.0f;
        f.move[1] = moving ? std::cos(a) * c.stick : 0.0f;
        f.haveTarget = moving && c.dirDeg == 0.0f;
        f.targetYawDeg = 0;
        const float ahead[3] = {0.0f, 60.0f, 1.4f};
        motiondriver::SetCameraTarget(c.aim, c.aim, c.aim ? ahead : nullptr);
        if (aMoveTo && i == 480)
            bs::SetHeights(aBody == 0 ? *aMoveTo : 0.0f, aBody == 1 ? *aMoveTo : 0.0f);
        motiondriver::FeedAirFromInput(f);
        g_log = {};
        motionhost::Feed(f);
        x += f.velWorld[0] * kDt;
        y += f.velWorld[1] * kDt;
        if (!ReadPublished() || !g_log.stepResult)
        {
            was[0] = was[1] = false;
            drawnAt = 0.0f;
            continue;
        }
        out.hash = (out.hash ^ SnapHash(g_read)) * 1099511628211ull;
        if (i < 240) // the steady part only
            continue;
        ++frames;
        out.travelM += v * kDt;
        const float s = aDrawn > 0.0f ? aDrawn : bs::Applied();
        for (size_t b = 0; b < joints.size(); ++b)
        {
            float m[3];
            if (!body[b] || !ModelPos(g_read, aRig, static_cast<int>(b), m))
                continue;
            const std::array<float, 3> at{s * m[0], s * m[1], s * m[2]}, last = joints[b];
            joints[b] = at;
            if (drawnAt > 0.0f)
                out.boneStepCm = std::max(out.boneStepCm, 100.0 * std::hypot(at[0] - last[0], at[1] - last[1], at[2] - last[2]));
        }
        if (drawnAt > 0.0f)
            out.factorStep = std::max(out.factorStep, std::fabs(double(s) - drawnAt));
        drawnAt = s;
        const std::string pk = StatusField(motiondriver::Status(), "pick=clip:");
        const size_t at = pk.find('@'), sl = pk.find("/db");
        const int clip = at == std::string::npos ? -1 : std::atoi(pk.substr(0, at).c_str());
        const float ct = at == std::string::npos || sl == std::string::npos ? 0.0f : static_cast<float>(std::atof(pk.substr(at + 1, sl - at - 1).c_str()));
        out.rate += std::atof(StatusField(motiondriver::Status(), "rate=").c_str());
        for (int side = 0; side < 2; ++side)
        {
            float m[3];
            const bool on = ContactAt(aDb, clip, ct, side) >= 0.5f && ModelPos(g_read, aRig, aToe[side], m);
            if (on)
            {
                const double w[2] = {x + s * m[0], y + s * m[1]};
                if (was[side])
                    out.slideCm += 100.0 * std::hypot(w[0] - prev[side][0], w[1] - prev[side][1]), ++out.planted;
                else
                    ++steps;
                prev[side][0] = w[0], prev[side][1] = w[1];
            }
            was[side] = on;
        }
    }
    out.stride = frames ? static_cast<float>(steps) / (static_cast<float>(frames) * kDt) : 0.0f;
    out.rate /= std::max(frames, 1);
    out.ok = out.planted > 60;
    return out;
}

// Starts and stops in eight directions at a walk, a run and a sprint: how far the foot lock holds an ankle off its pose at most. drawnCm = on the
// screen, from the published poses with and without the lock; statusCm = the host's own number (status and trace lines).
struct HeldFoot
{
    double drawnCm = 0, statusCm = 0;
};
HeldFoot HoldInStops(const Rig& aRig, const int (&aAnkle)[2], int aBody, float aCm)
{
    HeldFoot out;
    std::vector<std::array<float, 6>> plain; // both ankles without the lock
    for (const bool lock : {false, true})
    {
        if (!ResetBase(aRig))
            return {};
        motionhost::SetFootLock(lock);
        motionhost::SetOffsetRoot(true);
        motionhost::SetHoldPose(true);
        DriverOptionShipped();
        motiondriver::SetEnabled(true);
        motiondriver::SetOverlayInputs(0, 0, false, false);
        bs::SetArmed(true);
        bs::SetHeights(aBody == 0 ? aCm : 0.0f, aBody == 1 ? aCm : 0.0f);
        motionhost::FeedInput f;
        f.tppActive = f.haveAir = f.onGround = true;
        f.dt = kDt;
        f.psmBlock = mm::integ::kPsmWeaponKnown;
        size_t frame = 0;
        float v = 0.0f;
        for (const float speed : {1.9f, 3.8f, 8.0f})
            for (int turn = 0; turn < 8; ++turn)
                for (int i = 0; i < 264; ++i, ++frame)
                {
                    const bool moving = i < 84;
                    const float a = 45.0f * static_cast<float>(turn) * mm::integ::kDegToRad, stick = speed < 2.5f ? 0.5f : 1.0f;
                    v = moving ? std::fmin(speed, v + 5.0f * kDt) : std::fmax(0.0f, v - 22.0f * kDt);
                    f.locoState = moving && speed > 7.0f ? mm::integ::kLocoSprint : mm::integ::kLocoStand;
                    f.velWorld[0] = -std::sin(a) * v;
                    f.velWorld[1] = std::cos(a) * v;
                    f.move[0] = moving ? -std::sin(a) * stick : 0.0f;
                    f.move[1] = moving ? std::cos(a) * stick : 0.0f;
                    motiondriver::FeedAirFromInput(f);
                    motionhost::Feed(f);
                    std::array<float, 6> at{};
                    const bool ok = ReadPublished() && ModelPos(g_read, aRig, aAnkle[0], &at[0]) && ModelPos(g_read, aRig, aAnkle[1], &at[3]);
                    if (!lock)
                    {
                        at[0] = ok ? at[0] : 1e9f;
                        plain.push_back(at);
                        continue;
                    }
                    const std::string st = motionhost::Status();
                    out.statusCm = std::max({out.statusCm, std::atof(StatusField(st, "corrL=").c_str()), std::atof(StatusField(st, "corrR=").c_str())});
                    for (int side = 0; ok && plain[frame][0] < 1e8f && side < 2; ++side)
                    {
                        const float *p = &plain[frame][side * 3], *q = &at[side * 3];
                        out.drawnCm = std::max(out.drawnCm, 100.0 * bs::Applied() * std::hypot(q[0] - p[0], q[1] - p[1], q[2] - p[2]));
                    }
                }
    }
    return out;
}

// Climbs and vaults of the real clips past a box at one size: how deep the drawn body (points and flesh radii x the size) stays in the box
// after the obstacle contact, and how far a held hand is off its point.
struct AtObstacle
{
    int plans = 0, frames = 0, held = 0;
    double depthCm = 0, worstCm = 0, handCm = 0; // all points of a frame together (mean over the frames), one point at most, held hands at most
    std::string worstAt;                         // clip, frame, point and obstacle of worstCm
    double walkHandCm = 0;                       // the same for the walking climb onto a low edge, whose hands are off the edge in the clip
};
AtObstacle Obstacles(const Rig& aRig, const mm::motion::MotionDatabase& aDb, const mm::traversal::TraversalFile& aFile,
                     const mm::traversal::DecisionTable& aTable, double aSize, std::initializer_list<double> aSpeeds)
{
    namespace tr = mm::traversal;
    namespace tc = tr::contact;
    AtObstacle out;
    const int n = static_cast<int>(aDb.NumBones());
    const std::vector<int32_t> parents(aRig.parents.begin(), aRig.parents.end());
    const tc::Rig rig = tc::FindRig(n, parents.data(), 2, [&](int b) { return aDb.BoneName(static_cast<uint32_t>(b)); });
    std::vector<size_t> from(static_cast<size_t>(n), 0);
    for (int b = 0; b < n; ++b)
        for (size_t k = 0; k < aFile.poseBones.size(); ++k)
            if (aFile.poseBones[k] == aDb.BoneName(static_cast<uint32_t>(b)))
                from[static_cast<size_t>(b)] = k;
    if (!rig.ok)
        return out;
    std::vector<BoneTransform> scratch(static_cast<size_t>(n)), pose(static_cast<size_t>(n));
    double sum = 0;
    for (const bool climb : {false, true})
        for (const double h : {0.6, 0.8, 0.95, 1.1, 1.3, 1.6, 2.0, 2.4})
            for (const double depth : {0.1, 0.3, 0.55})
                for (const double speed : aSpeeds)
                    for (const double dist : {0.5, 0.8, 1.1})
                        for (const uint8_t foot : {uint8_t(1), uint8_t(2)})
                    {
                        if (climb ? depth != 0.3 : h > 1.2)
                            continue;
                        tr::v2::GameObstacle o;
                        o.action = climb ? tr::v2::GameAction::Climb : tr::v2::GameAction::Vault;
                        o.topExtent = climb ? 1.5 : depth;
                        o.topPoint = {0.0, dist, h};
                        o.collisionNormal = {0, -1, 0};
                        o.obstacleEnd = {0.0, dist + o.topExtent, h};
                        o.behindPoint = {0.0, dist + o.topExtent + 0.3, climb ? h : 0.0};
                        o.inputDirection = {0, 1, 0};
                        o.hasHands = climb;
                        o.leftHand = {-0.22, dist, h};
                        o.rightHand = {0.22, dist, h};
                        tr::v2::CapsuleState c;
                        c.speed = speed;
                        c.leadFoot = foot;
                        tr::v2::Config cfg;
                        cfg.leadFootRow = true;
                        cfg.bodyScale = aSize;
                        const tr::v2::Plan plan = tr::v2::PlanTraversal(aTable, aFile, o, c, tr::v2::GameTweaks{}, cfg);
                        if (plan.result != tr::v2::StartResult::Ok || !plan.montage->HasPose())
                            continue;
                        const tr::TravMontage& m = *plan.montage;
                        const auto clip = [&](int f, BoneTransform* to) {
                            for (int b = 0; b < n; ++b)
                            {
                                const float* x = &m.pose[(static_cast<size_t>(f) * aFile.poseBones.size() + from[static_cast<size_t>(b)]) * 7];
                                to[b].p = {x[0], x[1], x[2]};
                                to[b].q = {x[3], x[4], x[5], x[6]};
                            }
                        };
                        const tc::Track track = tc::Build(plan, o, 0.0, rig, scratch.data(), clip);
                        if (!track.valid)
                            continue;
                        ++out.plans;
                        double& handCm = m.name.find("_Mantle_1_0_walk_") != std::string::npos ? out.walkHandCm : out.handCm;
                        tc::HandState hands;
                        for (int f = track.first; f <= track.last; ++f, ++out.frames)
                        {
                            const tr::RootKey& r = plan.warped[static_cast<size_t>(f)];
                            const tc::Space space{r.pos, r.yaw, aSize};
                            clip(f, pose.data());
                            const tc::Applied a = tc::Apply(track, rig, pose.data(), space, f / m.fps, {true, true}, hands, 1.0 / m.fps);
                            for (const tc::BodyPoint& bp : tc::kBodyPoints)
                            {
                                const double d = 100.0 * tc::Penetration(track.box, tc::PointWorld(rig, pose.data(), space, bp), bp.radius * aSize);
                                sum += d;
                                if (d > out.worstCm)
                                {
                                    char at[160];
                                    std::snprintf(at, sizeof at, "%s frame %d of %d..%d, %s, height %.2f, depth %.2f, %.1f m/s, %.1f m before it", m.name.c_str(), f, track.first, track.last,
                                                  bp.name, h, depth, speed, dist);
                                    out.worstCm = d, out.worstAt = at;
                                }
                            }
                            for (int side = 0; side < 2; ++side)
                                if (a.arm[side].weight > 0.999)
                                {
                                    const tr::V3 at = tc::ToWorld(space, track.hand[side].atWrist ? tc::ModelOf(rig, pose.data(), rig.id[side ? tc::kRHand : tc::kLHand]).p
                                                                                                  : tc::detail::Palm(rig, pose.data(), side));
                                    handCm = std::max(handCm, 100.0 * tr::Len(at - track.hand[side].target));
                                    ++out.held;
                                }
                        }
                    }
    out.depthCm = sum / std::max(out.frames, 1);
    return out;
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::puts("usage BodyHeightHostTest <driver-data> <basedb> [woman|man]");
        return 2;
    }
    const std::string bodyName = argc > 3 ? argv[3] : "woman";
    const int body = bodyName == "man" ? 1 : 0;
    Rig rig;
    std::unique_ptr<mm::motion::MotionDatabase> db;
    if (!RigFromDb(DataPaths(argv[1], bodyName.c_str()).files.db, rig, &db))
        return 3;
    int toe[2] = {-1, -1};
    for (uint32_t b = 0; b < db->NumBones(); ++b)
        toe[0] = db->BoneName(b) == "LeftToeBase" ? int(b) : toe[0], toe[1] = db->BoneName(b) == "RightToeBase" ? int(b) : toe[1];
    g_baseDb = std::wstring(argv[2], argv[2] + std::strlen(argv[2]));
    motiondriver::SetPathsOverride(body, DataPaths(argv[1], bodyName.c_str()));
    motiondriver::SetRigBody(body);
    motiondriver::SetOverlayInputs(0, 0, false, false);
    const motionhost::MotionHooks hooks{&WStep, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &WFrame, &motiondriver::OwnsTraversal};
    motionhost::SetMotionHooks(&hooks);
    Check(ResetBase(rig), "real host initialized");
    motiondriver::SetEnabled(true);
    motiondriver::Step({}, 0, kDt);
    motiondriver::WaitLoader();
    Check(toe[0] >= 0 && toe[1] >= 0 && mm::integ::KnownBody() == body, "fixture: toes and the known body");
    Run(rig, *db, toe, {"warm-up", 1.9f, 0.0f, 0.5f, false}, body, 0.0f, 0.0f); // the first run after the load starts from another history

    const Case cases[] = {{"walk", 1.9f, 0.0f, 0.5f, false}, {"jog", 3.5f, 0.0f, 1.0f, false}, {"sprint", 6.5f, 0.0f, 1.0f, false},
                          {"aimed walk to the side", 1.9f, 90.0f, 0.5f, true}};
    for (const Case& c : cases)
    {
        const Out base = Run(rig, *db, toe, c, body, 0.0f, 0.0f);
        bs::SetArmed(false);
        const Out again = Run(rig, *db, toe, c, body, 0.0f, 0.0f);
        const Out without = Run(rig, *db, toe, c, body, 0.0f, 0.0f, false);
        const Out tall = Run(rig, *db, toe, c, body, 10.0f, 0.0f);
        const float sTall = bs::Applied();
        const Out small = Run(rig, *db, toe, c, body, -10.0f, 0.0f);
        const float sSmall = bs::Applied();
        const Out control = Run(rig, *db, toe, c, body, 0.0f, sTall);
        const auto per = [](const Out& o) { return o.travelM > 0 ? o.slideCm / o.travelM : 1e9; };
        char d[256];
        std::snprintf(d, sizeof d, "slide cm per m: -10 cm %.2f, 0 %.2f, +10 cm %.2f (conversions off %.2f); play rate %.3f %.3f %.3f; factors %.4f %.4f",
                      per(small), per(base), per(tall), per(control), small.rate, base.rate, tall.rate, sSmall, sTall);
        const std::string n = std::string(c.name) + ": ";
        std::printf("INFO %s %s%s\n", bodyName.c_str(), n.c_str(), d);
        std::printf("INFO   pick %s\n", StatusField(motiondriver::Status(), "pick=clip:").c_str());
        std::printf("INFO   poses at the game's height: %016llx\n", static_cast<unsigned long long>(base.hash));
        Check(base.ok && tall.ok && small.ok && control.ok, n + "fixture: planted feet measured", d);
        Check(base.hash == again.hash, n + "0 cm publishes the same poses every time");
        Check(base.hash == without.hash, n + "the game's height publishes the poses of a run without the feature");
        Check(std::fabs(sTall - bs::FactorOf(body, 10.0f)) < 1e-6f && std::fabs(sSmall - bs::FactorOf(body, -10.0f)) < 1e-6f, n + "the factor is the slider's", d);
        Check(per(tall) <= per(base) + 0.5 && per(small) <= per(base) + 0.5, n + "the drawn planted foot holds at both ends", d);
        Check(per(control) >= per(tall) + 0.3, n + "control: without the conversions the same measure finds the slide", d);
        for (int k = 0; k < 3; ++k)
        {
            const float cm = kSliderCm[body][k];
            const Out at = Run(rig, *db, toe, c, body, cm, 0.0f);
            std::snprintf(d, sizeof d, "slider %+d (%+.1f cm): slide cm per m %.2f (game's height %.2f), play rate %.3f, factor %.4f", 10 * (k - 1), cm, per(at), per(base),
                          at.rate, bs::Applied());
            std::printf("INFO %s %s%s\n", bodyName.c_str(), n.c_str(), d);
            Check(at.ok && std::fabs(bs::Applied() - (1.0f + cm / (body ? 180.8f : 180.0f))) < 1e-6f, n + "the slider's height is the drawn one", d);
            Check(per(at) <= per(base) + 0.5, n + "the drawn planted foot holds at the slider's height", d);
        }
    }
    // a held foot in starts and stops: at most 30 cm (FirmFeetConfig::limit) from its pose on the screen at every height
    for (const float cm : {0.0f, kSliderCm[body][0], kSliderCm[body][1], kSliderCm[body][2]})
    {
        int ankle[2] = {-1, -1};
        for (uint32_t b = 0; b < db->NumBones(); ++b)
            ankle[0] = db->BoneName(b) == "LeftFoot" ? int(b) : ankle[0], ankle[1] = db->BoneName(b) == "RightFoot" ? int(b) : ankle[1];
        const HeldFoot most = HoldInStops(rig, ankle, body, cm);
        char d[160];
        std::snprintf(d, sizeof d, "%+.1f cm: %.2f cm off its pose at most, status %.1f", cm, most.drawnCm, most.statusCm);
        std::printf("INFO %s held foot in starts and stops, %s\n", bodyName.c_str(), d);
        Check(most.drawnCm > 29.0 && most.drawnCm <= 30.05, "a held foot is at most 30 cm from its pose on the screen", d);
        Check(std::fabs(most.statusCm - most.drawnCm) <= 0.1, "the status gives the correction of the foot as it is drawn", d);
    }
    // the slider moved during a walk: from its zero to the top, and from the top all the way down
    for (const auto& [from, to] : {std::pair{1, 2}, {2, 0}})
    {
        const float a = kSliderCm[body][from], b = kSliderCm[body][to];
        const Out before = Run(rig, *db, toe, cases[0], body, a, 0.0f), after = Run(rig, *db, toe, cases[0], body, b, 0.0f);
        const Out moved = Run(rig, *db, toe, cases[0], body, a, 0.0f, true, &b);
        const auto per = [](const Out& o) { return o.travelM > 0 ? o.slideCm / o.travelM : 1e9; };
        const double still = std::max(before.boneStepCm, after.boneStepCm), grows = 100.0 * bs::kSizePerSecond * kDt * 2.0; // of a point 2 m up
        char d[240];
        std::snprintf(d, sizeof d, "%+.1f -> %+.1f cm: factor %.4f, at most %.5f a frame; a joint moves %.2f cm a frame at most (steady heights %.2f); slide cm per m %.2f (%.2f, %.2f)",
                      a, b, bs::Applied(), moved.factorStep, moved.boneStepCm, still, per(moved), per(before), per(after));
        std::printf("INFO %s height changed while walking, %s\n", bodyName.c_str(), d);
        Check(moved.ok && std::fabs(bs::Applied() - bs::FactorOf(body, b)) < 1e-6f && moved.factorStep > 0.0, "a height changed while walking is reached", d);
        Check(moved.factorStep <= bs::kSizePerSecond * kDt + 1e-6 && moved.boneStepCm <= still + grows, "a height changed while walking: no jump of the size or of a joint", d);
        Check(per(moved) <= std::max(per(before), per(after)) + 0.5, "a height changed while walking: the drawn planted foot holds", d);
    }
    {
        std::string json, err;
        mm::traversal::DecisionTable table;
        mm::traversal::TraversalFile file;
        std::ifstream in(DataPaths(argv[1], bodyName.c_str()).traversalTable, std::ios::binary);
        json.assign(std::istreambuf_iterator<char>(in), {});
        Check(table.Load(json, err) && mm::traversal::LoadTraversalFile(DataPaths(argv[1], bodyName.c_str()).traversal, file, err), "fixture: traversal clips", err);
        const auto all = [&](double aSize) { return Obstacles(rig, *db, file, table, aSize, {0.0, 3.5, 6.5}); };
        const auto walk = [&](double aSize) { return Obstacles(rig, *db, file, table, aSize, {2.0}); };
        const AtObstacle game = all(1.0), gameWalk = walk(1.0);
        for (const float cm : kSliderCm[body])
        {
            const double size = bs::FactorOf(body, cm);
            const AtObstacle at = all(size), slow = walk(size);
            char d[320];
            std::snprintf(d, sizeof d, "%+.1f cm: %d plans, mean depth in the obstacle %.2f cm a frame (game's height %.2f), one point %.1f (%.1f); held hands %.2f cm off at most (%.2f)", cm,
                          at.plans, at.depthCm, game.depthCm, at.worstCm, game.worstCm, at.handCm, game.handCm);
            std::printf("INFO %s climbs and vaults at %s\nINFO   deepest point: %s\n", bodyName.c_str(), d, at.worstAt.c_str());
            Check(at.plans == game.plans && at.plans > 100 && at.held > 100, "climbs and vaults: every plan of the game's height starts at the slider's", d);
            Check(at.depthCm <= game.depthCm, "climbs and vaults: the drawn body is on the mean no deeper in the obstacle", d);
            Check(at.worstCm <= game.worstCm + 5.0, "climbs and vaults: no point of the drawn body is much deeper in the obstacle (5 cm)", d);
            Check(at.handCm <= 5.0, "climbs and vaults: the held hands are on the edge (<= 5 cm)", d);
            // The walking climb onto a low edge holds its hands off the edge at the game's height too. A walk starts it, and near the top of the
            // man's slider a run as well, where the running climb goes past the planner's step limit (Config::maxStepRunM).
            const double off = std::max(at.walkHandCm, slow.walkHandCm);
            std::snprintf(d, sizeof d, "%+.1f cm: %d plans, mean depth in the obstacle %.2f cm a frame (game's height %.2f), one point %.1f (%.1f); hands of the walking climb %.2f cm off at most (%.2f), from a run %.2f",
                          cm, slow.plans, slow.depthCm, gameWalk.depthCm, slow.worstCm, gameWalk.worstCm, off, gameWalk.walkHandCm, at.walkHandCm);
            std::printf("INFO %s climbs and vaults from a walk at %s\n", bodyName.c_str(), d);
            Check(slow.plans == gameWalk.plans && slow.plans > 100 && gameWalk.walkHandCm > 0.0, "climbs and vaults from a walk: every plan of the game's height starts at the slider's", d);
            Check(slow.worstCm <= game.worstCm && slow.handCm <= 5.0, "climbs and vaults from a walk: no point deeper than in the others, the held hands on the edge (<= 5 cm)", d);
            Check(off <= gameWalk.walkHandCm + 2.0, "the walking climb: the hands are hardly further off the edge than at the game's height (2 cm)", d);
        }
    }
    // states with the game's size
    {
        Run(rig, *db, toe, cases[0], body, 10.0f, 0.0f);
        motionhost::FeedInput f;
        f.tppActive = true;
        f.locoState = mm::integ::kLocoStand;
        f.haveAir = f.onGround = true;
        f.dt = kDt;
        f.psmBlock = mm::integ::kPsmWeaponKnown;
        motionhost::Feed(f);
        const float before = bs::Applied();
        f.psmBlock |= mm::integ::kPsmVehicle;
        float prev = before, jump = 0;
        for (int i = 0; i < 40; ++i)
        {
            motionhost::Feed(f);
            jump = std::fmax(jump, std::fabs(bs::Applied() - prev));
            prev = bs::Applied();
        }
        Check(before > 1.05f && prev == 1.0f && jump < 0.005f, "a vehicle leads to the game's size without a jump");
        // from the top of the slider: the same time and the same eased way
        f.psmBlock &= ~uint32_t(mm::integ::kPsmVehicle);
        bs::SetHeights(kSliderCm[0][2], kSliderCm[1][2]);
        for (int i = 0; i < 120; ++i)
            motionhost::Feed(f);
        const float top = prev = bs::Applied();
        f.psmBlock |= mm::integ::kPsmVehicle;
        jump = 0;
        for (int i = 0; i < 40; ++i)
        {
            motionhost::Feed(f);
            jump = std::fmax(jump, std::fabs(bs::Applied() - prev));
            prev = bs::Applied();
        }
        Check(top > 1.09f && prev == 1.0f && jump <= 1.5f * (top - 1.0f) * kDt / bs::kRestSeconds + 1e-5f, "... from the top of the slider too", std::to_string(jump));
        f.psmBlock &= ~uint32_t(mm::integ::kPsmVehicle);
        f.tppActive = false;
        motionhost::Feed(f);
        Check(bs::Applied() == 1.0f, "first person: the game's size");
    }
    // body shape and body length (src/BodyShapeRuntime.hpp) step with the height, in the same feeds; the base figure is off
    {
        namespace sh = utpp::bodyshaperuntime;
        mm::bodyfigure::g_own.store(false);
        const auto shape = [&](float aWidth, float aLength) {
            const mm::bodyshape::Sliders s{aWidth, 0.0f, 0.0f, aLength};
            sh::SetSliders(body == 0 ? s : mm::bodyshape::Sliders{}, body == 1 ? s : mm::bodyshape::Sliders{});
        };
        const Out base = Run(rig, *db, toe, cases[0], body, 10.0f, 0.0f);
        const float height = bs::Applied();
        sh::g_usable.store(true);
        shape(0.0f, 0.0f);
        const Out still = Run(rig, *db, toe, cases[0], body, 10.0f, 0.0f);
        Check(still.hash == base.hash && bs::Applied() == height && !sh::Active(), "body shape at 0: the poses and the factor of before");
        shape(-6.0f, 0.0f);
        const Out slim = Run(rig, *db, toe, cases[0], body, 10.0f, 0.0f);
        Check(slim.hash == base.hash && bs::Applied() == height && sh::Active(), "body width: the poses and the factor stay, the stage is on");
        shape(0.0f, 3.0f);
        const Out longer = Run(rig, *db, toe, cases[0], body, 10.0f, 0.0f);
        const auto per = [](const Out& o) { return o.travelM > 0 ? o.slideCm / o.travelM : 1e9; };
        char d[160];
        std::snprintf(d, sizeof d, "factor %.4f -> %.4f, slide cm per m %.2f -> %.2f", height, bs::Applied(), per(base), per(longer));
        std::printf("INFO %s body length %s\n", bodyName.c_str(), d);
        Check(std::fabs(bs::Applied() - height * 1.03f) < 1e-6f && bs::g_heightOnly.load() == height, "body length is a part of the factor", d);
        Check(longer.ok && per(longer) <= per(base) + 0.5, "the drawn planted foot holds with the body length", d);
        motionhost::FeedInput f;
        f.tppActive = true;
        f.locoState = mm::integ::kLocoStand;
        f.haveAir = f.onGround = true;
        f.dt = kDt;
        f.psmBlock = mm::integ::kPsmWeaponKnown;
        // every published state: width x length and the Root factor come from one step
        double apart = 0;
        const auto feed = [&](int aFeeds) {
            for (int i = 0; i < aFeeds; ++i)
            {
                motionhost::Feed(f);
                if (!sh::Active())
                    continue;
                sh::State s;
                sh::g_state.Read(s);
                apart = std::fmax(apart, std::fabs(double(s.factors.width) * s.factors.length - 1.0));
                apart = std::fmax(apart, std::fabs(double(s.root) - double(bs::Applied())));
            }
        };
        feed(5);
        f.psmBlock |= mm::integ::kPsmVehicle;
        feed(12);
        const bool onTheWay = sh::Active() && bs::Applied() > 1.0f;
        feed(20);
        Check(onTheWay && !sh::Active() && bs::Applied() == 1.0f, "a vehicle leads to the game's shape on the height's way");
        f.psmBlock &= ~uint32_t(mm::integ::kPsmVehicle);
        feed(40);
        Check(sh::Active() && std::fabs(bs::Applied() - height * 1.03f) < 1e-6f, "... and back");
        f.tppActive = false;
        feed(1);
        Check(!sh::Active() && bs::Applied() == 1.0f, "first person: the game's shape at once");
        f.tppActive = true;
        feed(3);
        Check(apart < 1e-6, "length, width and Root factor are of one step in every feed", std::to_string(apart));
        sh::g_usable.store(false); // a rig that does not fit
        feed(1);
        Check(!sh::Active() && bs::Applied() == height, "no usable rig: the height without the length");
        // at height 0 a mount without another feed still counts as a fresh step until the shape is gone
        sh::g_usable.store(true);
        bs::SetHeights(0.0f, 0.0f);
        shape(-6.0f, 0.0f);
        feed(60);
        motionhost::MountEvent(true);
        const int64_t before = bs::g_stepTicks.load();
        int stamped = 0;
        for (int i = 0; i < 120 && sh::Active(); ++i)
        {
            Sleep(10);
            motionhost::Tick();
            stamped += bs::g_stepTicks.load() != before;
        }
        Check(!sh::Active() && stamped > 5, "a mount without another feed: a smooth way at height 0 too", std::to_string(stamped));
        motionhost::OnDisarmed();
        Check(!sh::Active(), "a disarm ends the shape");
        shape(0.0f, 0.0f);
        sh::g_usable.store(false);
        bs::SetArmed(true);
    }
    // the base figure (sliders at 0, natural proportions on) through the same feeds
    {
        namespace sh = utpp::bodyshaperuntime;
        namespace bsh = mm::bodyshape;
        // the natural proportions also turn the clavicles in the pose, so the run without the shape has them on, too
        mm::bodyfigure::g_own.store(true);
        const Out base = Run(rig, *db, toe, cases[0], body, 10.0f, 0.0f);
        const float height = bs::Applied();
        const bool sleeps = !sh::Active();
        const bsh::Factors want = bsh::FactorsOf(bsh::kBaseFigure, 1.0f);
        const auto drawn = [&] {
            sh::State s;
            sh::g_state.Read(s);
            return sh::Active() && s.body == body && s.root == bs::Applied() && std::memcmp(&s.factors, &want, sizeof want) == 0;
        };
        sh::g_usable.store(true);
        const Out figure = Run(rig, *db, toe, cases[0], body, 10.0f, 0.0f);
        Check(figure.ok && drawn() && bs::Applied() == height, "base figure: on with every slider at 0, the height factor stays");
        Check(sleeps && figure.hash == base.hash && figure.slideCm == base.slideCm, "base figure: the published poses and the planted foot are the ones of before");
        const bsh::Sliders game{-bsh::kBaseFigure.width, -bsh::kBaseFigure.depth, -bsh::kBaseFigure.waist, 0.0f};
        sh::SetSliders(game, game);
        const Out as = Run(rig, *db, toe, cases[0], body, 10.0f, 0.0f);
        Check(as.hash == base.hash && bs::Applied() == height && !sh::Active(), "base figure: sliders at +6, +6, +8 are the game's body, the stage sleeps");
        sh::SetSliders({}, {});
        // the first feeds of a session, the body reported only after the view: no frame between the two shapes
        ResetBase(rig);
        mm::integ::SetKnownBody(-1);
        bs::SetArmed(true);
        motionhost::FeedInput f;
        f.tppActive = true;
        f.locoState = mm::integ::kLocoStand;
        f.haveAir = f.onGround = true;
        f.dt = kDt;
        f.psmBlock = mm::integ::kPsmWeaponKnown;
        bool game1 = true, full = true;
        for (int i = 0; i < 10; ++i)
            motionhost::Feed(f), game1 = game1 && !sh::Active();
        mm::integ::SetKnownBody(body);
        for (int i = 0; i < 10; ++i)
            motionhost::Feed(f), full = full && drawn();
        Check(game1 && full, "base figure: the first feed with a known body has the final width");
        f.tppActive = false;
        motionhost::Feed(f);
        const bool closed = !sh::Active();
        f.tppActive = true;
        motionhost::Feed(f);
        Check(closed && drawn(), "base figure: first person and back, the final width at once");
        mm::bodyfigure::g_own.store(false);
        motionhost::Feed(f);
        const bool onTheWay = sh::Active() && !drawn();
        for (int i = 0; i < 20; ++i)
            motionhost::Feed(f);
        Check(onTheWay && !sh::Active(), "base figure: switched off it eases to the game's body");
        motionhost::OnDisarmed();
        sh::g_usable.store(false);
        bs::SetArmed(true);
    }
    // a long gun at the shoulder: the driver poses the stock for the shoulder that the shape will draw
    {
        namespace sh = utpp::bodyshaperuntime;
        namespace bsh = mm::bodyshape;
        namespace sg = mm::sgrip;
        mm::ov::Skeleton sk;
        mm::gik::Rig arms;
        sk.n = static_cast<int>(db->NumBones());
        for (int b = 0; b < sk.n; ++b)
        {
            sk.parent[b] = static_cast<int16_t>(rig.parents[static_cast<size_t>(b)]);
            const auto name = db->BoneName(static_cast<uint32_t>(b));
            for (const auto& [bone, at] : {std::pair{"LeftArm", &arms.left.upper}, {"LeftForeArm", &arms.left.lower}, {"LeftHand", &arms.left.hand}, {"RightArm", &arms.right.upper},
                                           {"RightForeArm", &arms.right.lower}, {"RightHand", &arms.right.hand}, {"WeaponLeft", &arms.weaponLeft}, {"WeaponRight", &arms.weaponRight}})
                if (name == bone)
                    *at = b;
        }
        constexpr int kProfile = 18; // a long gun with a measured stock
        motiondriver::SetRecoilProfile(900, kProfile);
        const auto gap = [&](const bsh::Sliders& aSliders, const bsh::Factors& aShape) { // stock to shoulder on the last published pose (cm)
            sh::SetSliders(aSliders, aSliders);
            if (!Run(rig, *db, toe, {"aimed stand", 0.0f, 0.0f, 0.0f, true, true}, body, 0.0f, 0.0f).ok || !ReadPublished())
                return 99.0f;
            mm::ov::Pose pose;
            pose.n = sk.n;
            for (int b = 0; b < sk.n; ++b)
            {
                const float* x = &g_read.pose[static_cast<size_t>(b) * 7];
                pose.b[b].t = {x[0], x[1], x[2]};
                pose.b[b].r = {x[3], x[4], x[5], x[6]};
            }
            return 100.0f * sg::StockGap(sk, pose, arms, arms.right.upper, body == 0 ? sg::kPocketWoman : sg::kPocketMan, *sg::Of(kProfile), aShape);
        };
        mm::bodyfigure::g_own.store(true);
        sh::g_usable.store(true);
        const bsh::Sliders narrow{bsh::kSliderRanges.width.min, bsh::kSliderRanges.depth.min, bsh::kSliderRanges.waist.min, 0.0f};
        const float base = gap({}, bsh::FactorsOf(bsh::kBaseFigure, 1.0f)), slim = gap(narrow, bsh::FactorsOf(bsh::Total(narrow, true), 1.0f));
        const bsh::Sliders full{bsh::kSliderRanges.width.max, bsh::kSliderRanges.depth.max, bsh::kSliderRanges.waist.max, 0.0f};
        // the aimed gun of the man keeps some room to his shoulder on purpose
        const float room = 100.0f * mm::clavangle::kStockAheadM[body == 0 ? 0 : 1];
        const float wide = gap(full, bsh::FactorsOf(bsh::Total(full, true), 1.0f)), missed = std::fmax(std::fabs(gap(full, {}) - room), std::fabs(gap(narrow, {}) - room));
        sh::g_usable.store(false); // the stage sleeps with the narrow shape as its last one
        const float plain = gap(narrow, {});
        char d[160];
        std::snprintf(d, sizeof d, "game's body %.2f cm, base figure %.2f, narrow end %.2f, wide end %.2f, wanted %.2f (against the shoulder before the shape %.2f off)", plain,
                      base, slim, wide, room, missed);
        std::printf("INFO %s stock on the drawn shoulder: %s\n", bodyName.c_str(), d);
        // the way to the drawn shoulder is a few millimetres only, so the limit is a fifth of the grip's own tolerance
        const auto held = [room](float aGap) { return std::fabs(aGap - room) <= 20.0f * sg::kStockGapTolerance; };
        Check(held(plain) && held(base) && held(slim) && held(wide) && missed > 40.0f * sg::kStockGapTolerance, "aiming a long gun: the stock is on the drawn shoulder with every shape", d);
        motiondriver::SetRecoilProfile(0, 0);
        mm::bodyfigure::g_own.store(false);
        sh::SetSliders({}, {});
        sh::g_usable.store(false);
    }
    // the ground feet gate while V runs down stairs (about 1 m/s down, on the ground) and in a jump, a fall and a lift
    {
        const auto open = [&](float aSpeed, float aVz, bool aGround, int aFeeds) {
            ResetBase(rig);
            motiondriver::SetEnabled(true);
            motionhost::SetGroundFeet(true);
            motionhost::FeedInput f;
            f.tppActive = true;
            f.locoState = mm::integ::kLocoStand;
            f.haveAir = f.onGround = true;
            f.dt = kDt;
            f.psmBlock = mm::integ::kPsmWeaponKnown;
            f.velWorld[1] = aSpeed;
            f.move[1] = aSpeed > 0.0f ? 1.0f : 0.0f;
            int n = 0;
            for (int i = 0; i < 60 + aFeeds; ++i)
            {
                if (i >= 60) // the sink speed of a flight swings around its mean
                    f.velWorld[2] = aVz * (1.0f + 0.3f * std::sin(static_cast<float>(i))), f.onGround = aGround;
                motiondriver::FeedAirFromInput(f);
                motionhost::Feed(f);
                n += i >= 60 && mm::groundfeet::rt::GateOpen();
            }
            motionhost::SetGroundFeet(false);
            return n;
        };
        const int level = open(3.5f, 0.0f, true, 60), stairs = open(3.5f, -1.0f, true, 60), sprint = open(6.5f, -2.0f, true, 60);
        const int rise = open(3.5f, 2.0f, true, 60), fall = open(3.5f, -2.0f, false, 60), lift = open(0.0f, -2.0f, true, 60),
                  deep = open(3.5f, -7.0f, true, 60);
        char d[200];
        std::snprintf(d, sizeof d, "open feeds of 60: level %d, stairs down at a run %d, at a sprint %d; rising %d, falling %d, lowered in place %d, 7 m/s down %d",
                      level, stairs, sprint, rise, fall, lift, deep);
        std::printf("INFO %s ground feet gate, %s\n", bodyName.c_str(), d);
        Check(level == 60 && stairs == 60 && sprint == 60, "running down stairs keeps the feet on the ground placement", d);
        Check(rise == 0 && fall == 0 && lift == 0 && deep == 0, "a jump, a fall and a lift end it", d);
    }
    // without feeds: the host's tick goes on (real clock)
    {
        const auto ticks = [](float aSeconds, bool aPermission, float& aJump) {
            float prev = bs::Applied(), left = aSeconds;
            aJump = 0;
            while (left > 0)
            {
                Sleep(10);
                if (aPermission)
                    g_hot.perspectiveWrite.Publish(true, QpcNow());
                motionhost::Tick();
                aJump = std::fmax(aJump, std::fabs(bs::Applied() - prev));
                prev = bs::Applied();
                left -= 0.01f;
            }
        };
        LARGE_INTEGER hz;
        QueryPerformanceFrequency(&hz);
        g_hot.perspectiveWriteMaxAge.store(hz.QuadPart / 2, std::memory_order_release);
        g_hot.perspectiveWrite.Reset();
        const float own = bs::FactorOf(body, 10.0f);
        motionhost::FeedInput f;
        f.tppActive = true;
        f.locoState = mm::integ::kLocoStand;
        f.haveAir = f.onGround = true;
        f.dt = kDt;
        f.psmBlock = mm::integ::kPsmWeaponKnown;
        float jump = 0;
        const auto start = [&](bool aFeeds) {
            ResetBase(rig);
            motiondriver::SetEnabled(true);
            bs::SetArmed(true);
            bs::SetHeights(body == 0 ? 10.0f : 0.0f, body == 1 ? 10.0f : 0.0f);
            for (int i = 0; aFeeds && i < 5; ++i)
                motionhost::Feed(f);
        };
        start(true);
        Check(std::fabs(bs::Applied() - own) < 1e-6f, "fixture: V's own size on foot");
        ticks(0.6f, true, jump);
        Check(std::fabs(bs::Applied() - own) < 1e-6f && jump == 0.0f, "a scene without feeds keeps V's height");
        motionhost::SetHoldPose(false);
        motionhost::SetEnabled(false);
        bs::SetHeights(0.0f, 0.0f);
        ticks(1.2f, true, jump);
        Check(bs::Applied() == 1.0f && jump < 0.03f, "the mod's animations switched off without another feed: the game's size", std::to_string(bs::Applied()));
        start(true);
        motionhost::MountEvent(true);
        ticks(1.2f, false, jump);
        Check(bs::Applied() == 1.0f && jump > 0.0f && jump < 0.03f, "a mount without another feed: a smooth way to the game's size", std::to_string(jump));
        // a scene takes the view: the last feed says third person, no other follows, the camera's permission is gone
        {
            namespace sh = utpp::bodyshaperuntime;
            namespace bf = mm::bodyfigure;
            bf::g_own.store(true);
            bf::g_meshReady.store(true);
            bf::SetFigure(-1.0f, -1.0f, 0.0f, 0.0f); // the man's figure has only the shoulder slider
            sh::g_usable.store(true);
            sh::SetSliders({}, {});
            start(true);
            g_hot.perspectiveWrite.Reset();
            ticks(0.3f, false, jump);
            const bool kept = bs::Applied() == own && sh::Active() && bf::g_active.load();
            motionhost::ThirdPersonEnded();
            Check(kept && bs::Applied() == 1.0f && !sh::Active() && !bf::g_active.load(), "a scene in first person without another feed: the game's size, shape and figure at once",
                  std::to_string(bs::Applied()));
            ticks(1.2f, false, jump);
            Check(jump == 0.0f && bs::Applied() == 1.0f && !sh::Active() && !bf::g_active.load(), "... for as long as the scene has the view");
            ticks(0.05f, true, jump);
            Check(bs::Applied() == own && sh::Active() && bf::g_active.load(), "third person after the scene: V's own size, shape and figure at once", std::to_string(bs::Applied()));
            start(true);
            motionhost::MountEvent(true);
            motionhost::ThirdPersonEnded();
            const float mounting = bs::Applied();
            ticks(1.2f, false, jump);
            Check(mounting == own && bs::Applied() == 1.0f && jump > 0.0f && jump < 0.03f, "the signal ends while V gets into a vehicle: the smooth way goes on", std::to_string(jump));
            bf::SetFigure(0.0f, 0.0f, 0.0f, 0.0f);
            bf::g_meshReady.store(false);
            bf::g_own.store(false);
            sh::g_usable.store(false);
        }
        start(false);
        motionhost::SetBootPose(1);
        ticks(0.3f, true, jump);
        const float shown = bs::Applied();
        motionhost::Feed(f);
        Check(std::fabs(shown - own) < 1e-6f && bs::Applied() == shown, "the load pose shows V's own size; the first feed changes nothing",
              std::to_string(shown));
        // the same with the base figure of the body shape: whatever the load pose shows has the final width
        {
            namespace sh = utpp::bodyshaperuntime;
            namespace bsh = mm::bodyshape;
            const bsh::Factors want = bsh::FactorsOf(bsh::kBaseFigure, 1.0f);
            const auto drawn = [&] {
                sh::State s;
                sh::g_state.Read(s);
                return sh::Active() && std::memcmp(&s.factors, &want, sizeof want) == 0;
            };
            motionhost::SetBootPose(0);
            start(false);
            mm::bodyfigure::g_own.store(true);
            sh::g_usable.store(true);
            const bool before = sh::Active();
            motionhost::SetBootPose(1);
            int full = 0, other = 0;
            for (int i = 0; i < 30; ++i)
            {
                Sleep(10);
                g_hot.perspectiveWrite.Publish(true, QpcNow());
                motionhost::Tick();
                if (sh::Active())
                    ++(drawn() ? full : other);
            }
            const bool held = drawn();
            motionhost::Feed(f);
            Check(!before && held && full > 5 && other == 0 && drawn(), "the load pose shows the base figure from its first frame on; the first feed changes nothing",
                  std::to_string(full) + " ticks, " + std::to_string(other) + " with another width");
            mm::bodyfigure::g_own.store(false);
            sh::g_usable.store(false);
        }
        start(true);
        motionhost::OnDisarmed();
        bs::SetHeights(0.0f, 0.0f);
        Check(bs::Applied() == 1.0f && bs::g_stepTicks.load() == 0, "a disarm forgets the size of the last player");
        motionhost::SetBootPose(0);
    }
    bs::SetArmed(false);
    bs::SetHeights(0.0f, 0.0f);
    std::printf("body height host: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

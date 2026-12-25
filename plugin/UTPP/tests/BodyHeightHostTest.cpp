// Body height (src/mm/BodyScale.hpp) through the real host and motion driver: V walks, jogs, sprints and strafes (aiming) on a steady stick at
// -10, 0 and +10 cm. The drawn planted foot (factor x published pose) must hold its place in the world at both ends about as well as at the
// game's height; at 0 cm the published poses are the ones of a run without the feature, bit for bit. Control: with the conversions off (the
// body drawn larger, the host told nothing) the same measure finds the slide. Vehicle and ragdoll feeds lead to the game's size.
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main
#include "../src/BodyShapeRuntime.hpp"
#include "../src/mm/BodyScale.hpp"
#include "../src/mm/GroundFeetRuntime.hpp"
#include "../src/mm/SupportGrip.hpp"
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
    uint64_t hash = 1469598103934665603ull;
};
constexpr float kDt = 1.0f / 60.0f;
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

Out Run(const Rig& aRig, const mm::motion::MotionDatabase& aDb, const int (&aToe)[2], const Case& c, int aBody, float aCm, float aDrawn)
{
    Out out;
    if (!ResetBase(aRig))
        return out;
    motionhost::SetOffsetRoot(true);
    motionhost::SetHoldPose(true);
    DriverOptionShipped();
    motiondriver::SetEnabled(true);
    bs::SetArmed(true);
    bs::SetHeights(aBody == 0 ? aCm : 0.0f, aBody == 1 ? aCm : 0.0f);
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
        motiondriver::FeedAirFromInput(f);
        g_log = {};
        motionhost::Feed(f);
        x += f.velWorld[0] * kDt;
        y += f.velWorld[1] * kDt;
        if (!ReadPublished() || !g_log.stepResult)
        {
            was[0] = was[1] = false;
            continue;
        }
        out.hash = (out.hash ^ SnapHash(g_read)) * 1099511628211ull;
        if (i < 240) // the steady part only
            continue;
        ++frames;
        out.travelM += v * kDt;
        const float s = aDrawn > 0.0f ? aDrawn : bs::Applied();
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
        Check(base.ok && tall.ok && small.ok && control.ok, n + "fixture: planted feet measured", d);
        Check(base.hash == again.hash, n + "0 cm publishes the same poses every time");
        Check(std::fabs(sTall - bs::FactorOf(body, 10.0f)) < 1e-6f && std::fabs(sSmall - bs::FactorOf(body, -10.0f)) < 1e-6f, n + "the factor is the slider's", d);
        Check(per(tall) <= per(base) + 0.5 && per(small) <= per(base) + 0.5, n + "the drawn planted foot holds at both ends", d);
        Check(per(control) >= per(tall) + 0.3, n + "control: without the conversions the same measure finds the slide", d);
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
        const float wide = gap(full, bsh::FactorsOf(bsh::Total(full, true), 1.0f)), missed = std::fmax(std::fabs(gap(full, {})), std::fabs(gap(narrow, {})));
        sh::g_usable.store(false); // the stage sleeps with the narrow shape as its last one
        const float plain = gap(narrow, {});
        char d[160];
        std::snprintf(d, sizeof d, "game's body %.2f cm, base figure %.2f, narrow end %.2f, wide end %.2f (against the shoulder before the shape %.2f)", plain, base, slim,
                      wide, missed);
        std::printf("INFO %s stock on the drawn shoulder: %s\n", bodyName.c_str(), d);
        // the way to the drawn shoulder is a few millimetres only, so the limit is a fifth of the grip's own tolerance
        const auto held = [](float aGap) { return std::fabs(aGap) <= 20.0f * sg::kStockGapTolerance; };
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

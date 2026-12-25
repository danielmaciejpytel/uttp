// The figure (src/mm/BodyFigure.hpp) through the real motion host: which state of the feed, the length stage and the mod gives which shares, for
// both bodies. The pose thread reads nothing else. The jump out of a vehicle also with the body height and the body shape.
// usage: BodyFigureHostTest <driver data> <host database> woman|man
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main
#include "../src/BodyLengthsRuntime.hpp"
#include "../src/BodyShapeRuntime.hpp"
#include "../src/mm/BodyFigure.hpp"
#include "../src/ragdoll/RagdollEpisode.hpp"
#include "BodyHeightSliders.hpp"

int main(int argc, char** argv)
{
    namespace bf = utpp::mm::bodyfigure;
    namespace lr = utpp::bodylengthsruntime;
    namespace bsh = utpp::mm::bodyshape;
    if (argc < 4)
        return 2;
    const std::string bodyName = argv[3];
    const int body = bodyName == "man" ? 1 : 0;
    Rig rig;
    std::unique_ptr<mm::motion::MotionDatabase> db;
    if (!RigFromDb(DataPaths(argv[1], bodyName.c_str()).files.db, rig, &db))
        return 3;
    g_baseDb = std::wstring(argv[2], argv[2] + std::strlen(argv[2]));
    motiondriver::SetPathsOverride(body, DataPaths(argv[1], bodyName.c_str()));
    motiondriver::SetRigBody(body);
    const motionhost::MotionHooks hooks{&WStep, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &WFrame, &motiondriver::OwnsTraversal};
    motionhost::SetMotionHooks(&hooks);
    Check(ResetBase(rig), "real host initialized");
    motiondriver::SetEnabled(true);
    motiondriver::Step({}, 0, 1.f / 60.f);
    motiondriver::WaitLoader();
    bf::g_own.store(true), bf::g_meshReady.store(true);
    bf::SetFigure(0.f, -2.f, 0.f, 0.f); // the man has only the shoulder slider
    ResetBase(rig);
    motiondriver::SetEnabled(true);
    motionhost::FeedInput f;
    f.tppActive = f.haveAir = f.onGround = true;
    f.locoState = mm::integ::kLocoStand;
    f.dt = 1.f / 60.f;
    f.psmBlock = mm::integ::kPsmWeaponKnown;
    const auto feed = [&](int aFeeds) {
        while (aFeeds-- > 0)
            motionhost::Feed(f);
    };
    const auto is = [&](float aArm, float aTrunk) {
        bf::Shares s;
        return bf::g_active.load() && bf::g_shares.Read(s) && s.body == body && s.arm == (body ? 0.f : aArm) && s.trunk == aTrunk;
    };
    feed(3);
    Check(is(1, 1) && bf::g_ownShare.load() == 1.f, "on foot: all shares");
    f.psmBlock |= mm::integ::kPsmVehicle;
    feed(40);
    Check(body ? !bf::g_active.load() : is(1, 0), "a vehicle: the trunk rests, the arms stay");
    f.psmBlock &= ~uint32_t(mm::integ::kPsmVehicle);
    feed(40);
    Check(is(1, 1), "... and back");
    utpp::ragdoll::g_getUpOwns.store(true);
    feed(4);
    Check(!bf::g_active.load(), "the get-up takes the body at once");
    utpp::ragdoll::g_getUpOwns.store(false);
    feed(60);
    Check(is(1, 1), "... and back");
    f.tppActive = false;
    feed(1);
    Check(!bf::g_active.load(), "first person: nothing to do at once");
    f.tppActive = true;
    feed(1);
    Check(is(1, 1), "third person: at once");
    lr::g_off.store(lr::OffReason::Lengths);
    feed(40);
    Check(body ? is(1, 1) : !bf::g_active.load() && bf::g_ownShare.load() == 0.f, "the length stage is off: the older figure (the man keeps his)");
    lr::g_off.store(lr::OffReason::None);
    feed(40);
    Check(is(1, 1), "... and back");
    motionhost::SetEnabled(false);
    for (int i = 0; i < 60; ++i)
    {
        Sleep(10);
        g_hot.perspectiveWrite.Publish(true, QpcNow());
        motionhost::Tick();
        feed(1);
    }
    Check(!bf::g_active.load(), "the mod's animations are off: nothing to do");
    ResetBase(rig);
    motiondriver::SetEnabled(true);
    feed(40);
    Check(is(1, 1), "fixture: on again");
    motionhost::OnDisarmed();
    Check(!bf::g_active.load() && bf::g_ownShare.load() == 0.f, "a disarm forgets the figure");
    // The jump out of a vehicle: its state outlives the unmount by more than half of the flight. Size, width and shares come back while the
    // mod's pose takes over after the launch, and nothing changes any more while V falls and lands.
    {
        namespace bs = utpp::mm::bodyscale;
        namespace sh = utpp::bodyshaperuntime;
        struct Seen
        {
            float size = 1, width = 1, trunk = 0;
            bool operator==(const Seen&) const = default;
        };
        const auto seen = [&] {
            Seen s{bs::Applied()};
            sh::State shape;
            if (sh::Active() && sh::g_state.Read(shape))
                s.width = shape.factors.width;
            bf::Shares shares;
            if (bf::g_active.load() && bf::g_shares.Read(shares))
                s.trunk = shares.trunk;
            return s;
        };
        ResetBase(rig);
        motiondriver::SetEnabled(true);
        sh::g_usable.store(true);
        sh::SetSliders({}, {});
        bs::SetHeights(utpp::heightsliders::kSentCm[0][1], utpp::heightsliders::kSentCm[1][1]);
        bs::SetArmed(true);
        const Seen own{bs::SizeOf(body), bsh::FactorsOf(bsh::kBaseFigure, 1.f).width, 1};
        f.dt = 1.f / 60.f;
        const int ride = 120, launch = ride + 3, back = launch + 30, stateEnds = launch + 46, land = launch + 85;
        float z = 0, vz = 9.7f, jump = 0, weight = 0;
        Seen riding, now, last;
        int changes = 0;
        for (int i = 0; i < land + 90; ++i)
        {
            const bool air = i >= launch && i < land;
            f.psmBlock = mm::integ::kPsmWeaponKnown | (i < stateEnds ? mm::integ::kPsmVehicle : 0u) | (i < ride ? mm::integ::kPsmWorkspot : 0u);
            f.locoState = i < stateEnds ? 0 : mm::integ::kLocoStand;
            z = air ? z + vz * f.dt : 0;
            f.velWorld[2] = air ? vz : 0.f;
            f.onGround = !air;
            f.distToGround = f.capsulePos[2] = z;
            f.haveExtra = true;
            motiondriver::FeedAirFromInput(f);
            motionhost::Feed(f);
            now = seen();
            jump = i ? std::max(jump, std::fabs(now.size - last.size)) : 0;
            if (i == launch - 1)
                riding = now;
            if (i == back)
                weight = ReadPublished() ? g_read.weight : 0;
            changes += i > back && !(now == last);
            if (i == back)
                Check(weight == 1.f && now == own, "half a second after the jump out of a vehicle: the mod's pose with V's own size and figure",
                      "size " + std::to_string(now.size) + ", width " + std::to_string(now.width) + ", trunk " + std::to_string(now.trunk));
            last = now;
            vz -= air ? 15.8f * f.dt : 0;
        }
        Check(riding == Seen{}, "fixture: the ride has the game's size and figure");
        Check(changes == 0 && now == own && jump < 0.005f, "... and they stay through the fall and the landing, without a hop", std::to_string(changes) + " feeds with a change, largest step " + std::to_string(jump));
        f.psmBlock |= mm::integ::kPsmVehicle | mm::integ::kPsmWorkspot;
        feed(40);
        Check(seen() == Seen{}, "the next ride has the game's size and figure again");
        bs::SetArmed(false);
    }
    std::printf("body figure host: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

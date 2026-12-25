// The arms when something else takes them over. Two tests, one per way of building the file:
//   - with UTPP_MOTION_DRIVER_TEST_TRAV, on the real host and driver: the motion driver is switched off while a hand is on an obstacle, and the
//     weight of that hand in the published pose eases out with the bones, by no more than one step of the blend a picture;
//   - else in the real evaluator: the elbow under a lowered long gun (man) goes out only while the hand is on the gun; in a reload it stays
//     where the animation has it, and it goes there and back with the fade of the reload, not in one picture.
#if defined(UTPP_MOTION_DRIVER_TEST_TRAV)
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main

namespace
{
motionhost::FeedInput Standing(uint32_t aPsm = 0)
{
    motionhost::FeedInput f;
    f.tppActive = true;
    f.locoState = mm::integ::kLocoStand;
    f.haveAir = f.onGround = true;
    f.dt = 1.0f / 60.0f;
    f.psmBlock = mm::integ::kPsmWeaponKnown | aPsm;
    return f;
}
bool Picture(const motionhost::FeedInput& aFeed) // g_read = the published pose
{
    motiondriver::FeedAirFromInput(aFeed);
    motionhost::Feed(aFeed);
    return ReadPublished();
}

// Up onto a block of 1 m; the driver is switched off aFeeds feeds into the climb, while the hand aSide (0 left, 1 right) is on the block.
void LedgeHandOver(const Rig& aRig, const char* aClip, int aSide, int aFeeds)
{
    bool ok = ResetBase(aRig);
    motionhost::SetHoldPose(true);
    motiondriver::SetEnabled(true);
    for (int i = 0; i < 90; ++i)
        ok = Picture(Standing()) && ok;
    motiondriver::TestForceTraversal(aClip, false);
    motiondriver::TraversalEvent e;
    e.action = 8;
    e.topPoint[1] = 0.6f;
    e.topPoint[2] = e.obstacleEnd[2] = 1.0f;
    e.collisionNormal[1] = -1.0f;
    e.topExtent = 0.8f;
    e.obstacleEnd[1] = 1.4f;
    e.behindPoint[1] = 1.7f;
    e.inputDirection[1] = e.ownerForward[1] = e.climbSpeedModifier = 1.0f;
    ok = motiondriver::FeedTraversal(e) && ok;
    for (int i = 0; i < aFeeds; ++i)
        ok = Picture(Standing(mm::integ::kPsmDetailed | (uint32_t(8 + 1) << mm::integ::kPsmDetailShift))) && ok;
    motiondriver::TestForceTraversal("", false);
    float last[2] = {g_read.ledgeHand[0], g_read.ledgeHand[1]}, step = 0.0f;
    const float held = last[aSide];
    int between = 0;
    motiondriver::SetEnabled(false);
    for (int i = 0; i < 60; ++i)
    {
        ok = Picture(Standing()) && ok;
        bool way = false;
        for (int side = 0; side < 2; ++side)
        {
            const float now = g_read.ledgeHand[side];
            step = std::fmax(step, std::fabs(now - last[side]));
            way = way || (now > 0.01f && now < 0.99f);
            last[side] = now;
        }
        between += way;
    }
    motiondriver::SetEnabled(true);
    char d[160];
    std::snprintf(d, sizeof d, "%s hand, %d feeds into the climb: ledge %.2f, %.2f in the end, largest step %.3f, %d frames between", aSide ? "right" : "left", aFeeds, held,
                  std::fmax(last[0], last[1]), step, between);
    // the bones go over in 0.12 s: at most 1.5 / 7.2 a frame
    Check(ok && held > 0.5f && last[0] < 0.01f && last[1] < 0.01f && step < 0.22f && between >= 5, "a hand-over to the other driver with a hand on an obstacle: its weight eases out with the pose", d);
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 4)
    {
        std::puts("usage ArmHandOverTest <driver-data> <basedb> woman|man");
        return 2;
    }
    const std::string bodyName = argv[3];
    const int body = bodyName == "man" ? 1 : 0;
    Rig rig;
    std::unique_ptr<mm::motion::MotionDatabase> db;
    if (!RigFromDb(DataPaths(argv[1], bodyName.c_str()).files.db, rig, &db))
        return 3;
    g_baseDb = std::wstring(argv[2], argv[2] + std::strlen(argv[2]));
    motiondriver::SetPathsOverride(body, DataPaths(argv[1], bodyName.c_str()));
    motiondriver::SetRigBody(body);
    motiondriver::SetOverlayInputs(0, 0, false, false);
    const motionhost::MotionHooks hooks{&WStep, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &WFrame, &motiondriver::OwnsTraversal};
    motionhost::SetMotionHooks(&hooks);
    Check(ResetBase(rig), "real host initialized");
    motiondriver::SetEnabled(true);
    motiondriver::Step({}, 0, 1.0f / 60.0f);
    motiondriver::WaitLoader();
    motiondriver::SetTraversalObstacleContact(true);
    for (const int feeds : {14, 20}) // the hand is on the ledge, and on its way off it
        LedgeHandOver(rig, "AM_M_Neutral_Traversal_Mantle_1_0_stand_F_Lfoot", 0, feeds);
    LedgeHandOver(rig, "AM_M_Neutral_Traversal_Mantle_1_0_stand_F_Rfoot", 1, 14);
    std::printf("arm hand-over on the host, %s: %d checks failed\n", bodyName.c_str(), g_fail);
    return g_fail ? 1 : 0;
}
#else
#define main UnusedStandingMain
#include "StandingPostureTest.cpp"
#undef main
#include "../src/mm/ReloadContactFade.hpp"

namespace
{
struct Arm // the left one
{
    float outDeg = 0.0f;   // the elbow about the line from the shoulder to the hand, from the outer side of the chest
    float askedDeg = 0.0f; // FrameInfo::clavicles.elbowDeg
    bool ok = false;
};
struct Hold // a long gun in the hands, the clip stands still
{
    Body& b;
    motionpose::OverlayFrameInputs in;
    motion::MatchResult m;

    Hold(Body& aB, const State& aS, int aGun, float aOwn) : b(aB), in(Inputs(aB, aS, true))
    {
        b.ev->Reset();
        in.supportGrip = aGun ? sgrip::Of(aGun) : nullptr;
        in.ownFigure = aOwn;
        m.clip = b.Clip(aS.clip);
        m.clipTime = 0.3f;
    }
    Arm Pictures(int aCount, float aDt, float aAoScale) // the arm in the last one
    {
        Arm r;
        in.aoScale = aAoScale;
        motionpose::FrameInfo info;
        r.ok = m.clip >= 0;
        for (int f = 0; f < aCount && r.ok; ++f)
            r.ok = b.ev->Evaluate(aDt, m, in, b.out.data(), b.n, &info);
        auto p = std::make_unique<Pose3>();
        b.Mesh(*p);
        const gik::ArmChain& arm = b.ev->GripRig().left;
        const math::Quat chest = math::QuatMul(p->q[b.b.spine[3]], math::QuatInv(b.b.bind[b.b.spine[3]]));
        const math::Vec3 to = legik::Norm(p->p[arm.hand] - p->p[arm.upper]);
        const auto across = [&](const math::Vec3& v) { return v - to * math::Dot(v, to); };
        const math::Vec3 elbow = across(p->p[arm.lower] - p->p[arm.upper]), out = across(math::QuatRotate(chest, math::Vec3{-1.0f, 0.0f, 0.0f}));
        r.outDeg = std::atan2(gik::Len(math::Cross(out, elbow)), math::Dot(out, elbow)) * kDeg;
        r.askedDeg = info.clavicles.elbowDeg;
        return r;
    }
};
Arm Steady(Body& aB, const State& aS, int aGun, float aOwn, float aAoScale)
{
    return Hold(aB, aS, aGun, aOwn).Pictures(240, 1.0f / 60.0f, aAoScale);
}

// Into a reload and out of it with the fade of the driver: the largest turn of the elbow in one picture.
void ReloadFade(Body& aB, const State& aS, int aGun, int aFps, float aLimitDeg)
{
    const float dt = 1.0f / static_cast<float>(aFps);
    Hold hold(aB, aS, aGun, 1.0f);
    const Arm before = hold.Pictures(4 * aFps, dt, 1.0f);
    Arm arm = before;
    bool ok = arm.ok;
    float step[2] = {}, reloaded = 0.0f, asked = 0.0f;
    reload_contacts_runtime::UpperEnvelope fade;
    for (const bool reload : {true, false})
    {
        for (int f = 0; f < aFps; ++f)
        {
            const Arm now = hold.Pictures(1, dt, motionpose::AoReloadScale(fade.Step(dt, reload, false), 0.0f));
            step[reload ? 0 : 1] = std::fmax(step[reload ? 0 : 1], std::fabs(now.outDeg - arm.outDeg));
            ok = ok && now.ok;
            arm = now;
        }
        if (reload)
        {
            reloaded = arm.outDeg;
            asked = arm.askedDeg;
        }
    }
    Check(ok && asked == 0.0f && reloaded > before.outDeg + 15.0f && std::fabs(arm.outDeg - before.outDeg) < 1.0f && step[0] < aLimitDeg && step[1] < aLimitDeg,
          F("rifle %d %s, %d fps: the elbow goes in and out with the fade of a reload (%.1f -> %.1f -> %.1f deg, at most %.1f and %.1f deg a picture, limit %.0f)", aGun, aS.name, aFps,
            before.outDeg, reloaded, arm.outDeg, step[0], step[1], aLimitDeg));
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 7)
    {
        std::printf("usage: %s woman.utppmm woman.utppov woman_style.txt man.utppmm man.utppov man_style.txt\n", argv[0]);
        return 2;
    }
    const State lowered[] = {{O::Rifle, false, false, false, false, kIdle, "lowered"}, {O::Rifle, false, true, false, false, kWalk, "lowered, walk"},
                             {O::Rifle, false, false, true, false, kIdle, "ready"}};
    Body b;
    b.man = true; // the elbow of the woman never goes out
    b.tag = "man";
    if (b.Load(argv[4], argv[5], argv[6]))
        for (const int gun : {0, 12, 16}) // 0 = no grip of its own
            for (const State& s : lowered)
            {
                const Arm held0 = Steady(b, s, gun, 0.0f, 1.0f), held1 = Steady(b, s, gun, 1.0f, 1.0f);
                const Arm reload0 = Steady(b, s, gun, 0.0f, 0.0f), reload1 = Steady(b, s, gun, 1.0f, 0.0f);
                const bool ok = held0.ok && held1.ok && reload0.ok && reload1.ok;
                const std::string n = F("rifle %d %s", gun, s.name);
                Check(ok && reload1.askedDeg == 0.0f && std::fabs(reload1.outDeg - reload0.outDeg) < 5.0f,
                      F("%s: the elbow stays as the animation has it during a reload (%.1f -> %.1f deg from the outer side)", n.c_str(), reload0.outDeg, reload1.outDeg));
                if (s.ready && gun != 12) // here the hand has room for the whole turn
                    Check(ok && held1.outDeg < held0.outDeg - 15.0f, F("%s: with the hand on the gun the elbow goes out (%.1f -> %.1f deg)", n.c_str(), held0.outDeg, held1.outDeg));
                if (s.ready && gun != 12)
                    for (const auto& [fps, limit] : {std::pair{25, 12.0f}, std::pair{60, 8.0f}, std::pair{144, 5.0f}})
                        ReloadFade(b, s, gun, fps, limit);
            }
    std::printf("arms taken over: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
#endif

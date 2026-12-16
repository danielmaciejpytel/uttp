// Entry to third person on the real host and motion driver: the body was not on screen, so the first open feed shows the whole pose of the
// mod at once (no 0.25 s fade from the game's own base) with the masks at their settled values. A gate that closed in third person
// (a ladder, a takedown) still fades in.
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main

namespace
{
motionhost::FeedInput Feed(bool aTpp, uint32_t aPsm, int32_t aLoco)
{
    motionhost::FeedInput f;
    f.tppActive = aTpp;
    f.locoState = aLoco;
    f.haveAir = f.onGround = true;
    f.psmBlock = aPsm;
    f.dt = 1.0f / 60.0f;
    return f;
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::puts("usage ThirdPersonEntryHostTest <driver-data> <basedb>");
        return 2;
    }
    Rig rig;
    if (!RigFromDb(DataPaths(argv[1], "man").files.db, rig))
    {
        std::puts("FAIL the database opens");
        return 3;
    }
    g_baseDb = std::wstring(argv[2], argv[2] + std::strlen(argv[2]));
    motiondriver::SetPathsOverride(1, DataPaths(argv[1], "man"));
    motiondriver::SetRigBody(1);
    motiondriver::SetOverlayInputs(0, 0, false, false);
    const motionhost::MotionHooks hooks{&WStep, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &WFrame, &motiondriver::OwnsTraversal};
    motionhost::SetMotionHooks(&hooks);
    Check(ResetBase(rig), "real host initialized");
    motiondriver::SetEnabled(true);
    motiondriver::Step({}, 0, 1.0f / 60.0f);
    motiondriver::WaitLoader();
    motionhost::SetUpperMask(true);
    const auto feeds = [](int aN, bool aTpp, uint32_t aPsm, int32_t aLoco) {
        for (int i = 0; i < aN; ++i)
            motionhost::Feed(Feed(aTpp, aPsm, aLoco));
        (void)ReadPublished();
    };
    const uint32_t hands = mm::integ::kPsmWeaponKnown, gun = hands | mm::integ::kPsmWeaponDrawn;
    struct Case
    {
        const char* name;
        uint32_t psm;
        bool driver, mask;
    };
    for (const Case& c : {Case{"empty hands", hands, true, false}, Case{"empty hands, without the driver", hands, false, false},
                          Case{"a drawn weapon with the game's arms", gun, false, true}})
    {
        motiondriver::SetEnabled(c.driver);
        motionhost::SetWeaponUpper(c.mask);
        feeds(120, true, c.psm, mm::integ::kLocoStand);
        feeds(60, false, c.psm, mm::integ::kLocoStand);
        const float closed = g_read.weight;
        feeds(1, true, c.psm, mm::integ::kLocoStand);
        const float w = g_read.weight, up = g_read.upperScale, lo = g_read.lowerScale;
        feeds(120, true, c.psm, mm::integ::kLocoStand);
        char d[160];
        std::snprintf(d, sizeof d, "weight %.2f -> %.2f, upper %.2f / %.2f, lower %.2f / %.2f", closed, w, up, g_read.upperScale, lo, g_read.lowerScale);
        Check(closed == 0.0f && w == 1.0f, std::string(c.name) + ": the first frame shows the whole pose", d);
        Check(up == g_read.upperScale && lo == g_read.lowerScale && (up < 0.5f) == c.mask, std::string(c.name) + ": the masks are settled on it", d);
    }
    motiondriver::SetEnabled(true);
    motionhost::SetWeaponUpper(false);
    feeds(120, true, hands, mm::integ::kLocoStand);
    feeds(60, true, hands | mm::integ::kPsmScene, mm::integ::kLocoStand);
    const float closed = g_read.weight;
    feeds(1, true, hands, mm::integ::kLocoStand);
    const float first = g_read.weight;
    feeds(30, true, hands, mm::integ::kLocoStand);
    Check(closed == 0.0f && first < 0.1f && g_read.weight == 1.0f, "a block that ends in third person fades in", std::to_string(first));
    motiondriver::SetEnabled(false);
    motionhost::SetMotionHooks(nullptr);
    motiondriver::Shutdown();
    std::printf("%s third person entry: %d passed, %d failed\n", g_fail ? "FAILED" : "PASS", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

// Body figure (src/mm/BodyFigure.hpp): which share is wanted in which state, the ways between the states at every frame rate, first
// person at once, the sliders, and that nothing is active while there is nothing to do. Also the snapshot fields and the writer the
// late length stage uses.
#include "../src/mm/BodyFigure.hpp"
#include "../src/mm/CoreWriteRecord.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

using namespace utpp::mm;
namespace bf = utpp::mm::bodyfigure;

static int g_fail = 0;
static void Check(bool aOk, const std::string& aWhat)
{
    std::printf("%s %s\n", aOk ? "PASS" : "FAIL", aWhat.c_str());
    g_fail += aOk ? 0 : 1;
}
static bool Near(float a, float b, float aTol = 1e-4f) { return std::fabs(a - b) <= aTol; }

static void Settings(bool aOwn, bool aMesh)
{
    bf::g_own.store(aOwn);
    bf::g_meshReady.store(aMesh);
    bf::g_longArms.store(false);
    bf::SetFigure(0, 0, 0, 0);
}
static bf::Inputs On(int32_t aBody)
{
    bf::Inputs in;
    in.shown = in.enabled = true;
    in.body = aBody;
    return in;
}
static const bf::Shares& Run(bf::Driver& aDriver, const bf::Inputs& aIn, float aSeconds, float aFps = 60.0f)
{
    const int n = std::max(1, int(std::lround(aSeconds * aFps)));
    for (int i = 0; i < n; ++i)
        aDriver.Step(aIn, 1.0f / aFps);
    return aDriver.Last();
}

static void States()
{
    struct Row { const char* name; bool shown, enabled, rest, quick; float arm, trunkWoman, trunkMan; };
    const Row rows[] = {{"on foot", true, true, false, false, 1, 1, 1},          {"vehicle or mounting", true, true, true, false, 1, 0, 0},
                        {"ragdoll or get-up", true, true, true, true, 0, 0, 0},  {"first person", false, true, false, false, 0, 0, 0},
                        {"first person in a vehicle", false, true, true, false, 0, 0, 0}, {"animations off", true, false, false, false, 0, 0, 0}};
    Settings(true, true);
    for (int body = 0; body < 2; ++body)
        for (const Row& r : rows)
        {
            bf::Driver d;
            d.Reset();
            Run(d, On(body), 1.0f);
            bf::Inputs in = On(body);
            in.shown = r.shown; in.enabled = r.enabled; in.rest = r.rest; in.quick = r.quick;
            const bf::Shares s = Run(d, in, 1.0f);
            const float arm = body == 0 ? r.arm : 0.0f, trunk = body == 0 ? r.trunkWoman : r.trunkMan;
            Check(s.arm == arm && s.trunk == trunk && s.body == body && d.Settled(),
                  std::string(body ? "man, " : "woman, ") + r.name + ": arm " + std::to_string(int(arm)) + ", trunk " + std::to_string(int(trunk)));
            Check(d.Own() == (r.enabled ? 1.0f : 0.0f) && bf::g_ownShare.load() == d.Own(), "... and the share of the motion pose");
            Check(bf::g_active.load() == (body == 0 && (arm > 0 || trunk > 0)), "... active only when bones change");
        }
    bf::Driver d;
    d.Reset();
    bf::Inputs in = On(-1);
    const bf::Shares s = Run(d, in, 1.0f);
    Check(s.arm == 0 && s.trunk == 0 && d.Own() == 0 && !bf::g_active.load(), "an unknown body stays as it is");
}

static void Off()
{
    for (const auto& [own, mesh, name] : {std::tuple{false, true, "the setting is off"}, std::tuple{true, false, "her helper program is not armed"}})
    {
        Settings(own, mesh);
        bf::SetFigure(-3, 0, 5, 0);
        bf::Driver d;
        d.Reset();
        const bf::Shares s = Run(d, On(0), 1.0f);
        Check(s.arm == 0 && s.trunk == 0 && d.Own() == 0 && !bf::g_active.load(), std::string("woman: nothing is active while ") + name);
    }
    Settings(true, false);
    bf::Driver d;
    d.Reset();
    Run(d, On(1), 1.0f);
    Check(d.Own() == 1 && !bf::g_active.load(), "man: the angle needs no helper program and his bones stay");
    Settings(false, false);
    bf::SetFigure(0, -3, 0, 0);
    const bf::Shares s = Run(d, On(1), 1.0f);
    Check(d.Own() == 0 && s.trunk == 1 && s.shoulderCm == -3 && bf::g_active.load(), "man: his slider works with the setting off");
    Settings(false, false);
    Run(d, On(1), 1.0f);
    Check(!bf::g_active.load(), "... and at 0 nothing is active");
}

static void Fades()
{
    for (const float fps : {30.0f, 60.0f, 144.0f, 240.0f})
    {
        const std::string at = " at " + std::to_string(int(fps)) + " fps";
        Settings(true, true);
        bf::Driver d;
        d.Reset();
        const bf::Shares first = d.Step(On(0), 1.0f / fps);
        Check(first.arm == 1 && first.trunk == 1 && d.Own() == 1, "the first shown frame has the wanted state" + at);

        bf::Inputs car = On(0);
        car.rest = true;
        Check(Near(Run(d, car, 0.2f, fps).trunk, 0.5f, 0.06f), "mounting: half way after 0.2 s" + at);
        const bf::Shares seated = Run(d, car, 0.25f, fps);
        Check(seated.trunk == 0 && seated.arm == 1, "... done after 0.45 s, the arms keep their lengths" + at);
        Run(d, On(0), 0.5f, fps);
        Check(d.Last().trunk == 1, "... and back" + at);

        bf::Inputs fall = On(0);
        fall.rest = fall.quick = true;
        const bf::Shares limp = Run(d, fall, 0.05f, fps);
        Check(limp.arm == 0 && limp.trunk == 0 && d.Own() == 1, "a ragdoll takes the body within 0.05 s" + at);
        Run(d, On(0), 0.1f, fps);
        Check(d.Last().arm > 0 && d.Last().arm < 0.5f && d.Last().arm == d.Last().trunk, "... and gives it back slowly" + at);
        Run(d, On(0), 0.5f, fps);

        bf::Inputs fpp = On(0);
        fpp.shown = false;
        const bf::Shares closed = d.Step(fpp, 1.0f / fps);
        Check(closed.arm == 0 && closed.trunk == 0 && !bf::g_active.load(), "first person: nothing at once" + at);
        const bf::Shares open = d.Step(On(0), 1.0f / fps);
        Check(open.arm == 1 && open.trunk == 1 && bf::g_active.load(), "... and back at once" + at);

        // the switch in both directions, turned round half way: no share jumps by more than one frame's part
        float last = d.Own(), jump = 0;
        bool together = true;
        for (int i = 0; i < int(fps * 1.2f); ++i)
        {
            bf::g_own.store(i > int(fps * 0.2f));
            d.Step(On(0), 1.0f / fps);
            jump = std::max(jump, std::fabs(d.Own() - last));
            together &= Near(d.Own(), d.Last().arm) && Near(d.Own(), d.Last().trunk);
            last = d.Own();
        }
        Check(jump <= 1.5f / (0.4f * fps) + 1e-4f && last == 1, "the switch fades without a jump" + at);
        Check(together, "... with the lengths and the angle in step" + at);
    }
    Settings(true, true);
    bf::Driver d;
    d.Reset();
    Run(d, On(0), 1.0f);
    Check(d.Step(On(0), std::numeric_limits<float>::quiet_NaN()).arm == 1 && d.Step(On(0), -1.0f).arm == 1, "a broken or negative step changes nothing");
    const bf::Shares man = d.Step(On(1), 1.0f / 60.0f);
    Check(man.arm == 0 && man.trunk == 1 && man.body == 1, "another body starts with its own state");
}

static void Sliders()
{
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    Settings(true, true);
    Check(bf::SetFigure(2, -1, 3, 4), "four numbers are taken");
    Check(!bf::SetFigure(nan, 0, 0, 0) && !bf::SetFigure(0, inf, 0, 0) && !bf::SetFigure(0, 0, nan, 0) && !bf::SetFigure(0, 0, 0, -inf) &&
              bf::g_shoulderCm[0].load() == 2 && bf::g_shoulderCm[1].load() == -1 && bf::g_armDeg[0].load() == 3 && bf::g_armDeg[1].load() == 4,
          "a value that is no number is refused and nothing changes");
    bf::SetFigure(-50, -50, -50, -50);
    Check(bf::g_shoulderCm[0].load() == -3 && bf::g_shoulderCm[1].load() == -4 && bf::g_armDeg[0].load() == -1 && bf::g_armDeg[1].load() == -2, "lower ends");
    bf::SetFigure(50, 50, 50, 50);
    Check(bf::g_shoulderCm[0].load() == 5 && bf::g_shoulderCm[1].load() == 2 && bf::g_armDeg[0].load() == 7 && bf::g_armDeg[1].load() == 5, "upper ends");

    Settings(true, true);
    bf::Driver d;
    d.Reset();
    Run(d, On(0), 0.5f);
    bf::SetFigure(5, -4, 7, 0);
    const bf::Shares s = Run(d, On(0), 0.1f);
    Check(Near(s.shoulderCm, 1.0f, 0.01f) && Near(bf::g_armDegNow.load(), 2.0f, 0.02f) && !d.Settled(), "a slider moves at 10 cm/s and 20 deg/s");
    Run(d, On(0), 0.5f);
    Check(d.Last().shoulderCm == 5 && bf::g_armDegNow.load() == 7 && d.Settled(), "... and arrives exactly");
    bf::Shares seen;
    Check(bf::g_shares.Read(seen) && std::memcmp(&seen, &d.Last(), sizeof(seen)) == 0, "the pose thread reads the same state");
    Check(d.Step(On(1), 0.01f).shoulderCm == -4 && bf::g_armDegNow.load() == 0, "each body has its own sliders");

    bf::g_longArms.store(true);
    Run(d, On(0), 0.02f);
    Run(d, On(0), 0.5f);
    bf::g_longArms.store(false);
    Check(Near(Run(d, On(0), 0.1f).longArms, 0.5f, 0.05f) && Run(d, On(0), 0.15f).longArms == 0, "arm cyberware: 0.2 s");
    d.Reset();
    Check(!bf::g_active.load() && bf::g_ownShare.load() == 0 && bf::g_armDegNow.load() == 0 && d.Settled(), "a reset clears what the others read");
}

static void Contract()
{
    namespace cw = corewrite;
    Check(std::string(cw::kWriterNames[cw::kBodyLengths]) == "lengths" && (cw::kZeroWriterMask & cw::Bit(cw::kBodyLengths)) &&
              !(cw::kPublishedMask & cw::Bit(cw::kBodyLengths)) && (cw::kWriterMask & (cw::kZeroWindow | cw::kVehicleThirdPerson | cw::kEvaluated | cw::kPlayerCall)) == 0,
          "the length stage has its own writer bit, valid at weight 0");
    static integ::PoseSnapshot snap;
    Check(snap.longGunWeight == 0 && snap.pistolWeight == 0 && snap.twoHandWeight == 0 && snap.ledgeHand[0] == 0 && snap.ledgeHand[1] == 0,
          "a new snapshot holds nothing in the hands");
    snap.longGunWeight = snap.pistolWeight = snap.twoHandWeight = snap.ledgeHand[0] = snap.ledgeHand[1] = 1;
    integ::StampHostIdentity(snap);
    Check(snap.longGunWeight == 0 && snap.pistolWeight == 0 && snap.twoHandWeight == 0 && snap.ledgeHand[0] == 0 && snap.ledgeHand[1] == 0,
          "a pose that is not the motion driver's holds nothing");
}

int main()
{
    States();
    Off();
    Fades();
    Sliders();
    Contract();
    std::printf("%s\n", g_fail ? "FAIL" : "ALL PASS");
    return g_fail ? 1 : 0;
}

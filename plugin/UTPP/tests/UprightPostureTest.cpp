// Upright posture with a drawn gun (mm.uprightPosture: src/mm/UprightPosture.hpp, OverlayFrameInputs::uprightPosture) in the real
// evaluator on both bodies:
//   1. standing Ready / Aim, idle, walk and run, two-handed pistol and long gun: the trunk and the neck are straighter than with the option
//      off and, in every direction of movement, not straighter than the locomotion pose; the turns stay within the caps; the head keeps its
//      direction and the support hand its place on the gun;
//   2. one-handed pistol, crouch, Relaxed, unarmed and a reload (aoScale 0): bit-identical to the option off;
//   3. aiming at a point with the barrel loop on: the barrel error at 2.5 .. 50 m and -30 .. +30 deg is, point by point, not larger than
//      without the option;
//   4. the option switched on and off while aiming: no bone moves in one step, and off again is bit-identical to never on.
//   5. weapon state changes with the option on (Ready, Aim, Relaxed, crouch, one hand, holster, a reload) at 30 / 60 / 144 fps: the turns
//      fade, no step; the inertialized overlay switch is on, as in the game;
//   6. vault, hurdle and turn clips: the pass adds no step to the neck where its pitch is not defined; a traversal clip fades the pass out;
//   7. the moving part of the option (hipsFollowClip, readyLeanLimit): hips and legs of a moving V are the clip's with every gun; a run and
//      its start in Ready lean no further than the clip or the Ready pose; standing, crouching and the injured walk are bit-identical; a
//      change of the weapon from Ready turns nothing more than without the limit. The sections above run without this part.
// Mutations UTPP_UPRIGHT_MUTATION: 1 = the pass never runs (1 fails), 2 = the head and the arms are not held (1 / 3 fail), 3 = the option
// has no fade (4 fails), 4 = the pass ignores the reload share (2 fails), 5 = the pitch of a level segment is trusted (6 fails), 6 = the
// neck follows the spine past the locomotion pose (1 fails), 7 = the turns change without a rate limit (5 / 6 fail), 8 = the weapon pose
// moves the hips of a moving V, 9 = the Ready pose's own lean is not allowed for (7 fails).
#include "../src/mm/MotionPose.hpp"
#include "../src/mm/VisualRootFrame.hpp"
#include "TestFailFast.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace utpp;
using namespace utpp::mm;

namespace
{
int g_fail = 0, g_pass = 0;
std::string F(const char* aFmt, ...)
{
    char b[512];
    va_list a;
    va_start(a, aFmt);
    std::vsnprintf(b, sizeof(b), aFmt, a);
    va_end(a);
    return b;
}
void Check(bool aOk, const std::string& aWhat)
{
    std::printf("[%s] %s\n", aOk ? "PASS" : "FAIL", aWhat.c_str());
    aOk ? ++g_pass : ++g_fail;
    if (!aOk)
        UtppFailFastNote(aWhat);
}
constexpr float kRad = 180.0f / math::kPi;
constexpr float kMuzzle = 0.25f;

struct Posture
{
    float trunk = 0, neck = 0, headZ = 0, headY = 0;
};

struct Body
{
    std::string tag;
    bool man = false;
    std::unique_ptr<motion::MotionDatabase> db = std::make_unique<motion::MotionDatabase>();
    std::unique_ptr<ov::OverlayFile> ovf = std::make_unique<ov::OverlayFile>();
    ov::StyleFamilyData style;
    std::unique_ptr<motionpose::PoseEvaluator> ev = std::make_unique<motionpose::PoseEvaluator>();
    uint32_t n = 0;
    upright::Bones b;
    int toe = -1;
    std::vector<BoneTransform> out;

    bool Load(const char* aDb, const char* aOv, const char* aStyle)
    {
        std::string err;
        std::ifstream sf(aStyle, std::ios::binary);
        std::stringstream ss;
        ss << sf.rdbuf();
        const bool ok = db->LoadFromFile(aDb, man ? motion::kRigIdentityMan : motion::kRigIdentityWoman, err) &&
                        ovf->LoadFromFile(aOv, man ? ov::kRigIdentityManOv : ov::kRigIdentityWomanOv, err) && sf.good() &&
                        style.Parse(ss.str(), &err) && ev->Init(db.get(), ovf.get(), &style, 2, err);
        ev->SetOverlayInertialSwitch(true); // as the driver ships it
        Check(ok, F("%s: data and evaluator (%s)", tag.c_str(), err.c_str()));
        if (!ok)
            return false;
        n = db->NumBones();
        out.resize(n);
        b = upright::FindBones(ev->Skel().n, [&](int i) { return ovf->BoneName(i); });
        for (int i = 0; i < ev->Skel().n; ++i)
            if (ovf->BoneName(i) == "LeftToeBase")
                toe = i;
        Check(b.Valid() && toe >= 0, tag + ": bones of the pass");
        return b.Valid() && toe >= 0;
    }
    int Clip(const char* aName) const
    {
        for (uint32_t c = 0; c < db->NumClips(); ++c)
            if (db->ClipName(c) == aName)
                return static_cast<int>(c);
        return -1;
    }
    Posture Measure(const ov::Pose& aP) const
    {
        math::Vec3 p[ov::kMaxBones];
        math::Quat q[ov::kMaxBones];
        ov::MeshPositions(ev->Skel(), aP, p, q);
        Posture r;
        r.trunk = upright::PitchDeg(p[b.hips], p[b.neck1]);
        r.neck = upright::PitchDeg(p[b.neck], p[b.neck1]);
        r.headZ = p[b.head].z - p[toe].z;
        r.headY = p[b.head].y - p[b.hips].y;
        return r;
    }
};

struct State
{
    ov::PoseOverlay overlay = ov::PoseOverlay::Default;
    bool crouch = false, moving = false, ready = false, aim = false;
    const char* clip = "M_Neutral_Stand_Idle_Loop";
    const char* name = "";
};

motionpose::OverlayFrameInputs Inputs(const Body& aB, const State& aS, bool aOn)
{
    motionpose::OverlayFrameInputs in;
    in.bodyWoman = !aB.man;
    in.maleIdlePistolStance = aB.man;
    in.keepStanceOnDraw = true;
    in.machine.style = aB.man ? ov::Style::Masculine : ov::Style::Feminine;
    in.machine.overlay = aS.overlay;
    in.machine.crouch = aS.crouch;
    in.machine.moving = in.machine.hasVelocity = aS.moving;
    in.machine.wantsReady = aS.ready;
    in.machine.wantsToAim = aS.aim;
    in.authoredTwoHandGrip = aS.overlay == ov::PoseOverlay::Pistol2H || aS.overlay == ov::PoseOverlay::Rifle;
    in.supportGrip = aS.overlay == ov::PoseOverlay::Rifle ? sgrip::Of(14) : nullptr; // an entry with stock contact
    in.uprightPosture = aOn;
    return in;
}

bool Settle(Body& aB, const State& aS, bool aOn, ov::Pose& aOut, motionpose::FrameInfo& aInfo, float aAoScale = 1.0f)
{
    aB.ev->Reset();
    auto in = Inputs(aB, aS, aOn);
    in.aoScale = aAoScale;
    motion::MatchResult r;
    r.clip = aB.Clip(aS.clip);
    r.clipTime = 0.3f;
    bool ok = r.clip >= 0;
    for (int f = 0; f < 240 && ok; ++f)
        ok = aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &aInfo);
    aB.ev->ToOv(aB.out.data(), aOut);
    return ok;
}

void PostureChecks(Body& aB)
{
    const char *idle = "M_Neutral_Stand_Idle_Loop", *walk = "M_Neutral_Walk_Loop_F", *run = "M_Neutral_Run_Loop_F";
    using O = ov::PoseOverlay;
    const State states[] = {
        {O::Pistol2H, false, false, true, false, idle, "Pistol2H Ready idle"}, {O::Pistol2H, false, false, true, true, idle, "Pistol2H Aim idle"},
        {O::Pistol2H, false, true, true, true, walk, "Pistol2H Aim walk"},     {O::Pistol2H, false, true, true, false, run, "Pistol2H Ready run"},
        {O::Rifle, false, false, true, false, idle, "Rifle Ready idle"},       {O::Rifle, false, false, true, true, idle, "Rifle Aim idle"},
        {O::Rifle, false, true, true, true, walk, "Rifle Aim walk"},           {O::Rifle, false, true, true, false, run, "Rifle Ready run"}};
    auto off = std::make_unique<ov::Pose>(), on = std::make_unique<ov::Pose>(), bare = std::make_unique<ov::Pose>();
    const gik::Rig& rig = aB.ev->GripRig();
    for (const State& s : states)
    {
        motionpose::FrameInfo io, in, ib;
        State plain = s;
        plain.overlay = O::Default;
        plain.ready = plain.aim = false;
        const bool ok = Settle(aB, plain, false, *bare, ib) && Settle(aB, s, false, *off, io) && Settle(aB, s, true, *on, in);
        const Posture u = aB.Measure(*bare), a = aB.Measure(*off), c = aB.Measure(*on);
        math::Quat q0[ov::kMaxBones], q1[ov::kMaxBones];
        math::Vec3 p0[ov::kMaxBones], p1[ov::kMaxBones];
        ov::MeshPositions(aB.ev->Skel(), *off, p0, q0);
        ov::MeshPositions(aB.ev->Skel(), *on, p1, q1);
        const float head = ov::AngleDeg(q0[aB.b.head], q1[aB.b.head]);
        const float gunTurn = ov::AngleDeg(q0[rig.weaponRight], q1[rig.weaponRight]);
        const float gunMove = gik::Len(p1[rig.weaponRight] - p0[rig.weaponRight]);
        const float headGun = gik::Len((p1[aB.b.head] - p1[rig.weaponRight]) - (p0[aB.b.head] - p0[rig.weaponRight]));
        const float grip = std::fabs(gik::Len(p1[rig.left.hand] - p1[rig.weaponRight]) - gik::Len(p0[rig.left.hand] - p0[rig.weaponRight]));
        std::printf("[posture %s %-20s] trunk %5.1f -> %5.1f (unarmed %5.1f)  neck %5.1f -> %5.1f (%5.1f)  head %.1f -> %.1f cm (%.1f), "
                    "forward %.1f -> %.1f cm (%.1f); turn %.1f / %.1f; head turn %.2f, gun turn %.2f deg, gun %.1f cm, head vs gun %.1f cm, "
                    "grip %.2f cm\n",
                    aB.tag.c_str(), s.name, a.trunk, c.trunk, u.trunk, a.neck, c.neck, u.neck, a.headZ * 100, c.headZ * 100, u.headZ * 100,
                    a.headY * 100, c.headY * 100, u.headY * 100, in.upright.trunkDeg, in.upright.neckDeg, head, gunTurn, gunMove * 100,
                    headGun * 100, grip * 100);
        const float capT = s.overlay == O::Rifle ? upright::kRifleTrunkDeg : upright::kPistolTrunkDeg;
        const float capN = s.overlay == O::Rifle ? upright::kRifleNeckDeg : upright::kPistolNeckDeg;
        Check(ok && in.upright.applied && !io.upright.applied && c.trunk < a.trunk - 1.0f && c.neck < a.neck - 3.0f && c.headZ > a.headZ + 0.005f,
              F("%s %s: the trunk, the neck and the head come up", aB.tag.c_str(), s.name));
        Check(c.trunk > u.trunk - 1.0f && c.neck > u.neck - 1.0f, F("%s %s: not straighter than unarmed", aB.tag.c_str(), s.name));
        Check(in.upright.trunkDeg <= capT + 1e-3f && in.upright.neckDeg <= capN + 1e-3f, F("%s %s: turns within the caps", aB.tag.c_str(), s.name));
        Check(head < 0.5f && gunTurn < 1.0f && grip < 0.005f,
              F("%s %s: head %.2f deg, gun %.2f deg, support hand %.2f cm kept", aB.tag.c_str(), s.name, head, gunTurn, grip * 100));
    }
    // every direction of movement, aimed and ready: never straighter than the smaller bend of the weapon pose and the unarmed pose
    for (const O o : {O::Pistol2H, O::Rifle})
        for (const bool aim : {false, true})
        {
            float overTrunk = 0.0f, overNeck = 0.0f;
            std::string worst;
            for (const char* clip : {"M_Neutral_Run_Loop_F", "M_Neutral_Run_Loop_B", "M_Neutral_Run_Loop_BL", "M_Neutral_Run_Loop_BR",
                                     "M_Neutral_Run_Loop_LL", "M_Neutral_Run_Loop_RL", "M_Neutral_Walk_Loop_F", "M_Neutral_Walk_Loop_B",
                                     "M_Neutral_Walk_Loop_LL", "M_Neutral_Walk_Loop_RL"})
            {
                State s{o, false, true, true, aim, clip, clip};
                State plain{O::Default, false, true, false, false, clip, clip};
                motionpose::FrameInfo i;
                const bool ok = Settle(aB, plain, false, *bare, i) && Settle(aB, s, false, *off, i) && Settle(aB, s, true, *on, i);
                const Posture u = aB.Measure(*bare), a = aB.Measure(*off), c = aB.Measure(*on);
                const float t = std::min(a.trunk, u.trunk) - c.trunk, k = std::min(a.neck, u.neck) - c.neck;
                if (!ok || k > overNeck)
                    worst = clip;
                overTrunk = std::max(overTrunk, ok ? t : 99.0f);
                overNeck = std::max(overNeck, ok ? k : 99.0f);
            }
            Check(overTrunk < 1.0f && overNeck < 1.0f,
                  F("%s %s %s: all directions, straighter than unarmed by at most %.2f (trunk) / %.2f deg (neck, %s)", aB.tag.c_str(),
                    o == O::Rifle ? "Rifle" : "Pistol2H", aim ? "Aim" : "Ready", overTrunk, overNeck, worst.c_str()));
        }
    const State same[] = {
        {O::Pistol1H, false, false, true, true, idle, "Pistol1H Aim"},       {O::Pistol1H, false, true, true, false, run, "Pistol1H Ready run"},
        {O::Pistol2H, true, false, true, true, idle, "Pistol2H crouch Aim"}, {O::Rifle, true, false, true, false, idle, "Rifle crouch Ready"},
        {O::Pistol2H, false, false, false, false, idle, "Pistol2H Relaxed"}, {O::Rifle, false, true, false, false, run, "Rifle Relaxed run"},
        {O::Default, false, true, false, false, run, "unarmed run"},         {O::Rifle, false, false, true, true, idle, "Rifle Aim, reload"}};
    for (const State& s : same)
    {
        const float scale = std::strstr(s.name, "reload") ? 0.0f : 1.0f;
        motionpose::FrameInfo i;
        const bool ok = Settle(aB, s, false, *off, i, scale) && Settle(aB, s, true, *on, i, scale);
        Check(ok && std::memcmp(off->b, on->b, sizeof(ov::Xf) * static_cast<size_t>(aB.ev->Skel().n)) == 0,
              F("%s %s: bit-identical with the option on", aB.tag.c_str(), s.name));
    }
}

float Elevation(const math::Vec3& aV) { return std::atan2(aV.z, std::sqrt(aV.x * aV.x + aV.y * aV.y)) * kRad; }
float Heading(const math::Vec3& aV) { return std::atan2(-aV.x, aV.y) * kRad; }

void BarrelChecks(Body& aB)
{
    const gik::Rig& rig = aB.ev->GripRig();
    auto pose = std::make_unique<ov::Pose>();
    for (const ov::PoseOverlay o : {ov::PoseOverlay::Pistol2H, ov::PoseOverlay::Rifle})
    {
        float worst[2][2] = {}; // [option][near, far]: largest direction error
        float errOf[2][12] = {}, rise = -1e9f; // per point; largest increase with the option
        for (int on = 0; on < 2; ++on)
        {
            int cell = 0;
            for (const float pitch : {0.0f, 30.0f, -30.0f})
                for (const float dist : {50.0f, 5.0f, 3.0f, 2.5f})
                {
                    State s;
                    s.overlay = o;
                    s.ready = s.aim = true;
                    auto in = Inputs(aB, s, on == 1);
                    // the point sits dist metres from a chest-high eye: the same point with and without the option
                    const float p = pitch / kRad;
                    const math::Vec3 point{0.0f, dist * std::cos(p), 1.45f + dist * std::sin(p)};
                    visualroot::Aim target;
                    in.haveAim = visualroot::ComputeAim(visualroot::Frame{}, point, target);
                    in.aimYawDeg = target.yawDeg;
                    in.aimPitchDeg = target.pitchDeg;
                    in.haveActorAimPoint = true;
                    in.actorAimPoint = point;
                    in.barrelLoop = in.haveAimPointVisual = true;
                    in.aimPointVisual = point;
                    motion::MatchResult r;
                    r.clip = aB.Clip(s.clip);
                    r.clipTime = 0.3f;
                    aB.ev->Reset();
                    for (int f = 0; f < 300; ++f)
                        aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n);
                    aB.ev->ToOv(aB.out.data(), *pose);
                    math::Quat q;
                    math::Vec3 w;
                    gik::ModelOf(aB.ev->Skel(), *pose, rig.weaponRight, q, w);
                    const math::Vec3 barrel = math::QuatRotate(q, math::Vec3{0.0f, 1.0f, 0.0f});
                    const math::Vec3 want = point - (w + barrel * kMuzzle);
                    const float err = std::max(std::fabs(Elevation(barrel) - Elevation(want)), std::fabs(Heading(barrel) - Heading(want)));
                    float& slot = worst[on][dist >= 5.0f ? 1 : 0];
                    slot = std::max(slot, err);
                    errOf[on][cell] = err;
                    if (on == 1)
                        rise = std::max(rise, err - errOf[0][cell]);
                    ++cell;
                }
        }
        const char* name = o == ov::PoseOverlay::Rifle ? "Rifle" : "Pistol2H";
        std::printf("[barrel %s %s] worst error 2.5-3 m %.2f -> %.2f deg, 5-50 m %.2f -> %.2f deg\n", aB.tag.c_str(), name, worst[0][0],
                    worst[1][0], worst[0][1], worst[1][1]);
        Check(rise <= 0.15f, F("%s %s: the barrel keeps its aim (largest increase at one point %.2f deg)", aB.tag.c_str(), name, rise));
    }
}

void ToggleChecks(Body& aB)
{
    const size_t bytes = sizeof(BoneTransform) * aB.n;
    State s;
    s.ready = s.aim = true;
    motion::MatchResult r;
    r.clip = aB.Clip(s.clip);
    r.clipTime = 0.3f;
    for (const ov::PoseOverlay o : {ov::PoseOverlay::Pistol2H, ov::PoseOverlay::Rifle})
    for (const float fps : {30.0f, 60.0f, 144.0f})
    {
        s.overlay = o;
        const char* gun = o == ov::PoseOverlay::Rifle ? "Rifle" : "Pistol2H";
        aB.ev->Reset();
        const float dt = 1.0f / fps;
        auto in = Inputs(aB, s, false);
        std::vector<BoneTransform> prev(aB.n), before(aB.n);
        for (int f = 0; f < static_cast<int>(4 * fps); ++f)
            aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n);
        before = prev = aB.out;
        float step = 0.0f, total = 0.0f;
        for (int phase = 0; phase < 2; ++phase)
        {
            in.uprightPosture = phase == 0;
            for (int f = 0; f < static_cast<int>(1.5f * fps); ++f)
            {
                aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n);
                for (uint32_t k = 0; k < aB.n; ++k)
                {
                    const auto q = [](const BoneTransform& t) { return math::Quat{t.q.x, t.q.y, t.q.z, t.q.w}; };
                    step = std::max(step, ov::AngleDeg(q(prev[k]), q(aB.out[k])));
                    total = std::max(total, ov::AngleDeg(q(before[k]), q(aB.out[k])));
                }
                prev = aB.out;
            }
        }
        const float bound = 1.5f * total * dt / upright::kFadeSeconds + 0.05f; // a straight fade, half as much again for the arms' IK
        Check(total > 3.0f && step <= bound,
              F("%s %s %.0f fps: switching while aiming, largest step %.2f deg <= %.2f (of %.1f)", aB.tag.c_str(), gun, fps, step, bound, total));
        Check(std::memcmp(before.data(), aB.out.data(), bytes) == 0, F("%s %s %.0f fps: off again is bit-identical", aB.tag.c_str(), gun, fps));
    }
}

// The turns while the weapon state changes (dt-independent rate) and over clips whose neck passes the level.
void TransitionChecks(Body& aB)
{
    using O = ov::PoseOverlay;
    struct Change
    {
        const char* name;
        State from, to;
        bool reload;
    };
    const State aimP{O::Pistol2H, false, false, true, true}, aimR{O::Rifle, false, false, true, true};
    const Change changes[] = {
        {"Aim -> Ready", aimP, {O::Pistol2H, false, false, true, false}, false}, {"Aim -> Relaxed", aimP, {O::Pistol2H}, false},
        {"Aim -> crouch", aimP, {O::Pistol2H, true, false, true, true}, false},  {"Aim -> one hand", aimP, {O::Pistol1H, false, false, true, true}, false},
        {"Aim -> holster", aimP, {O::Default}, false},                           {"Aim -> Rifle", aimP, aimR, false},
        {"Rifle Aim -> holster", aimR, {O::Default}, false},                     {"Rifle Aim -> reload", aimR, aimR, true}};
    for (const float fps : {30.0f, 60.0f, 144.0f})
        for (const Change& c : changes)
        {
            const float dt = 1.0f / fps;
            motion::MatchResult r;
            r.clip = aB.Clip(c.from.clip);
            r.clipTime = 0.3f;
            aB.ev->Reset();
            motionpose::FrameInfo info;
            float rate = 0.0f, peak = 0.0f, prevT = 0.0f, prevN = 0.0f, scale = 1.0f;
            bool ok = r.clip >= 0;
            for (int leg = 0; leg < 3 && ok; ++leg) // from, to, from
            {
                for (int f = 0; f < static_cast<int>((leg == 0 ? 3.0f : 1.5f) * fps) && ok; ++f)
                {
                    const float want = c.reload && leg == 1 ? 0.0f : 1.0f; // the driver's reload envelope: 0.12 s in, 0.2 s out
                    scale = want < scale ? std::max(want, scale - dt / 0.12f) : std::min(want, scale + dt / 0.2f);
                    auto in = Inputs(aB, leg == 1 ? c.to : c.from, true);
                    in.aoScale = scale;
                    ok = aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n, &info);
                    const float t = info.upright.trunkDeg, n = info.upright.neckDeg;
                    peak = std::max(peak, t + n);
                    if (leg > 0)
                        rate = std::max(rate, std::max(std::fabs(t - prevT), std::fabs(n - prevN)) / dt);
                    prevT = t;
                    prevN = n;
                }
            }
            const float bound = upright::kTurnRateDeg + 1.0f;
            Check(ok && peak > 5.0f && rate <= bound,
                  F("%s %.0f fps %s and back: turns change by at most %.0f deg/s <= %.0f", aB.tag.c_str(), fps, c.name, rate, bound));
        }
}

void ClipChecks(Body& aB)
{
    using O = ov::PoseOverlay;
    const float dt = 1.0f / 120.0f;
    float worst = 0.0f;
    std::string where;
    int clips = 0;
    for (uint32_t c = 0; c < aB.db->NumClips(); ++c)
    {
        const std::string name(aB.db->ClipName(c));
        const bool traversal = name.find("Traversal_Vault_1_0_run") != std::string::npos || name.find("Traversal_Hurdle_1_0_run") != std::string::npos;
        if (!traversal && name.find("M_Neutral_Run_Pivot_") == std::string::npos && name.find("M_Neutral_Run_Turn_") == std::string::npos)
            continue;
        ++clips;
        for (const O o : {O::Pistol2H, O::Rifle})
            for (const bool aim : {false, true})
            {
                State s{o, false, true, true, aim};
                aB.ev->Reset();
                motionpose::FrameInfo info;
                auto in = Inputs(aB, s, true);
                motion::MatchResult r;
                r.clip = static_cast<int>(c);
                r.clipTime = 0.0f;
                for (int f = 0; f < 120; ++f)
                    aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &info);
                float t0 = info.upright.trunkDeg, n0 = info.upright.neckDeg;
                const float end = std::min(static_cast<float>(aB.db->Clip(c).numFrames - 1) / 30.0f, 3.0f);
                for (float t = dt; t < end; t += dt)
                {
                    r.clipTime = t;
                    aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n, &info);
                    const float step = std::max(std::fabs(info.upright.trunkDeg - t0), std::fabs(info.upright.neckDeg - n0));
                    if (step > worst)
                        worst = step, where = F("%s %s %s t=%.2f", name.c_str(), o == O::Rifle ? "Rifle" : "Pistol2H", aim ? "Aim" : "Ready", t);
                    t0 = info.upright.trunkDeg;
                    n0 = info.upright.neckDeg;
                }
            }
    }
    Check(clips >= 10 && worst <= upright::kTurnRateDeg * dt + 0.01f, F("%s: %d vault, hurdle, pivot and turn clips at 120 fps, largest step of a turn %.2f deg (%s)",
                                         aB.tag.c_str(), clips, worst, where.c_str()));
    // a neck bent past the level has no usable pitch: no neck turn
    {
        const State aim{O::Pistol2H, false, false, true, true};
        auto pose = std::make_unique<ov::Pose>(), bare = std::make_unique<ov::Pose>();
        motionpose::FrameInfo i;
        Settle(aB, State{}, false, *bare, i);
        Settle(aB, aim, false, *pose, i);
        ov::ApplyChainAxisTurn(aB.ev->Skel(), *pose, &aB.b.neck, 1, math::Vec3{1.0f, 0.0f, 0.0f}, -70.0f / kRad);
        const float pitch = aB.Measure(*pose).neck;
        upright::State turns;
        upright::Result res;
        upright::Apply(aB.ev->Skel(), aB.b, *bare, upright::Caps{upright::kPistolTrunkDeg, upright::kPistolNeckDeg}, 1.0f, dt, turns, *pose, res);
        Check(pitch > 100.0f && res.applied && res.neckDeg == 0.0f && res.trunkDeg > 1.0f,
              F("%s: neck bent to %.0f deg: no neck turn (%.2f), the trunk turns (%.1f)", aB.tag.c_str(), pitch, res.neckDeg, res.trunkDeg));
    }
    // a traversal clip of the game session (montageBase): the pass fades out and comes back
    State s{O::Pistol2H, false, true, true, false, "M_Neutral_Run_Loop_F"};
    motion::MatchResult r;
    r.clip = aB.Clip(s.clip);
    r.clipTime = 0.3f;
    aB.ev->Reset();
    motionpose::FrameInfo info;
    auto in = Inputs(aB, s, true);
    for (int f = 0; f < 120; ++f)
        aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n, &info);
    const float before = info.uprightWeight;
    in.montageBase = true;
    aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n, &info);
    const float first = info.uprightWeight;
    for (int f = 0; f < 40; ++f)
        aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n, &info);
    Check(before == 1.0f && first > 0.9f && first < 1.0f && info.uprightWeight == 0.0f && !info.upright.applied,
          F("%s: a traversal clip fades the pass out (%.2f, %.2f, %.2f)", aB.tag.c_str(), before, first, info.uprightWeight));
    in.montageBase = false;
    for (int f = 0; f < 40; ++f)
        aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n, &info);
    Check(info.uprightWeight == 1.0f && info.upright.applied, F("%s: it is back after the traversal clip", aB.tag.c_str()));
}

// 7. the part of the option for a moving V
void MovingChecks(Body& aB)
{
    using O = ov::PoseOverlay;
    const int bones = aB.ev->Skel().n;
    const auto settle = [&](const State& s, bool aMoving, float aTime, ov::Pose& aOut, motionpose::FrameInfo& aInfo) {
        auto in = Inputs(aB, s, true);
        in.hipsFollowClip = in.readyLeanLimit = aMoving;
        aB.ev->Reset();
        motion::MatchResult r;
        r.clip = aB.Clip(s.clip);
        r.clipTime = aTime;
        bool ok = r.clip >= 0;
        for (int f = 0; f < 240 && ok; ++f)
            ok = aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &aInfo);
        aB.ev->ToOv(aB.out.data(), aOut);
        return ok;
    };
    std::vector<int> lower;
    for (int i = 0; i < bones; ++i)
        for (const char* n : {"Hips", "LeftUpLeg", "LeftLeg", "LeftFoot", "LeftToeBase", "RightUpLeg", "RightLeg", "RightFoot", "RightToeBase"})
            if (aB.ovf->BoneName(i) == n)
                lower.push_back(i);
    auto bare = std::make_unique<ov::Pose>(), off = std::make_unique<ov::Pose>(), on = std::make_unique<ov::Pose>();
    motionpose::FrameInfo i0, i1, i2;
    const char *idle = "M_Neutral_Stand_Idle_Loop", *walk = "M_Neutral_Walk_Loop_F", *run = "M_Neutral_Run_Loop_F", *start = "M_Neutral_Run_Start_F_Lfoot";
    float worstPos = 0.0f, worstAngle = 0.0f, before = 0.0f;
    bool ok = lower.size() == 9;
    for (const O o : {O::Pistol1H, O::Pistol2H, O::Rifle})
        for (const int aimState : {0, 1, 2})
            for (const char* clip : {walk, run, start})
            {
                const State s{o, false, true, aimState > 0, aimState == 2, clip, clip}, plain{O::Default, false, true, false, false, clip, clip};
                ok = ok && settle(plain, false, 0.6f, *bare, i0) && settle(s, false, 0.6f, *off, i1) && settle(s, true, 0.6f, *on, i2);
                math::Vec3 p0[ov::kMaxBones], p1[ov::kMaxBones], p2[ov::kMaxBones];
                math::Quat q0[ov::kMaxBones], q1[ov::kMaxBones], q2[ov::kMaxBones];
                ov::MeshPositions(aB.ev->Skel(), *bare, p0, q0);
                ov::MeshPositions(aB.ev->Skel(), *off, p1, q1);
                ov::MeshPositions(aB.ev->Skel(), *on, p2, q2);
                for (const int b : lower)
                {
                    before = std::max(before, gik::Len(p1[b] - p0[b]));
                    worstPos = std::max(worstPos, gik::Len(p2[b] - p0[b]));
                    worstAngle = std::max(worstAngle, ov::AngleDeg(q0[b], q2[b]));
                }
            }
    Check(ok && worstPos < 0.001f && worstAngle < 0.1f && before > 0.05f,
          F("%s moving with a gun: hips and legs of the clip, %.2f cm / %.2f deg off (weapon pose: %.1f cm)", aB.tag.c_str(), worstPos * 100, worstAngle,
            before * 100));
    for (const O o : {O::Pistol2H, O::Rifle})
    {
        const char* gun = o == O::Rifle ? "Rifle" : "Pistol2H";
        const State still{o, false, false, true, false, idle, "Ready"};
        // the authored Ready pose: standing, without the option
        Settle(aB, still, false, *off, i0);
        const Posture ready = aB.Measure(*off);
        const auto gripOf = [&](const ov::Pose& aP) { // the support hand in the frame of the gun
            math::Quat q;
            math::Vec3 w, h;
            math::Quat hq;
            gik::ModelOf(aB.ev->Skel(), aP, aB.ev->GripRig().weaponRight, q, w);
            gik::ModelOf(aB.ev->Skel(), aP, aB.ev->GripRig().left.hand, hq, h);
            return math::QuatRotate(math::QuatInv(q), h - w);
        };
        const math::Vec3 held = gripOf(*off);
        for (const char* clip : {start, run, walk})
            for (const float time : {0.5f, 0.7f, 0.9f, 1.1f})
            {
                const State s{o, false, true, true, false, clip, clip}, plain{O::Default, false, true, false, false, clip, clip};
                ok = settle(plain, false, time, *bare, i0) && settle(s, false, time, *off, i1) && settle(s, true, time, *on, i2);
                const Posture u = aB.Measure(*bare), a = aB.Measure(*off), c = aB.Measure(*on);
                const gik::Rig& rig = aB.ev->GripRig();
                math::Quat q1[ov::kMaxBones], q2[ov::kMaxBones];
                math::Vec3 p1[ov::kMaxBones], p2[ov::kMaxBones];
                ov::MeshPositions(aB.ev->Skel(), *off, p1, q1);
                ov::MeshPositions(aB.ev->Skel(), *on, p2, q2);
                const float gunTurn = ov::AngleDeg(q1[rig.weaponRight], q2[rig.weaponRight]);
                // the support hand against its place on the gun in the standing pose: a run takes the long gun to the end of the arm's reach
                const float g1 = gik::Len(gripOf(*off) - held), g2 = gik::Len(gripOf(*on) - held);
                const float h1 = p1[aB.b.head].z, h2 = p2[aB.b.head].z; // over the floor: the weapon pose also sinks the feet
                std::printf("[moving %s %-8s %s %.1f s] trunk %.1f -> %.1f (unarmed %.1f, Ready %.1f)  head %.1f -> %.1f cm over the floor  gun turn %.2f deg, grip %.2f -> %.2f cm\n",
                            aB.tag.c_str(), gun, clip, time, a.trunk, c.trunk, u.trunk, ready.trunk, h1 * 100, h2 * 100, gunTurn, g1 * 100, g2 * 100);
                Check(ok && c.trunk < std::max(u.trunk, ready.trunk) + 5.0f && c.trunk > u.trunk - 1.0f && h2 > h1 + 0.01f,
                      F("%s %s %s %.1f s: the lean of the clip or of Ready, not the sum", aB.tag.c_str(), gun, clip, time));
                Check(gunTurn < 1.0f && g2 < 0.015f, F("%s %s %s %.1f s: gun %.2f deg, support hand %.2f cm from its place", aB.tag.c_str(), gun, clip, time, gunTurn, g2 * 100));
            }
    }
    const State same[] = {{O::Pistol1H, false, false, true, true, idle, "Pistol1H Aim"},   {O::Pistol2H, false, false, true, false, idle, "Pistol2H Ready"},
                          {O::Pistol2H, false, false, true, true, idle, "Pistol2H Aim"},   {O::Rifle, false, false, true, false, idle, "Rifle Ready"},
                          {O::Rifle, false, false, true, true, idle, "Rifle Aim"},         {O::Pistol2H, true, true, true, true, walk, "Pistol2H crouch walk"},
                          {O::Rifle, true, false, true, false, idle, "Rifle crouch Ready"}, {O::Injured, false, true, false, false, walk, "injured walk"},
                          {O::Injured, true, false, false, false, idle, "injured crouch"}, {O::Default, false, true, false, false, run, "unarmed run"}};
    for (const State& s : same)
    {
        ok = settle(s, false, 0.3f, *off, i1) && settle(s, true, 0.3f, *on, i2);
        float worst = 0.0f;
        for (int b = 0; b < bones; ++b)
            worst = std::max(worst, ov::AngleDeg(off->b[b].r, on->b[b].r));
        Check(ok && std::memcmp(off->b, on->b, sizeof(ov::Xf) * static_cast<size_t>(bones)) == 0,
              F("%s %s: bit-identical with the part for moving (largest %.3f deg)", aB.tag.c_str(), s.name, worst));
    }
    // another weapon from the long gun in Ready, standing
    const State from{O::Rifle, false, false, true, false, idle, "Rifle Ready"};
    const State to[] = {{O::Pistol1H, false, false, true, false, idle, "Pistol1H Ready"}, {O::Pistol1H, false, false, false, false, idle, "Pistol1H Relaxed"},
                        {O::Pistol1H, false, false, true, true, idle, "Pistol1H Aim"},   {O::Pistol2H, false, false, true, false, idle, "Pistol2H Ready"},
                        {O::Default, false, false, false, false, idle, "holster"}};
    for (const State& t : to)
    {
        std::vector<std::pair<float, float>> turns[2];
        motion::MatchResult r;
        r.clip = aB.Clip(idle);
        r.clipTime = 0.3f;
        for (int k = 0; k < 2; ++k)
        {
            aB.ev->Reset();
            motionpose::FrameInfo info;
            for (int f = 0; f < 240; ++f)
            {
                auto in = Inputs(aB, f < 150 ? from : t, true);
                in.hipsFollowClip = in.readyLeanLimit = k == 1;
                aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &info);
                turns[k].emplace_back(info.upright.trunkDeg, info.upright.neckDeg);
            }
        }
        float worst = 0.0f;
        for (size_t f = 0; f < turns[0].size(); ++f)
            worst = std::max({worst, std::fabs(turns[0][f].first - turns[1][f].first), std::fabs(turns[0][f].second - turns[1][f].second)});
        Check(worst < 0.5f, F("%s Rifle Ready -> %s: the limit turns %.2f deg", aB.tag.c_str(), t.name, worst));
    }
    // starting and stopping to run in Ready: no step of the turns
    for (const float fps : {30.0f, 60.0f, 144.0f})
    {
        const float dt = 1.0f / fps;
        aB.ev->Reset();
        motionpose::FrameInfo info;
        float rate = 0.0f, prevT = 0.0f, prevN = 0.0f, t = 0.0f;
        for (int f = 0; f < static_cast<int>(6.0f * fps); ++f)
        {
            const float now = static_cast<float>(f) * dt;
            const bool moving = now >= 2.0f && now < 4.0f;
            auto in = Inputs(aB, State{O::Rifle, false, moving, true, false}, true);
            in.hipsFollowClip = in.readyLeanLimit = true;
            motion::MatchResult r;
            r.clip = aB.Clip(now < 2.0f ? idle : moving ? start : "M_Neutral_Run_Stop_F_Rfoot");
            t = now < 2.0f ? 0.3f : moving ? std::min(now - 2.0f, 1.2f) : std::min(now - 4.0f, 1.2f);
            r.clipTime = t;
            aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n, &info);
            if (f > static_cast<int>(1.0f * fps))
                rate = std::max({rate, std::fabs(info.upright.trunkDeg - prevT) / dt, std::fabs(info.upright.neckDeg - prevN) / dt});
            prevT = info.upright.trunkDeg;
            prevN = info.upright.neckDeg;
        }
        Check(rate <= upright::kTurnRateDeg + 1.0f, F("%s %.0f fps, a run and its stop in Ready: turns change by at most %.0f deg/s", aB.tag.c_str(), fps, rate));
    }
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 7)
    {
        std::printf("usage: %s woman.utppmm woman.utppov woman_style.txt man.utppmm man.utppov man_style.txt\n", argv[0]);
        return 2;
    }
    for (int k = 0; k < 2; ++k)
    {
        Body b;
        b.man = k == 1;
        b.tag = b.man ? "man" : "woman";
        if (!b.Load(argv[1 + k * 3], argv[2 + k * 3], argv[3 + k * 3]))
            continue;
        PostureChecks(b);
        BarrelChecks(b);
        ToggleChecks(b);
        TransitionChecks(b);
        ClipChecks(b);
        MovingChecks(b);
    }
    std::printf("upright posture: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}

// Natural standing posture (mm.naturalStance: src/mm/StandingPosture.hpp, OverlayFrameInputs::naturalStance) in the real evaluator on both
// bodies, together with mm.uprightPosture as in the game:
//   1. standing unarmed and with a two-handed pistol and a long gun, relaxed, ready and aimed: the pelvis, the trunk and the middle of the back
//      come up, the shoulders go back; ankles, feet, gaze and barrel keep their place and direction, the support hand its place on the gun,
//      the gun moves straight back by a few centimetres at most and no leg gets straighter than it may;
//   2. walking, running and crouching: the pelvis and the legs are bit-identical, only the shoulders stay back; a traversal clip and a reload
//      are bit-identical to the option off;
//   3. aiming at a point with the barrel loop on: the barrel error at 2.5 .. 50 m and -30 .. +30 deg does not grow;
//   4. the option switched on and off: no joint jumps, and off again is bit-identical to never on;
//   5. drawing, raising, aiming, holstering, a run start and stop, crouching and a jump at 30 / 60 / 144 fps: no joint moves in one frame
//      noticeably further than without the option;
//   6. the clips themselves: a turn in place keeps the turn of the shoulders against the hips and gets no hop of the pelvis; every start clip
//      after the idle, every stop clip after a loop and a walk begun at 12 phases of its loop get no jump of a knee or of the hips;
//   7. aiming a rifle up, level and down, standing and walking: the stock pass keeps room; the eyes stay at their height over the gun; a V made
//      taller (mm bodyScale) keeps feet, gun and support hand as well.
// Mutations UTPP_STANDING_MUTATION: 1 = the pass never runs (1 fails), 2 = the standing part stays in motion (2 fails), 3 = the head turns with the
// chest (1 fails), 4 = the legs go with the hips (1 fails), 5 = the gun goes with the shoulders (1 fails), 6 = the option has no fade (4 fails),
// 7 = the chest loses its own turn against the pelvis (6 fails), 8 = the pelvis is lifted while both legs have the room (6 fails), 9 = a straight
// knee goes where the clip has it (6 fails).
#include "../src/mm/MotionPose.hpp"
#include "../src/mm/VisualRootFrame.hpp"
#include "BodyHeightSliders.hpp"
#include "TestFailFast.hpp"

#include <algorithm>
#include <array>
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
constexpr float kDeg = 180.0f / math::kPi;
constexpr float kMuzzle = 0.25f;
using O = ov::PoseOverlay;
constexpr const char *kIdle = "M_Neutral_Stand_Idle_Loop", *kWalk = "M_Neutral_Walk_Loop_F", *kRun = "M_Neutral_Run_Loop_F";

struct Pose3 // a pose in the frame of the character
{
    math::Vec3 p[ov::kMaxBones];
    math::Quat q[ov::kMaxBones];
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
    standing::Bones b;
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
        math::Quat rest[ov::kMaxBones];
        for (uint32_t i = 0; i < n; ++i)
            for (int k = 0; k < ev->Skel().n; ++k)
                if (db->BoneName(i) == ovf->BoneName(k))
                {
                    const auto& r = db->RigRest(i);
                    rest[k] = math::QuatNormalize(math::Quat{r.qx, r.qy, r.qz, r.qw});
                }
        b = standing::FindBones(ev->Skel(), rest, [&](int i) { return ovf->BoneName(i); });
        Check(b.ok, tag + ": bones of the pass");
        return b.ok;
    }
    int Clip(const char* aName) const
    {
        for (uint32_t c = 0; c < db->NumClips(); ++c)
            if (db->ClipName(c) == aName)
                return static_cast<int>(c);
        return -1;
    }
    void Mesh(Pose3& aOut)
    {
        auto pose = std::make_unique<ov::Pose>();
        ev->ToOv(out.data(), *pose);
        ov::MeshPositions(ev->Skel(), *pose, aOut.p, aOut.q);
    }
};

struct State
{
    O overlay = O::Default;
    bool crouch = false, moving = false, ready = false, aim = false;
    const char* clip = kIdle;
    const char* name = "";
};

motionpose::OverlayFrameInputs Inputs(const Body& aB, const State& aS, bool aOn)
{
    motionpose::OverlayFrameInputs in;
    in.bodyWoman = !aB.man;
    in.maleIdlePistolStance = aB.man;
    in.keepStanceOnDraw = in.uprightPosture = in.hipsFollowClip = in.readyLeanLimit = true;
    in.machine.style = aB.man ? ov::Style::Masculine : ov::Style::Feminine;
    in.machine.overlay = aS.overlay;
    in.machine.crouch = aS.crouch;
    in.machine.moving = in.machine.hasVelocity = aS.moving;
    in.machine.wantsReady = aS.ready;
    in.machine.wantsToAim = aS.aim;
    in.authoredTwoHandGrip = aS.overlay == O::Pistol2H || aS.overlay == O::Rifle;
    in.supportGrip = aS.overlay == O::Rifle ? sgrip::Of(14) : nullptr; // an entry with stock contact
    in.naturalStance = aOn;
    return in;
}

bool Settle(Body& aB, const State& aS, bool aOn, Pose3& aOut, motionpose::FrameInfo& aInfo, std::vector<BoneTransform>* aRaw = nullptr,
            float aAoScale = 1.0f, bool aMontage = false, float aBodyScale = 1.0f)
{
    aB.ev->Reset();
    auto in = Inputs(aB, aS, aOn);
    in.aoScale = aAoScale;
    in.montageBase = aMontage;
    in.bodyScale = aBodyScale;
    motion::MatchResult r;
    r.clip = aB.Clip(aS.clip);
    r.clipTime = 0.3f;
    bool ok = r.clip >= 0;
    for (int f = 0; f < 240 && ok; ++f)
        ok = aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &aInfo);
    aB.Mesh(aOut);
    if (aRaw)
        *aRaw = aB.out;
    return ok;
}

float ShouldersAhead(const Body& aB, const Pose3& aP) // cm, shoulder joints ahead of the neck joint, in the chest's heading
{
    const math::Vec3 f = math::QuatRotate(math::QuatMul(aP.q[aB.b.spine[3]], math::QuatInv(aB.b.bind[aB.b.spine[3]])), math::Vec3{0, 1, 0});
    const float l = std::sqrt(f.x * f.x + f.y * f.y);
    const math::Vec3 mid = (aP.p[aB.b.arm[0]] + aP.p[aB.b.arm[1]]) * 0.5f - aP.p[aB.b.neck];
    return (mid.x * f.x + mid.y * f.y) / std::max(l, 1e-4f) * 100.0f;
}
float KneeDeg(const Body& aB, const Pose3& aP, int aSide)
{
    const int* l = aB.b.leg[aSide];
    math::Vec3 a, c;
    gik::Norm(aP.p[l[1]] - aP.p[l[0]], a);
    gik::Norm(aP.p[l[2]] - aP.p[l[1]], c);
    return std::acos(std::clamp(math::Dot(a, c), -1.0f, 1.0f)) * kDeg;
}

void PostureChecks(Body& aB)
{
    const State states[] = {{O::Default, false, false, false, false, kIdle, "unarmed"},
                            {O::Pistol2H, false, false, false, false, kIdle, "Pistol2H Relaxed"},
                            {O::Pistol2H, false, false, true, false, kIdle, "Pistol2H Ready"},
                            {O::Pistol2H, false, false, true, true, kIdle, "Pistol2H Aim"},
                            {O::Rifle, false, false, false, false, kIdle, "Rifle Relaxed"},
                            {O::Rifle, false, false, true, false, kIdle, "Rifle Ready"},
                            {O::Rifle, false, false, true, true, kIdle, "Rifle Aim"},
                            {O::Pistol1H, false, false, true, true, kIdle, "Pistol1H Aim"}};
    const gik::Rig& rig = aB.ev->GripRig();
    const auto& b = aB.b;
    for (const State& s : states)
    {
        auto p0 = std::make_unique<Pose3>(), p1 = std::make_unique<Pose3>();
        motionpose::FrameInfo i0, i1;
        const bool ok = Settle(aB, s, false, *p0, i0) && Settle(aB, s, true, *p1, i1);
        const auto pitch = [&](const Pose3& p, int k) { return standing::PitchFromBind(p.q[k], b.bind[k]); };
        const float lean0 = upright::PitchDeg(p0->p[b.hips], p0->p[b.neck]), lean1 = upright::PitchDeg(p1->p[b.hips], p1->p[b.neck]);
        const float kink0 = pitch(*p0, b.spine[2]) - pitch(*p0, b.spine[3]), kink1 = pitch(*p1, b.spine[2]) - pitch(*p1, b.spine[3]);
        const float sh0 = ShouldersAhead(aB, *p0), sh1 = ShouldersAhead(aB, *p1);
        float ankle = 0.0f, foot = 0.0f;
        for (int k = 0; k < 2; ++k)
        {
            ankle = std::max(ankle, gik::Len(p1->p[b.leg[k][2]] - p0->p[b.leg[k][2]]) * 100.0f);
            foot = std::max(foot, ov::AngleDeg(p0->q[b.leg[k][2]], p1->q[b.leg[k][2]]));
        }
        const float head = ov::AngleDeg(p0->q[b.head], p1->q[b.head]);
        const float knee = std::min(KneeDeg(aB, *p1, 0) - std::min(KneeDeg(aB, *p0, 0), 12.0f), KneeDeg(aB, *p1, 1) - std::min(KneeDeg(aB, *p0, 1), 12.0f));
        const math::Vec3 gun = (p1->p[rig.weaponRight] - p0->p[rig.weaponRight]) * 100.0f;
        const float gunTurn = ov::AngleDeg(p0->q[rig.weaponRight], p1->q[rig.weaponRight]);
        const float grip = std::fabs(gik::Len(p1->p[rig.left.hand] - p1->p[rig.weaponRight]) - gik::Len(p0->p[rig.left.hand] - p0->p[rig.weaponRight])) * 100.0f;
        std::printf("[posture %s %-16s] pelvis %5.1f -> %4.1f, lean %5.1f -> %5.1f, back over chest %5.1f -> %4.1f deg, shoulders ahead %4.1f -> %3.1f cm; "
                    "ankles %.2f cm, feet %.2f deg, head %.2f deg, knees %.0f / %.0f -> %.0f / %.0f, gun %+.1f %+.1f %+.1f cm %.2f deg, grip %.2f cm (item grip %.2f -> %.2f, hand twist %.0f -> %.0f)\n",
                    aB.tag.c_str(), s.name, pitch(*p0, b.hips), pitch(*p1, b.hips), lean0, lean1, kink0, kink1, sh0, sh1, ankle, foot, head, KneeDeg(aB, *p0, 0),
                    KneeDeg(aB, *p0, 1), KneeDeg(aB, *p1, 0), KneeDeg(aB, *p1, 1), gun.x, gun.y, gun.z, gunTurn, grip,
                    i0.supportGripWeight, i1.supportGripWeight, i0.supportTwistAfterDeg, i1.supportTwistAfterDeg);
        const char* t = aB.tag.c_str();
        Check(ok && i1.standing.applied && !i0.standing.applied && pitch(*p1, b.hips) < pitch(*p0, b.hips) - 3.0f && lean1 < lean0 - 3.0f &&
                  std::fabs(kink1) < std::max(4.0f, std::fabs(kink0) * 0.6f) && sh1 < sh0 - 1.5f && sh1 < 9.0f,
              F("%s %s: pelvis, back and shoulders come up", t, s.name));
        Check(ankle < 0.1f && foot < 0.3f, F("%s %s: the feet stay (%.2f cm, %.2f deg)", t, s.name, ankle, foot));
        Check(knee > -0.5f, F("%s %s: no leg straighter than before or than 12 deg of knee bend", t, s.name));
        Check(head < (s.overlay == O::Default ? 2.5f : 0.5f), F("%s %s: the head keeps its direction (%.2f deg)", t, s.name, head));
        if (s.overlay == O::Pistol2H || s.overlay == O::Rifle)
        {
            // a hand that was short of the gun (weight below 1) may come onto it
            const bool fuller = i0.supportGripWeight < 0.98f && i1.supportGripWeight > 0.99f && grip < 1.5f;
            Check(gunTurn < 1.0f && (grip < 0.5f || fuller), F("%s %s: gun %.2f deg, support hand %.2f cm kept (weight %.2f -> %.2f)", t, s.name, gunTurn, grip,
                                                               i0.supportGripWeight, i1.supportGripWeight));
            Check(std::fabs(gun.x) < 1.5f && std::fabs(gun.z) < 2.5f && gun.y < 0.8f && gun.y > -8.0f,
                  F("%s %s: the gun moves back by %.1f cm at most a few", t, s.name, -gun.y));
        }
    }
}

void UntouchedChecks(Body& aB)
{
    const State same[] = {{O::Default, false, true, false, false, kWalk, "unarmed walk"},  {O::Default, false, true, false, false, kRun, "unarmed run"},
                          {O::Pistol2H, false, true, true, true, kWalk, "Pistol2H Aim walk"}, {O::Rifle, false, true, true, false, kRun, "Rifle Ready run"},
                          {O::Default, true, false, false, false, "M_Neutral_Crouch_Idle_Loop", "unarmed crouch"},
                          {O::Rifle, true, false, true, true, "M_Neutral_Crouch_Idle_Loop", "Rifle crouch Aim"}};
    auto p0 = std::make_unique<Pose3>(), p1 = std::make_unique<Pose3>();
    std::vector<BoneTransform> r0, r1;
    motionpose::FrameInfo i;
    for (State s : same)
    {
        if (aB.Clip(s.clip) < 0)
            s.clip = kIdle;
        const bool ok = Settle(aB, s, false, *p0, i, &r0) && Settle(aB, s, true, *p1, i, &r1);
        bool legs = true;
        for (const int k : {aB.b.hips, aB.b.leg[0][0], aB.b.leg[0][1], aB.b.leg[0][2], aB.b.leg[1][0], aB.b.leg[1][1], aB.b.leg[1][2]})
            legs = legs && gik::Len(p1->p[k] - p0->p[k]) < 1e-5f && ov::AngleDeg(p0->q[k], p1->q[k]) < 0.03f;
        // a ready rifle: the support arm has little room beside the chest, so its clavicle goes back less
        Check(ok && legs && ShouldersAhead(aB, *p1) < ShouldersAhead(aB, *p0) - (s.overlay == O::Rifle && !s.aim ? 1.0f : 1.5f),
              F("%s %s: pelvis and legs unchanged, shoulders %.1f -> %.1f cm ahead", aB.tag.c_str(), s.name, ShouldersAhead(aB, *p0), ShouldersAhead(aB, *p1)));
    }
    const State aim{O::Rifle, false, false, true, true};
    bool ok = Settle(aB, aim, false, *p0, i, &r0, 0.0f) && Settle(aB, aim, true, *p1, i, &r1, 0.0f);
    // the woman's shoulder width has the amount of the option in a reload too: only the trunk and the legs are compared for her
    bool trunk = ok;
    for (const int k : {aB.b.hips, aB.b.spine[0], aB.b.spine[1], aB.b.spine[2], aB.b.spine[3], aB.b.neck, aB.b.head, aB.b.leg[0][1], aB.b.leg[1][1]})
        trunk = trunk && gik::Len(p1->p[k] - p0->p[k]) < 1e-5f && ov::AngleDeg(p0->q[k], p1->q[k]) < 0.03f;
    Check(trunk && (!aB.man || std::memcmp(r0.data(), r1.data(), sizeof(BoneTransform) * aB.n) == 0), aB.tag + ": a reload keeps the authored torso");
    const State vault{O::Default, false, true, false, false, kRun};
    ok = Settle(aB, vault, false, *p0, i, &r0, 1.0f, true) && Settle(aB, vault, true, *p1, i, &r1, 1.0f, true);
    Check(ok && std::memcmp(r0.data(), r1.data(), sizeof(BoneTransform) * aB.n) == 0, aB.tag + ": a traversal clip is bit-identical");
}

float Elevation(const math::Vec3& aV) { return std::atan2(aV.z, std::sqrt(aV.x * aV.x + aV.y * aV.y)) * kDeg; }
float Heading(const math::Vec3& aV) { return std::atan2(-aV.x, aV.y) * kDeg; }

void BarrelChecks(Body& aB)
{
    const gik::Rig& rig = aB.ev->GripRig();
    auto pose = std::make_unique<Pose3>();
    for (const O o : {O::Pistol2H, O::Rifle})
    {
        float worst[2] = {}, errOf[2][12] = {}, rise = -1e9f;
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
                    const float p = pitch / kDeg;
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
                    aB.Mesh(*pose);
                    const math::Vec3 barrel = math::QuatRotate(pose->q[rig.weaponRight], math::Vec3{0.0f, 1.0f, 0.0f});
                    const math::Vec3 want = point - (pose->p[rig.weaponRight] + barrel * kMuzzle);
                    const float err = std::max(std::fabs(Elevation(barrel) - Elevation(want)), std::fabs(Heading(barrel) - Heading(want)));
                    worst[on] = std::max(worst[on], err);
                    errOf[on][cell] = err;
                    if (on == 1)
                        rise = std::max(rise, err - errOf[0][cell]);
                    ++cell;
                }
        }
        const char* name = o == O::Rifle ? "Rifle" : "Pistol2H";
        Check(rise <= 0.25f, F("%s %s: the barrel keeps its aim (worst error %.2f -> %.2f deg, largest increase at one point %.2f)", aB.tag.c_str(), name,
                               worst[0], worst[1], rise));
    }
}

const int* Joints(const Body& aB, const gik::Rig& aRig, int (&aOut)[9])
{
    const int j[9] = {aB.b.hips, aB.b.neck, aB.b.head, aB.b.arm[0], aB.b.arm[1], aRig.left.hand, aRig.right.hand, aB.b.leg[0][1], aB.b.leg[1][1]};
    std::copy(j, j + 9, aOut);
    return aOut;
}

void ToggleChecks(Body& aB)
{
    const State states[] = {{O::Default, false, false, false, false, kIdle, "unarmed"}, {O::Pistol2H, false, false, true, true, kIdle, "Pistol2H Aim"},
                            {O::Rifle, false, false, true, false, kIdle, "Rifle Ready"}};
    int joints[9];
    Joints(aB, aB.ev->GripRig(), joints);
    auto now = std::make_unique<Pose3>(), prev = std::make_unique<Pose3>(), first = std::make_unique<Pose3>();
    for (const State& s : states)
        for (const float fps : {30.0f, 144.0f})
        {
            const float dt = 1.0f / fps;
            motion::MatchResult r;
            r.clip = aB.Clip(s.clip);
            r.clipTime = 0.3f;
            aB.ev->Reset();
            auto in = Inputs(aB, s, false);
            for (int f = 0; f < static_cast<int>(4 * fps); ++f)
                aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n);
            const std::vector<BoneTransform> before = aB.out;
            aB.Mesh(*first);
            *prev = *first;
            float step = 0.0f, total = 0.0f;
            for (int phase = 0; phase < 2; ++phase)
            {
                in.naturalStance = phase == 0;
                for (int f = 0; f < static_cast<int>(2.0f * fps); ++f)
                {
                    aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n);
                    aB.Mesh(*now);
                    for (const int k : joints)
                    {
                        step = std::max(step, gik::Len(now->p[k] - prev->p[k]) * 100.0f);
                        total = std::max(total, gik::Len(now->p[k] - first->p[k]) * 100.0f);
                    }
                    *prev = *now;
                }
            }
            const float bound = 2.0f * total * dt / standing::kFadeSeconds + 0.05f;
            Check(total > 3.0f && step <= bound, F("%s %s %.0f fps: switching the option, largest step %.2f cm <= %.2f (of %.1f)", aB.tag.c_str(), s.name, fps,
                                                   step, bound, total));
            Check(std::memcmp(before.data(), aB.out.data(), sizeof(BoneTransform) * aB.n) == 0,
                  F("%s %s %.0f fps: off again is bit-identical", aB.tag.c_str(), s.name, fps));
        }
}

// Largest way of each joint in one frame over the changes of state, with and without the option.
void TransitionChecks(Body& aB)
{
    struct Change
    {
        const char* name;
        State from, to;
        float airTo;
    };
    const State idle{}, relaxed{O::Pistol2H}, ready{O::Pistol2H, false, false, true}, aim{O::Pistol2H, false, false, true, true}, rifle{O::Rifle},
        rifleReady{O::Rifle, false, false, true}, rifleAim{O::Rifle, false, false, true, true};
    const Change changes[] = {{"draw and holster a pistol", idle, relaxed, 0.0f},
                              {"raise and lower a pistol", relaxed, ready, 0.0f},
                              {"aim a pistol", ready, aim, 0.0f},
                              {"draw and holster a rifle", idle, rifle, 0.0f},
                              {"raise and lower a rifle", rifle, rifleReady, 0.0f},
                              {"aim a rifle", rifleReady, rifleAim, 0.0f},
                              {"run and stop", idle, {O::Default, false, true, false, false, kRun}, 0.0f},
                              {"crouch", idle, {O::Default, true}, 0.0f},
                              {"jump", idle, idle, 1.0f}};
    int joints[9];
    Joints(aB, aB.ev->GripRig(), joints);
    auto now = std::make_unique<Pose3>(), prev = std::make_unique<Pose3>();
    for (const Change& c : changes)
        for (const float fps : {30.0f, 60.0f, 144.0f})
        {
            const float dt = 1.0f / fps;
            float step[2] = {}, extra = 0.0f;
            std::vector<std::vector<float>> way[2];
            for (int on = 0; on < 2; ++on)
            {
                aB.ev->Reset();
                float air = 0.0f;
                bool have = false;
                int clip = -1;
                for (int leg = 0; leg < 3; ++leg) // from, to, from
                {
                    const State& s = leg == 1 ? c.to : c.from;
                    motion::MatchResult r;
                    r.clip = aB.Clip(s.clip);
                    r.clipTime = 0.3f;
                    for (int f = 0; f < static_cast<int>((leg == 0 ? 3.0f : 1.2f) * fps); ++f)
                    {
                        const float want = leg == 1 ? c.airTo : 0.0f;
                        air += std::clamp(want - air, -dt / 0.2f, dt / 0.2f);
                        auto in = Inputs(aB, s, on == 1);
                        in.machine.airW = air;
                        r.jumped = r.blend.valid = clip >= 0 && r.clip != clip; // the driver blends every change of the clip
                        r.blend.blendTime = 0.3f;
                        clip = r.clip;
                        aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n);
                        aB.Mesh(*now);
                        if (have && leg > 0)
                        {
                            std::vector<float> d(9);
                            for (int k = 0; k < 9; ++k)
                            {
                                d[k] = gik::Len(now->p[joints[k]] - prev->p[joints[k]]) * 100.0f;
                                step[on] = std::max(step[on], d[k]);
                            }
                            way[on].push_back(d);
                        }
                        *prev = *now;
                        have = true;
                    }
                }
            }
            for (size_t f = 0; f < way[0].size() && f < way[1].size(); ++f)
                for (int k = 0; k < 9; ++k)
                    extra = std::max(extra, way[1][f][k] - way[0][f][k]);
            // the way of the fade itself (up to 14 cm of a hand in 0.2 s, three halves for the ends of the curve) and a tenth of the
            // way the change itself takes
            const float bound = 1.5f * 14.0f * dt / 0.2f + 0.1f * step[0];
            Check(extra <= bound && step[1] <= step[0] + bound * 0.6f + 0.1f,
                  F("%s %.0f fps, %s: largest step %.2f -> %.2f cm, added in one frame at most %.2f (<= %.2f)", aB.tag.c_str(), fps, c.name, step[0], step[1],
                    extra, bound));
        }
}
// One played sequence, 60 fps: the joints the clip checks look at.
struct Track
{
    std::vector<math::Vec3> hips, knee[2], ankle[2];
    std::vector<float> twist; // shoulder line against hip line, deg
};
struct Part
{
    int clip = -1;
    float start = 0.0f;
    int frames = 0, movingFrames = 0; // V counts as moving for the first movingFrames of the part
    bool loop = true;
};
void Play(Body& aB, const State& aS, bool aOn, const std::vector<Part>& aParts, float aFps, size_t aFrom, Track& aOut)
{
    aB.ev->Reset();
    auto pose = std::make_unique<Pose3>();
    int prev = -1;
    for (size_t k = 0; k < aParts.size(); ++k)
    {
        const Part& part = aParts[k];
        const auto& c = aB.db->Clip(part.clip);
        const float len = (c.numFrames - 1) / aB.db->Header().fps;
        float t = part.start;
        for (int f = 0; f < part.frames; ++f, t += 1.0f / aFps)
        {
            State s = aS;
            s.moving = f < part.movingFrames;
            auto in = Inputs(aB, s, aOn);
            motion::MatchResult r;
            r.clip = part.clip;
            r.clipTime = part.loop ? std::fmod(t, len) : std::fmin(t, len);
            r.jumped = r.blend.valid = prev >= 0 && prev != part.clip;
            r.blend.blendTime = 0.3f;
            prev = part.clip;
            aB.ev->Evaluate(1.0f / aFps, r, in, aB.out.data(), aB.n);
            if (k < aFrom)
                continue;
            aB.Mesh(*pose);
            aOut.hips.push_back(pose->p[aB.b.hips]);
            for (int e = 0; e < 2; ++e)
            {
                aOut.knee[e].push_back(pose->p[aB.b.leg[e][1]]);
                aOut.ankle[e].push_back(pose->p[aB.b.leg[e][2]]);
            }
            const math::Vec3 a = pose->p[aB.b.arm[1]] - pose->p[aB.b.arm[0]], h = pose->p[aB.b.leg[1][0]] - pose->p[aB.b.leg[0][0]];
            const float d = (std::atan2(a.y, a.x) - std::atan2(h.y, h.x)) * kDeg;
            aOut.twist.push_back(d - 360.0f * std::round(d / 360.0f));
        }
    }
}
float ExtraStep(const std::vector<math::Vec3>& a0, const std::vector<math::Vec3>& a1) // cm: way of a joint in one frame beyond that without the option
{
    float extra = 0.0f;
    for (size_t f = 1; f < a0.size() && f < a1.size(); ++f)
        extra = std::max(extra, (gik::Len(a1[f] - a1[f - 1]) - gik::Len(a0[f] - a0[f - 1])) * 100.0f);
    return extra;
}
float LargestStep(const std::vector<math::Vec3>& a) // cm
{
    float step = 0.0f;
    for (size_t f = 1; f < a.size(); ++f)
        step = std::max(step, gik::Len(a[f] - a[f - 1]) * 100.0f);
    return step;
}

void ClipChecks(Body& aB)
{
    const char* t = aB.tag.c_str();
    const int idle = aB.Clip(kIdle), walk = aB.Clip(kWalk), run = aB.Clip(kRun);
    const State unarmed{}, rifleAim{O::Rifle, false, false, true, true};
    // turns in place, one evaluation per clip frame
    {
        const float fps = aB.db->Header().fps;
        float range[2] = {}, hop = 0.0f, ankle = 0.0f;
        int turns = 0;
        for (uint32_t c = 0; c < aB.db->NumClips(); ++c)
        {
            if (std::string(aB.db->ClipName(c)).rfind("M_Neutral_Stand_Turn_", 0) != 0)
                continue;
            ++turns;
            Track tr[2];
            for (int on = 0; on < 2; ++on)
            {
                Play(aB, unarmed, on == 1, {{idle, 0.3f, static_cast<int>(fps)}, {static_cast<int>(c), 0.0f, static_cast<int>(aB.db->Clip(c).numFrames), 0, false}},
                     fps, 1, tr[on]);
                const auto mm = std::minmax_element(tr[on].twist.begin(), tr[on].twist.end());
                range[on] = std::max(range[on], *mm.second - *mm.first);
            }
            for (size_t f = 0; f < tr[0].hips.size(); ++f)
            {
                if (f > 0)
                    hop = std::max(hop, std::fabs((tr[1].hips[f].z - tr[0].hips[f].z) - (tr[1].hips[f - 1].z - tr[0].hips[f - 1].z)) * 100.0f);
                for (int e = 0; e < 2; ++e)
                    ankle = std::max(ankle, gik::Len(tr[1].ankle[e][f] - tr[0].ankle[e][f]) * 100.0f);
            }
        }
        Check(turns >= 8 && range[1] >= 0.9f * range[0], F("%s: %d turns in place keep the turn of the shoulders (%.1f -> %.1f deg)", t, turns, range[0], range[1]));
        Check(turns >= 8 && hop <= 0.5f && ankle < 0.15f, F("%s: turns in place: added height of the hips changes %.2f cm per clip frame at most, ankles %.2f cm", t, hop, ankle));
    }
    // every start clip after the idle, every stop clip after a loop
    for (const State& s : {unarmed, rifleAim})
    {
        float knee = 0.0f, hips = 0.0f;
        std::string at;
        int clips = 0;
        for (uint32_t c = 0; c < aB.db->NumClips(); ++c)
        {
            const std::string n(aB.db->ClipName(c));
            const bool stop = n.find("_Stop_") != n.npos;
            if (n.rfind("M_Neutral_", 0) != 0 || n.find("Crouch") != n.npos || n.find("Jump") != n.npos || (!stop && n.find("_Start_") == n.npos) ||
                (s.aim && n.find("Sprint") != n.npos))
                continue;
            ++clips;
            const int loop = n.find("Walk") != n.npos ? walk : run;
            std::vector<Part> parts = {{idle, 0.3f, 50}, {static_cast<int>(c), 0.0f, 45, 45, false}};
            if (stop)
                parts = {{loop, 0.3f, 20, 20}, {static_cast<int>(c), 0.0f, 55, 18, false}, {idle, 0.3f, 30}};
            Track tr[2];
            for (int on = 0; on < 2; ++on)
                Play(aB, s, on == 1, parts, 60.0f, 1, tr[on]);
            const float k = std::max(ExtraStep(tr[0].knee[0], tr[1].knee[0]), ExtraStep(tr[0].knee[1], tr[1].knee[1]));
            if (k > knee)
                knee = k, at = n;
            hips = std::max(hips, LargestStep(tr[1].hips) - LargestStep(tr[0].hips));
        }
        Check(clips >= 20 && knee <= 2.5f && hips <= 0.8f, F("%s %s: %d start and stop clips add at most %.2f cm to a knee step (%s), %.2f cm to the largest hip step", t,
                                                             s.aim ? "Rifle Aim" : "unarmed", clips, knee, at.c_str(), hips));
    }
    // a walk begun and ended at 12 phases of its loop
    float knee = 0.0f;
    const auto& w = aB.db->Clip(walk);
    for (int ph = 0; ph < 12; ++ph)
    {
        Track tr[2];
        for (int on = 0; on < 2; ++on)
            Play(aB, unarmed, on == 1, {{idle, 0.3f, 60}, {walk, (w.numFrames - 1) / aB.db->Header().fps * ph / 12.0f, 50, 50}, {idle, 0.3f + 0.4f * ph, 50}}, 60.0f, 1, tr[on]);
        knee = std::max({knee, ExtraStep(tr[0].knee[0], tr[1].knee[0]), ExtraStep(tr[0].knee[1], tr[1].knee[1])});
    }
    Check(knee <= 2.2f, F("%s: a walk begun at 12 phases adds at most %.2f cm to a knee step", t, knee));
}

void GunChecks(Body& aB)
{
    const char* t = aB.tag.c_str();
    const gik::Rig& rig = aB.ev->GripRig();
    auto p0 = std::make_unique<Pose3>(), p1 = std::make_unique<Pose3>();
    motionpose::FrameInfo i0, i1;
    // the stock pass (its shift is clamped at 0.12 m) with the three rifles that need it most
    float shift = 0.0f, gap = 0.0f, gap0 = 0.0f;
    auto shown = std::make_unique<ov::Pose>();
    int pocketBone = -1;
    for (int k = 0; k < aB.ev->Skel().n; ++k)
        if (aB.ovf->BoneName(k) == sgrip::kPocketBone)
            pocketBone = k;
    for (const int gun : {12, 15, 18})
        for (const bool moving : {false, true})
            for (const float pitch : {-30.0f, 0.0f, 30.0f})
                for (int on = 0; on < 2; ++on)
                {
                    const State s{O::Rifle, false, moving, true, true, moving ? kWalk : kIdle};
                    auto in = Inputs(aB, s, on == 1);
                    in.supportGrip = sgrip::Of(gun);
                    in.haveAim = true;
                    in.aimPitchDeg = pitch;
                    motion::MatchResult r;
                    r.clip = aB.Clip(s.clip);
                    r.clipTime = 0.3f;
                    aB.ev->Reset();
                    motionpose::FrameInfo i;
                    for (int f = 0; f < 180; ++f)
                        aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &i);
                    aB.ev->ToOv(aB.out.data(), *shown);
                    (on ? gap : gap0) = std::max(on ? gap : gap0, std::fabs(sgrip::StockGap(aB.ev->Skel(), *shown, rig, pocketBone,
                        aB.man ? sgrip::kPocketMan : sgrip::kPocketWoman, *in.supportGrip)) * 100.0f);
                    if (on)
                        shift = std::max(shift, std::fabs(i.stockShiftM) * 100.0f);
                }
    Check(shift <= 11.0f && gap <= 0.5f, F("%s: the stock pass moves the rifle %.1f cm at most (of 12), the stock stays on the shoulder (%.2f -> %.2f cm)", t, shift, gap0, gap));
    for (const O o : {O::Pistol2H, O::Rifle})
    {
        const State s{o, false, false, true, true};
        const bool ok = Settle(aB, s, false, *p0, i0) && Settle(aB, s, true, *p1, i1);
        const float rise = ((p1->p[aB.b.head].z - p1->p[rig.weaponRight].z) - (p0->p[aB.b.head].z - p0->p[rig.weaponRight].z)) * 100.0f;
        Check(ok && std::fabs(rise) <= 1.5f, F("%s %s: the head stays at its height over the gun (%+.2f cm)", t, o == O::Rifle ? "Rifle" : "Pistol2H", rise));
    }
    for (const float cm : heightsliders::kSentCm[aB.man ? 1 : 0]) // the height slider at -10, 0 and 10
    for (const State& s : {State{}, State{O::Pistol2H, false, false, true, true}, State{O::Rifle, false, false, true, true}, State{O::Rifle, false, false, true}})
    {
        const float scale = bodyscale::FactorOf(aB.man ? 1 : 0, cm);
        const bool ok = Settle(aB, s, false, *p0, i0, nullptr, 1.0f, false, scale) && Settle(aB, s, true, *p1, i1, nullptr, 1.0f, false, scale);
        float ankle = 0.0f, grip = 0.0f;
        for (int e = 0; e < 2; ++e)
            ankle = std::max(ankle, gik::Len(p1->p[aB.b.leg[e][2]] - p0->p[aB.b.leg[e][2]]) * 100.0f);
        if (s.overlay != O::Default)
            grip = std::fabs(gik::Len(p1->p[rig.left.hand] - p1->p[rig.weaponRight]) - gik::Len(p0->p[rig.left.hand] - p0->p[rig.weaponRight])) * 100.0f;
        const bool fuller = scale == 1.0f && i0.supportGripWeight < 0.98f && i1.supportGripWeight > 0.99f && grip < 1.5f; // as in PostureChecks
        Check(ok && ankle < 0.1f && (grip < 0.5f || fuller) && ShouldersAhead(aB, *p1) < ShouldersAhead(aB, *p0) - 1.5f,
              F("%s, %.1f %% taller, overlay %d: ankles %.2f cm, support hand %.2f cm (weight %.2f -> %.2f), shoulders %.1f -> %.1f cm", t, (scale - 1.0f) * 100.0f,
                static_cast<int>(s.overlay), ankle, grip, i0.supportGripWeight, i1.supportGripWeight, ShouldersAhead(aB, *p0), ShouldersAhead(aB, *p1)));
    }
}

// The shares of the clavicle amounts (standing::Apply, last parameters, left and right): 1 = the pass as it is, bit for bit; 0 = the
// clavicles stay on the chest as they come and everything else of the posture is there.
void GirdleShareChecks(Body& aB)
{
    const ov::Skeleton& sk = aB.ev->Skel();
    auto pose = std::make_unique<Pose3>();
    bool same = true, kept = true, rest = true, each = true;
    float turned = 1e9f;
    for (const State& s : {State{}, State{O::Default, false, true, false, false, kWalk}, State{O::Pistol2H, false, false, true}, State{O::Rifle, false, false, true, true}})
    {
        motionpose::FrameInfo info;
        const bool ok = Settle(aB, s, false, *pose, info);
        auto from = std::make_unique<ov::Pose>();
        aB.ev->ToOv(aB.out.data(), *from);
        std::unique_ptr<ov::Pose> to[4]; // the default, share 1, share 0, share 0 on the left and 1 on the right
        standing::Result r[4];
        bool ran = ok;
        for (int k = 0; k < 4; ++k)
        {
            to[k] = std::make_unique<ov::Pose>(*from);
            const ov::OverlayMachine& m = aB.ev->FadeMachine();
            const standing::Amounts* t = aB.man ? standing::kMan : standing::kWoman;
            ran = (k == 0 ? standing::Apply(sk, aB.b, aB.ev->GripRig(), m, t, 1.0f, 0.0f, *to[k], r[k])
                          : standing::Apply(sk, aB.b, aB.ev->GripRig(), m, t, 1.0f, 0.0f, *to[k], r[k], k == 1 ? 1.0f : 0.0f, k == 2 ? 0.0f : 1.0f)) && ran;
        }
        same = same && ran && std::memcmp(to[0]->b, to[1]->b, sizeof(to[0]->b[0]) * sk.n) == 0;
        for (int e = 0; e < 2; ++e)
        {
            const int c = aB.b.clav[e];
            kept = kept && ov::AngleDeg(from->b[c].r, to[2]->b[c].r) < 0.05f;
            turned = std::min(turned, ov::AngleDeg(from->b[c].r, to[1]->b[c].r));
            each = each && std::memcmp(&to[3]->b[c], &to[e ? 1 : 2]->b[c], sizeof(to[3]->b[c])) == 0;
        }
        for (const int b : {aB.b.hips, aB.b.spine[0], aB.b.spine[1], aB.b.spine[2], aB.b.spine[3], aB.b.neck, aB.b.neck1, aB.b.head})
            rest = rest && std::memcmp(&to[1]->b[b], &to[2]->b[b], sizeof(to[1]->b[b])) == 0;
    }
    Check(same, aB.tag + ": share 1 of the clavicle amounts is the pass as it is, bit for bit");
    Check(kept && rest && turned > 3.0f, F("%s: share 0 leaves the clavicles on the chest (share 1 turns them %.1f deg or more) and keeps the rest", aB.tag.c_str(), turned));
    Check(each, aB.tag + ": each clavicle has its own share");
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
        UntouchedChecks(b);
        BarrelChecks(b);
        ToggleChecks(b);
        TransitionChecks(b);
        ClipChecks(b);
        GunChecks(b);
        GirdleShareChecks(b);
    }
    std::printf("natural standing posture: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}

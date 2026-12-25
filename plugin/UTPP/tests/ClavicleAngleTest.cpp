// Clavicle angle of both bodies (src/mm/ClavicleAngle.hpp, OverlayFrameInputs::ownFigure) in the real evaluator, on the poses of the standing
// posture test, with the natural standing posture off and on:
//   1. share 0: byte-identical, whatever the other inputs of the pass are; the rules of the band and of the average;
//   2. steady poses: both clavicles end inside their bands, or stay exactly where they are when the arms of a held gun do not reach; the
//      shoulder joints never end further apart than before; the standing posture on or off ends at the same width (nothing turns twice);
//   3. a held gun keeps its direction, moves straight back only, and both hands stay on it;
//   4. walking and running keep the swing of the shoulders;
//   5. free arms hang at the distance of the slider;
//   6. a traversal clip and the game's melee upper body: no turn, and a fade of 0.25 s to it and back;
//   7. drawing, raising, aiming, holstering, putting an aimed pistol away, a run and the share itself at 30 / 60 / 144 fps: the shoulders make
//      no jump;
//   8. starts, turns, landings and weapon changes in real time: no joint of an arm makes a step that neither the frames beside it have nor
//      the same frames without the turn, and the shoulders are not pinched on the way;
//   9. the left hand on its way to a drawn long gun and on its place at the gun: no further off than without the turn; the elbow of that arm;
//  10. the left hand of a lowered pistol that has swung away from it: on the place and in the rotation of the clip in every gait, start, stop,
//      turn, landing and change of pose, and its elbow moves without a jump and as fast at 25 and 144 fps as at 60, also when the pistol is
//      aimed for a moment in a run that ends; a nearly straight arm is not stretched further;
//  11. the poses at share 1 as a digest per body.
// Mutations UTPP_CLAVANGLE_MUTATION: 1 = the turn never gives way to the arms of a held gun (3 fails), 2 = it gives way by just as much as is
// missing (2 fails), 3 = no average (4 fails), 4 = the turn stays over a traversal clip (6 fails), 5 = the hand that has swung away goes with its
// shoulder (10 fails), 6 = its elbow bends to the side the clip has it on (10 fails), 7 = its arm may end straight (10 fails), 8 = its shoulder
// gives nothing back for the reach (10 fails), 9 = the hand keeps its angle to the forearm instead of its rotation (10 fails).
// Built with UTPP_MOTION_DRIVER_TEST_TRAV the file is another test, on the real host and driver: the shares of mm/BodyFigure.hpp reach the
// published pose, the poses that are not from the clips of the motion set take the turn back or hold it, and the snapshot tells what the
// hands hold.
#if defined(UTPP_MOTION_DRIVER_TEST_TRAV)
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main
#include "../src/mm/BodyFigure.hpp"
namespace figure = utpp::mm::bodyfigure;
namespace
{
constexpr float kDt = 1.0f / 60.0f;
bool g_meleeUpper = false; // the game's melee clip owns the upper body
bool StepAs(const motionhost::FeedInput& aRaw, uint32_t aEffGate, float aDt)
{
    motionhost::FeedInput f = aRaw;
    f.meleeUpperMasked = f.meleeUpperMasked || g_meleeUpper;
    return WStep(f, aEffGate, aDt);
}
motionhost::FeedInput Standing(bool aDrawn)
{
    motionhost::FeedInput f;
    f.tppActive = true;
    f.locoState = mm::integ::kLocoStand;
    f.haveAir = f.onGround = true;
    f.dt = kDt;
    f.psmBlock = mm::integ::kPsmWeaponKnown | (aDrawn ? uint32_t(mm::integ::kPsmWeaponDrawn) : 0u);
    return f;
}
// One feed; g_read = the published pose. False: it is not the pose of the motion driver.
bool Feed(const motionhost::FeedInput& aFeed, float aShare, float aArmDeg = 0.0f)
{
    figure::g_ownShare.store(aShare);
    figure::g_armDegNow.store(aArmDeg);
    motiondriver::FeedAirFromInput(aFeed);
    g_log = {};
    motionhost::Feed(aFeed);
    return ReadPublished() && g_log.stepResult;
}
void Shares(float aShare, float aArmDeg = 0.0f)
{
    figure::g_own.store(aShare > 0.0f);
    figure::g_meshReady.store(true);
    figure::SetFigure(0.0f, 0.0f, aArmDeg, aArmDeg);
}
// Stands with this weapon pose; aPsm: more bits of the feeds.
bool Stand(const Rig& aRig, int aOverlay, int aAim, float aShare, float aArmDeg, int aFrames = 90, bool aReset = true, uint32_t aPsm = 0)
{
    if (aReset)
    {
        g_meleeUpper = false;
        if (!ResetBase(aRig))
            return false;
        motionhost::SetHoldPose(true);
        motiondriver::SetEnabled(true);
    }
    motiondriver::SetOverlayInputs(aOverlay, aAim, false, false);
    motionhost::FeedInput f = Standing(aOverlay != 0);
    f.psmBlock |= aPsm;
    Shares(aShare, aArmDeg);
    bool ok = false;
    for (int i = 0; i < aFrames; ++i)
        ok = Feed(f, aShare, aArmDeg);
    return ok;
}

struct Bones
{
    int clav[2] = {-1, -1}, arm[2] = {-1, -1}, hand[2] = {-1, -1};
};
// Clavicles in the frame of the chest in g_read.
struct Clavicles
{
    math::Vec3 dir[2];
};
Clavicles ReadClavicles(const Bones& aB)
{
    Clavicles c;
    for (int e = 0; e < 2; ++e)
    {
        const float* q = &g_read.pose[size_t(aB.clav[e]) * 7 + 3];
        const float* p = &g_read.pose[size_t(aB.arm[e]) * 7];
        c.dir[e] = math::QuatRotate(math::Quat{q[0], q[1], q[2], q[3]}, math::Vec3{p[0], p[1], p[2]});
    }
    return c;
}
float ApartDeg(const Clavicles& a, const Clavicles& b)
{
    float most = 0.0f;
    for (int e = 0; e < 2; ++e)
    {
        const math::Vec3 x = math::Cross(a.dir[e], b.dir[e]);
        most = std::fmax(most, std::atan2(std::sqrt(math::Dot(x, x)), math::Dot(a.dir[e], b.dir[e])) * 57.29578f);
    }
    return most;
}
// What the hands hold, over some frames.
struct Held
{
    float step = 0.0f, most[4] = {}, last[4] = {}; // long gun, pistol, two hands, the larger ledge hand; step: largest change in one frame
    int between = 0;                               // frames with one of them on its way
    bool have = false;
    void Add()
    {
        const float now[4] = {g_read.longGunWeight, g_read.pistolWeight, g_read.twoHandWeight, std::fmax(g_read.ledgeHand[0], g_read.ledgeHand[1])};
        bool way = false;
        for (int k = 0; k < 4; ++k)
        {
            step = have ? std::fmax(step, std::fabs(now[k] - last[k])) : step;
            most[k] = std::fmax(most[k], now[k]);
            last[k] = now[k];
            way = way || (now[k] > 0.01f && now[k] < 0.99f);
        }
        between += way ? 1 : 0;
        have = true;
    }
    std::string Text() const
    {
        char d[200];
        std::snprintf(d, sizeof d, "long gun %.2f, ledge %.2f at most, %.2f and %.2f in the end, largest step %.3f, %d frames between", most[0], most[3], last[0], last[3], step, between);
        return d;
    }
};

// The game's melee clip over the upper body of this pose: the turn of the clavicles leaves it.
void MeleeChecks(const Rig& aRig, const Bones& aB)
{
    const bool stood = Stand(aRig, int(mm::ov::PoseOverlay::Game), 0, 1.0f, 0.0f);
    const Clavicles before = ReadClavicles(aB);
    Clavicles last = before;
    g_meleeUpper = true;
    float step = 0.0f;
    bool ok = stood;
    for (int i = 0; i < 20; ++i)
    {
        ok = Feed(Standing(true), 1.0f) && ok;
        const Clavicles now = ReadClavicles(aB);
        step = std::fmax(step, ApartDeg(now, last));
        last = now;
    }
    g_meleeUpper = false;
    char d[160];
    std::snprintf(d, sizeof d, "clavicles %.1f deg back to the clip in 0.33 s, at most %.2f deg a frame", ApartDeg(last, before), step);
    Check(ok && ApartDeg(last, before) > 12.0f && step < 3.0f, "a melee clip on the upper body: the turn fades out", d);
}

// Two pistols: the left arm is drawn as the mirror image of the right one after the pose, on a shoulder with the same turn.
void TwoPistolChecks(const Rig& aRig, const Bones& aB)
{
    for (const int aim : {1, 2})
    {
        float hands[2] = {}, at[2][2][3] = {};
        bool ok = true;
        for (int own = 0; own < 2; ++own)
        {
            ok = Stand(aRig, int(mm::ov::PoseOverlay::Pistol2H), aim, float(own), 0.0f, 150, true, mm::integ::kPsmDualFlag) && ok;
            for (int e = 0; e < 2; ++e)
                ok = ModelPos(g_read, aRig, aB.hand[e], at[own][e]) && ok;
            const float* l = at[own][0];
            const float* r = at[own][1];
            hands[own] = 100.0f * std::sqrt((l[0] - r[0]) * (l[0] - r[0]) + (l[1] - r[1]) * (l[1] - r[1]) + (l[2] - r[2]) * (l[2] - r[2]));
        }
        const std::string mirror = StatusField(motiondriver::Status(), "dualMirror=");
        char d[200];
        std::snprintf(d, sizeof d, "hands %.1f -> %.1f cm apart, left arm mirrored %s", hands[0], hands[1], mirror.c_str());
        Check(ok && std::fabs(std::atof(mirror.c_str()) - 1.0) < 0.01 && std::fabs(hands[1] - hands[0]) < 2.0f, std::string("two pistols, ") + (aim == 1 ? "ready" : "aimed") + ": the left hand goes with the right one", d);
    }
}

// Onto a block: the hand on the ledge weighs as much as the obstacle contact holds it there; when the clip is left with the hand still on it,
// the weight goes with the turn of the arms. A hand that is held does not lose its weight in between, and a gun drawn in both hands takes it
// off the ledge without a jump.
void LedgeChecks(const Rig& aRig)
{
    motiondriver::SetTraversalObstacleContact(true);
    for (const int leave : {150, 14}) // feeds of the climb
    {
        bool ok = Stand(aRig, 0, 0, 1.0f, 0.0f);
        motiondriver::SetTraversalFinishClip(leave > 100);
        motiondriver::TestForceTraversal("AM_M_Neutral_Traversal_Mantle_1_0_stand_F_Lfoot", false);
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
        motionhost::FeedInput f = Standing(false);
        f.psmBlock |= mm::integ::kPsmDetailed | (uint32_t(8 + 1) << mm::integ::kPsmDetailShift);
        Held on, off;
        float apart = 0.0f;
        for (int i = 0; i < 200; ++i)
        {
            (void)Feed(i < leave ? f : Standing(false), 1.0f);
            (i < leave ? on : off).Add();
            const float* w = motiondriver::ProbeTraversal().contactHandW;
            for (int side = 0; side < 2 && i < leave; ++side)
                apart = std::fmax(apart, std::fabs(g_read.ledgeHand[side] - w[side]));
        }
        motiondriver::TestForceTraversal("", false);
        motiondriver::SetTraversalFinishClip(true);
        if (leave > 100)
            Check(ok && on.most[3] > 0.99f && on.last[3] < 0.01f && apart < 0.001f && on.between >= 6, "onto a block: the hand on the ledge", on.Text());
        else
            Check(ok && on.last[3] > 0.99f && off.last[3] < 0.01f && off.step < 0.2f && off.between >= 6, "the climb is left with a hand on the ledge: the weight eases out", off.Text());
    }
    // the hand reaches the point where the game holds it, so the contact has nothing left to move
    int climbs = 0, held = 0, lost = 0;
    for (const float top : {0.7f, 1.0f, 1.2f, 1.5f, 2.2f})
        for (const float speed : {0.0f, 1.7f})
        {
            const bool stood = Stand(aRig, 0, 0, 1.0f, 0.0f);
            motiondriver::TraversalEvent e;
            e.action = 8;
            e.topPoint[1] = 0.5f;
            e.topPoint[2] = e.obstacleEnd[2] = e.behindPoint[2] = top;
            e.collisionNormal[1] = -1.0f;
            e.topExtent = 1.5f;
            e.obstacleEnd[1] = 2.0f;
            e.behindPoint[1] = 2.3f;
            e.inputDirection[1] = e.ownerForward[1] = e.climbSpeedModifier = 1.0f;
            e.speed = speed;
            e.hasHands = true;
            e.leftHand[0] = -0.2f;
            e.rightHand[0] = 0.2f;
            e.leftHand[1] = e.rightHand[1] = 0.5f;
            e.leftHand[2] = e.rightHand[2] = top;
            if (!stood || !motiondriver::FeedTraversal(e))
                continue;
            ++climbs;
            motionhost::FeedInput f = Standing(false);
            f.psmBlock |= mm::integ::kPsmDetailed | (uint32_t(8 + 1) << mm::integ::kPsmDetailShift);
            float last[2] = {};
            for (int i = 0; i < 150; ++i)
            {
                (void)Feed(f, 1.0f);
                for (int side = 0; side < 2; ++side)
                {
                    const float now = g_read.ledgeHand[side];
                    held += now > 0.99f;
                    lost += last[side] > 0.9f && now < 0.01f;
                    last[side] = now;
                }
            }
        }
    char d[160];
    std::snprintf(d, sizeof d, "%d climbs, %d feeds with a held hand, %d falls from the full weight to nothing", climbs, held, lost);
    Check(climbs == 10 && held > 100 && lost == 0, "climbs with the hand points of the game: a held hand keeps its weight", d);

    bool ok = Stand(aRig, 0, 0, 1.0f, 0.0f);
    motiondriver::TestForceTraversal("AM_M_Neutral_Traversal_Mantle_1_0_stand_F_Lfoot", false);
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
    Held before, drawn;
    float rise = 0.0f;
    for (int i = 0; i < 40; ++i)
    {
        const bool gun = i >= 14;
        motionhost::FeedInput f = Standing(gun);
        f.psmBlock |= mm::integ::kPsmDetailed | (uint32_t(8 + 1) << mm::integ::kPsmDetailShift);
        motiondriver::SetOverlayInputs(gun ? 3 : 0, gun ? 1 : 0, false, false);
        const float was = std::fmax(g_read.ledgeHand[0], g_read.ledgeHand[1]);
        (void)Feed(f, 1.0f);
        if (gun && i > 14)
            rise = std::fmax(rise, std::fmax(g_read.ledgeHand[0], g_read.ledgeHand[1]) - was);
        if (gun && !drawn.have)
            drawn = before, drawn.step = 0.0f, drawn.between = 0; // the change at the draw counts
        (gun ? drawn : before).Add();
    }
    motiondriver::TestForceTraversal("", false);
    motiondriver::SetOverlayInputs(0, 0, false, false);
    Check(ok && before.last[3] > 0.99f && drawn.last[3] < 0.01f && drawn.step < 0.3f && rise <= 0.0f && drawn.between >= 3,
          "a gun in both hands is drawn with a hand on the ledge: the hand leaves it without a jump", drawn.Text());
}

// The pose goes over to the other driver, and a pose of the get-up over this one.
void OtherPoseWeightChecks(const Rig& aRig)
{
    Held h;
    bool ok = Stand(aRig, 1, 0, 1.0f, 0.0f);
    h.Add();
    motiondriver::SetEnabled(false);
    for (int i = 0; i < 60; ++i)
    {
        (void)Feed(Standing(true), 1.0f);
        h.Add();
    }
    motiondriver::SetEnabled(true);
    // the bones go over in 0.12 s: at most 1.5 / 7.2 a frame
    Check(ok && h.most[0] > 0.99f && h.last[0] < 0.01f && h.step < 0.22f && h.between >= 5, "a hand-over to the other driver: the weights ease out with the pose", h.Text());

    ok = Stand(aRig, 1, 0, 1.0f, 0.0f);
    const std::string started = motiondriver::RagdollGetUpProbeStart(0.0f, 0.4f);
    Held up, back;
    for (int i = 0; i < 120; ++i) // its clock is the one on the wall
    {
        Sleep(16);
        (void)Feed(Standing(true), 1.0f);
        (motiondriver::RagdollGetUpProbeStatus().compare(0, 4, "hold") == 0 ? up : back).Add();
    }
    Check(ok && started.compare(0, 7, "started") == 0 && up.have && up.most[0] == 0.0f && up.most[2] == 0.0f, "a pose of the get-up holds nothing", started + "; " + up.Text());
    Check(back.have && back.last[0] > 0.99f && back.step < 0.22f && back.between >= 5, "back from it the weights come in with the pose", back.Text());
}

// A ground dodge out of a run: the clip keeps the upper body of its first frame, and so do the clavicles.
void DodgeChecks(const Rig& aRig, const Bones& aB)
{
    float moved[2] = {};
    int frames = 0;
    for (int own = 0; own < 2; ++own)
        for (int k = 0; k < 6; ++k) // from other phases of the run
        {
            bool ok = Stand(aRig, 0, 0, float(own), 0.0f, 60);
            motiondriver::SetLean(false); // the lean goes on under the clip
            float v[2] = {0.0f, 0.0f}, entry = 0.0f;
            Clavicles first;
            bool have = false;
            const int press = 90 + 6 * k;
            for (int i = 0; i < press + 40 && ok; ++i)
            {
                const float t = (i - press) * kDt;
                const bool dodge = i >= press && t < 0.2f - 1e-4f;
                entry = i == press ? v[1] : entry;
                if (dodge && t > 1e-4f)
                {
                    const float n = t * 60.0f; // the push of the game to the left, on top of the way in
                    v[0] = -(n < 1.5f ? 6.2f * std::fmin(1.0f, n) : std::fmax(0.0f, 11.4f - (n - 2.0f)));
                    v[1] = entry * (n < 1.5f ? 1.0f - 0.27f * std::fmin(1.0f, n) : std::fmax(0.3f, 0.6f - 0.05f * (n - 2.0f)));
                }
                else if (!dodge)
                    v[0] = i < press ? 0.0f : -3.85f, v[1] = i < press ? std::fmin(3.85f, v[1] + 8.0f * kDt) : 0.0f;
                motionhost::FeedInput f = Standing(false);
                f.velWorld[0] = v[0];
                f.velWorld[1] = v[1];
                f.move[1] = 1.0f;
                f.haveTarget = true;
                f.targetYawDeg = i >= press ? 90.0f : 0.0f;
                f.locoState = dodge ? 0 : mm::integ::kLocoStand;
                f.psmBlock |= dodge ? uint32_t(7 + 1) << mm::integ::kPsmDetailShift : 0u;
                (void)Feed(f, float(own));
                const motiondriver::DodgeProbe p = motiondriver::TestDodgeProbe();
                if (!p.active || i > press + 12) // later the upper body moves on already
                    continue;
                const Clavicles now = ReadClavicles(aB);
                first = have ? first : now;
                have = true;
                moved[own] = std::fmax(moved[own], ApartDeg(now, first));
                frames += own;
            }
        }
    char d[200];
    std::snprintf(d, sizeof d, "clavicles move %.2f deg in %d frames of the clip (share 0: %.2f)", moved[1], frames, moved[0]);
    Check(frames > 30 && moved[1] < moved[0] + 0.2f, "a ground dodge: the turn stays as it is", d);
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::puts("usage ClavicleAngleTest <driver-data> <basedb> [woman|man]");
        return 2;
    }
    const std::string bodyName = argc > 3 ? argv[3] : "woman";
    const int body = bodyName == "man" ? 1 : 0;
    Rig rig;
    std::unique_ptr<mm::motion::MotionDatabase> db;
    if (!RigFromDb(DataPaths(argv[1], bodyName.c_str()).files.db, rig, &db))
        return 3;
    Bones bones;
    const auto& arm = bones.arm;
    const auto& hand = bones.hand;
    for (uint32_t b = 0; b < db->NumBones(); ++b)
    {
        const auto name = db->BoneName(b);
        for (int e = 0; e < 2; ++e)
        {
            bones.clav[e] = name == (e ? "RightShoulder" : "LeftShoulder") ? int(b) : bones.clav[e];
            bones.arm[e] = name == (e ? "RightArm" : "LeftArm") ? int(b) : bones.arm[e];
            bones.hand[e] = name == (e ? "RightHand" : "LeftHand") ? int(b) : bones.hand[e];
        }
    }
    g_baseDb = std::wstring(argv[2], argv[2] + std::strlen(argv[2]));
    motiondriver::Paths paths = DataPaths(argv[1], bodyName.c_str());
    if (argc > 4)
        paths.dodge = argv[4];
    motiondriver::SetPathsOverride(body, paths);
    motiondriver::SetRigBody(body);
    motiondriver::SetOverlayInputs(0, 0, false, false);
    const motionhost::MotionHooks hooks{&StepAs, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &WFrame, &motiondriver::OwnsTraversal};
    motionhost::SetMotionHooks(&hooks);
    Check(ResetBase(rig), "real host initialized");
    motiondriver::SetEnabled(true);
    motiondriver::Step({}, 0, kDt);
    motiondriver::WaitLoader();
    Check(bones.clav[0] >= 0 && bones.clav[1] >= 0 && arm[0] >= 0 && arm[1] >= 0 && hand[0] >= 0 && hand[1] >= 0, "fixture: arms and hands");
    const auto apart = [&](const int (&aBone)[2]) { // cm
        float a[3], b[3];
        return ModelPos(g_read, rig, aBone[0], a) && ModelPos(g_read, rig, aBone[1], b)
                   ? 100.0f * std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]))
                   : 0.0f;
    };
    Stand(rig, 0, 0, 0.0f, 0.0f); // the first run after the load starts from another history

    char d[200];
    const bool ok0 = Stand(rig, 0, 0, 0.0f, 0.0f);
    const float joints0 = apart(arm);
    const uint64_t hash0 = SnapHash(g_read);
    const bool again = Stand(rig, 0, 0, 0.0f, 5.0f) && SnapHash(g_read) == hash0;
    const bool ok1 = Stand(rig, 0, 0, 1.0f, 0.0f);
    const float joints1 = apart(arm), hands1 = apart(hand);
    const bool ok2 = Stand(rig, 0, 0, 1.0f, 5.0f);
    const float hands2 = apart(hand);
    std::snprintf(d, sizeof d, "shoulder joints %.2f -> %.2f cm, hands %.1f -> %.1f cm with the arms 5 deg out", joints0, joints1, hands1, hands2);
    std::printf("INFO %s %s\n", bodyName.c_str(), d);
    Check(ok0 && again, "share 0: the arm distance changes nothing");
    Check(ok0 && ok1 && (body == 1 ? joints1 < joints0 - 2.0f : std::fabs(joints1 - joints0) > 0.3f), "the share reaches the published pose", d);
    Check(ok2 && hands2 > hands1 + 4.0f, "the arm distance reaches the published pose", d);

    struct Case
    {
        const char* name;
        int overlay, aim;
        float longGun, pistol, twoHand;
    };
    const Case cases[] = {{"empty hands", 0, 0, 0, 0, 0}, {"rifle", 1, 0, 1, 0, 1}, {"rifle, aimed", 1, 2, 1, 0, 1}, {"pistol lowered in one hand", 2, 0, 0, 0, 0},
                          {"pistol in one hand", 2, 1, 0, 1, 0},
                          {"pistol in two hands", 3, 1, 0, 1, 1}, {"injured", 9, 0, 0, 0, 0}};
    for (const Case& c : cases)
    {
        const bool ok = Stand(rig, c.overlay, c.aim, 1.0f, 0.0f);
        std::snprintf(d, sizeof d, "long gun %.2f, pistol %.2f, two hands %.2f, ledge %.2f %.2f", g_read.longGunWeight, g_read.pistolWeight, g_read.twoHandWeight,
                      g_read.ledgeHand[0], g_read.ledgeHand[1]);
        Check(ok && std::fabs(g_read.longGunWeight - c.longGun) < 0.01f && std::fabs(g_read.pistolWeight - c.pistol) < 0.01f &&
                  std::fabs(g_read.twoHandWeight - c.twoHand) < 0.01f && g_read.ledgeHand[0] == 0.0f && g_read.ledgeHand[1] == 0.0f,
              std::string(c.name) + ": what the hands hold", d);
    }
    // holstering a rifle: the weights ease out with the pose
    Stand(rig, 1, 0, 1.0f, 0.0f);
    Held h;
    h.Add();
    for (int i = 0; i < 90; ++i)
    {
        Stand(rig, 0, 0, 1.0f, 0.0f, 1, false);
        h.Add();
    }
    Check(h.last[0] < 0.01f && h.step < 0.2f && h.between >= 6, "the weights ease out with the pose", h.Text());
    MeleeChecks(rig, bones);
    TwoPistolChecks(rig, bones);
    LedgeChecks(rig);
    OtherPoseWeightChecks(rig);
    if (argc > 4)
        DodgeChecks(rig, bones);
    figure::g_own.store(false);
    figure::g_ownShare.store(0.0f);
    std::printf("clavicle angle on the host, %s: %d checks failed\n", bodyName.c_str(), g_fail);
    return g_fail ? 1 : 0;
}
#else
#if defined(UTPP_CLAVANGLE_MUTATION) && UTPP_CLAVANGLE_MUTATION > 4 // the rules the held gun test takes away under these numbers
#define UTPP_HELD_GUN_MUTATION (UTPP_CLAVANGLE_MUTATION + (UTPP_CLAVANGLE_MUTATION > 6 ? 18 : 17))
#endif
#define main UnusedStandingMain
#include "StandingPostureTest.cpp"
#undef main

namespace
{
constexpr const char *kCrouch = "M_Neutral_Crouch_Idle_Loop", *kSprint = "M_Neutral_Sprint_Loop_F";
const State kStates[] = {{O::Default, false, false, false, false, kIdle, "unarmed"},
                         {O::Default, false, true, false, false, kWalk, "unarmed walk"},
                         {O::Default, false, true, false, false, kRun, "unarmed run"},
                         {O::Default, true, false, false, false, kCrouch, "unarmed crouch"},
                         {O::Injured, false, false, false, false, kIdle, "injured"},
                         {O::Pistol1H, false, false, false, false, kIdle, "Pistol1H Relaxed"},
                         {O::Pistol1H, false, false, true, true, kIdle, "Pistol1H Aim"},
                         {O::Pistol2H, false, false, false, false, kIdle, "Pistol2H Relaxed"},
                         {O::Pistol2H, false, false, true, false, kIdle, "Pistol2H Ready"},
                         {O::Pistol2H, false, false, true, true, kIdle, "Pistol2H Aim"},
                         {O::Pistol2H, false, true, true, true, kWalk, "Pistol2H Aim walk"},
                         {O::Rifle, false, false, false, false, kIdle, "Rifle Relaxed"},
                         {O::Rifle, false, false, true, false, kIdle, "Rifle Ready"},
                         {O::Rifle, false, false, true, true, kIdle, "Rifle Aim"},
                         {O::Rifle, false, true, true, false, kRun, "Rifle Ready run"},
                         {O::Rifle, true, false, true, true, kCrouch, "Rifle crouch Aim"}};
bool HasGun(const State& aS) { return aS.overlay == O::Pistol1H || aS.overlay == O::Pistol2H || aS.overlay == O::Rifle; }
bool TwoHands(const State& aS) { return aS.overlay == O::Pistol2H || aS.overlay == O::Rifle; }

struct Setup // the inputs of the pass
{
    float own = 1.0f, arm = 0.0f;
    bool stance = true, montage = false, melee = false;
    float aoScale = 1.0f; // 0 = a reload
};
motionpose::OverlayFrameInputs With(const Body& aB, const State& aS, const Setup& aSet)
{
    auto in = Inputs(aB, aS, aSet.stance);
    in.ownFigure = aSet.own;
    in.armDistanceDeg = aSet.arm;
    in.montageBase = aSet.montage;
    in.upperMasked = aSet.melee;
    in.aoScale = aSet.aoScale;
    return in;
}
struct Shot
{
    Pose3 pose;
    motionpose::FrameInfo info;
    std::vector<BoneTransform> raw;
    clavangle::Angles angle[2]; // measured on the pose
    float width = 0.0f;         // cm, distance of the shoulder joints
    bool ok = false;
};
void Measure(Body& aB, Shot& aShot)
{
    aB.Mesh(aShot.pose);
    const auto& p = aShot.pose;
    const math::Quat toChest = math::QuatMul(aB.b.bind[aB.b.spine[3]], math::QuatInv(p.q[aB.b.spine[3]]));
    for (int s = 0; s < 2; ++s)
        aShot.angle[s] = clavangle::AnglesOf(math::QuatRotate(toChest, p.p[aB.b.arm[s]] - p.p[aB.b.clav[s]]), s == 0 ? -1.0f : 1.0f);
    aShot.width = gik::Len(p.p[aB.b.arm[0]] - p.p[aB.b.arm[1]]) * 100.0f;
}
std::unique_ptr<Shot> Steady(Body& aB, const State& aS, const Setup& aSet)
{
    auto shot = std::make_unique<Shot>();
    aB.ev->Reset();
    const auto in = With(aB, aS, aSet);
    motion::MatchResult r;
    r.clip = aB.Clip(aS.clip);
    r.clipTime = 0.3f;
    shot->ok = r.clip >= 0;
    for (int f = 0; f < 240 && shot->ok; ++f)
        shot->ok = aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &shot->info);
    shot->raw = aB.out;
    Measure(aB, *shot);
    return shot;
}
bool Same(const Body& aB, const Shot& a, const Shot& b)
{
    return a.ok && b.ok && std::memcmp(a.raw.data(), b.raw.data(), sizeof(BoneTransform) * aB.n) == 0;
}

void RuleChecks()
{
    using namespace clavangle;
    const Band band{20.0f, 26.0f};
    bool inside = true, rising = true, close = true;
    float before = Into(-20.25f, band);
    for (float x = -20.0f; x <= 60.0f; x += 0.25f)
    {
        const float y = Into(x, band);
        inside = inside && (std::fabs(x - 23.0f) > 0.01f || std::fabs(y - x) < 1e-4f) && y > band.lo - 0.2f * std::max(0.0f, band.lo - x) - 0.7f &&
                 y < band.hi + 0.2f * std::max(0.0f, x - band.hi) + 0.7f;
        rising = rising && y > before && y - before < 0.26f;
        close = close && std::fabs(y - x) <= 0.6f + 0.8f * std::max({0.0f, band.lo - x, x - band.hi}) + 1e-3f;
        before = y;
    }
    Check(inside && rising && close, "band: the middle stays, the edges bend without a step");
    float slow = 10.0f;
    for (int i = 0; i < 24; ++i)
        slow = Average(slow, 20.0f, true, 1.0f / 60.0f);
    Check(std::fabs(slow - (20.0f - 10.0f * std::exp(-1.0f))) < 0.01f && Average(3.0f, 9.0f, true, 0.0f) == 3.0f && Average(3.0f, 9.0f, false, 0.0f) == 9.0f &&
              Average(3.0f, 40.0f, true, 0.01f) == 40.0f - kLeashDeg && Average(3.0f, 9.0f, true, 0.3f) == 9.0f,
          "average: 0.4 s, stands still at dt 0, goes along with a jump of the angle at the end of its leash, starts anew after a jump of the time");
    ov::OverlayMachine m;
    m.poses.count = 3;
    const auto key = [](O o, ov::AimState a, bool crouch, bool moving) { return static_cast<int>(o) * 12 + static_cast<int>(a) * 4 + (crouch ? 2 : 0) + (moving ? 1 : 0); };
    m.poses.key[0] = key(O::Rifle, ov::AimState::Aiming, false, true), m.poses.w[0] = 0.5f;
    m.poses.key[1] = key(O::Pistol1H, ov::AimState::Relaxed, false, false), m.poses.w[1] = 0.3f;
    m.poses.key[2] = key(O::Default, ov::AimState::Relaxed, true, false), m.poses.w[2] = 0.2f;
    const Composition c = Of(m);
    const auto is = [](float a, float b) { return std::fabs(a - b) < 1e-5f; };
    // a pistol lowered in one hand rides with that arm: it is no held gun
    Check(is(c.longGun, 0.5f) && is(c.pistol, 0.0f) && is(c.twoHand, 0.5f) && is(c.holdL, 0.5f) && is(c.holdR, 0.5f) && is(c.longHeld, 0.5f) &&
              is(c.aim, 0.5f) && is(c.pistolAim, 0.0f) && is(c.freeShare, 0.2f) && c.game == 0.0f,
          "composition: weights of a crossfade between three weapon poses");
    m.poses.key[1] = key(O::Pistol1H, ov::AimState::Ready, false, false);
    const Composition r = Of(m);
    Check(is(r.longGun, 0.5f) && is(r.pistol, 0.3f) && is(r.twoHand, 0.5f) && is(r.holdL, 0.5f) && is(r.holdR, 0.8f) && is(r.freeShare, 0.2f),
          "composition: the same with the pistol raised in one hand");
}

void UntouchedShareChecks(Body& aB)
{
    bool same = true;
    for (const State& s : kStates)
        for (const bool stance : {false, true})
        {
            Setup plain, other;
            plain.own = other.own = 0.0f;
            plain.stance = other.stance = stance;
            other.arm = 5.0f;
            other.melee = !stance; // read by this pass only
            const auto a = Steady(aB, s, plain), b = Steady(aB, s, other);
            same = same && Same(aB, *a, *b) && !b->info.clavicles.applied;
        }
    Check(same, aB.tag + ": share 0 is byte-identical in every state");
}

uint64_t g_digest = 0;
constexpr uint64_t kDigestWoman = 0x6a1c4f269b030153ull, kDigestMan = 0xf5ea195e6c907f86ull; // recorded with share 1, every state above, standing posture off and on
void SteadyChecks(Body& aB)
{
    const char* t = aB.tag.c_str();
    const gik::Rig& rig = aB.ev->GripRig();
    const auto lateral = [&](const Shot& a) { // cm, the shoulder joints across the chest
        const math::Quat toChest = math::QuatMul(aB.b.bind[aB.b.spine[3]], math::QuatInv(a.pose.q[aB.b.spine[3]]));
        return std::fabs(math::QuatRotate(toChest, a.pose.p[aB.b.arm[1]] - a.pose.p[aB.b.arm[0]]).x) * 100.0f;
    };
    for (const State& s : kStates)
    {
        const bool oneAim = s.overlay == O::Pistol1H && s.aim, kept = s.aim && s.overlay != O::Rifle, gun = HasGun(s);
        const bool hold[2] = {TwoHands(s), TwoHands(s) || oneAim};
        std::unique_ptr<Shot> stance0;
        for (const bool stance : {false, true})
        {
            Setup off, on, under;
            off.own = 0.0f;
            off.stance = on.stance = under.stance = stance;
            under.melee = true; // the pose this pass gets: the older passes gone, the turn held back
            const auto a = Steady(aB, s, off), i = Steady(aB, s, under), b = Steady(aB, s, on);
            for (const auto& x : b->raw)
                for (const unsigned char* c = reinterpret_cast<const unsigned char*>(&x), *e = c + sizeof(x); c != e; ++c)
                    g_digest = (g_digest ^ *c) * 1099511628211ull;
            const auto& r = b->info.clavicles;
            const std::string n = F("%s %s%s", t, s.name, stance ? " (standing posture)" : "");
            std::printf("[steady %-46s] joints %.1f (as it comes %.1f) -> %.1f cm, back %5.1f %5.1f -> %4.1f %4.1f, down %5.1f %5.1f -> %4.1f %4.1f deg, "
                        "keep %.2f, gun back %.1f cm, support grip %.2f -> %.2f\n",
                        n.c_str(), a->width, i->width, b->width, i->angle[0].back, i->angle[1].back, b->angle[0].back, b->angle[1].back,
                        i->angle[0].down, i->angle[1].down, b->angle[0].down, b->angle[1].down, r.keep, r.gunBackM * 100.0f, a->info.supportGripWeight,
                        b->info.supportGripWeight);
            Check(a->ok && i->ok && b->ok && !i->info.clavicles.applied && r.keep == (kept ? 0.0f : 1.0f),
                  F("%s: the %s", n.c_str(), kept ? "arms of the gun keep their shoulders" : "whole turn"));
            // the angles
            // The shoulder of the arm that supports a gun takes its share of the turn, or less where the hand would not reach; every other one
            // the whole turn.
            const float whole[2] = {!hold[0] || kept               ? 1.0f
                                    : s.overlay == O::Pistol2H     ? clavangle::kPistolSupportTurn
                                    : s.overlay != O::Rifle        ? 1.0f
                                    : s.ready || s.aim             ? clavangle::kSupportTurn[aB.man]
                                                                   : clavangle::kSupportTurnLow[aB.man],
                                    1.0f};
            bool rule = true, near = true, still = true, shares = true;
            for (int e = 0; e < 2; ++e)
            {
                const clavangle::Angles x = i->angle[e], y = b->angle[e];
                if (kept && hold[e])
                {
                    still = still && std::fabs(y.back - x.back) < 0.05f && std::fabs(y.down - x.down) < 0.05f;
                    continue;
                }
                const clavangle::Band backBand = aB.man ? clavangle::kBackMan[gun] : clavangle::kBackWoman[gun], downBand = clavangle::kDownWoman[gun];
                const float slope = s.aim ? 6.0f : 12.0f, back = clavangle::Into(x.back + 19.8f, backBand);
                const float down = aB.man ? x.down : clavangle::Into(x.down + slope, downBand);
                const float taken = r.taken[e], sign = e ? 1.0f : -1.0f;
                shares = shares && taken < whole[e] + 1e-3f && taken > (whole[e] < 1.0f ? 0.5f * whole[e] : 0.999f);
                const math::Vec3 from = clavangle::DirOf(x, sign), to = clavangle::DirOf({back, down}, sign);
                const clavangle::Angles want = clavangle::AnglesOf(legik::Norm(from + (to - from) * taken), sign);
                rule = rule && std::fabs(y.back - want.back) < 0.3f && std::fabs(y.down - want.down) < 0.3f;
                if (whole[e] == 1.0f)
                    near = near && y.back > backBand.lo - 4.5f && y.back < backBand.hi + 1.0f && (aB.man || (y.down > downBand.lo - 1.5f && y.down < downBand.hi + 1.0f));
            }
            Check(rule && near && still, n + ": both clavicles at the angle of the band, or on the way to it");
            Check(kept || shares, F("%s: shares of the turn %.2f %.2f of %.2f %.2f", n.c_str(), r.taken[0], r.taken[1], whole[0], whole[1]));
            // one shoulder back and one with the gun: their distance goes with the depth between them, so across the chest is measured
            const float before = oneAim ? lateral(*i) : i->width, after = oneAim ? lateral(*b) : b->width;
            // One centimetre at least; less where the shoulder of the support arm keeps most of its place: her aimed long gun, his long gun at the
            // shoulder and his pistol in two hands.
            const bool low = s.overlay == O::Rifle && !s.ready && !s.aim;
            const float least = whole[0] == 1.0f || low ? 1.0f : aB.man ? 0.6f : s.aim ? 0.8f : 1.0f;
            Check(after <= before + 0.3f && (kept || after < before - least), F("%s: shoulder joints %.2f -> %.2f cm%s", n.c_str(), before, after, oneAim ? " across" : ""));
            if (aB.man && !oneAim)
                Check(b->width <= a->width + 0.3f, F("%s: not wider than without the share (%.2f -> %.2f cm)", n.c_str(), a->width, b->width));
            if (kept && !oneAim)
                Check(Same(aB, *i, *b) && !r.applied, n + ": the pose is untouched, bit for bit");
            if (kept)
            {
                // The arms of the gun are the ones of the pose without the share, the clavicle amounts of the standing posture included.
                float ahead = 0.0f;
                for (int e = 0; e < 2; ++e)
                    ahead = hold[e] ? std::max(ahead, a->angle[e].back - b->angle[e].back) : ahead;
                Check(ahead < 1.0f, F("%s: the shoulders of the gun no further forward than without the share (%.1f %.1f -> %.1f %.1f deg back)", n.c_str(), a->angle[0].back,
                                      a->angle[1].back, b->angle[0].back, b->angle[1].back));
            }
            // the gun and its hands
            if (hold[0] || hold[1])
            {
                // Back as far as the pass says, a long gun at the shoulder sideways and up with that shoulder too, but for the stage after the pass
                // that lets a long gun slide along its barrel for the left hand.
                const math::Vec3 beside = r.gunSide * 100.0f;
                const float up = beside.z + r.gunUpM * 100.0f;
                const bool shouldered = s.overlay == O::Rifle && (s.ready || s.aim);
                const math::Vec3 barrel = math::QuatRotate(i->pose.q[rig.weaponRight], math::Vec3{0.0f, 1.0f, 0.0f});
                const math::Vec3 way = (b->pose.p[rig.weaponRight] - i->pose.p[rig.weaponRight] + barrel * (b->info.reachShiftM - i->info.reachShiftM)) * 100.0f;
                const float turned = ov::AngleDeg(i->pose.q[rig.weaponRight], b->pose.q[rig.weaponRight]);
                const float miss = std::max(hold[0] ? r.handErr[0] : 0.0f, hold[1] ? r.handErr[1] : 0.0f) * 100.0f;
                Check(miss < 0.1f && turned < 0.1f && std::fabs(way.x - beside.x) < 0.3f && std::fabs(way.z - up) < 0.3f && way.y < 0.05f && way.y > -10.5f,
                      F("%s: the gun %.1f cm back, sideways %+.2f of %+.2f, up %+.2f of %+.2f, turned %.3f deg, hands %.3f cm", n.c_str(), -way.y, way.x, beside.x,
                        way.z, up, turned, miss));
                Check(shouldered && !s.aim ? r.gunUpM >= 0.0f && r.gunUpM < 0.08f : r.gunUpM == 0.0f,
                      F("%s: the gun goes up with the shoulder only when it is ready there (%.1f cm)", n.c_str(), r.gunUpM * 100.0f));
                Check(shouldered ? beside.x < -1.0f && beside.x > -7.0f && std::fabs(math::Dot(r.gunSide, barrel)) < 1e-4f : gik::Len(beside) == 0.0f,
                      F("%s: %s (%+.2f)", n.c_str(), shouldered ? "the gun comes in across its barrel" : "no way sideways", beside.x));
                if (s.overlay == O::Pistol2H)
                    Check(gik::Len((b->pose.p[rig.left.hand] - i->pose.p[rig.left.hand]) * 100.0f - way) < 0.1f, n + ": the support hand stays on the pistol");
            }
            if (!stance)
                stance0 = std::make_unique<Shot>(*b);
            else
            {
                float apart = 0.0f;
                for (int e = 0; e < 2; ++e)
                    if (!kept || !hold[e])
                        apart = std::max({apart, std::fabs(b->angle[e].back - stance0->angle[e].back), std::fabs(b->angle[e].down - stance0->angle[e].down)});
                Check((kept || std::fabs(b->width - stance0->width) < 1.0f) && apart < 1.0f,
                      F("%s: with and without the standing posture %.2f / %.2f cm, %.2f deg", n.c_str(), stance0->width, b->width, apart));
            }
        }
    }
}

// The slider turns the free arms by its angle and leaves held hands where they are.
void ArmDistanceChecks(Body& aB)
{
    const gik::Rig& rig = aB.ev->GripRig();
    const auto lift = [&](const Shot& a, int e) { // deg, upper arm away from the body in the plane of the chest
        const math::Quat toChest = math::QuatMul(aB.b.bind[aB.b.spine[3]], math::QuatInv(a.pose.q[aB.b.spine[3]]));
        const math::Vec3 v = math::QuatRotate(toChest, a.pose.p[e ? rig.right.lower : rig.left.lower] - a.pose.p[aB.b.arm[e]]);
        return std::atan2(e ? v.x : -v.x, -v.z) / standing::kRad;
    };
    Setup under, zero, out, in;
    under.melee = true;
    out.arm = 5.0f;
    in.arm = -5.0f;
    for (const State& s : {State{}, State{O::Default, false, true, false, false, kWalk}})
    {
        const auto u = Steady(aB, s, under), z = Steady(aB, s, zero), o = Steady(aB, s, out), n = Steady(aB, s, in);
        bool ok = true;
        for (int e = 0; e < 2; ++e)
            ok = ok && std::fabs(lift(*o, e) - lift(*z, e) - 5.0f) < 0.1f && std::fabs(lift(*z, e) - lift(*n, e) - 5.0f) < 0.1f &&
                 std::fabs(lift(*u, e) - lift(*z, e) - (aB.man ? 0.0f : clavangle::kArmInDeg)) < 0.1f;
        Check(ok && std::fabs(o->width - z->width) < 0.01f,
              F("%s %s: arms at %.1f %.1f deg as they come, %.1f %.1f / %.1f %.1f / %.1f %.1f at -5 / 0 / +5", aB.tag.c_str(), s.moving ? "walk" : "idle", lift(*u, 0),
                lift(*u, 1), lift(*n, 0), lift(*n, 1), lift(*z, 0), lift(*z, 1), lift(*o, 0), lift(*o, 1)));
    }
    for (const O overlay : {O::Pistol2H, O::Rifle})
        Check(Same(aB, *Steady(aB, State{overlay, false, false, true}, zero), *Steady(aB, State{overlay, false, false, true}, out)),
              aB.tag + ": the slider leaves the arms of a gun alone");
}

// Poses that are not from the clips of the motion set.
void OtherPoseChecks(Body& aB)
{
    bool none = true, same = true;
    for (const State& s : {State{}, State{O::Default, false, true, false, false, kRun}, State{O::Pistol2H, false, false, true}, State{O::Rifle, false, false, true, true}})
        for (const bool stance : {false, true})
        {
            Setup clip, before;
            clip.stance = before.stance = stance;
            clip.montage = before.montage = true;
            before.own = 0.0f;
            const auto x = Steady(aB, s, clip), y = Steady(aB, s, before);
            none = none && x->ok && !x->info.clavicles.applied;
            same = same && (!aB.man || Same(aB, *x, *y));
        }
    Check(none && same, aB.tag + ": a traversal clip keeps its own shoulders" + (aB.man ? ", bit for bit" : ""));
    State game;
    game.overlay = O::Game;
    const auto x = Steady(aB, game, Setup{});
    Check(x->ok && !x->info.clavicles.applied, aB.tag + ": the game's own upper body keeps its shoulders");
    // a reload with the motion set's arms: the standing posture leaves the pose, the angle of the clavicles and the hands stay
    for (const State& s : {State{O::Pistol2H, false, false, true}, State{O::Rifle, false, false, true}, State{O::Rifle, false, false, true, true}})
    {
        Setup reload;
        reload.aoScale = 0.0f;
        const auto a = Steady(aB, s, Setup{}), b = Steady(aB, s, reload);
        float turned = 0.0f, miss = 0.0f;
        for (int e = 0; e < 2; ++e)
        {
            turned = std::max({turned, std::fabs(a->info.clavicles.back[e] - b->info.clavicles.back[e]), std::fabs(a->info.clavicles.down[e] - b->info.clavicles.down[e])});
            miss = std::max(miss, b->info.clavicles.handErr[e] * 100.0f);
        }
        Check(a->ok && b->ok && b->info.clavicles.applied && b->info.clavicles.keep > 0.99f && turned < 0.5f && std::fabs(a->width - b->width) < 0.3f && miss < 0.1f,
              F("%s: a reload keeps the shoulders (%.1f / %.1f cm, %.2f deg apart, hands %.3f cm)", aB.tag.c_str(), a->width, b->width, turned, miss));
    }
    // the fade: gone after 0.25 s, back after 0.25 s
    const State idle{};
    motion::MatchResult r;
    r.clip = aB.Clip(kIdle);
    r.clipTime = 0.3f;
    Setup clip;
    clip.montage = true;
    motionpose::FrameInfo info;
    aB.ev->Reset();
    const auto run = [&](const Setup& aSet, int aFrames) {
        const auto in = With(aB, idle, aSet);
        for (int f = 0; f < aFrames; ++f)
            aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &info);
        return info.clavicles;
    };
    const auto whole = run(Setup{}, 120), half = run(clip, 8), out = run(clip, 9), half2 = run(Setup{}, 8), in = run(Setup{}, 60);
    const float from = whole.back[0], to = half.back[0], again = half2.back[0];
    Check(whole.applied && half.applied && half2.applied && in.applied && !out.applied && to < from - 3.0f && again < from - 3.0f && std::fabs(in.back[0] - from) < 0.1f,
          F("%s: over a traversal clip the turn goes in 0.25 s and comes back in 0.25 s (%.1f, %.1f, 0, %.1f, %.1f deg)", aB.tag.c_str(), from, to, again, in.back[0]));
}

// Play a loop and look at the swing of both clavicles over its last two seconds.
void SwingChecks(Body& aB)
{
    const State loops[] = {{O::Default, false, true, false, false, kWalk, "walk"}, {O::Default, false, true, false, false, kRun, "run"},
                           {O::Default, false, true, false, false, kSprint, "sprint"}};
    for (const State& s : loops)
        for (const bool stance : {false, true})
        {
            float swing[3][2] = {}, mean[2] = {}; // without the share, with it, the clip as it comes
            for (int on = 0; on < 3; ++on)
            {
                Setup set;
                set.own = on ? 1.0f : 0.0f;
                set.melee = on == 2;
                set.stance = stance;
                const auto in = With(aB, s, set);
                motion::MatchResult r;
                r.clip = aB.Clip(s.clip);
                aB.ev->Reset();
                Shot shot;
                float lo[2] = {1e9f, 1e9f}, hi[2] = {-1e9f, -1e9f};
                for (int f = 0; f < 240; ++f)
                {
                    r.clipTime = std::fmod(static_cast<float>(f) / 60.0f, (aB.db->Clip(r.clip).numFrames - 1) / aB.db->Header().fps);
                    aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &shot.info);
                    Measure(aB, shot);
                    for (int e = 0; e < 2 && f >= 120; ++e)
                        lo[e] = std::min(lo[e], shot.angle[e].back), hi[e] = std::max(hi[e], shot.angle[e].back), mean[e] += on == 1 ? shot.angle[e].back / 120.0f : 0.0f;
                }
                swing[on][0] = hi[0] - lo[0], swing[on][1] = hi[1] - lo[1];
            }
            const auto share = [&](int aOf) { return std::min(swing[1][0] / swing[aOf][0], swing[1][1] / swing[aOf][1]); };
            // The shoulder width pass bends the swing of the woman's clavicles too: without the standing posture the clip is the measure.
            Check(share(2) >= 0.9f && (share(0) >= 0.9f || (!stance && !aB.man)),
                  F("%s %s%s: swing of the shoulders %.1f %.1f (clip %.1f %.1f) -> %.1f %.1f deg, %.0f %% (of the clip %.0f %%), around %.1f %.1f", aB.tag.c_str(), s.name,
                    stance ? " (standing posture)" : "", swing[0][0], swing[0][1], swing[2][0], swing[2][1], swing[1][0], swing[1][1], share(0) * 100.0f,
                    share(2) * 100.0f, mean[0], mean[1]));
        }
}

// Shoulders, elbows and hands (cm, frame of the chest), frame by frame, while the clips run in real time.
struct Leg
{
    State s;
    float seconds;
};
struct Played
{
    std::vector<std::array<math::Vec3, 6>> at;
    std::vector<math::Quat> hand; // left hand
    std::vector<float> width;
    size_t second = 0; // first frame of the second leg
};
constexpr const char* kJoint[6] = {"left shoulder", "right shoulder", "left elbow", "right elbow", "left hand", "right hand"};
Played Play(Body& aB, std::initializer_list<Leg> aLegs, const Setup& aSet, float aFps)
{
    Played t;
    const gik::Rig& rig = aB.ev->GripRig();
    const int bone[6] = {aB.b.arm[0], aB.b.arm[1], rig.left.lower, rig.right.lower, rig.left.hand, rig.right.hand};
    auto pose = std::make_unique<Pose3>();
    motionpose::FrameInfo info;
    aB.ev->Reset();
    int clip = -1;
    float time = 0.0f;
    for (const Leg& leg : aLegs)
    {
        const auto in = With(aB, leg.s, aSet);
        motion::MatchResult r;
        r.clip = aB.Clip(leg.s.clip);
        const float length = (aB.db->Clip(r.clip).numFrames - 1) / aB.db->Header().fps;
        if (!t.second)
            t.second = t.at.size();
        for (int f = 0; f < static_cast<int>(leg.seconds * aFps + 0.5f); ++f)
        {
            r.jumped = r.blend.valid = clip >= 0 && r.clip != clip;
            r.blend.blendTime = 0.3f;
            time = r.clip != clip ? 0.0f : time + 1.0f / aFps;
            if (time > length)
                time = std::string_view(leg.s.clip).find("_Loop") != std::string_view::npos ? std::fmod(time, length) : length;
            r.clipTime = time;
            clip = r.clip;
            aB.ev->Evaluate(1.0f / aFps, r, in, aB.out.data(), aB.n, &info);
            aB.Mesh(*pose);
            const math::Quat toChest = math::QuatMul(aB.b.bind[aB.b.spine[3]], math::QuatInv(pose->q[aB.b.spine[3]]));
            auto& at = t.at.emplace_back();
            for (int j = 0; j < 6; ++j)
                at[j] = math::QuatRotate(toChest, pose->p[bone[j]] - pose->p[aB.b.spine[3]]) * 100.0f;
            t.hand.push_back(math::QuatNormalize(math::QuatMul(toChest, pose->q[rig.left.hand])));
            t.width.push_back(gik::Len(at[0] - at[1]));
        }
    }
    return t;
}
// A jump is a step that neither the frames beside it have nor the same frames without the turn (aRef: the same with the turn held back).
// speed: of a shoulder with the pass / without it (cm/s).
struct Jump
{
    float step = 0.0f, speed[2] = {}, time = 0.0f;
    int joint = 0;
};
Jump LargestJump(const Played& aOn, const Played& aRef, float aFps)
{
    Jump j;
    const auto step = [](const Played& a, size_t i, int k) { return gik::Len(a.at[i][k] - a.at[i - 1][k]); };
    for (size_t i = aOn.second; i + 1 < aOn.at.size(); ++i)
        for (int k = 0; k < 6; ++k)
        {
            float other = std::max(step(aOn, i - 1, k), step(aOn, i + 1, k));
            for (size_t n = i - 1; n <= i + 1; ++n)
                other = std::max(other, step(aRef, n, k));
            const float lone = step(aOn, i, k) - other;
            if (lone > j.step)
                j.step = lone, j.joint = k, j.time = static_cast<float>(i - aOn.second) / aFps;
            if (k < 2)
            {
                j.speed[0] = std::max(j.speed[0], step(aOn, i, k) * aFps);
                j.speed[1] = std::max(j.speed[1], step(aRef, i, k) * aFps);
            }
        }
    return j;
}

// Clips that throw the shoulders far within a few frames, and the pistol pose whose left hand leaves the pistol in motion.
void RealTimeChecks(Body& aB)
{
    constexpr float kFps = 60.0f, kJump = 2.0f; // cm
    Setup held;
    held.melee = true;
    const State unarmed{O::Default, false, false, false, false, kIdle, "unarmed"}, pistol{O::Pistol2H, false, false, false, false, kIdle, "lowered pistol"},
        ready{O::Rifle, false, false, true, false, kIdle, "ready rifle"}, aim{O::Rifle, false, false, true, true, kIdle, "aimed rifle"};
    const struct
    {
        const State& pose;
        const char* clip;
    } plays[] = {{unarmed, "M_Neutral_Run_Start_RL_Rfoot"}, {unarmed, "M_Neutral_Run_Box_B_RR_Rfoot"}, {unarmed, "M_Neutral_Jump_RL_Land_Run_Light"},
                 {unarmed, "M_Neutral_Jump_F_Land_Walk_Heavy_Lfoot"}, {unarmed, "M_Neutral_Run_Pivot_FL_BR_Rfoot"},
                 {pistol, "M_Neutral_Run_Start_LR_Lfoot"}, {pistol, "M_Neutral_Run_Pivot_FL_BR_Rfoot"}, {pistol, "M_Neutral_Jump_F_Land_Run_Light_Lfoot"},
                 {pistol, "M_Neutral_Jump_F_Land_Run_Light_Rfoot"}, {pistol, kRun},
                 {ready, "M_Neutral_Sprint_Turn_R_180_Rfoot"}, {ready, "M_Neutral_Run_Start_RL_Rfoot"},
                 {aim, "M_Neutral_Crouch_Turn_R_090_Lfoot"}, {aim, "M_Neutral_Crouch_Turn_L_180_Rfoot"}};
    for (const auto& p : plays)
    {
        State from = p.pose, to = p.pose;
        to.clip = p.clip;
        to.moving = true;
        from.crouch = to.crouch = std::strstr(p.clip, "Crouch") != nullptr;
        const auto on = Play(aB, {{from, 1.5f}, {to, 2.5f}}, Setup{}, kFps), ref = Play(aB, {{from, 1.5f}, {to, 2.5f}}, held, kFps);
        const Jump j = LargestJump(on, ref, kFps);
        Check(j.step < kJump && j.speed[0] < std::max(220.0f, 1.25f * j.speed[1]),
              F("%s %s, %s from idle: the shoulders run at up to %.0f (without the turn %.0f) cm/s, largest jump %.2f cm (%s at %.2f s)", aB.tag.c_str(),
                p.pose.name, p.clip, j.speed[0], j.speed[1], j.step, kJoint[j.joint], j.time));
    }
    const State crouch{O::Default, true, false, false, false, kCrouch}, sprint{O::Default, false, true, false, false, kSprint}, aim2{O::Pistol2H, false, false, true, true};
    const auto one = [](bool aReady, bool aAim) { return State{O::Pistol1H, true, false, aReady, aAim, kCrouch}; };
    const State runRifle{O::Rifle, false, true, true, false, kRun}, runPistol{O::Pistol1H, false, true, false, false, kRun};
    const struct
    {
        const char* name;
        State a, b;
    } swaps[] = {{"one-handed aim in a crouch, let go", one(true, true), one(true, false)}, {"one-handed aim in a crouch for a second", one(true, false), one(true, true)},
                 {"rifle to a lowered pistol in a run", runRifle, runPistol}, {"put away an aimed pistol", aim2, unarmed},
                 {"aimed pistol to a crouch", aim2, crouch}, {"aimed pistol to a sprint", aim2, sprint}, {"one-handed aim away", State{O::Pistol1H, false, false, true, true}, unarmed}};
    for (const auto& s : swaps)
    {
        const auto on = Play(aB, {{s.a, 2.0f}, {s.b, 1.0f}, {s.a, 1.2f}}, Setup{}, kFps), ref = Play(aB, {{s.a, 2.0f}, {s.b, 1.0f}, {s.a, 1.2f}}, held, kFps);
        const Jump j = LargestJump(on, ref, kFps);
        const size_t back = on.second + static_cast<size_t>(kFps);
        const float rest = std::min({on.width[on.second - 1], on.width[back - 1], on.width.back()}), least = *std::min_element(on.width.begin() + on.second, on.width.end());
        const bool still = !s.b.moving && !s.a.moving; // a run moves the shoulders itself
        Check(j.step < kJump && j.speed[0] < std::max(220.0f, 1.25f * j.speed[1]) && (!still || least > rest - 2.8f),
              F("%s %s and back: the shoulders run at up to %.0f (without the turn %.0f) cm/s, largest jump %.2f cm (%s at %.2f s), joints %.1f cm at rest, %.1f in between",
                aB.tag.c_str(), s.name, j.speed[0], j.speed[1], j.step, kJoint[j.joint], j.time, rest, least));
    }
}

// The left hand of a lowered pistol that V carries while she moves: against the same frames without the turn.
void SwungHandChecks(Body& aB)
{
    const auto low = [](const char* aClip, bool aMoving = true, bool aCrouch = false) { return State{O::Pistol2H, aCrouch, aMoving, false, false, aClip}; };
    const State idle = low(kIdle, false), run = low(kRun), aim{O::Pistol2H, false, true, true, true, kRun}, one{O::Pistol1H, false, true, false, false, kRun};
    const struct
    {
        const char* name;
        State a, b;
        float off = 0.5f; // cm; the shoulder needs a moment to give way when a turn, a landing or a raise throws the arm out straight
        float seconds = 1.5f;
    } plays[] = {{"walk", idle, low(kWalk)}, {"run", idle, run}, {"sprint", run, low(kSprint)}, {"start", idle, low("M_Neutral_Run_Start_LR_Lfoot")},
                 {"start to the right", idle, low("M_Neutral_Run_Start_RL_Rfoot")}, {"stop", run, low("M_Neutral_Run_Stop_F_Lfoot")},
                 {"pivot", idle, low("M_Neutral_Run_Pivot_FL_BR_Rfoot"), 1.0f}, {"landing", idle, low("M_Neutral_Jump_F_Land_Run_Light_Lfoot"), 1.5f},
                 {"landing to the side", idle, low("M_Neutral_Jump_LL_Land_Walk_Heavy"), 1.5f, 3.0f},
                 {"crouch in a walk", low(kWalk), low(kCrouch, false, true), 1.2f}, {"aim in a run", run, aim, 1.0f}, {"one hand in a run", run, one, 0.0f}};
    Setup held;
    held.melee = true;
    for (const auto& p : plays)
    {
        float speed[3] = {}, off = 0.0f, mean = 0.0f, rest = 0.0f, lone = 0.0f, turned = 0.0f;
        constexpr float kRates[3] = {60.0f, 25.0f, 144.0f};
        for (int k = 0; k < 3; ++k)
        {
            const float fps = kRates[k];
            const auto on = Play(aB, {{p.a, 1.5f}, {p.b, p.seconds}, {p.a, 1.0f}}, Setup{}, fps), ref = Play(aB, {{p.a, 1.5f}, {p.b, p.seconds}, {p.a, 1.0f}}, held, fps);
            float sum = 0.0f;
            for (size_t i = on.second; i < on.at.size(); ++i)
            {
                const float d = gik::Len(on.at[i][4] - ref.at[i][4]);
                off = std::max(off, d), sum += d / static_cast<float>(on.at.size() - on.second);
                turned = std::max(turned, math::QuatAngleBetween(on.hand[i], ref.hand[i]) * kDeg);
                speed[k] = std::max(speed[k], gik::Len(on.at[i][2] - on.at[i - 1][2]) * fps);
            }
            mean = std::max(mean, sum), rest = std::max(rest, gik::Len(on.at.back()[4] - ref.at.back()[4]));
            const Jump j = LargestJump(on, ref, fps);
            lone = fps < 60.0f ? lone : std::max(lone, j.step);
        }
        const bool free = p.off <= 0.0f; // a hand without a gun goes with its shoulder
        Check(rest < 0.5f && (free || (off < p.off && mean < 0.35f)), F("%s lowered pistol, %s: the left hand %.2f cm off the place of the clip at most, %.2f on average, %.2f in the end",
                                                                       aB.tag.c_str(), p.name, off, mean, rest));
        Check(turned < 1.0f, F("%s lowered pistol, %s: the left hand turned by %.2f deg against the clip at most", aB.tag.c_str(), p.name, turned));
        Check(lone < 2.0f && speed[1] < 1.15f * speed[0] && speed[2] < 1.15f * speed[0],
              F("%s lowered pistol, %s: largest jump %.2f cm, the elbow runs at up to %.0f / %.0f / %.0f cm/s at 25 / 60 / 144 fps", aB.tag.c_str(), p.name, lone, speed[1], speed[0], speed[2]));
    }
}

// A pistol aimed for a moment in a run that ends: the clips of the stop have the left arm nearly straight while the hand leaves the pistol.
void ShortAimChecks(Body& aB)
{
    const State run{O::Pistol2H, false, true, false, false, kRun}, aim{O::Pistol2H, false, true, true, true, kRun};
    Setup held;
    held.melee = true;
    for (const char* clip : {"M_Neutral_Run_Stop_F_Lfoot", "M_Neutral_Run_Stop_F_Rfoot", "M_Neutral_Sprint_Stop_F_Lfoot", "M_Neutral_Sprint_Stop_F_Rfoot"})
    {
        const State stop{O::Pistol2H, false, false, false, false, clip};
        Jump most;
        float rate = 0.0f, aimed = 0.0f;
        for (const float seconds : {0.16f, 0.32f, 0.48f, 0.64f})
            for (const float fps : {25.0f, 60.0f, 144.0f})
            {
                const auto on = Play(aB, {{run, 1.2f}, {aim, seconds}, {stop, 1.2f}}, Setup{}, fps), ref = Play(aB, {{run, 1.2f}, {aim, seconds}, {stop, 1.2f}}, held, fps);
                if (const Jump j = LargestJump(on, ref, fps); j.step >= most.step)
                    most = j, rate = fps, aimed = seconds;
            }
        Check(most.step < 2.0f, F("%s lowered pistol, aimed for a moment in a run, %s: largest jump %.2f cm (%s, %.2f s after an aim of %.2f s, %.0f fps)", aB.tag.c_str(), clip,
                                  most.step, kJoint[most.joint], most.time - aimed, aimed, rate));
    }
}

// The solve of a hand that swings free, alone: a target out of reach never makes the arm straighter than the bound or than it was.
void StraightArmChecks(Body& aB)
{
    const ov::Skeleton& sk = aB.ev->Skel();
    const gik::ArmChain& arm = aB.ev->GripRig().left;
    Steady(aB, kStates[0], Setup{});
    auto from = std::make_unique<ov::Pose>();
    aB.ev->ToOv(aB.out.data(), *from);
    const float full = gik::Len(from->b[arm.lower].t) + gik::Len(from->b[arm.hand].t);
    for (const float was : {0.9f, 0.98f, 0.992f, 0.997f})
    {
        auto pose = std::make_unique<ov::Pose>(*from);
        const auto reach = [&](math::Vec3& aJoint, math::Vec3& aHand, math::Quat& aTurn) {
            math::Quat unused;
            gik::ModelOf(sk, *pose, arm.upper, unused, aJoint);
            gik::ModelOf(sk, *pose, arm.hand, aTurn, aHand);
            return gik::Len(aHand - aJoint) / full;
        };
        math::Vec3 joint, hand;
        math::Quat turn;
        reach(joint, hand, turn);
        const math::Vec3 way = (hand - joint) * (1.0f / gik::Len(hand - joint));
        clavangle::SwingBack(sk, arm, joint + way * (was * full), turn, was, 1.0f, *pose); // an arm of this length
        const float got = reach(joint, hand, turn);
        clavangle::SwingBack(sk, arm, joint + way * (1.05f * full), turn, was, 1.0f, *pose); // ... for a hand out of its reach
        const float now = reach(joint, hand, turn), most = std::max(was, clavangle::kSwingReach[1]);
        Check(std::fabs(got - was) < 0.002f && now <= most + 0.0005f, F("%s: an arm at %.3f of its length ends at %.4f for a target out of reach, at most %.3f", aB.tag.c_str(), got, now, most));
    }
}

// Without the standing posture this pass alone moves the arms while a gun is drawn: the left hand goes to the gun on the way of the pose.
void DrawChecks(Body& aB)
{
    const State from[2] = {{O::Default, false, false, false, false, kIdle, "a rifle"}, {O::Default, false, true, false, false, kWalk, "a rifle, walk"}};
    const State to[2] = {{O::Rifle}, {O::Rifle, false, true, false, false, kWalk}};
    for (int k = 0; k < 2; ++k)
    {
        Setup set, held;
        set.stance = held.stance = false;
        held.melee = true;
        const auto on = Play(aB, {{from[k], 2.0f}, {to[k], 1.0f}, {from[k], 1.0f}}, set, 60.0f), ref = Play(aB, {{from[k], 2.0f}, {to[k], 1.0f}, {from[k], 1.0f}}, held, 60.0f);
        const auto way = [&](size_t aFrame) { return gik::Len(on.at[on.second - 1 + aFrame][4] - ref.at[ref.second - 1 + aFrame][4]); };
        const Jump j = LargestJump(on, ref, 60.0f);
        Check(way(0) > 4.0f && way(12) < 0.4f && way(60) < 0.1f && j.step < 1.0f,
              F("%s draw %s: the left hand %.2f cm off the pose at first, %.2f after 0.1 s, %.2f after 0.2 s, %.2f in the end, largest jump %.2f cm (%s at %.2f s)", aB.tag.c_str(),
                from[k].name, way(0), way(6), way(12), way(60), j.step, kJoint[j.joint], j.time));
    }
}

// The left hand on a long gun: on the place the gun has for it as well as without the share, and the elbow of the man out of his chest.
void SupportHandChecks(Body& aB)
{
    const gik::Rig& rig = aB.ev->GripRig();
    auto pose = std::make_unique<Pose3>();
    struct Hold
    {
        float off = 0.0f, weight = 0.0f, gun = 0.0f, slide = 0.0f, elbow = 0.0f, twist = 0.0f, bend = 0.0f, turn = 0.0f; // means over a second (cm, deg)
    };
    const auto hold = [&](const State& aS, int aGun, float aOwn) {
        Hold h;
        Setup set;
        set.own = aOwn;
        auto in = With(aB, aS, set);
        in.supportGrip = aGun ? sgrip::Of(aGun) : nullptr;
        motion::MatchResult r;
        r.clip = aB.Clip(aS.clip);
        const float length = (aB.db->Clip(r.clip).numFrames - 1) / aB.db->Header().fps;
        motionpose::FrameInfo info;
        aB.ev->Reset();
        for (int f = 0; f < 240; ++f)
        {
            r.clipTime = std::fmod(static_cast<float>(f) / 60.0f, length);
            aB.ev->Evaluate(1.0f / 60.0f, r, in, aB.out.data(), aB.n, &info);
            if (f < 180)
                continue;
            aB.Mesh(*pose);
            const auto local = [&](int a, const math::Vec3& v) { return math::QuatRotate(math::QuatInv(pose->q[a]), v - pose->p[a]); };
            if (aGun)
                h.off += gik::Len(local(rig.weaponRight, pose->p[rig.left.hand]) - in.supportGrip->t) * 100.0f / 60.0f;
            h.weight += info.supportGripWeight / 60.0f;
            h.gun = std::max(h.gun, info.clavicles.gunBackM * 100.0f);
            h.slide = std::max(h.slide, info.reachShiftM * 100.0f);
            const math::Quat toChest = math::QuatMul(aB.b.bind[aB.b.spine[3]], math::QuatInv(pose->q[aB.b.spine[3]]));
            h.elbow -= math::QuatRotate(toChest, pose->p[rig.left.lower] - pose->p[aB.b.spine[3]]).x * 100.0f / 60.0f;
            const math::Quat hand = math::QuatNormalize(math::QuatMul(math::QuatInv(pose->q[rig.left.lower]), pose->q[rig.left.hand]));
            const math::Vec3 along = local(rig.left.lower, pose->p[rig.left.hand]);
            h.twist = std::max(h.twist, std::fabs(ov::TwistAngleDeg(hand, along * (1.0f / gik::Len(along)))));
            h.bend = std::max(h.bend, sgrip::WristBendDeg(hand));
            h.turn = std::max(h.turn, info.clavicles.elbowDeg);
        }
        return h;
    };
    const State ready{O::Rifle, false, false, true}, readyRun{O::Rifle, false, true, true, false, kRun}, aim{O::Rifle, false, false, true, true},
        aimWalk{O::Rifle, false, true, true, true, kWalk}, low{O::Rifle};
    const struct
    {
        const char* name;
        const State& s;
        bool moves, down;
    } states[] = {{"lowered", low, false, true}, {"ready", ready, false, true}, {"ready, run", readyRun, true, true}, {"aimed", aim, false, false}, {"aimed, walk", aimWalk, true, false}};
    for (const int gun : {12, 14, 16, 0})
        for (const auto& s : states)
        {
            const Hold a = hold(s.s, gun, 0.0f), b = hold(s.s, gun, 1.0f);
            const std::string n = F("%s rifle %d %s", aB.tag.c_str(), gun, s.name);
            if (gun)
                Check(b.off < a.off + (s.moves ? 2.5f : 0.5f) && b.gun < 10.05f,
                      F("%s: the left hand %.1f -> %.1f cm off its place (weight %.2f -> %.2f), the gun %.1f cm back and slides %.1f -> %.1f cm", n.c_str(), a.off, b.off,
                        a.weight, b.weight, b.gun, a.slide, b.slide));
            // with these two the hand is not at its limit yet
            const bool room = aB.man && s.s.ready && s.down && (gun == 16 || gun == 0);
            Check(b.twist < std::max(85.0f, a.twist) + 0.5f && b.bend < std::max(75.0f, a.bend) + 0.5f && (aB.man && s.down ? b.turn > (room ? 10.0f : 0.0f) : b.turn == 0.0f) &&
                      (!room || b.elbow > a.elbow - 1.5f),
                  F("%s: left elbow %.1f -> %.1f cm out, twist of the hand %.0f -> %.0f deg, bend %.0f -> %.0f deg, up to %.0f deg outwards", n.c_str(), a.elbow, b.elbow, a.twist, b.twist,
                    a.bend, b.bend, b.turn));
        }
}

// Largest way of the shoulders against the chest and of the hands in one frame over the changes of state.
void ChangeChecks(Body& aB)
{
    struct Change
    {
        const char* name;
        State from, to;
        Setup a, b;
    };
    const State idle{}, relaxed{O::Pistol2H}, ready{O::Pistol2H, false, false, true}, aim{O::Pistol2H, false, false, true, true}, rifle{O::Rifle},
        rifleReady{O::Rifle, false, false, true}, rifleAim{O::Rifle, false, false, true, true}, run{O::Default, false, true, false, false, kRun},
        one{O::Pistol1H}, oneAim{O::Pistol1H, false, false, true, true}, crouch{O::Default, true, false, false, false, kCrouch},
        sprint{O::Default, false, true, false, false, kSprint};
    const Setup now{}, none{0.0f}, montage{1.0f, 0.0f, true, true}, melee{1.0f, 0.0f, true, false, true};
    const Change changes[] = {{"draw a pistol", idle, relaxed, now, now}, {"raise a pistol", relaxed, ready, now, now}, {"aim a pistol", ready, aim, now, now},
                              {"aim from the hip", relaxed, aim, now, now}, {"aim one-handed", one, oneAim, now, now},
                              {"draw a rifle", idle, rifle, now, now}, {"raise a rifle", rifle, rifleReady, now, now}, {"aim a rifle", rifleReady, rifleAim, now, now},
                              {"pistol to rifle", aim, rifleAim, now, now}, {"run and stop", idle, run, now, now},
                              {"put away an aimed pistol", aim, idle, now, now}, {"aimed pistol to a crouch", aim, crouch, now, now},
                              {"aimed pistol to a sprint", aim, sprint, now, now},
                              {"switch, unarmed", idle, idle, none, now}, {"switch, pistol aim", aim, aim, none, now}, {"switch, rifle aim", rifleAim, rifleAim, none, now},
                              {"traversal clip", run, run, now, montage}, {"melee upper body", idle, idle, now, melee}};
    const gik::Rig& rig = aB.ev->GripRig();
    const int hand[2] = {rig.left.hand, rig.right.hand};
    auto shot = std::make_unique<Shot>();
    for (const Change& c : changes)
        for (const float fps : {30.0f, 60.0f, 144.0f})
        {
            const float dt = 1.0f / fps;
            float joint[2] = {}, hands[2] = {}, turn[2] = {};
            for (int on = 0; on < 2; ++on)
            {
                aB.ev->Reset();
                bool have = false;
                int clip = -1;
                float own = c.a.own;
                math::Vec3 oldJoint[2], oldHand[2];
                float oldBack[2] = {};
                for (int leg = 0; leg < 3; ++leg) // from, to, from
                {
                    const State& s = leg == 1 ? c.to : c.from;
                    Setup set = leg == 1 ? c.b : c.a;
                    motion::MatchResult r;
                    r.clip = aB.Clip(s.clip);
                    r.clipTime = 0.3f;
                    for (int f = 0; f < static_cast<int>((leg == 0 ? 3.0f : 1.2f) * fps); ++f)
                    {
                        own += std::clamp(set.own - own, -dt / 0.4f, dt / 0.4f);
                        Setup frame = set;
                        frame.own = on ? own * own * (3.0f - 2.0f * own) : 0.0f;
                        const auto in = With(aB, s, frame);
                        r.jumped = r.blend.valid = clip >= 0 && r.clip != clip;
                        r.blend.blendTime = 0.3f;
                        clip = r.clip;
                        aB.ev->Evaluate(dt, r, in, aB.out.data(), aB.n, &shot->info);
                        Measure(aB, *shot);
                        const math::Quat toChest = math::QuatInv(shot->pose.q[aB.b.spine[3]]);
                        for (int e = 0; e < 2; ++e)
                        {
                            const math::Vec3 j = math::QuatRotate(toChest, shot->pose.p[aB.b.arm[e]] - shot->pose.p[aB.b.clav[e]]), h = shot->pose.p[hand[e]];
                            if (have && leg > 0)
                            {
                                joint[on] = std::max(joint[on], gik::Len(j - oldJoint[e]) * 100.0f);
                                hands[on] = std::max(hands[on], gik::Len(h - oldHand[e]) * 100.0f);
                                turn[on] = std::max(turn[on], std::fabs(shot->angle[e].back - oldBack[e]));
                            }
                            oldJoint[e] = j, oldHand[e] = h, oldBack[e] = shot->angle[e].back;
                        }
                        have = true;
                    }
                }
            }
            Check(joint[1] * fps < std::max(220.0f, 1.25f * joint[0] * fps) && hands[1] * fps < 1.3f * hands[0] * fps + 60.0f,
                  F("%s %s at %.0f fps: shoulders %.0f -> %.0f cm/s, %.1f -> %.1f deg a frame, hands %.0f -> %.0f cm/s", aB.tag.c_str(), c.name, fps, joint[0] * fps,
                    joint[1] * fps, turn[0], turn[1], hands[0] * fps, hands[1] * fps));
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
    RuleChecks();
    for (int k = 0; k < 2; ++k)
    {
        Body b;
        b.man = k == 1;
        b.tag = b.man ? "man" : "woman";
        if (!b.Load(argv[1 + k * 3], argv[2 + k * 3], argv[3 + k * 3]))
            continue;
        UntouchedShareChecks(b);
        g_digest = 1469598103934665603ull;
        SteadyChecks(b);
#if !defined(UTPP_CLAVANGLE_MUTATION)
        const uint64_t want = b.man ? kDigestMan : kDigestWoman;
        Check(g_digest == want, F("%s: digest of the steady poses at share 1 %016llx (recorded %016llx)", b.tag.c_str(), static_cast<unsigned long long>(g_digest),
                                  static_cast<unsigned long long>(want)));
#endif
        SwingChecks(b);
        ArmDistanceChecks(b);
        OtherPoseChecks(b);
        ChangeChecks(b);
        RealTimeChecks(b);
        SwungHandChecks(b);
        ShortAimChecks(b);
        StraightArmChecks(b);
        DrawChecks(b);
        SupportHandChecks(b);
    }
    std::printf("clavicle angle: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
#endif

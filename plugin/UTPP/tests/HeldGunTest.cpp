// Held guns on the pose that is drawn: evaluator (standing and upright posture on) -> bone lengths -> body shape -> size of the body, against the
// same pose without natural proportions, for both bodies.
//   1. long guns, lowered, ready and aimed, standing, crouched, walking and running, and a start and stop: the support hand stays on the gun and
//      moves on it without a step, the stock stays at the drawn shoulder and beside it, at one place standing and moving, the shoulder and the
//      upper arm of the support arm go no further into the chest, the wrist is not twisted further than it may, the shoulders are narrower and
//      the barrel meets the aim point; the wrists bend and the support elbow folds only a little more, the stock of an aimed gun stays out of the
//      chest and the one of a ready gun away from the head, and the support arm never reaches its full length;
//   2. pistols: the second hand keeps its place, its shoulder takes a part of the turn; with two aimed pistols both shoulders are back;
//      A hand that has left the pistol gets no arm length for it, and a pistol lowered in one hand counts as none;
//   3. a rifle changed for a pistol and back: no joint of the arms jumps further than without the proportions;
//   4. the height of the body: the stock of the man stays where it is at the height of the pose; from end to end of the slider the support hand
//      stays on a lowered, a ready and an aimed gun and the stock away from the head;
//   5. a long gun changed for another one or for a pistol in two hands, and back: no jump of an elbow or a hand;
//   6. the slide with one foot out in the ready pose, and a gun raised while the body turns to the right: the support hand stays on its place, or
//      at least much nearer to it than without the proportions;
//   7. hands that hold nothing: beside the thighs hardly closer than without the proportions, those of the standing woman no closer, and the two
//      at most 0.5 cm wider apart: the arms make the figure no wider; the left one of a lowered pistol that V carries while she moves swings
//      about as far ahead as without the proportions, and its elbow makes no jump; with a weapon in it that hand is not solved back: its arm
//      goes with the shoulder.
// usage: HeldGunTest woman.utppmm woman.utppov woman_style.txt man.utppmm man.utppov man_style.txt [mutation]
// Mutations (each takes one rule away and must be reported): 1 = the support shoulder takes the whole turn, 2 = the gun stays in its own line when
// the shoulder goes inward, 3 = a grip that hangs low is no exception, 4 = the elbow turns without regard to the wrist, 5 = a slide without room is
// dropped, 6 = the shoulder of a second aimed pistol goes without the standing posture, 7 = the second hand on a pistol costs its shoulder
// nothing, 8 = a hand is on a pistol as far away as on a long gun, 9 = a pistol lowered in one hand counts as held, 10 = the support shoulder
// gives nothing back for reach, 11 = the gun stays where a body of the height of the pose holds it, 12 = the gun keeps its height when the
// shoulder goes up, 13 = the stock of an aimed gun comes back to the shoulder, 14 = a gun goes up with the shoulder all the way, 15 = the support arm
// may use its full length, 16 = the elbow goes out while the hand is still on its way to the gun, 17 = the support shoulder takes no more of its
// turn with a lowered gun, 18 = the stock keeps its room when the support hand has no reach left, 19 = the support shoulder gives way only when the
// reach has ended, 20 = 1, 2 and 10 together, 21 = the free arms of the woman hang closer, 22 = the left hand of a lowered pistol goes with its
// shoulder, 23 = its elbow bends to the side the clip has it on, 24 = a left arm that mirrors the right one is solved back as well. The numbers
// from 25 on belong to tests/ClavicleAngleTest.cpp.
namespace utpp::mm
{
inline int g_heldGunMutation = 0;
}
#define UTPP_HELD_GUN_MUTATION ::utpp::mm::g_heldGunMutation
#define main UnusedStandingMain
#include "StandingPostureTest.cpp"
#undef main
#include "../src/mm/BodyLengths.hpp"
#include "../src/mm/BodyScale.hpp"
#include "../src/mm/BodyShape.hpp"

namespace
{
namespace bl = bodylengths;
namespace bsh = bodyshape;
constexpr const char *kCrouchIdle = "M_Neutral_Crouch_Idle_Loop", *kCrouchWalk = "M_Neutral_Crouch_Loop_F";

struct Drawn // model frame, metres of the world
{
    math::Vec3 p[ov::kMaxBones], s[ov::kMaxBones];
    math::Quat q[ov::kMaxBones];
};
math::Vec3 Mul(const math::Vec3& a, const math::Vec3& b) { return {a.x * b.x, a.y * b.y, a.z * b.z}; }

struct Frame // cm and degrees
{
    math::Vec3 hand;                                // left hand in the frame of the gun
    float off = 0, gap = 0, beside = 0, joints = 0; // hand off its place; stock ahead of the shoulder point; that point to the right of the gun
    float twist = 0, muzzle = 0, back = 0;          // left wrist; barrel against the aim point; left clavicle
    float armAhead = 0;                             // middle of the left upper arm ahead of the chest bone
    float armBack = 0, taken = 0;                   // length given back; share of the turn of the left shoulder
    float backR = 0;                                // right clavicle
    float bend[2] = {}, elbow[2] = {};              // wrists and elbows, left and right
    float reach = 0;                                // left hand from its shoulder joint, share of the length of the arm
    float butt = 0, head = 0;                       // end of the stock ahead of the chest bone; from the head bone
    float clear[2] = {};                            // hands from the line between hip and knee of their side, body at the height of the pose
    math::Vec3 joint[4];                            // elbows (left, right) and hands in the frame of the chest
};
struct Log
{
    std::vector<Frame> f;
    template <class T> float Most(T aGet) const
    {
        float m = -1e9f;
        for (const Frame& x : f)
            m = std::max(m, aGet(x));
        return m;
    }
    template <class T> float Least(T aGet) const
    {
        return -Most([&](const Frame& x) { return -aGet(x); });
    }
    template <class T> float Mean(T aGet) const
    {
        float m = 0.0f;
        for (const Frame& x : f)
            m += aGet(x) / static_cast<float>(f.size());
        return m;
    }
    float Jump(int aJoint) const // largest step of an elbow or a hand that the frames beside it do not share
    {
        float m = 0.0f;
        const auto step = [&](size_t i) { return gik::Len(f[i].joint[aJoint] - f[i - 1].joint[aJoint]); };
        for (size_t i = 2; i + 1 < f.size(); ++i)
            m = std::max(m, step(i) - std::max(step(i - 1), step(i + 1)));
        return m;
    }
    float Step() const // largest way of the hand on the gun in one frame
    {
        float m = 0.0f;
        for (size_t i = 1; i < f.size(); ++i)
            m = std::max(m, gik::Len(f[i].hand - f[i - 1].hand));
        return m;
    }
};
struct Item
{
    const char* name;
    State s;
    float pitch = 0.0f;
    const char *start = nullptr, *stop = nullptr;
    bool twoPistols = false;
    const State* other = nullptr; // a change to this one and back
    int otherGun = 0;             // its grip data, 0 none
    const State* first = nullptr; // before it, not kept: this one instead of the same pose standing
};

class Runner
{
public:
    explicit Runner(Body& aB) : b(aB) {}
    bool Init()
    {
        // the bones of the overlay skeleton, the skin helpers of the shape stage under theirs and unnamed bones up to a full rig
        const ov::Skeleton& sk = b.ev->Skel();
        at.assign(size_t(sk.n), 0);
        int root = 0;
        for (int i = 0; i < sk.n; ++i)
            root = sk.parent[i] < 0 ? i : root;
        const auto add = [&](const std::string& aName, int aParent) { names.push_back(integ::CNameHash(aName.c_str())), parents.push_back(int16_t(aParent)); };
        add(std::string(b.ovf->BoneName(root)), -1);
        for (int i = 0; i < sk.n; ++i)
        {
            const std::string name(b.ovf->BoneName(i));
            if (name == sgrip::kPocketBone)
                pocket = i;
            for (int e = 0; e < 2; ++e)
                for (int k = 0; k < 2; ++k)
                    if (name == std::string(e ? "Right" : "Left") + (k ? "Leg" : "UpLeg"))
                        leg[e][k] = i;
            if (i == root)
                continue;
            at[size_t(i)] = int(names.size());
            add(name, at[size_t(sk.parent[i])]);
        }
        for (int h = 0; h < bsh::kHelpers; ++h)
            add(bsh::HelperName(h), int(std::find(names.begin(), names.end(), integ::CNameHash(bsh::kCore[bsh::HelperSegment(h)].name)) - names.begin()));
        while (names.size() < bsh::kMinBones + 1)
            add(F("rest_%zu", names.size()), 0);
        bones = bl::FindBones(names, parents);
        plan = bsh::Resolve(names, parents);
        return bones.ok && plan.status == bsh::RigStatus::Ready && std::min({pocket, leg[0][0], leg[0][1], leg[1][0], leg[1][1]}) >= 0;
    }

    // aNow: every stage as shipped; else the pose without natural proportions
    Log Run(const Item& aItem, int aGun, bool aNow, float aTallerCm = -100.0f) // default: the height of the slider at 0
    {
        const sgrip::Entry* gun = aGun ? sgrip::Of(aGun) : nullptr;
        entry = gun;
        now = aNow;
        size = now ? bodyscale::FactorOf(b.man ? 1 : 0, aTallerCm > -100.0f ? aTallerCm : b.man ? 10.0f : 7.5f) : 1.0f;
        b.ev->Reset();
        memory = {};
        Log log;
        int clip = -1;
        float time = 0.0f;
        const auto play = [&](const char* aName, const State& s, int aFrames, bool aLoop, float aStart, bool aKeep) {
            const int c = b.Clip(aName);
            if (c < 0)
                return;
            const float length = (b.db->Clip(uint32_t(c)).numFrames - 1) / b.db->Header().fps;
            motion::MatchResult r;
            r.jumped = r.blend.valid = clip >= 0 && c != clip;
            r.blend.blendTime = 0.3f;
            const int frames = aFrames > 0 ? aFrames : std::max(1, int(length * 60.0f));
            for (int k = 0; k < frames; ++k)
            {
                time = clip != c ? aStart : time + 1.0f / 60.0f;
                clip = c;
                time = aLoop ? std::fmod(time, length) : std::min(time, length);
                r.clip = c, r.clipTime = time;
                Frame f;
                ok = Step(r, s, aItem, f) && ok;
                r.jumped = r.blend.valid = false;
                if (aKeep)
                    log.f.push_back(f);
            }
        };
        State stand = aItem.s;
        stand.moving = false;
        const char* rest = aItem.first && aItem.s.crouch ? kCrouchIdle : kIdle;
        if (aItem.first && !aItem.start)
            play(aItem.first->clip, *aItem.first, 180, true, 0.3f, false), play(aItem.s.clip, aItem.s, 90, false, 0.0f, true);
        else if (aItem.start)
        {
            aItem.first ? play(aItem.first->clip, *aItem.first, 180, true, 0.3f, false) : play(rest, stand, 180, true, 0.3f, false);
            play(aItem.start, aItem.s, 0, false, 0.0f, true), play(aItem.s.clip, aItem.s, 60, true, 0.0f, true);
            play(aItem.stop, stand, 0, false, 0.0f, true), play(rest, stand, 60, true, 0.3f, true);
        }
        else
            play(aItem.s.clip, aItem.s, 180, true, 0.3f, false), play(aItem.s.clip, aItem.s, 72, true, 0.3f, true);
        if (aItem.other)
        {
            entry = aItem.otherGun ? sgrip::Of(aItem.otherGun) : nullptr;
            play(aItem.other->clip, *aItem.other, 72, true, 0.3f, true);
            entry = gun;
            play(aItem.s.clip, aItem.s, 72, true, 0.3f, true);
        }
        ok = ok && !log.f.empty();
        log.f.resize(std::max<size_t>(log.f.size(), 1));
        return log;
    }
    clavangle::Composition Held() const { return clavangle::Of(b.ev->FadeMachine()); }
    bool ok = true;

private:
    bool Step(const motion::MatchResult& r, const State& aState, const Item& aItem, Frame& f)
    {
        const bsh::Factors factors = now ? bsh::FactorsOf(bsh::Total({}, true), 1.0f) : bsh::Factors{};
        auto in = Inputs(b, aState, true);
        in.supportGrip = entry;
        in.ownFigure = now ? 1.0f : 0.0f;
        in.bodyScale = size;
        in.bodyShape = factors;
        in.leftAsRight = aItem.twoPistols ? 1.0f : 0.0f;
        const float p = aItem.pitch / kDeg;
        const math::Vec3 point{0.0f, 10.0f * std::cos(p), 1.5f * (now ? 1.04f : 1.0f) + 10.0f * std::sin(p)};
        if (aState.aim)
        {
            visualroot::Aim target;
            in.haveAim = visualroot::ComputeAim(visualroot::Frame{}, point * (1.0f / size), target);
            in.aimYawDeg = target.yawDeg, in.aimPitchDeg = target.pitchDeg;
            in.haveActorAimPoint = in.barrelLoop = in.haveAimPointVisual = true;
            in.actorAimPoint = in.aimPointVisual = point * (1.0f / size);
        }
        motionpose::FrameInfo info;
        if (!b.ev->Evaluate(1.0f / 60.0f, r, in, b.out.data(), b.n, &info))
            return false;
        b.ev->ToOv(b.out.data(), *pose);
        const ov::Skeleton& sk = b.ev->Skel();
        const uint32_t count = uint32_t(names.size());
        rec.assign(size_t(count) * 12, 0.0f);
        for (size_t i = 0; i < count; ++i)
            for (const int k : {3, 7, 8, 9, 10, 11})
                rec[i * 12 + size_t(k)] = 1.0f;
        for (int i = 0; i < sk.n; ++i)
        {
            float* x = &rec[size_t(at[size_t(i)]) * 12];
            const ov::Xf& v = pose->b[i];
            x[0] = v.t.x, x[1] = v.t.y, x[2] = v.t.z, x[4] = v.r.x, x[5] = v.r.y, x[6] = v.r.z, x[7] = v.r.w;
        }
        bl::Result lengths;
        if (now)
        {
            const clavangle::Composition held = clavangle::Of(b.ev->FadeMachine());
            bl::HandInputs hi;
            hi.motion = 1.0f, hi.longGun = held.longGun, hi.pistol = held.pistol, hi.two = held.twoHand;
            hi.handDistance = bl::detail::Len(bl::LeftHandInRight(rec.data(), count, bones));
            const bodyfigure::Shares shares{1.0f, 1.0f, 0.0f, 0.0f, b.man ? 1 : 0};
            bl::Apply(rec.data(), count, bones, shares, 1.0f, bl::Combine(hi), 1.0f / 60.0f, memory, lengths);
            if (lengths.refused || bsh::Apply(rec.data(), count, plan, factors, b.man ? 1 : 0) != bsh::Result::Written)
                return false;
        }
        Drawn& d = *drawn;
        for (int i = 0; i < sk.n; ++i)
        {
            const float* x = &rec[size_t(at[size_t(i)]) * 12];
            const math::Vec3 t{x[0], x[1], x[2]}, s{x[8], x[9], x[10]};
            const math::Quat q = math::QuatNormalize({x[4], x[5], x[6], x[7]});
            const int up = sk.parent[i];
            d.s[i] = up < 0 ? s * size : Mul(d.s[up], s);
            d.p[i] = up < 0 ? t * size : d.p[up] + math::QuatRotate(d.q[up], Mul(d.s[up], t));
            d.q[i] = up < 0 ? q : math::QuatNormalize(math::QuatMul(d.q[up], q));
        }

        const gik::Rig& g = b.ev->GripRig();
        const math::Quat gun = d.q[g.weaponRight], toGun = math::QuatInv(gun);
        const math::Vec3 gunAt = d.p[g.weaponRight], barrel = math::QuatRotate(gun, math::Vec3{0, 1, 0});
        f.hand = math::QuatRotate(toGun, d.p[g.left.hand] - gunAt) * 100.0f;
        f.off = entry ? gik::Len(f.hand - entry->t * 100.0f) : 0.0f;
        const math::Vec3 point0 = d.p[pocket] + math::QuatRotate(d.q[pocket], Mul(d.s[pocket], (b.man ? sgrip::kPocketMan : sgrip::kPocketWoman).local));
        const math::Vec3 shoulder = math::QuatRotate(toGun, point0 - gunAt) * 100.0f;
        f.gap = (entry && entry->stockY < 0.0f ? entry->stockY * 100.0f : -25.0f) - shoulder.y;
        f.beside = shoulder.x;
        f.joints = gik::Len(d.p[g.left.upper] - d.p[g.right.upper]) * 100.0f;
        math::Vec3 fore, along, want;
        gik::Norm(d.p[g.left.hand] - d.p[g.left.lower], fore);
        gik::Norm(math::QuatRotate(math::QuatInv(d.q[g.left.lower]), fore), along);
        f.twist = std::fabs(ov::TwistAngleDeg(math::QuatNormalize(math::QuatMul(math::QuatInv(d.q[g.left.lower]), d.q[g.left.hand])), along));
        for (int e = 0; e < 2; ++e)
        {
            const auto& arm = e ? g.right : g.left;
            math::Vec3 first, second;
            gik::Norm(d.p[arm.lower] - d.p[arm.upper], first), gik::Norm(d.p[arm.hand] - d.p[arm.lower], second);
            f.elbow[e] = std::acos(std::clamp(math::Dot(first, second), -1.0f, 1.0f)) * kDeg;
            f.bend[e] = sgrip::WristBendDeg(math::QuatNormalize(math::QuatMul(math::QuatInv(d.q[arm.lower]), d.q[arm.hand])));
        }
        f.reach = gik::Len(d.p[g.left.hand] - d.p[g.left.upper]) / (gik::Len(d.p[g.left.lower] - d.p[g.left.upper]) + gik::Len(d.p[g.left.hand] - d.p[g.left.lower]));
        gik::Norm(point - (gunAt + barrel * kMuzzle), want);
        f.muzzle = aState.aim ? std::acos(std::clamp(math::Dot(barrel, want), -1.0f, 1.0f)) * kDeg : 0.0f;
        const int chest = b.b.spine[3];
        const math::Quat toChest = math::QuatInv(math::QuatNormalize(math::QuatMul(d.q[chest], math::QuatInv(b.b.bind[chest]))));
        f.back = clavangle::AnglesOf(math::QuatRotate(toChest, d.p[b.b.arm[0]] - d.p[b.b.clav[0]]), -1.0f).back;
        f.armAhead = math::QuatRotate(toChest, (d.p[g.left.upper] + d.p[g.left.lower]) * 0.5f - d.p[chest]).y * 100.0f;
        f.backR = clavangle::AnglesOf(math::QuatRotate(toChest, d.p[b.b.arm[1]] - d.p[b.b.clav[1]]), 1.0f).back;
        const math::Vec3 butt = gunAt + barrel * (entry && entry->stockY < 0.0f ? entry->stockY : -0.25f);
        f.butt = math::QuatRotate(toChest, butt - d.p[chest]).y * 100.0f;
        f.head = gik::Len(butt - d.p[b.b.head]) * 100.0f;
        const int joints[4] = {g.left.lower, g.right.lower, g.left.hand, g.right.hand};
        for (int k = 0; k < 4; ++k)
            f.joint[k] = math::QuatRotate(toChest, d.p[joints[k]] - d.p[chest]) * 100.0f;
        for (int e = 0; e < 2; ++e)
        {
            const math::Vec3 hip = d.p[leg[e][0]], way = d.p[leg[e][1]] - hip, hand = d.p[(e ? g.right : g.left).hand] - hip;
            f.clear[e] = gik::Len(hand - way * std::clamp(math::Dot(hand, way) / math::Dot(way, way), 0.0f, 1.0f)) * 100.0f / size;
        }
        f.armBack = lengths.armBack[0] * 100.0f, f.taken = info.clavicles.taken[0];
        return true;
    }

    Body& b;
    std::vector<uint64_t> names;
    std::vector<int16_t> parents;
    std::vector<int> at; // bone of the overlay skeleton -> record
    std::vector<float> rec;
    bl::Bones bones;
    bsh::Plan plan;
    bl::Memory memory;
    std::unique_ptr<ov::Pose> pose = std::make_unique<ov::Pose>();
    std::unique_ptr<Drawn> drawn = std::make_unique<Drawn>();
    const sgrip::Entry* entry = nullptr;
    int pocket = -1, leg[2][2] = {{-1, -1}, {-1, -1}}; // hips and knees, left and right
    float size = 1.0f;
    bool now = false;
};
#define COL(x) [](const Frame& f) { return f.x; }
constexpr const char* kJoint[4] = {"left elbow", "right elbow", "left hand", "right hand"};

void LongGunChecks(Runner& r, bool aMan, const std::string& aTag)
{
    const Item items[] = {{"lowered", {O::Rifle}},
                          {"ready", {O::Rifle, false, false, true}},
                          {"aimed", {O::Rifle, false, false, true, true}},
                          {"aimed down", {O::Rifle, false, false, true, true}, -40},
                          {"ready, run", {O::Rifle, false, true, true, false, kRun}},
                          {"crouched, lowered", {O::Rifle, true, false, false, false, kCrouchIdle}},
                          {"crouched, ready, walk", {O::Rifle, true, true, true, false, kCrouchWalk}},
                          {"ready, start and stop", {O::Rifle, false, true, true, false, kRun}, 0, "M_Neutral_Run_Start_F_Lfoot", "M_Neutral_Run_Stop_F_Lfoot"},
                          {"lowered, start and stop", {O::Rifle, false, true, false, false, kRun}, 0, "M_Neutral_Run_Start_F_Lfoot", "M_Neutral_Run_Stop_F_Lfoot"},
                          {"aimed, start and stop", {O::Rifle, false, true, true, true, kRun}, 0, "M_Neutral_Run_Start_F_Lfoot", "M_Neutral_Run_Stop_F_Lfoot"}};
    for (const int gun : {12, 13, 15, 16, 23, 27})
    {
        float standing = 0.0f; // the place of the stock of the ready gun at the shoulder
        for (const Item& it : items)
        {
            const Log a = r.Run(it, gun, false), c = r.Run(it, gun, true);
            const std::string n = F("%s, gun %d %s", aTag.c_str(), gun, it.name);
            const bool lowGrip = gun == 23, held = it.s.ready;
            const float off0 = a.Most(COL(off)), off1 = c.Most(COL(off)), step0 = a.Step(), step1 = c.Step();
            const float gap0 = a.Mean(COL(gap)), gap1 = c.Mean(COL(gap)), side0 = a.Mean(COL(beside)), side1 = c.Mean(COL(beside));
            const float wide0 = a.Mean(COL(joints)), wide1 = c.Mean(COL(joints)), twist0 = a.Most(COL(twist)), twist1 = c.Most(COL(twist));
            const float ahead0 = a.Mean(COL(armAhead)), ahead1 = c.Mean(COL(armAhead));
            std::printf("[%-42s] hand off %4.1f -> %4.1f, step %.2f -> %.2f, stock ahead %5.1f -> %5.1f, beside %5.1f -> %5.1f, joints %.1f -> %.1f, "
                        "wrist %3.0f -> %3.0f, arm ahead %4.1f -> %4.1f, clavicle %4.1f -> %4.1f, arm back %.1f %%, taken %.2f, barrel %.2f -> %.2f\n",
                        n.c_str(), off0, off1, step0, step1, gap0, gap1, side0, side1, wide0, wide1, twist0, twist1, ahead0, ahead1, a.Mean(COL(back)), c.Mean(COL(back)),
                        c.Most(COL(armBack)), c.Mean(COL(taken)), a.Most(COL(muzzle)), c.Most(COL(muzzle)));
            std::printf("%46s wrists bent %3.0f %3.0f -> %3.0f %3.0f, elbows %3.0f %3.0f -> %3.0f %3.0f, stock ahead of the chest %5.1f -> %5.1f, from the head %4.1f -> %4.1f, left arm %.3f -> %.3f of its length\n", "",
                        a.Mean(COL(bend[0])), a.Mean(COL(bend[1])), c.Mean(COL(bend[0])), c.Mean(COL(bend[1])), a.Mean(COL(elbow[0])), a.Mean(COL(elbow[1])), c.Mean(COL(elbow[0])),
                        c.Mean(COL(elbow[1])), a.Mean(COL(butt)), c.Mean(COL(butt)), a.Least(COL(head)), c.Least(COL(head)), a.Most(COL(reach)), c.Most(COL(reach)));
            Check(off1 <= off0 + 0.5f, F("%s: the support hand %.1f cm off its place, %.1f without the proportions", n.c_str(), off1, off0));
            // The arm of a grip that hangs low reaches it for longer: when an aimed run starts, the hand leaves later and catches up with the clip.
            const float faster = it.start && it.s.aim && lowGrip ? 0.8f : 0.5f;
            Check(step1 <= step0 + faster, F("%s: it moves %.2f cm on the gun in one frame, %.2f without", n.c_str(), step1, step0));
            if (it.start && held && !it.s.aim && !lowGrip && gun != 27)
                Check(off1 <= off0 - (aMan ? 5.2f : 6.5f), F("%s: the shoulder gives way for the reach, %.1f cm off instead of %.1f", n.c_str(), off1, off0));
            const float wristLimit = std::max(it.s.crouch && !held ? 101.0f : 96.0f, twist0);
            Check(twist1 <= wristLimit, F("%s: the left wrist twisted by %.0f deg, at most %.0f", n.c_str(), twist1, wristLimit));
            const float narrower = !aMan ? 4.5f : lowGrip ? -0.1f : 0.5f;
            Check(wide1 <= wide0 - narrower, F("%s: shoulder joints %.1f -> %.1f cm apart, at least %.1f closer", n.c_str(), wide0, wide1, narrower));
            const float room = lowGrip && held && !it.s.moving ? 0.3f : held && !it.s.moving ? 3.0f : 3.5f;
            Check(ahead1 >= ahead0 - room, F("%s: the left upper arm %.1f -> %.1f cm ahead of the chest, at most %.1f less", n.c_str(), ahead0, ahead1, room));
            for (int e = 0; e < 2; ++e)
            {
                const float bend0 = a.Mean([e](const Frame& f) { return f.bend[e]; }), bend1 = c.Mean([e](const Frame& f) { return f.bend[e]; });
                const float more = e ? (aMan ? 5.5f : 6.5f) : (aMan ? 16.5f : 8.5f);
                Check(bend1 <= bend0 + more, F("%s: the %s wrist bent by %.0f deg, %.0f without, at most %.1f more", n.c_str(), e ? "right" : "left", bend1, bend0, more));
            }
            const float elbow0 = a.Mean(COL(elbow[0])), elbow1 = c.Mean(COL(elbow[0])), fold = aMan ? 28.0f : 17.0f;
            Check(elbow1 <= elbow0 + fold, F("%s: the left elbow bent by %.0f deg, %.0f without, at most %.0f more", n.c_str(), elbow1, elbow0, fold));
            Check(c.Most(COL(reach)) <= std::max(a.Most(COL(reach)), 0.99f) + 0.006f, F("%s: the left arm uses %.3f of its length", n.c_str(), c.Most(COL(reach))));
            if (!held)
                continue;
            const float head0 = a.Least(COL(head)), head1 = c.Least(COL(head)), nearer = aMan ? 3.0f : 4.8f;
            Check(head1 >= head0 - nearer, F("%s: the stock %.1f cm from the head, %.1f without, at most %.1f nearer", n.c_str(), head1, head0, nearer));
            if (it.s.aim)
            {
                const float butt0 = a.Mean(COL(butt)), butt1 = c.Mean(COL(butt)), in = aMan ? 2.7f : 3.8f;
                Check(butt1 >= butt0 - in, F("%s: the stock ends %.1f cm ahead of the chest bone, %.1f without, at most %.1f less", n.c_str(), butt1, butt0, in));
                if (it.start && !lowGrip && gun != 27)
                    Check(off1 <= off0 - 3.8f, F("%s: the stock comes back for the reach, the hand %.1f cm off instead of %.1f", n.c_str(), off1, off0));
            }
            if (&it == &items[1])
                standing = gap1;
            if (it.s.moving && !it.s.aim)
                Check(std::fabs(gap1 - standing) <= 2.5f, F("%s: the stock %.1f cm ahead of the shoulder, %.1f standing", n.c_str(), gap1, standing));
            Check(std::fabs(gap1) <= std::max(std::fabs(gap0), 3.0f) + 1.5f, F("%s: the stock %.1f cm ahead of the shoulder, %.1f without", n.c_str(), gap1, gap0));
            Check(std::fabs(side1) <= std::fabs(side0) + 1.5f, F("%s: the shoulder %.1f cm beside the stock, %.1f without", n.c_str(), side1, side0));
            if (it.s.aim)
                Check(c.Most(COL(muzzle)) <= a.Most(COL(muzzle)) + 0.1f, F("%s: the barrel meets the aim point, %.2f deg", n.c_str(), c.Most(COL(muzzle))));
        }
    }
}

// The slider of the height from end to end: the gun keeps its size, so the arms of a taller body are longer against it.
void HeightRangeChecks(Runner& r, bool aMan, const std::string& aTag)
{
    const Item items[] = {{"lowered, walk", {O::Rifle, false, true, false, false, kWalk}},
                          {"lowered, run", {O::Rifle, false, true, false, false, kRun}},
                          {"crouched, lowered", {O::Rifle, true, false, false, false, kCrouchIdle}},
                          {"crouched, lowered, walk", {O::Rifle, true, true, false, false, kCrouchWalk}},
                          {"crouched, ready, walk", {O::Rifle, true, true, true, false, kCrouchWalk}},
                          {"aimed", {O::Rifle, false, false, true, true}}};
    for (const int gun : {12, 13, 15, 16, 27})
        for (const Item& it : items)
        {
            const Log a = r.Run(it, gun, false);
            for (const float way : {-10.0f, 0.0f, 10.0f})
            {
                const Log c = r.Run(it, gun, true, (aMan ? 10.0f : 7.5f) + way);
                const std::string n = F("%s %+.0f cm, gun %d %s", aTag.c_str(), way, gun, it.name);
                std::printf("[%-46s] hand off %4.1f -> %4.1f, bend %3.0f %3.0f -> %3.0f %3.0f, elbow %3.0f -> %3.0f, stock ahead %5.1f -> %5.1f, of the chest %5.1f -> %5.1f, "
                            "from the head %4.1f -> %4.1f\n",
                            n.c_str(), a.Most(COL(off)), c.Most(COL(off)), a.Mean(COL(bend[0])), a.Mean(COL(bend[1])), c.Mean(COL(bend[0])), c.Mean(COL(bend[1])),
                            a.Mean(COL(elbow[0])), c.Mean(COL(elbow[0])), a.Mean(COL(gap)), c.Mean(COL(gap)), a.Mean(COL(butt)), c.Mean(COL(butt)), a.Least(COL(head)),
                            c.Least(COL(head)));
                // The arm of the tallest woman folds so far under a lowered gun that her wrist cannot follow the whole way.
                const float room = !aMan && way > 0.0f && it.s.crouch && !it.s.ready ? 1.3f : aMan ? 0.5f : 0.6f;
                Check(c.Most(COL(off)) <= a.Most(COL(off)) + room, F("%s: the support hand %.1f cm off its place, %.1f without", n.c_str(), c.Most(COL(off)), a.Most(COL(off))));
                if (it.s.ready)
                {
                    const float nearer = aMan ? 3.6f : 5.4f;
                    Check(c.Least(COL(head)) >= a.Least(COL(head)) - nearer,
                          F("%s: the stock %.1f cm from the head, %.1f without, at most %.1f nearer", n.c_str(), c.Least(COL(head)), a.Least(COL(head)), nearer));
                }
            }
        }
}

// A gun changed for another one or for a pistol, both held in the same way, and back.
void SwapChecks(Runner& r, const std::string& aTag)
{
    static const State low{O::Rifle}, aimed2{O::Pistol2H, false, false, true, true};
    struct Swap
    {
        Item item;
        int gun;
    };
    const Swap swaps[] = {{{"lowered, changed for gun 16", low, 0, nullptr, nullptr, false, &low, 16}, 0},
                          {{"lowered, changed for gun 16", low, 0, nullptr, nullptr, false, &low, 16}, 12},
                          {{"aimed, changed for a pistol", {O::Rifle, false, false, true, true}, 0, nullptr, nullptr, false, &aimed2}, 27}};
    for (const Swap& s : swaps)
    {
        const Log a = r.Run(s.item, s.gun, false), c = r.Run(s.item, s.gun, true);
        const std::string n = F("%s, gun %d %s", aTag.c_str(), s.gun, s.item.name);
        std::printf("[%-46s] jumps %.2f %.2f %.2f %.2f -> %.2f %.2f %.2f %.2f, left arm %.3f -> %.3f of its length\n", n.c_str(), a.Jump(0), a.Jump(1), a.Jump(2), a.Jump(3), c.Jump(0), c.Jump(1), c.Jump(2), c.Jump(3), a.Most(COL(reach)), c.Most(COL(reach)));
        for (int k = 0; k < 4; ++k)
            Check(c.Jump(k) <= a.Jump(k) + 0.6f, F("%s: the %s jumps by %.2f cm at most, %.2f without", n.c_str(), kJoint[k], c.Jump(k), a.Jump(k)));
        Check(c.Most(COL(reach)) <= std::max(a.Most(COL(reach)), 0.99f) + 0.006f, F("%s: the left arm uses %.3f of its length", n.c_str(), c.Most(COL(reach))));
    }
}

// The slide with one foot out in the ready pose, which bends the trunk over the gun, and a gun raised while the body still turns to the right
// to the aim point: the support shoulder gives way before the hand leaves the gun.
void ReachChecks(Runner& r, bool aMan, const std::string& aTag)
{
    static const State sprint{O::Rifle, false, true, false, false, "M_Neutral_Sprint_Loop_F"}, low{O::Rifle};
    const State slide{O::Rifle, true, true, true, false, "M_Neutral_Slide_FootOut_Loop"};
    const Item items[] = {{"slide, left foot", slide, 0, "M_Neutral_Slide_FootOut_Into_Lfoot", "M_Neutral_Slide_FootOut_Out_Idle_Crouch", false, nullptr, 0, &sprint},
                          {"slide, right foot", slide, 0, "M_Neutral_Slide_FootOut_Into_Rfoot", "M_Neutral_Slide_FootOut_Out_Idle_Crouch", false, nullptr, 0, &sprint},
                          {"raised in a turn to the right", {O::Rifle, false, false, true, true, "M_Neutral_Stand_Turn_090_R"}, 0, nullptr, nullptr, false, nullptr, 0, &low}};
    // The largest distance in the slide and in the raise (woman, man): the arms are short for the last two guns in the middle of the turn.
    const struct
    {
        int gun;
        float slide, raise[2];
    } limits[] = {{12, 0.3f, {0.3f, 0.3f}}, {13, 0.3f, {2.0f, 2.0f}}, {14, 0.3f, {2.0f, 2.0f}}, {15, 0.3f, {4.4f, 5.2f}}, {27, 1.4f, {6.7f, 5.8f}}};
    for (const auto& [gun, slideMost, raiseMost] : limits)
        for (const Item& it : items)
        {
            const Log a = r.Run(it, gun, false), c = r.Run(it, gun, true);
            const auto far = [](const Log& l) { return static_cast<int>(std::count_if(l.f.begin(), l.f.end(), [](const Frame& f) { return f.off > 1.0f; })); };
            const std::string n = F("%s, gun %d %s", aTag.c_str(), gun, it.name);
            std::printf("[%-46s] hand off %4.1f -> %4.1f, mean %.2f -> %.2f, over 1 cm in %d -> %d frames of %zu, step %.2f -> %.2f\n", n.c_str(), a.Most(COL(off)), c.Most(COL(off)),
                        a.Mean(COL(off)), c.Mean(COL(off)), far(a), far(c), c.f.size(), a.Step(), c.Step());
            const float most = it.start ? slideMost : raiseMost[aMan ? 1 : 0], off0 = a.Most(COL(off)), off1 = c.Most(COL(off));
            Check(off1 <= most && off1 <= off0 + 0.1f && far(c) <= far(a), F("%s: the support hand %.1f cm off its place, at most %.1f, %.1f without the proportions", n.c_str(), off1, most, off0));
            Check(c.Step() <= a.Step() + 0.5f, F("%s: it moves %.2f cm on the gun in one frame, %.2f without", n.c_str(), c.Step(), a.Step()));
        }
}

// Hands that hold nothing: beside the thighs, and the left one of a lowered pistol that V carries while she moves. Lengths at the height of the pose.
void FreeHandChecks(Runner& r, bool aMan, const std::string& aTag)
{
    const Item items[] = {{"free hands", {}}, {"free hands, walk", {O::Default, false, true, false, false, kWalk}},
                          {"lowered pistol, walk", {O::Pistol2H, false, true, false, false, kWalk}},
                          {"lowered pistol, run", {O::Pistol2H, false, true, false, false, kRun}},
                          {"lowered pistol, sprint", {O::Pistol2H, false, true, false, false, "M_Neutral_Sprint_Loop_F"}},
                          {"lowered pistol, start and stop", {O::Pistol2H, false, true, false, false, kRun}, 0, "M_Neutral_Run_Start_LR_Lfoot", "M_Neutral_Run_Stop_F_Lfoot"},
                          {"two lowered pistols, walk", {O::Pistol2H, false, true, false, false, kWalk}, 0, nullptr, nullptr, true}};
    const float size = bodyscale::FactorOf(aMan ? 1 : 0, aMan ? 10.0f : 7.5f); // of the slider at 0
    for (const Item& it : items)
    {
        const Log a = r.Run(it, 0, false), c = r.Run(it, 0, true);
        const std::string n = aTag + ", " + it.name;
        const auto apart = [](const Log& l) { return l.Mean([](const Frame& f) { return gik::Len(f.joint[2] - f.joint[3]); }); };
        const float apart0 = apart(a), apart1 = apart(c) / size, ahead0 = a.Mean(COL(joint[2].y)), ahead1 = c.Mean(COL(joint[2].y)) / size;
        std::printf("[%-42s] hands %4.1f %4.1f -> %4.1f %4.1f from the thigh, %4.1f -> %4.1f apart, left one %5.1f -> %5.1f ahead, jumps %.2f %.2f -> %.2f %.2f\n", n.c_str(),
                    a.Mean(COL(clear[0])), a.Mean(COL(clear[1])), c.Mean(COL(clear[0])), c.Mean(COL(clear[1])), apart0, apart1, ahead0, ahead1, a.Jump(0), a.Jump(2), c.Jump(0), c.Jump(2));
        if (it.s.overlay == O::Default)
        {
            for (int e = 0; e < 2; ++e)
            {
                const float clear0 = a.Mean([e](const Frame& f) { return f.clear[e]; }), clear1 = c.Mean([e](const Frame& f) { return f.clear[e]; });
                const float closer = aMan ? 1.6f : it.s.moving ? 1.0f : 0.0f;
                Check(clear1 >= clear0 - closer, F("%s: the %s %.1f cm from the thigh, %.1f without, at most %.1f less", n.c_str(), kJoint[2 + e], clear1, clear0, closer));
            }
            Check(apart1 <= apart0 + 0.5f, F("%s: the hands %.1f cm apart, %.1f without, at most 0.5 more", n.c_str(), apart1, apart0));
            continue;
        }
        if (it.twoPistols)
        {
            const float bend0 = a.Mean(COL(elbow[0])), bend1 = c.Mean(COL(elbow[0]));
            Check(std::fabs(bend1 - bend0) <= 6.0f, F("%s: the left elbow bent by %.1f deg, %.1f without, at most 6 apart", n.c_str(), bend1, bend0));
            continue;
        }
        Check(ahead1 >= ahead0 - 3.0f, F("%s: the left hand swings %.1f cm ahead of the chest, %.1f without", n.c_str(), ahead1, ahead0));
        Check(c.Jump(0) <= 1.3f && c.Jump(2) <= 1.3f, F("%s: the left elbow jumps by %.2f cm at most, the hand by %.2f", n.c_str(), c.Jump(0), c.Jump(2)));
    }
}

void PistolChecks(Runner& r, const std::string& aTag)
{
    static const State walk2{O::Pistol2H, false, true, false, false, kWalk}, low2{O::Pistol2H}, aim1{O::Pistol1H, false, false, true, true};
    const Item items[] = {{"pistol, lowered", {O::Pistol2H}},
                          {"pistol, ready", {O::Pistol2H, false, false, true}},
                          {"pistol, aimed", {O::Pistol2H, false, false, true, true}},
                          {"pistol, crouched, lowered", {O::Pistol2H, true, false, false, false, kCrouchIdle}},
                          {"pistol, walk", walk2},
                          {"one hand, lowered", {O::Pistol1H}},
                          {"one hand, ready", {O::Pistol1H, false, false, true}},
                          {"one hand, aimed", aim1},
                          {"two pistols, aimed", aim1, 0, nullptr, nullptr, true},
                          {"pistol, lowered, a walk between", {O::Pistol2H}, 0, nullptr, nullptr, false, &walk2},
                          {"rifle to one hand and back", {O::Rifle, false, false, true, true}, 0, nullptr, nullptr, false, &aim1}};
    for (const Item& it : items)
    {
        const int gun = it.s.overlay == O::Rifle ? 12 : 0;
        const Log a = r.Run(it, gun, false), c = r.Run(it, gun, true);
        const std::string n = aTag + ", " + it.name;
        std::printf("[%-42s] hand %5.1f %5.1f %5.1f -> %5.1f %5.1f %5.1f, joints %.1f -> %.1f, wrist %3.0f -> %3.0f, arm ahead %4.1f -> %4.1f, clavicle %4.1f %4.1f -> %4.1f "
                    "%4.1f, taken %.2f, arm back %.1f, jumps %.2f %.2f %.2f %.2f -> %.2f %.2f %.2f %.2f\n",
                    n.c_str(), a.Mean(COL(hand.x)), a.Mean(COL(hand.y)), a.Mean(COL(hand.z)), c.Mean(COL(hand.x)), c.Mean(COL(hand.y)), c.Mean(COL(hand.z)),
                    a.Mean(COL(joints)), c.Mean(COL(joints)), a.Most(COL(twist)), c.Most(COL(twist)), a.Mean(COL(armAhead)), c.Mean(COL(armAhead)), a.Mean(COL(back)),
                    a.Mean(COL(backR)), c.Mean(COL(back)), c.Mean(COL(backR)), c.Mean(COL(taken)), c.Most(COL(armBack)), a.Jump(0), a.Jump(1), a.Jump(2), a.Jump(3),
                    c.Jump(0), c.Jump(1), c.Jump(2), c.Jump(3));
        const bool onPistol = it.s.overlay == O::Pistol2H && !it.s.moving && !it.other;
        if (onPistol)
        {
            float off = 0.0f;
            for (size_t i = 0; i < c.f.size(); ++i)
                off = std::max(off, gik::Len(c.f[i].hand - a.f[i].hand));
            Check(off <= 0.2f, F("%s: the second hand keeps its place on the pistol (%.2f cm)", n.c_str(), off));
            const float room = it.s.aim ? 3.4f : it.s.crouch ? 3.3f : 2.6f, less = a.Mean(COL(armAhead)) - c.Mean(COL(armAhead));
            Check(less <= room, F("%s: the left upper arm %.1f cm nearer to the chest, at most %.1f", n.c_str(), less, room));
        }
        if (it.s.overlay == O::Pistol2H && it.s.moving)
            Check(c.Most(COL(armBack)) <= 0.1f, F("%s: no arm length for a hand that has left the pistol (%.1f %%)", n.c_str(), c.Most(COL(armBack))));
        if (it.s.overlay == O::Pistol1H)
        {
            const float pistol = r.Held().pistol, want = it.s.ready ? 1.0f : 0.0f;
            Check(pistol == want, F("%s: counted as a held pistol by %.1f", n.c_str(), pistol));
        }
        if (it.twoPistols)
            for (const bool left : {true, false})
            {
                const float was = left ? a.Mean(COL(back)) : a.Mean(COL(backR)), is = left ? c.Mean(COL(back)) : c.Mean(COL(backR));
                Check(is >= was - 1.0f, F("%s: the %s shoulder stays back, %.1f deg, %.1f without", n.c_str(), left ? "left" : "right", is, was));
            }
        if (it.other)
            for (int k = 0; k < 4; ++k)
            {
                const float was = a.Jump(k), is = c.Jump(k);
                Check(is <= was + (k == 1 ? 0.1f : 0.6f), F("%s: the %s jumps by %.2f cm at most, %.2f without", n.c_str(), kJoint[k], is, was));
            }
    }
}

void HeightChecks(Runner& r, const std::string& aTag)
{
    for (const bool aim : {false, true})
    {
        const Item it{aim ? "aimed" : "ready", {O::Rifle, false, false, true, aim}};
        const float level = r.Run(it, 16, true, 0.0f).Mean(COL(gap)), tall = r.Run(it, 16, true).Mean(COL(gap));
        Check(std::fabs(tall - level) <= 0.6f, F("%s, gun 16 %s: the stock %.1f cm ahead of the shoulder of the taller body, %.1f at the height of the pose", aTag.c_str(),
                                                it.name, tall, level));
    }
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 7)
    {
        std::printf("usage: %s woman.utppmm woman.utppov woman_style.txt man.utppmm man.utppov man_style.txt [mutation]\n", argv[0]);
        return 2;
    }
    g_heldGunMutation = argc > 7 ? std::atoi(argv[7]) : 0;
    for (int k = 0; k < 2; ++k)
    {
        Body b;
        b.man = k == 1;
        b.tag = b.man ? "man" : "woman";
        if (!b.Load(argv[1 + k * 3], argv[2 + k * 3], argv[3 + k * 3]))
            continue;
        Runner r(b);
        Check(r.Init(), b.tag + ": bones of the drawn body");
        const int m = g_heldGunMutation; // a mutation runs only the part it belongs to
        if (m < 5 || (m > 9 && m < 20 && m != 15 && m != 16 && m != 17))
            LongGunChecks(r, b.man, b.tag);
        if (m == 0 || (m >= 5 && m <= 9))
            PistolChecks(r, b.tag);
        if (m == 0 || m == 17)
            HeightRangeChecks(r, b.man, b.tag);
        if (m == 0 || m == 15 || m == 16)
            SwapChecks(r, b.tag);
        if (m == 0 || m == 10 || m == 20)
            ReachChecks(r, b.man, b.tag);
        if (m == 0 || m > 20)
            FreeHandChecks(r, b.man, b.tag);
        if (b.man && (m == 0 || m == 11))
            HeightChecks(r, b.tag);
        Check(r.ok, b.tag + ": every pose drawn");
    }
    std::printf("held guns: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}

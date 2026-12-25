// Straighter standing legs (src/mm/StandingLegs.hpp) on the real host and driver, one body per call. Two runs of the same feeds, with and
// without the stage, over standing, a walk, a stop, a run, a stop, a turn in place, a crouch, a teleport and a fall:
//   - standing posture off: the same published poses to the last bit; on: the same ones whenever V does not stand;
//   - the live pose history (what the motion search reads) never contains the lift: the same to the last bit while V does not aim, and so is
//     every clip choice; aimed, the barrel target moved against the lift changes the history by a small part of a degree and no clip choice;
//   - the published pose is the end of the leg chain with the hips raised and nothing else: both feet where the foot lock put them, the
//     knees straighter, no bone but the pelvis and the legs changed;
//   - the hips do not hop, a teleport and a high step drop the lift;
//   - aimed: the barrel line meets the target as without the stage, with and without the drawn root offset; control: the lift alone would
//     carry it off; aimed turns in place: the hips do not hop;
//   - the injured pose keeps its bent knees: the same poses to the last bit; hurt while V stands, the lift goes without a hop;
//   - V stands while the view is closed: it opens on the raised hips;
//   - with the ground feet stage behind the feed: stops on stairs leave the planted feet on their treads, stops up a slope let the rear foot
//     down at most 0.2 s later than without the stage and hold it less than 1 cm higher.
#define main UnusedIntegrationMain
#include "MotionDriverIntegrationTest.cpp"
#undef main
#include "../src/mm/BodyHeightRuntime.hpp"
#include "../src/mm/GroundFeetRuntime.hpp"
#include "../src/mm/StandingLegs.hpp"

#include <cstdarg>
#include <functional>

namespace
{
namespace sl = mm::standinglegs;
namespace kd = mm::kneeguard::detail;
namespace gf = mm::groundfeet::rt;
using mm::BoneTransform;
using mm::math::Vec3;
constexpr float kStep = 1.0f / 60.0f;

std::string F(const char* aFormat, ...)
{
    char s[600];
    va_list a;
    va_start(a, aFormat);
    std::vsnprintf(s, sizeof s, aFormat, a);
    va_end(a);
    return s;
}

std::vector<BoneTransform> g_history; // the pose of the last feed in the live pose history (Rec::own keeps it for aimed runs)
uint64_t g_historyHash = 0;
void WPublished(const BoneTransform* aPose, uint32_t aNumBones, float aDt, float aX, float aY, float aYaw)
{
    g_history.assign(aPose, aPose + aNumBones);
    const auto mix = [](const void* p, size_t n) {
        for (size_t i = 0; i < n; ++i)
            g_historyHash = (g_historyHash ^ static_cast<const uint8_t*>(p)[i]) * 1099511628211ull;
    };
    mix(aPose, sizeof(BoneTransform) * aNumBones);
    const float rest[4] = {aDt, aX, aY, aYaw};
    mix(rest, sizeof rest);
    motiondriver::RecordPublishedPose(aPose, aNumBones, aDt, aX, aY, aYaw);
}

struct Rec
{
    uint64_t shown = 0, history = 0;
    bool stepped = false;
    kd::Chain legs;
    BoneTransform gun{};
    float raiseCm = 0.0f, othersCm = 0.0f; // published against the raised end of the leg chain, and the bones it must not change
    float lift = 0.0f;                     // m, hips of the published pose over those of the history
    std::string clip;
    std::vector<BoneTransform> own;        // aimed runs: the pose in the history
    bool planted[2] = {};                  // runs over ground: contact of the leg chain
    float tread[2] = {};                   // m, runs over ground: height of the ground below the ball of the drawn foot
    float gap[2] = {}, sole[2] = {};       // m, that ball over the ground; without its height in the pose
    float hips = 0.0f;                     // m, runs over ground: world height of the drawn hips
};
struct Body
{
    const Rig* rig = nullptr;
    mm::bodyheight::LegRig legs;
    int32_t gun = -1;
    int index = 0;
};

float Bend(const kd::Chain& c, int s)
{
    const Vec3 a = mm::legik::Norm(c.knee[s].p - c.hip[s].p), b = mm::legik::Norm(c.ankle[s].p - c.knee[s].p);
    return std::acos(std::clamp(mm::math::Dot(a, b), -1.0f, 1.0f)) * 57.2957795f;
}
float Angle(const mm::math::Quat& a, const mm::math::Quat& b)
{
    const mm::math::Quat d = mm::math::QuatMul(a, mm::math::QuatInv(b));
    return 2.0f * std::atan2(std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z), std::fabs(d.w)) * 57.2957795f;
}

struct Weapon
{
    const char* name;
    int overlay, stance; // SetOverlayInputs
    bool aim;
    int hurtFrom = -1; // the injured pose from this feed on (-1 = never)
};
// What a run has in place of the course on level ground.
struct Play
{
    int fps = 60;
    bool offsetRoot = true;
    std::function<void(int, float&, float&)> drive; // feed -> wanted speed (m/s), yaw (deg)
    std::function<float(float)> ground;             // height over the way ahead (m); the stages of the animation thread then follow each feed
    std::function<bool(int)> view;                  // feed -> third person (none = always)
};
struct Mark // one stretch of the course
{
    const char* name;
    int from, to;
};
const Mark kCourse[] = {{"stand", 0, 240}, {"walk", 240, 400}, {"stop", 400, 640}, {"run", 640, 760}, {"stop from a run", 760, 1060}, {"turn", 1060, 1300},
                        {"crouch", 1300, 1420}, {"stand up", 1420, 1660}, {"teleport", 1660, 1800}, {"high step", 1800, 1920}, {"level again", 1920, 2100}, {"fall", 2100, 2140}, {"landed", 2140, 2400}};
int At(const char* aName, bool aEnd = false)
{
    for (const Mark& m : kCourse)
        if (std::string(m.name) == aName)
            return aEnd ? m.to : m.from;
    return 0;
}

// Height of the capsule on the ground: its round foot (radius 0.3 m) rides the highest edge below it.
float Base(const std::function<float(float)>& aGround, float y)
{
    float z = -1.0e9f;
    for (int k = -15; k <= 15; ++k)
        z = std::fmax(z, aGround(y + 0.02f * k) + std::sqrt(std::fmax(0.09f - 0.0004f * k * k, 0.0f)) - 0.3f);
    return z;
}

// Runs over ground, as the game does it: before the feed the script traces under the feet of the last pose, after it the animation thread
// moves the body height and puts the feet on the ground (the local copy of the published pose, here g_read).
int64_t g_clock = 10000000; // goes on over the runs
constexpr int64_t kHz = 10000000;
void Trace(const std::function<float(float)>& aGround, const float (&aCap)[3], float aYaw)
{
    bool hit[2] = {}, heelHit[2] = {};
    float pos[2][3] = {}, up[2][3] = {}, heel[2][3] = {};
    for (int k = 0; k < 2; ++k)
    {
        if (!gf::ProbePoint(k, aCap[0], aCap[1], aYaw, pos[k][0], pos[k][1]))
            return;
        hit[k] = true;
        pos[k][2] = aGround(pos[k][1]);
        const float slope = (aGround(pos[k][1] + 0.001f) - aGround(pos[k][1] - 0.001f)) / 0.002f;
        const Vec3 n = std::fabs(slope) < 1.0f ? mm::legik::Norm(Vec3{0.0f, -slope, 1.0f}) : Vec3{0.0f, 0.0f, 1.0f}; // the edge of a tread: level
        up[k][1] = n.y, up[k][2] = n.z;
        heelHit[k] = gf::HeelPoint(k, heel[k][0], heel[k][1]);
        heel[k][2] = aGround(heel[k][1]);
    }
    gf::SetHeelSamples(heelHit, heel);
    gf::PublishSamples(hit, pos, up, aCap[0], aCap[1], aCap[2], aYaw, g_clock);
}
void Balls(const mm::bodyheight::LegRig& aRig, const float* aPose, Vec3 (&aOut)[2])
{
    const kd::Chain c = kd::Fk(aRig, aPose);
    for (int s = 0; s < 2; ++s)
    {
        BoneTransform g = c.ankle[s];
        for (int32_t i = 0; i < aRig.toePathLen[s]; ++i)
            g = kd::Mul(g, kd::Load(aPose, aRig.toePath[s][i]));
        aOut[s] = g.p;
    }
}
void Draw(const mm::bodyheight::LegRig& aRig, const std::function<float(float)>& aGround, const float (&aCap)[3], float aYaw, Rec& r)
{
    Vec3 pose[2], drawn[2];
    Balls(aRig, g_read.pose, pose);
    mm::kneeguard::LegKnee before[2];
    mm::kneeguard::Measure(aRig, g_read.pose, before);
    const float off = mm::bodyheight::rt::Step(g_clock + 1000, kHz, true, aCap[2]);
    if (!gf::StepAndApply(g_read, g_clock + 1000, kHz, true, true, aCap, off))
        mm::bodyheight::rt::ApplyToSnapshot(g_read, off);
    mm::kneeguard::ClampStage(aRig, before, g_read.pose, mm::kneeguard::g_stageMax.load());
    Balls(aRig, g_read.pose, drawn);
    for (int s = 0; s < 2; ++s)
    {
        r.planted[s] = g_log.haveContact && g_log.tailContact[s] >= 0.5f;
        r.tread[s] = aGround(aCap[1] + std::sin(aYaw) * drawn[s].x + std::cos(aYaw) * drawn[s].y);
        r.gap[s] = aCap[2] + drawn[s].z - r.tread[s];
        r.sole[s] = r.gap[s] - pose[s].z;
    }
    r.hips = aCap[2] + kd::Fk(aRig, g_read.pose).pelvis.p.z;
}

std::vector<Rec> Run(const Body& b, bool aPosture, bool aStage, const Weapon& w, int aFeeds, const Vec3& aTarget = {0.0f, 20.0f, 1.4f}, const Play& p = {})
{
    const float step = 1.0f / static_cast<float>(p.fps);
    std::vector<Rec> out;
    if (!ResetBase(*b.rig))
        return out;
    motionhost::SetOffsetRoot(p.offsetRoot);
    motionhost::SetHoldPose(true);
    // the settings the game sends by default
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
    motiondriver::SetKeepStanceOnDraw(true);
    motiondriver::SetUprightPosture(true);
    motionhost::SetFirmFeet(true);
    motionhost::SetFootYawLock(true);
    motiondriver::SetNaturalStance(aPosture);
    motionhost::SetStandingLegs(aStage);
    motiondriver::SetEnabled(true);
    motionhost::FeedInput f;
    f.tppActive = f.haveAir = f.onGround = true;
    f.psmBlock = mm::integ::kPsmWeaponKnown | (w.overlay ? mm::integ::kPsmWeaponDrawn : 0u) | (w.aim ? uint32_t(6 + 1) << 13 : 0u);
    f.dt = step;
    f.haveExtra = p.ground != nullptr;
    gf::BumpSerial();
    float speed = 0.0f, yaw = 0.0f, cap[3] = {};
    g_historyHash = 0;
    const auto in = [](const char* aName, int i) { return i >= At(aName) && i < At(aName, true); };
    for (int i = 0; i < aFeeds; ++i)
    {
        const bool course = !p.drive;
        float want = course && in("walk", i) ? 1.9f : course && in("run", i) ? 3.5f : 0.0f;
        if (p.drive)
            p.drive(i, want, yaw);
        speed = want > speed ? std::fmin(want, speed + 6.0f * step) : std::fmax(want, speed - 10.0f * step);
        if (course && in("turn", i) && i < At("turn") + 20)
            yaw += 90.0f / 20.0f;
        const float a = yaw * mm::integ::kDegToRad;
        const bool jumpNow = course && i == At("teleport");
        motiondriver::SetOverlayInputs(w.overlay, w.stance, false, w.hurtFrom >= 0 && i >= w.hurtFrom);
        f.locoState = course && in("crouch", i) ? mm::integ::kLocoCrouch : mm::integ::kLocoStand;
        f.velWorld[0] = -std::sin(a) * (jumpNow ? 200.0f : speed);
        f.velWorld[1] = std::cos(a) * (jumpNow ? 200.0f : speed);
        f.onGround = !(course && in("fall", i));
        f.distToGround = f.onGround ? 0.0f : 1.0f;
        f.velWorld[2] = f.onGround ? 0.0f : -3.0f;
        f.move[0] = 0.0f;
        f.move[1] = want > 0.0f ? (want > 3.0f ? 1.0f : 0.5f) : 0.0f;
        f.playerYawDeg = f.cameraYawDeg = f.targetYawDeg = yaw;
        f.haveTarget = want > 0.0f;
        f.tppActive = !p.view || p.view(i);
        if (p.ground)
        {
            const float was = cap[2];
            cap[0] += f.velWorld[0] * step, cap[1] += f.velWorld[1] * step, cap[2] = Base(p.ground, cap[1]);
            f.velWorld[2] = i ? (cap[2] - was) / step : 0.0f;
            std::copy(cap, cap + 3, f.capsulePos);
            g_clock += kHz / p.fps;
            Trace(p.ground, cap, a);
        }
        for (int k = 0; k < 2 && !p.ground; ++k) // the ground as the ground feet stage hands it on
        {
            gf::g_planeH[k].store(k == 1 && course && in("high step", i) ? 0.18f : 0.0f);
            gf::g_weight[k].store(1.0f);
        }
        const float target[3] = {aTarget.x, aTarget.y, aTarget.z};
        motiondriver::SetCameraTarget(w.aim, w.aim, w.aim ? target : nullptr);
        motiondriver::SetAimTarget(w.aim, w.aim, w.aim ? target : nullptr);
        motiondriver::FeedAirFromInput(f);
        g_log = {};
        motionhost::Feed(f);
        Rec r;
        r.stepped = ReadPublished() && g_log.stepResult && g_history.size() == b.legs.numBones && g_read.numBones == b.legs.numBones;
        r.shown = SnapHash(g_read);
        r.history = g_historyHash;
        r.clip = StatusField(motiondriver::Status(), "pick=clip:");
        if (r.stepped)
        {
            const auto* pose = reinterpret_cast<const BoneTransform*>(g_read.pose);
            const kd::Chain own = kd::Fk(b.legs, reinterpret_cast<const float*>(g_history.data()));
            r.legs = kd::Fk(b.legs, g_read.pose);
            const Vec3 shift = r.legs.pelvis.p - own.pelvis.p;
            r.lift = shift.z;
            std::vector<BoneTransform> raised = g_history;
            if (mm::legik::Len(shift) > 1.0e-5f)
                sl::Raise(b.legs, own, g_history.data(), b.legs.numBones, shift, raised.data());
            for (uint32_t k = g_read.firstBone; k < b.legs.numBones; ++k)
            {
                const float d = std::fmax(mm::legik::Len(pose[k].p - raised[k].p) * 100.0f, Angle(pose[k].q, raised[k].q) * 0.1f); // 0.1 cm for a degree
                r.raiseCm = std::fmax(r.raiseCm, d);
                bool moved = static_cast<int32_t>(k) == b.legs.pelvis;
                for (const auto& chain : b.legs.chain)
                    for (const int32_t bone : chain)
                        moved = moved || static_cast<int32_t>(k) == bone;
                if (!moved)
                    r.othersCm = std::fmax(r.othersCm, std::fmax(mm::legik::Len(pose[k].p - g_history[k].p) * 100.0f, Angle(pose[k].q, g_history[k].q) * 0.1f));
            }
            BoneTransform g{};
            int32_t path[64], n = 0;
            for (int32_t k = b.gun; k >= 0 && n < 64; k = b.rig->parents[static_cast<size_t>(k)])
                path[n++] = k;
            while (n-- > 0)
                g = kd::Mul(g, pose[path[n]]);
            r.gun = g;
            if (w.aim)
                r.own = g_history;
            if (p.ground)
                Draw(b.legs, p.ground, cap, a, r);
        }
        out.push_back(r);
    }
    motionhost::SetStandingLegs(true);
    motiondriver::SetNaturalStance(false);
    return out;
}

// Where the barrel line passes the target (cm: to the side, up), aShift carried along with the gun.
Vec3 Miss(const Rec& r, const Vec3& aTarget, const Vec3& aShift = {})
{
    const Vec3 dir = mm::math::QuatRotate(r.gun.q, mm::math::Vec3{0.0f, 1.0f, 0.0f}); // aim::kDefaultBarrelAxis
    const Vec3 from = r.gun.p + aShift;
    const float t = (aTarget.y - from.y) / dir.y; // through the upright plane of the target
    const Vec3 hit = from + dir * t;
    return (hit - aTarget) * 100.0f;
}

// Largest speed (m/s) the stage adds to or takes from the hips between two feeds, a = without it, c = with it.
float Added(const std::vector<Rec>& a, const std::vector<Rec>& c, int aFrom, int aTo, int aFps, int* aAt = nullptr)
{
    float up = 0.0f;
    for (int i = std::max(aFrom, 1); i < aTo; ++i)
        if (a[i].stepped && c[i].stepped && a[i - 1].stepped && c[i - 1].stepped)
        {
            const float v = std::fabs((c[i].legs.pelvis.p.z - a[i].legs.pelvis.p.z) - (c[i - 1].legs.pelvis.p.z - a[i - 1].legs.pelvis.p.z)) * static_cast<float>(aFps);
            if (v > up)
            {
                up = v;
                if (aAt)
                    *aAt = i;
            }
        }
    return up;
}

// Aimed turns in place as the host chooses them: V stands, the camera swings by 90 and 180 degrees to both sides.
void AimedTurns(const Body& b, const std::string& aName)
{
    for (const Weapon& w : {Weapon{"pistol, one hand, aimed", 2, 2, true}, Weapon{"pistol, both hands, aimed", 3, 2, true}, Weapon{"rifle, aimed", 1, 2, true}})
        for (const int fps : {30, 60, 144})
        {
            const float turns[] = {90, -90, 180, -180, 90, -90, 180, -180}, rate[] = {200, 200, 200, 200, 450, 450, 450, 450};
            const int rest = 2 * fps, each = 5 * fps / 2;
            Play p;
            p.fps = fps;
            p.drive = [&](int i, float&, float& yaw) {
                const int k = (i - rest) / each, in = (i - rest) % each, n = k < 8 ? static_cast<int>(std::fabs(turns[k]) / rate[k] * static_cast<float>(fps)) : 0;
                if (i >= rest && k < 8 && in < n)
                    yaw += turns[k] / static_cast<float>(n);
            };
            const int feeds = rest + 8 * each;
            const auto a = Run(b, true, false, w, feeds, {0.0f, 20.0f, 1.4f}, p), c = Run(b, true, true, w, feeds, {0.0f, 20.0f, 1.4f}, p);
            int at = 0, played = 0;
            const float up = Added(a, c, 0, feeds, fps, &at);
            for (int i = rest; i < feeds; ++i)
                played += c[i].clip.substr(0, c[i].clip.find('@')) != c[i - 1].clip.substr(0, c[i - 1].clip.find('@'));
            Check(played >= 8 && up <= 0.2f && c.back().lift > 0.005f, aName + " " + w.name + F(", %d fps: eight turns in place, the hips do not hop", fps),
                  F("at most %.3f m/s added, feed %d; %d clip changes, lift at the end %.1f cm", up, at, played, c.back().lift * 100));
        }
}

// The injured pose (no weapon drawn) bends V on purpose: it stays as it is.
void Injured(const Body& b, const std::string& aName)
{
    const int end = At("stop from a run", true);
    const Weapon hurt{"injured", 0, 0, false, 0};
    const auto a = Run(b, true, false, hurt, end), c = Run(b, true, true, hurt, end);
    int differ = 0, stepped = 0;
    for (int i = 0; i < end; ++i)
        differ += a[i].shown != c[i].shown, stepped += a[i].stepped && c[i].stepped;
    const kd::Chain& k = c[At("stand", true) - 1].legs;
    Check(stepped > end * 9 / 10 && differ == 0 && std::fmin(Bend(k, 0), Bend(k, 1)) > 25.0f, aName + ": the injured pose is the same to the last bit with and without the stage", F("%d of %d feeds differ, knees %.0f / %.0f deg", differ, end, Bend(k, 0), Bend(k, 1)));
    const int from = 180;
    const Weapon later{"injured later", 0, 0, false, from};
    Play p;
    p.drive = [](int, float&, float&) {};
    const auto d = Run(b, true, false, later, from + 120, {}, p), e = Run(b, true, true, later, from + 120, {}, p);
    const float up = Added(d, e, from, from + 120, 60);
    Check(e[from - 1].lift > 0.008f && up <= 0.2f && e.back().shown == d.back().shown, aName + ": hurt while V stands, the lift goes without a hop",
          F("%.2f cm before, after half a second %.2f; at most %.3f m/s added", e[from - 1].lift * 100, e[from + 30].lift * 100, up));
}

// Nobody sees the hips rise when third person opens on a V who stands: the raise is there in the first feed.
void ViewOpens(const Body& b, const std::string& aName)
{
    const int closed = 90, open = closed + 120;
    Play p;
    p.drive = [](int, float&, float&) {};
    p.view = [=](int i) { return i < closed || i >= open; };
    const auto c = Run(b, true, true, Weapon{"free hands", 0, 0, false}, open + 210, {}, p);
    Check(c[open].stepped && c[open].lift > 0.008f && c.back().lift > 0.008f, aName + ": the view opens on the raised hips",
          F("%.2f cm in its first feed, %.2f in the second, %.2f at the end", c[open].lift * 100, c[open + 1].lift * 100, c.back().lift * 100));
}

// Stops with the ground feet stage behind the feed. A run has aStops of them, each a stretch of walking followed by a rest.
struct Stops
{
    int count, rest;
    std::function<float(int)> speed; // m/s of a stop
    std::function<int(int)> go;      // feeds V walks before it
    int From(int s) const // first feed of the rest of stop s
    {
        int i = 60;
        for (int k = 0; k <= s; ++k)
            i += go(k) + (k < s ? rest : 0);
        return i;
    }
    Play On(const std::function<float(float)>& aGround) const
    {
        Play p;
        p.ground = aGround;
        p.drive = [this](int i, float& want, float&) {
            for (int s = 0; s < count; ++s)
                if (i >= From(s) - go(s) && i < From(s))
                    want = speed(s);
        };
        return p;
    }
    int Feeds() const { return From(count - 1) + rest; }
};
void StairStops(const Body& b, const std::string& aName)
{
    const Weapon free{"free hands", 0, 0, false};
    const Stops st{24, 130, [](int) { return 1.9f; }, [](int s) { return 18 + s % 12; }}; // one to two steps: the feet end on different treads
    for (const float rise : {0.17f, -0.17f})
    {
        const Play p = st.On([rise](float y) { return rise * std::floor((y + 0.05f) / 0.28f); });
        const auto a = Run(b, true, false, free, st.Feeds(), {}, p), c = Run(b, true, true, free, st.Feeds(), {}, p);
        float worse = 0.0f, hips = 0.0f;
        int at = 0, late = 0, checked = 0;
        for (int s = 0; s < st.count; ++s)
        {
            int raised = 0;
            for (int i = st.From(s); i < st.From(s) + st.rest; ++i)
            {
                float d = 0.0f;
                for (int k = 0; k < 2; ++k)
                    if (a[i].stepped && c[i].stepped && a[i].planted[k] && c[i].planted[k] && a[i].tread[k] == c[i].tread[k])
                        ++checked, d = std::fmax(d, std::fabs(c[i].sole[k]) - std::fabs(a[i].sole[k]));
                raised += d > 0.01f;
                if (d > worse)
                    worse = d, at = i;
                hips = std::fmax(hips, c[i].hips - a[i].hips);
            }
            late += raised > 6;
        }
        Check(checked > st.count * st.rest && worse <= 0.02f && late == 0, aName + F(": %d stops going %s stairs, the planted feet stay on their treads", st.count, rise > 0.0f ? "up" : "down"),
              F("a planted foot at most %.2f cm further off than without the stage (feed %d), %d stops above 1 cm for over 0.1 s, hips up to %.1f cm higher", worse * 100, at, late, hips * 100));
    }
}
void SlopeStops(const Body& b, const std::string& aName)
{
    const Weapon free{"free hands", 0, 0, false};
    const float speeds[3] = {1.9f, 3.5f, 5.5f};
    const Stops st{9, 150, [&](int s) { return speeds[s / 3]; }, [](int s) { return 100 + 9 * (s % 3); }};
    const auto level = Run(b, true, false, free, st.Feeds(), {}, st.On([](float) { return 0.0f; }));
    for (const float deg : {10.0f, 15.0f, 20.0f})
    {
        const float k = std::tan(deg * mm::integ::kDegToRad);
        const Play p = st.On([k](float y) { return k * y; });
        const auto a = Run(b, true, false, free, st.Feeds(), {}, p), c = Run(b, true, true, free, st.Feeds(), {}, p);
        float extra = 0.0f, lift = 1.0f;
        int longer = 0;
        for (int s = 0; s < st.count; ++s)
        {
            const int from = st.From(s), to = from + st.rest;
            int up[2] = {}; // feeds with a foot more than 1 cm higher over the slope than over level ground in the same stop
            for (int i = from; i < to; ++i)
            {
                const auto over = [&](const std::vector<Rec>& r, int f) { return (r[i].gap[f] - r[to - 1].gap[f]) - (level[i].gap[f] - level[to - 1].gap[f]); };
                up[0] += std::fmax(over(a, 0), over(a, 1)) > 0.01f, up[1] += std::fmax(over(c, 0), over(c, 1)) > 0.01f;
                for (int f = 0; f < 2; ++f)
                    extra = std::fmax(extra, c[i].gap[f] - a[i].gap[f]);
            }
            longer = std::max(longer, up[1] - up[0]);
            lift = std::fmin(lift, c[to - 1].lift);
        }
        Check(longer <= 12 && extra <= 0.009f && lift > 0.005f, aName + F(": %d stops up a slope of %.0f deg, the rear foot comes down nearly as without the stage", st.count, deg),
              F("off the ground at most %d feeds longer and %.2f cm higher; lift at rest at least %.1f cm", longer, extra * 100, lift * 100));
    }
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 4)
    {
        std::puts("usage StandingLegsHostTest <driver-data> <basedb> woman|man");
        return 2;
    }
    const std::string name = argv[3];
    Rig rig;
    std::unique_ptr<mm::motion::MotionDatabase> db;
    if (!RigFromDb(DataPaths(argv[1], name.c_str()).files.db, rig, &db))
        return 3;
    Body b;
    b.rig = &rig;
    b.index = name == "man" ? 1 : 0;
    for (uint32_t i = 0; i < db->NumBones(); ++i)
        if (db->BoneName(i) == "WeaponRight")
            b.gun = static_cast<int32_t>(i);
    g_baseDb = std::wstring(argv[2], argv[2] + std::strlen(argv[2]));
    motiondriver::SetPathsOverride(b.index, DataPaths(argv[1], name.c_str()));
    motiondriver::SetRigBody(b.index);
    motionhost::MotionHooks hooks{&WStep, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &WFrame, &motiondriver::OwnsTraversal, nullptr, &motiondriver::TravActive};
    hooks.published = &WPublished;
    motionhost::SetMotionHooks(&hooks);
    const bool base = ResetBase(rig);
    motiondriver::SetEnabled(true);
    motiondriver::Step({}, 0, kStep);
    motiondriver::WaitLoader();
    Check(base && b.legs.Init(*db) && b.gun >= 0, name + ": fixture, real host, leg chains, weapon bone");
    const Weapon free{"free hands", 0, 0, false};
    const int end = At("landed", true);
    Run(b, true, true, free, 60); // the first run after the load starts from another history

    // standing posture off: the stage has no effect on anything
    {
        const auto a = Run(b, false, false, free, end), c = Run(b, false, true, free, end);
        int stepped = 0, shown = 0;
        for (int i = 0; i < end; ++i)
            stepped += a[i].stepped && c[i].stepped, shown += a[i].shown != c[i].shown || a[i].history != c[i].history;
        Check(stepped > end * 9 / 10 && shown == 0, name + ": posture off, the published poses and the history are the same to the last bit", F("%d of %d feeds differ, %d owned", shown, end, stepped));
    }

    for (const Weapon& w : {free, Weapon{"pistol, both hands", 3, 0, false}, Weapon{"rifle", 1, 0, false}})
    {
        const std::string t = name + " " + w.name + ": ";
        const auto a = Run(b, true, false, w, end), c = Run(b, true, true, w, end);
        int stepped = 0, history = 0, clips = 0, lifted = 0, moving = 0, plain = 0;
        float ankle = 0, foot = 0, raise = 0, others = 0, least = 180, up = 0;
        int upAt = 0;
        for (int i = 0; i < end; ++i)
        {
            history += a[i].history != c[i].history;
            clips += a[i].clip != c[i].clip;
            if (!a[i].stepped || !c[i].stepped)
                continue;
            ++stepped;
            lifted += c[i].lift > 0.005f;
            const bool goes = (i >= At("walk") + 90 && i < At("walk", true)) || (i >= At("run") + 90 && i < At("run", true)) || (i >= At("crouch") + 90 && i < At("crouch", true));
            moving += goes, plain += goes && a[i].shown == c[i].shown;
            raise = std::fmax(raise, c[i].raiseCm), others = std::fmax(others, c[i].othersCm);
            for (int k = 0; k < 2; ++k)
            {
                ankle = std::fmax(ankle, mm::legik::Len(a[i].legs.ankle[k].p - c[i].legs.ankle[k].p) * 100.0f);
                foot = std::fmax(foot, Angle(a[i].legs.ankle[k].q, c[i].legs.ankle[k].q));
                if (Bend(c[i].legs, k) < Bend(a[i].legs, k) - 0.05f)
                    least = std::fmin(least, Bend(c[i].legs, k));
            }
            if (i > 0 && c[i - 1].stepped && a[i - 1].stepped && i != At("teleport"))
            {
                const float v = std::fabs((c[i].legs.pelvis.p.z - a[i].legs.pelvis.p.z) - (c[i - 1].legs.pelvis.p.z - a[i - 1].legs.pelvis.p.z)) / kStep;
                if (v > up)
                    up = v, upAt = i;
            }
        }
        const auto show = [&](const char* aWhat, int i) {
            std::printf("INFO %s%-22s knees %4.1f / %4.1f -> %4.1f / %4.1f deg, hips %.1f -> %.1f cm (%+.1f level %+.1f %+.1f) clip %s\n", t.c_str(), aWhat, Bend(a[i].legs, 0), Bend(a[i].legs, 1),
                        Bend(c[i].legs, 0), Bend(c[i].legs, 1), a[i].legs.pelvis.p.z * 100, c[i].legs.pelvis.p.z * 100, (c[i].legs.pelvis.p.z - a[i].legs.pelvis.p.z) * 100,
                        (c[i].legs.pelvis.p.x - a[i].legs.pelvis.p.x) * 100, (c[i].legs.pelvis.p.y - a[i].legs.pelvis.p.y) * 100, c[i].clip.c_str());
        };
        for (const Mark& m : kCourse)
            show(m.name, m.to - 1);
        const auto rise = [&](const char* aName) { return c[At(aName, true) - 1].lift; };
        Check(stepped > end * 9 / 10 && history == 0 && clips == 0, t + "the pose history and every clip choice are the same to the last bit", F("history %d, clips %d of %d feeds, %d owned", history, clips, end, stepped));
        Check(lifted > 900, t + "the published hips stand higher than the history's", F("%d feeds", lifted));
        Check(raise < 0.01f && others < 0.001f, t + "the published pose is the end of the leg chain, raised, and nothing else", F("%.4f cm, other bones %.5f cm", raise, others));
        Check(ankle < 0.01f && foot < 0.1f, t + "the feet stay where the foot lock put them", F("%.4f cm, %.3f deg over all feeds", ankle, foot));
        Check(moving > 80 && plain == moving, t + "walking, running and crouched: the poses of before to the last bit", F("%d of %d feeds", plain, moving));
        const int s = At("stand", true) - 1;
        Check(std::fmin(Bend(c[s].legs, 0), Bend(c[s].legs, 1)) < 12.5f && std::fmin(Bend(a[s].legs, 0), Bend(a[s].legs, 1)) > 15.0f && c[s].lift > 0.008f, t + "standing on straighter legs",
              F("%.1f / %.1f -> %.1f / %.1f deg, hips %+.1f cm", Bend(a[s].legs, 0), Bend(a[s].legs, 1), Bend(c[s].legs, 0), Bend(c[s].legs, 1), c[s].lift * 100));
        Check(rise("stop") > 0.008f && rise("stop from a run") > 0.008f && rise("turn") > 0.008f && rise("stand up") > 0.008f && rise("landed") > 0.008f, t + "the lift is back after stops, a turn, a crouch and a fall",
              F("%.1f %.1f %.1f %.1f %.1f cm", rise("stop") * 100, rise("stop from a run") * 100, rise("turn") * 100, rise("stand up") * 100, rise("landed") * 100));
        Check(up <= 0.2f, t + "the hips do not hop", F("at most %.3f m/s added, feed %d", up, upAt));
        Check(least >= sl::Config{}.kneeFloorDeg - 0.1f, t + "no knee beyond its limit", F("%.1f deg", least));
        const int tp = At("teleport");
        Check(c[tp - 1].lift > 0.008f && std::fabs(c[tp].lift) < 1e-5f && c[tp + 2].lift < 0.001f && rise("teleport") > 0.008f, t + "a teleport drops the lift at once",
              F("%.2f -> %.2f cm, later %.2f", c[tp - 1].lift * 100, c[tp].lift * 100, rise("teleport") * 100));
        Check(std::fabs(rise("high step")) < 1.0e-3f && rise("level again") > 0.008f, t + "a foot on a high step takes the lift back", F("%.2f cm, on level ground again %.2f", rise("high step") * 100, rise("level again") * 100));
        Check(std::fabs(c[At("fall", true) - 1].lift) < 1.5e-3f, t + "no lift left at the end of a fall", F("%.2f cm", c[At("fall", true) - 1].lift * 100));
    }

    // aimed standing: the drawn barrel line and the target; with the drawn root offset (the game) and without it
    const Weapon pistol{"pistol, both hands, aimed", 3, 2, true}, rifle{"rifle, aimed", 1, 2, true};
    struct Aimed
    {
        Weapon w;
        bool root;
    };
    for (const auto& [w, root] : {Aimed{pistol, true}, Aimed{rifle, true}, Aimed{pistol, false}, Aimed{rifle, false}})
        for (const Vec3 target : {Vec3{0.0f, 5.0f, 1.4f}, Vec3{0.0f, 20.0f, 1.4f}, Vec3{0.0f, 10.0f, 4.0f}, Vec3{0.0f, 10.0f, -1.0f}})
        {
            const std::string t = name + " " + w.name + F(" at %.0f m, %.1f m high%s: ", target.y, target.z, root ? "" : ", no root offset");
            Play play;
            play.offsetRoot = root;
            const auto a = Run(b, true, false, w, 240, target, play), c = Run(b, true, true, w, 240, target, play);
            const Rec &p = a.back(), &q = c.back();
            const Vec3 shift = q.legs.pelvis.p - p.legs.pelvis.p;
            const Vec3 was = Miss(p, target), now = Miss(q, target), alone = Miss(p, target, shift);
            std::printf("INFO %sbarrel line past the target (side, up) %+.1f %+.1f cm -> %+.1f %+.1f cm; the lift alone %+.1f %+.1f; body moved %+.1f %+.1f %+.1f cm\n", t.c_str(), was.x, was.z, now.x, now.z,
                        alone.x, alone.z, shift.x * 100, shift.y * 100, shift.z * 100);
            Check(p.stepped && q.stepped && shift.z > 0.005f, t + "fixture, aimed and raised");
            Check(std::fabs(now.z - was.z) <= 0.5f, t + "the height of the barrel line at the target is kept", F("%.2f -> %.2f cm", was.z, now.z));
            Check(std::fabs(alone.z - was.z) >= 0.6f, t + "control: the lift alone would move it", F("%.2f cm", alone.z - was.z));
            // the history: the barrel target moved against the lift turns the arms and the trunk by a part of the angle it is seen under. A
            // step both runs take in one feed may come a few feeds apart, so each pose is held against the nearest of the feeds around it.
            const float seen = mm::legik::Len(shift) / (target.y - p.gun.p.y) * 57.2957795f;
            float turned = 0.0f, moved = 0.0f;
            int clips = 0, bone = 0, feed = 0;
            for (int i = 0; i < 240; ++i)
            {
                clips += a[i].clip != c[i].clip;
                for (size_t k = 0; k < std::min(a[i].own.size(), c[i].own.size()); ++k)
                {
                    float d = Angle(a[i].own[k].q, c[i].own[k].q);
                    for (int j = std::max(i - 4, 0); d > turned && j < std::min(i + 5, 240); ++j)
                        if (a[j].own.size() == c[i].own.size())
                            d = std::fmin(d, Angle(a[j].own[k].q, c[i].own[k].q));
                    if (d > turned)
                        turned = d, bone = static_cast<int>(k), feed = i;
                    moved = std::fmax(moved, mm::legik::Len(a[i].own[k].p - c[i].own[k].p) * 100.0f);
                }
            }
            std::printf("INFO %shistory: at most %.3f deg (%s, feed %d)\n", t.c_str(), turned, std::string(db->BoneName(static_cast<uint32_t>(bone))).c_str(), feed);
            Check(clips == 0 && turned > 0.0f && turned <= seen + 0.02f && moved < 0.02f, t + "the same clips, the history differs by less than the lift seen from the target", F("%d clips, %.3f of %.3f deg, %.4f cm", clips, turned, seen, moved));
        }
    AimedTurns(b, name);
    Injured(b, name);
    ViewOpens(b, name);
    StairStops(b, name);
    SlopeStops(b, name);
    std::printf("standing legs host, %s: %d passed, %d failed\n", name.c_str(), g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}

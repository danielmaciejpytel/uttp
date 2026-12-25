// UTPP motion matching runtime - feet on uneven ground (mm/GroundFeet.hpp), shared state between the game thread and the animation
// threads. Header-only, lock-free, allocation-free.
//   - game thread (feed / script / setting): SetEnabled, PublishGate, ProbeFromPose (at every publish: the balls and heels of the
//     published feet, the points the script traces under next), ProbePoint / HeelPoint (model -> world for the script), SetHeelSamples
//     and PublishSamples (the traces);
//   - in a vehicle seat, on the way in and on the way out the stage is closed and the published pose is not the drawn one: the stage of
//     the soles gives the drawn balls (PublishSeatFeet), the script traces under those and UnderfootInSeat hands the ground back;
//   - animation thread: StepAndApply (one stage update per frame, reused by every other call of the same frame; one leg solve for the
//     body height offset and the ground plan). An inactive plan returns false and the caller runs the body height stage alone, so the
//     pose is bit for bit what it was without this stage.
// On by default (mm.groundFeet). Off: no state is stepped, no trace is asked for and the snapshot is not touched.
#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>
#include <span>
#include <string_view>

#include "BodyHeightRuntime.hpp"
#include "BodyScale.hpp"
#include "GameIntegration.hpp"
#include "GroundFeet.hpp"
#include "StairSteps.hpp"

namespace utpp::mm::groundfeet::rt
{

inline std::atomic<bool> g_on{true}; // on by default (the menu default, motionhost g_groundFeetOn)
// bit 0: the stage may act (feed gate); bit 1: a moving platform carries V; bits 8..31: reset serial
inline std::atomic<uint32_t> g_gate{0};
inline integ::SeqlockBuffer<Samples> g_samples;
inline integ::SeqlockBuffer<Plan> g_plan;           // plan of the last stage update (reused by the other calls of a frame)
inline std::atomic<float> g_bias{0.0f};              // m, calibration (Config::bias)
inline constexpr double kSameFrameSeconds = 0.0005;
inline constexpr double kSampleMaxAge = 0.25;         // s, older traces are not used
inline constexpr float kProbeFloorRise = 0.06f;      // m/s, largest rise of the probe's floor estimate

// The ground under the balls as the traces found it, for a stage that needs the ground itself (the planting planes above are smoothed and
// follow a slope or a step behind the foot): model frame of the capsule the pose is drawn with, metres of the unscaled body. Written with
// every stage update; ticks: clock of that update (0 = none), its age tells whether it still counts.
struct Underfoot
{
    struct Foot
    {
        uint32_t known = 0; // 1 = traced
        float x = 0.0f, y = 0.0f, h = 0.0f;
        float nx = 0.0f, ny = 0.0f, nz = 1.0f;
    };
    Foot foot[2];
    int64_t ticks = 0;
};
static_assert(std::is_trivially_copyable_v<Underfoot> && sizeof(Underfoot) % 4 == 0);
inline integ::SeqlockBuffer<Underfoot> g_underfoot;
inline constexpr double kUnderfootMaxAge = 0.1;    // s, older traces are of another place
inline constexpr float kUnderfootMaxHeight = 0.6f; // m, a hit further from the level of the capsule is not the ground of this foot
inline constexpr float kUnderfootMaxStep = 0.5f;   // m, a longer way of the capsule since the trace is a teleport

// aDrawn: the world position the pose is drawn at. The capsule went on since the traces: their points move back by that way.
inline Underfoot UnderfootOf(const Samples& aSamples, const float (&aDrawn)[3], bool aHaveXY, float aBias, float aScale, int64_t aNow)
{
    Underfoot u;
    u.ticks = aNow;
    float stepX = 0.0f, stepY = 0.0f;
    if (aHaveXY)
        math::Rot2(-aSamples.yaw, aDrawn[0] - aSamples.capX, aDrawn[1] - aSamples.capY, stepX, stepY);
    if (!(stepX * stepX + stepY * stepY < kUnderfootMaxStep * kUnderfootMaxStep) || !(aScale > 0.0f))
        return u;
    const float k = 1.0f / aScale;
    for (int s = 0; s < 2; ++s)
    {
        const FootSample& f = aSamples.foot[s];
        const float h = f.z - aBias - aDrawn[2], length = std::sqrt(f.nx * f.nx + f.ny * f.ny + f.nz * f.nz);
        if (f.hit == 0 || !std::isfinite(f.x) || !std::isfinite(f.y) || !(std::fabs(h) < kUnderfootMaxHeight))
            continue;
        Underfoot::Foot& o = u.foot[s];
        o.known = 1;
        o.x = k * (f.x - stepX), o.y = k * (f.y - stepY), o.h = k * h;
        if (length > 0.1f && std::isfinite(length) && f.nz > 0.5f * length) // steeper: the edge of a step, the height counts, the tilt does not
            o.nx = f.nx / length, o.ny = f.ny / length, o.nz = f.nz / length;
    }
    return u;
}

// The balls of the drawn body in a seat: model space, metres of the unscaled body.
struct SeatFeet
{
    float ball[2][3] = {};
    uint32_t count = 0; // of the drawn frames in a seat
};
inline integ::SeqlockBuffer<SeatFeet> g_seatFeet;
inline constexpr float kSeatMaxAge = 0.1f;   // s without a drawn frame in a seat: it is over
inline constexpr float kSeatMaxAside = 0.2f; // m, a trace further from the drawn ball belongs to another pose
inline constexpr float kSeatMaxRise = 0.05f; // m, the player's place further from the capsule of the trace belongs to another way in or out ...
inline constexpr float kSeatMaxSpeed = 3.0f; // m/s ... but the body goes on after the trace, at most this fast on the way out

struct Stepper
{
    Stage stage;
    int64_t lastTicks = 0;
    uint32_t serial = 0;
    float bias = 0.0f;
    int64_t closedTicks = 0; // last update with the gate closed: older traces are of the ground before it
};
inline Stepper g_stepper;
inline std::atomic_flag g_stepLock = ATOMIC_FLAG_INIT;

// diagnostics (feed dump / trace)
inline std::atomic<uint64_t> g_steps{0}, g_applied{0}, g_identity{0}, g_noSamples{0}, g_kneeLimits{0}, g_clamps{0}, g_sudden{0}, g_rejected{0};
inline std::atomic<uint64_t> g_stairSwings{0}, g_stairLands{0}; // swings planned over a stair flight and their landings
inline std::atomic<uint64_t> g_landClamps{0};   // ... landings bounded by the foot's trace and the largest such correction (m)
inline std::atomic<float> g_landClampMax{0.0f};
inline std::atomic<float> g_lift[2] = {0.0f, 0.0f};  // m, ground height applied at the ball (last apply)
inline std::atomic<float> g_tilt[2] = {0.0f, 0.0f};  // rad
inline std::atomic<float> g_planeH[2] = {0.0f, 0.0f}; // m, planting plane height under the trace (model, last step)
inline std::atomic<float> g_weight[2] = {0.0f, 0.0f};
inline std::atomic<float> g_pelvis{0.0f};            // m, ground pelvis offset (last step)
inline std::atomic<float> g_lastUs{0.0f}, g_maxUs{0.0f};

inline bool Enabled() { return g_on.load(std::memory_order_relaxed); }

// Ground recorder (mm.trace): the script traces under the published feet and logs them, the pose is not changed. The probe
// points are kept while either the stage or the recorder is on.
inline std::atomic<bool> g_record{false};
inline bool Recording() { return g_record.load(std::memory_order_relaxed); }
inline bool WantsProbe() { return Enabled() || Recording(); }

inline void BumpSerial() { g_gate.fetch_add(1u << 8, std::memory_order_acq_rel); }

inline void SetEnabled(bool aOn)
{
    if (g_on.exchange(aOn, std::memory_order_acq_rel) != aOn)
        BumpSerial();
}

inline void SetBias(float aBias)
{
    if (std::isfinite(aBias) && std::fabs(aBias) < 0.2f)
        g_bias.store(aBias, std::memory_order_relaxed);
}

// Game thread, every publish while the stage is on.
inline void PublishGate(bool aAllowed, bool aReset, bool aPlatform = false)
{
    const uint32_t cur = g_gate.load(std::memory_order_relaxed);
    const uint32_t serial = (cur >> 8) + (aReset ? 1u : 0u);
    g_gate.store((serial << 8) | (aAllowed ? 1u : 0u) | (aPlatform ? 2u : 0u), std::memory_order_release);
}
inline bool StageOpen() { return (g_gate.load(std::memory_order_acquire) & 3u) == 1u; }

// ------------------------------------------------------------------------------------------------ probe points (game thread only)
struct Probe
{
    bool valid = false;
    math::Vec3 ball[2];         // model space, the published pose
    math::Vec3 heel[2];         // model space, the published pose (the ankle without a heel bone)
    float floor = 0.0f;         // model z of the clip's floor (lowest ball of either foot, rising at most kProbeFloorRise)
    bool haveFloor = false;
    float dt = 1.0f / 60.0f;    // s, time step of the published feed (the time a foot took between two trace points)
    float world[2][2] = {};     // the last world point handed out per foot
    bool haveWorld[2] = {false, false};
    float heelPoint[2][2] = {}; // the heel trace point of the last ProbePoint per foot (world x, y)
    bool haveHeel[2] = {false, false};
    bool seat = false;          // the balls are those of the drawn body in a seat
    uint32_t seatCount = 0;     // the last drawn frame in a seat and the time since it came
    float seatAge = 1.0f;
};
inline Probe g_probe;
inline bool GateOpen() { return StageOpen() || g_probe.seat; } // the script traces: for the stage, or for the soles in a seat

// Game thread, at a publish (after PublishGate): the balls of the published feet. aDt: time step of the feed (s).
inline void ProbeFromPose(const float* aPose, uint32_t aNumBones, float aDt = 1.0f / 60.0f)
{
    g_probe.dt = std::isfinite(aDt) && aDt > 0.0f ? std::clamp(aDt, 1.0f / 300.0f, 1.0f / 20.0f) : 1.0f / 60.0f;
    if (!StageOpen())
        g_probe.haveWorld[0] = g_probe.haveWorld[1] = false; // no points while closed: the first one after it has no motion to lead by
    SeatFeet seat;
    const bool drawn = g_seatFeet.Read(seat);
    g_probe.seatAge = drawn && seat.count != g_probe.seatCount ? 0.0f : std::fmin(g_probe.seatAge + g_probe.dt, 1.0f);
    g_probe.seatCount = seat.count;
    g_probe.seat = Enabled() && !StageOpen() && g_probe.seatAge <= kSeatMaxAge;
    bodyheight::LegRig rig;
    PoseFrame f;
    if (!WantsProbe() || !bodyheight::rt::g_rig.Read(rig) || !Gather(rig, aPose, aNumBones, f))
    {
        g_probe.valid = false;
        return;
    }
    g_probe.valid = true;
    for (int s = 0; s < 2; ++s)
    {
        g_probe.ball[s] = f.leg[s].ball;
        g_probe.heel[s] = f.leg[s].heel;
    }
    const float low = std::fmin(f.leg[0].ball.z, f.leg[1].ball.z);
    g_probe.floor = g_probe.haveFloor && std::isfinite(g_probe.floor) ? std::fmin(low, g_probe.floor + kProbeFloorRise * g_probe.dt) : low;
    g_probe.haveFloor = std::isfinite(g_probe.floor);
    for (int s = 0; s < 2 && g_probe.seat; ++s)
        g_probe.ball[s] = {seat.ball[s][0], seat.ball[s][1], seat.ball[s][2]};
}

// World point (x, y) to trace under for foot aSide with the capsule the pose will be drawn with (aCap, aYaw rad: world = cap + Rz(yaw)
// model). A foot that moved since the last point is led by one more step of that motion (a swinging foot; at most 0.3 m) and by up to
// kProbeToe further along it (full from kProbeToeSpeed, none below kProbeMinSpeed) while it is high in the swing (the ball between
// Config::swingLow and swingHigh above the clip's floor: the share the stage keeps only clearance for), so a swinging foot sees a step
// riser under its toe before the ball reaches it. A foot at rest or about to land is traced under its ball. The heel trace point of the
// same foot (HeelPoint) is its published heel led by the same step (without the toe lead). In a seat the point is the drawn ball itself,
// without a heel: only the soles use it.
inline constexpr float kProbeToe = 0.08f;     // m
inline constexpr float kProbeToeSpeed = 3.0f; // m/s
inline constexpr float kProbeMinSpeed = 0.6f; // m/s
inline bool ProbePoint(int aSide, float aCapX, float aCapY, float aYaw, float& aOutX, float& aOutY)
{
    if (aSide < 0 || aSide > 1)
        return false;
    g_probe.haveHeel[aSide] = false;
    if (!g_probe.valid || !std::isfinite(aCapX) || !std::isfinite(aCapY) || !std::isfinite(aYaw))
        return false;
    float wx = 0.0f, wy = 0.0f;
    math::Rot2(aYaw, g_probe.ball[aSide].x, g_probe.ball[aSide].y, wx, wy);
    const float scale = bodyscale::Applied(); // the traces go under the drawn foot
    if (scale != 1.0f)
        wx *= scale, wy *= scale;
    wx += aCapX;
    wy += aCapY;
    if (g_probe.seat)
    {
        aOutX = wx, aOutY = wy;
        return true;
    }
    float lx = 0.0f, ly = 0.0f, hx = 0.0f, hy = 0.0f;
    if (g_probe.haveWorld[aSide])
    {
        lx = wx - g_probe.world[aSide][0];
        ly = wy - g_probe.world[aSide][1];
        const float l = std::sqrt(lx * lx + ly * ly);
        const float speed = l / g_probe.dt;
        if (speed < kProbeMinSpeed || !std::isfinite(l))
            lx = ly = 0.0f;
        else
        {
            const Config c{};
            const float above = g_probe.haveFloor ? g_probe.ball[aSide].z - g_probe.floor : 0.0f;
            const float u = std::clamp((above - c.swingLow) / (c.swingHigh - c.swingLow), 0.0f, 1.0f);
            const float toe = kProbeToe * std::fmin(speed / kProbeToeSpeed, 1.0f) * (u * u * (3.0f - 2.0f * u));
            const float lead = std::fmin(l, 0.3f);
            hx = lx * (lead / l), hy = ly * (lead / l);
            lx *= (lead + toe) / l, ly *= (lead + toe) / l;
        }
    }
    g_probe.world[aSide][0] = wx;
    g_probe.world[aSide][1] = wy;
    g_probe.haveWorld[aSide] = true;
    aOutX = wx + lx;
    aOutY = wy + ly;
    float ex = 0.0f, ey = 0.0f;
    math::Rot2(aYaw, g_probe.heel[aSide].x, g_probe.heel[aSide].y, ex, ey);
    if (scale != 1.0f)
        ex *= scale, ey *= scale;
    g_probe.heelPoint[aSide][0] = aCapX + ex + hx;
    g_probe.heelPoint[aSide][1] = aCapY + ey + hy;
    g_probe.haveHeel[aSide] = std::isfinite(g_probe.heelPoint[aSide][0]) && std::isfinite(g_probe.heelPoint[aSide][1]);
    return true;
}

// The heel trace point (world x, y) of foot aSide from the last ProbePoint of that side. False = none.
inline bool HeelPoint(int aSide, float& aOutX, float& aOutY)
{
    if (aSide < 0 || aSide > 1 || !g_probe.haveHeel[aSide])
        return false;
    aOutX = g_probe.heelPoint[aSide][0];
    aOutY = g_probe.heelPoint[aSide][1];
    return true;
}

// Recorder: the published ball of foot aSide in world space with the given capsule (no lead). False = no published pose.
inline bool BallWorld(int aSide, float aCapX, float aCapY, float aCapZ, float aYaw, float (&aOut)[3])
{
    if (aSide < 0 || aSide > 1 || !g_probe.valid || !std::isfinite(aCapX) || !std::isfinite(aCapY) || !std::isfinite(aCapZ) ||
        !std::isfinite(aYaw))
        return false;
    math::Rot2(aYaw, g_probe.ball[aSide].x, g_probe.ball[aSide].y, aOut[0], aOut[1]);
    float height = g_probe.ball[aSide].z;
    if (const float scale = bodyscale::Applied(); scale != 1.0f)
        aOut[0] *= scale, aOut[1] *= scale, height *= scale;
    aOut[0] += aCapX;
    aOut[1] += aCapY;
    aOut[2] = aCapZ + height;
    return true;
}

// Recorder: cost of the script's trace block (QPC, game thread).
inline int64_t g_traceBegin = 0;
inline std::atomic<float> g_traceUs{0.0f}, g_traceMaxUs{0.0f};

// Recorder: the game's own world foot IK joints (Torso_World_LeftLeg_Foot_IK_JNT / Right) as the pose arrives at the FK pass,
// before UTPP writes it. Indices are found at arm time; the animation thread copies the local translation (read only).
struct IkJoints
{
    uint64_t rig = 0;
    uint32_t count = 0;
    int32_t idx[2] = {-1, -1};
    int32_t parent[2] = {-1, -1};
};
inline integ::SeqlockBuffer<IkJoints> g_ikJoints;
inline std::atomic<float> g_ikPre[2][3] = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
inline std::atomic<int64_t> g_ikTicks{0};

inline void ArmIkJoints(uint64_t aRig, std::span<const uint64_t> aNames, std::span<const int16_t> aParents)
{
    IkJoints j;
    if (aRig && !aNames.empty() && aNames.size() == aParents.size())
    {
        constexpr std::string_view kNames[2] = {"Torso_World_LeftLeg_Foot_IK_JNT", "Torso_World_RightLeg_Foot_IK_JNT"};
        j.rig = aRig;
        j.count = static_cast<uint32_t>(aNames.size());
        for (int s = 0; s < 2; ++s)
        {
            const uint64_t h = integ::CNameHash(kNames[s]);
            for (size_t i = 0; i < aNames.size(); ++i)
                if (aNames[i] == h)
                {
                    j.idx[s] = static_cast<int32_t>(i);
                    j.parent[s] = aParents[i];
                    break;
                }
        }
    }
    g_ikJoints.Publish(j);
}

// Game thread: the heel traces of this frame (world hit points), taken right before the ball traces; the next PublishSamples takes
// them (and clears them).
struct HeelTraces
{
    bool set = false;
    bool hit[2] = {false, false};
    float pos[2][3] = {};
};
inline HeelTraces g_heelTraces;
inline void SetHeelSamples(const bool (&aHit)[2], const float (&aPos)[2][3])
{
    g_heelTraces.set = true;
    for (int k = 0; k < 2; ++k)
    {
        g_heelTraces.hit[k] = aHit[k];
        for (int i = 0; i < 3; ++i)
            g_heelTraces.pos[k][i] = aPos[k][i];
    }
}

// Game thread: the traces of this frame in world space (hit points and normals) with the capsule they were taken with, stored in its
// model frame, with the heel traces set since the last call (level ground normal; none set: no heel samples).
inline void PublishSamples(const bool (&aHit)[2], const float (&aPos)[2][3], const float (&aNormal)[2][3], float aCapX, float aCapY,
                           float aCapZ, float aYaw, int64_t aTicks)
{
    Samples s;
    s.serial = g_gate.load(std::memory_order_relaxed) >> 8;
    s.yaw = aYaw;
    s.capX = aCapX;
    s.capY = aCapY;
    s.capZ = aCapZ;
    s.ticks = aTicks;
    for (int k = 0; k < 2; ++k)
    {
        FootSample& f = s.foot[k];
        f.hit = aHit[k] ? 1u : 0u;
        math::Rot2(-aYaw, aPos[k][0] - aCapX, aPos[k][1] - aCapY, f.x, f.y);
        f.z = aPos[k][2];
        math::Rot2(-aYaw, aNormal[k][0], aNormal[k][1], f.nx, f.ny);
        f.nz = aNormal[k][2];
        if (g_heelTraces.set && g_heelTraces.hit[k])
        {
            FootSample& h = s.heel[k];
            h.hit = 1u;
            math::Rot2(-aYaw, g_heelTraces.pos[k][0] - aCapX, g_heelTraces.pos[k][1] - aCapY, h.x, h.y);
            h.z = g_heelTraces.pos[k][2];
        }
    }
    if (stairsteps::rt::Enabled())
    {
        const bool heelHit[2] = {g_heelTraces.set && g_heelTraces.hit[0], g_heelTraces.set && g_heelTraces.hit[1]};
        stairsteps::rt::AddTraces(aHit, aPos, heelHit, g_heelTraces.pos); // the stair profile of mm.stairSteps (StairSteps.hpp)
        s.stair = stairsteps::rt::CurrentFlight(); // the swing of a foot over the flight (GroundFeet Stage)
    }
    g_heelTraces = HeelTraces{};
    g_samples.Publish(s);
}

// ------------------------------------------------------------------------------------------------ animation thread
inline void StoreMax(std::atomic<float>& aMax, float aValue)
{
    float prev = aMax.load(std::memory_order_relaxed);
    while (aValue > prev && !aMax.compare_exchange_weak(prev, aValue, std::memory_order_relaxed))
    {
    }
}

// One stage update per frame and the apply on the local copy of the published pose. aDrawn: the drawn world position of the player
// (x, y valid with aHaveXY; z required). aBodyOffset: the body height offset of this frame (0 when that stage is off). True when the
// pose was changed by the combined solve; false = nothing done here (the caller applies the body height offset alone).
inline bool StepAndApply(integ::PoseSnapshot& aSnap, int64_t aNow, int64_t aTicksPerSecond, bool aHaveZ, bool aHaveXY,
                         const float (&aDrawn)[3], float aBodyOffset)
{
    if (!Enabled())
        return false;
    bodyheight::LegRig rig;
    if (!(aSnap.weight > 0.0f) || integ::SnapshotLowerScale(aSnap) < 1.0f || !bodyheight::rt::g_rig.Read(rig) || !rig.Valid() ||
        aSnap.numBones != rig.numBones)
        return false;
    const float scale = bodyscale::Applied(); // the stage works in world metres, the pose and the published plan in body metres
    Plan plan;
    bool havePlan = false;
    if (!g_stepLock.test_and_set(std::memory_order_acquire))
    {
        Stepper& s = g_stepper;
        const uint32_t gate = g_gate.load(std::memory_order_acquire);
        const float bias = g_bias.load(std::memory_order_relaxed);
        if ((gate >> 8) != s.serial || bias != s.bias)
        {
            s.serial = gate >> 8;
            s.bias = bias;
            Config c = s.stage.Cfg();
            c.bias = bias;
            s.stage.SetConfig(c);
            s.stage.Reset();
            s.lastTicks = 0;
        }
        const double dt = s.lastTicks != 0 && aTicksPerSecond > 0 ? double(aNow - s.lastTicks) / double(aTicksPerSecond) : 0.0;
        if (!aHaveZ || !std::isfinite(aDrawn[2]))
        {
            s.stage.Reset();
            s.lastTicks = 0;
            g_plan.Publish(Plan{});
            g_underfoot.Publish(Underfoot{});
        }
        else if (s.lastTicks == 0 || dt >= kSameFrameSeconds)
        {
            if ((gate & 3u) != 1u)
                s.closedTicks = aNow;
            Samples smp;
            const bool have = g_samples.Read(smp) && smp.ticks != 0 && smp.ticks > s.closedTicks && aTicksPerSecond > 0 &&
                              double(aNow - smp.ticks) / double(aTicksPerSecond) <= kSampleMaxAge && (smp.serial == (gate >> 8));
            if (!have)
                g_noSamples.fetch_add(1, std::memory_order_relaxed);
            const StageDiag before = s.stage.Diagnostics();
            plan = s.stage.Step(static_cast<float>(dt), have ? &smp : nullptr, (gate & 1u) != 0, (gate & 2u) != 0, aDrawn, aHaveXY,
                                aBodyOffset, rig, aSnap.pose, aSnap.numBones, scale);
            if (scale != 1.0f)
                plan = PlanToBody(plan, scale);
            const StageDiag& after = s.stage.Diagnostics();
            g_sudden.fetch_add(after.sudden - before.sudden, std::memory_order_relaxed);
            g_rejected.fetch_add(after.rejected - before.rejected, std::memory_order_relaxed);
            g_stairSwings.fetch_add(after.stairSwings - before.stairSwings, std::memory_order_relaxed);
            g_stairLands.fetch_add(after.stairLands - before.stairLands, std::memory_order_relaxed);
            g_landClamps.fetch_add(after.landClamps - before.landClamps, std::memory_order_relaxed);
            if (after.landClamps != before.landClamps && after.landClampLast > g_landClampMax.load(std::memory_order_relaxed))
                g_landClampMax.store(after.landClampLast, std::memory_order_relaxed);
            s.lastTicks = aNow;
            g_steps.fetch_add(1, std::memory_order_relaxed);
            g_plan.Publish(plan);
            Underfoot none;
            none.ticks = aNow;
            const bool traced = have && (gate & 3u) == 1u && double(aNow - smp.ticks) / double(aTicksPerSecond) <= kUnderfootMaxAge;
            g_underfoot.Publish(traced ? UnderfootOf(smp, aDrawn, aHaveXY, bias, scale, aNow) : none);
            havePlan = true;
            for (int k = 0; k < 2; ++k)
            {
                g_planeH[k].store(plan.foot[k].h, std::memory_order_relaxed);
                g_weight[k].store(plan.foot[k].w, std::memory_order_relaxed);
            }
            g_pelvis.store(plan.pelvis, std::memory_order_relaxed);
        }
        g_stepLock.clear(std::memory_order_release);
    }
    if (!havePlan && !g_plan.Read(plan))
        return false;
    if (!plan.active)
    {
        g_identity.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    const ApplyResult r = Apply(Config{}, rig, aSnap.pose, aSnap.numBones, plan, bodyscale::ToBody(aBodyOffset, scale), aSnap.straightenedDeg); // the apply does not read the bias
    if (!r.applied)
    {
        g_identity.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    g_applied.fetch_add(1, std::memory_order_relaxed);
    g_kneeLimits.fetch_add(uint64_t(r.kneeLimited), std::memory_order_relaxed);
    g_clamps.fetch_add(uint64_t(r.clamped), std::memory_order_relaxed);
    for (int k = 0; k < 2; ++k)
    {
        g_lift[k].store(r.lift[k], std::memory_order_relaxed);
        g_tilt[k].store(r.tilt[k], std::memory_order_relaxed);
    }
    return true;
}

// ---- the soles in a seat
inline void PublishSeatFeet(const math::Vec3& aLeft, const math::Vec3& aRight)
{
    static uint32_t count = 0; // one drawn frame after another
    g_seatFeet.Publish({{{aLeft.x, aLeft.y, aLeft.z}, {aRight.x, aRight.y, aRight.z}}, ++count});
}

// The same ground seen from a body that leans (aRot: model -> world rotation it is drawn with, a unit quaternion). Its heading is that of the
// traces, only the lean counts: an upright body gets back what it gave.
inline void Lean(Underfoot& aUnder, const math::Quat& aRot, float aYaw)
{
    // aRot = lean * heading; the lean axis is level in the world, turned back by the yaw it is level in the frame of the traces
    const float length = std::sqrt(aRot.z * aRot.z + aRot.w * aRot.w);
    if (!(length > 0.5f)) // more than upside down: no way a body sits
    {
        aUnder.foot[0].known = aUnder.foot[1].known = 0;
        return;
    }
    const math::Quat heading{0.0f, 0.0f, aRot.z / length, aRot.w / length};
    math::Quat lean = math::QuatMul(aRot, math::QuatInv(heading));
    math::Rot2(-aYaw, lean.x, lean.y, lean.x, lean.y);
    const math::Quat back = math::QuatInv({lean.x, lean.y, 0.0f, lean.w});
    for (Underfoot::Foot& f : aUnder.foot)
    {
        const math::Vec3 at = math::QuatRotate(back, {f.x, f.y, f.h}), n = math::QuatRotate(back, {f.nx, f.ny, f.nz});
        f.x = at.x, f.y = at.y, f.h = at.z;
        f.nx = n.x, f.ny = n.y, f.nz = n.z;
    }
}

// The ground under the drawn feet in a seat (aDrawn, aRot: where the player is drawn in the world and how he is turned there; a vehicle on
// a slope tilts him). False = none was traced for them.
inline bool UnderfootInSeat(int64_t aNow, int64_t aTicksPerSecond, const float (&aDrawn)[3], const math::Quat& aRot, Underfoot& aOut)
{
    Samples smp;
    SeatFeet feet;
    if (!Enabled() || StageOpen() || aTicksPerSecond <= 0 || !g_seatFeet.Read(feet) || !g_samples.Read(smp) || smp.ticks == 0)
        return false;
    const double age = double(aNow - smp.ticks) / double(aTicksPerSecond);
    if (!(age <= kUnderfootMaxAge) || !(std::fabs(aDrawn[2] - smp.capZ) < kSeatMaxRise + kSeatMaxSpeed * std::fmax(float(age), 0.0f)) ||
        !(std::fabs(math::QuatDot(aRot, aRot) - 1.0f) < 0.01f))
        return false;
    aOut = UnderfootOf(smp, aDrawn, true, g_bias.load(std::memory_order_relaxed), bodyscale::Applied(), aNow);
    Lean(aOut, aRot, smp.yaw);
    for (int s = 0; s < 2; ++s)
    {
        Underfoot::Foot& f = aOut.foot[s];
        const float x = f.x - feet.ball[s][0], y = f.y - feet.ball[s][1];
        if (!(x * x + y * y < kSeatMaxAside * kSeatMaxAside))
            f.known = 0;
    }
    return aOut.foot[0].known != 0 || aOut.foot[1].known != 0;
}

} // namespace utpp::mm::groundfeet::rt

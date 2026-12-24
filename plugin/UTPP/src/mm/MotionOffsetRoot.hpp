// Offline planar adaptation of the verified motion OffsetRoot contract.
// Primary: UE5.8.3 AnimNode_OffsetRootBone.cpp (mode selection/damping),
// UnrealMathUtility.h InvExpApprox; bindings documented in sourcepack-offsetroot-contract.
// Not integrated. No 3D root attributes, collision, graph consumption or teleport policy.
//
// UTPP policy on top of the contract (deliberate deviations, all tested in tests/MotionOffsetRootTest.cpp and
// tests/RestOffsetCollapseTest.cpp; Step fields / the macros below switch each of them off):
//  1. The montage rotation Release (half-life 0.1 s) is bounded by kReleaseMaxRate. motion has no bound; with a large hidden yaw
//     offset it turned the visible body ~800 deg/s without footwork (recording 2026-10-21 12:15). Offsets below ~43 deg release
//     exactly like motion.
//  2. Rest recentering (Step::restRecenter, opt-in) - the FALLBACK of the rest turn-in-place (MotionAdapter restTurn: the matcher turns a
//     hidden offset with authored footwork, the root absorbs the clip's yaw). While V stands, grounded and nothing owns the facing
//     (no explicit aim, no montage), an offset beyond the knee that no authored turn has taken for kRestFallbackDelay (0.5 s) is
//     folded back at <= kRestRate with a soft knee. It turns the root without footwork (the FootLocker lets the feet slide, about
//     r * angle), so it only runs when the matcher did not pick a turn. Losing the permission (aim, stick, montage) slews the speed
//     down over kRestExit instead of stopping in one frame.
//  3. Translation continuity (Step::offsetAccel, opt-in). The offset (visual minus capsule) is what the camera sees of the body: a
//     capsule that changes speed or direction in one frame (dash, reversal, a stop that hands over to the release) moved it by up to
//     17 cm in one frame, and the 0.30 m radius stopped it dead. With offsetAccel the change of the offset's velocity is bounded per
//     second and its outward speed is braked to zero at the radius (v <= sqrt(2 a (R - r))); the rest of a capsule jump moves the body
//     with the capsule. The animation's own smooth acceleration (starts) is far below the bound and passes unchanged.
//  4. Yaw alignment (Step::yawAlign, opt-in): an in-place clip drawn in the visual frame (the ground dodge) turns the yaw offset toward
//     a given target at a bounded rate, so the clip moves along the capsule's travel. Translation is not touched.
//  5. Forward limit along travel (Step::forwardLimit, opt-in; UTPP_OFFSET_ROOT_FORWARD_LIMIT). In loops the legs cover more ground than the
//     capsule, so the offset drifts forward until it sits at the radius. At a stop the capsule halts within a feed or two and that forward
//     offset can only be removed by pulling the visible body back. While moving on the ground the component of the offset along the
//     capsule velocity may not grow past forwardLimit, and any part beyond it decays with its own half-life (forwardHalflife); the rest
//     of the leg / capsule mismatch goes to the foot locks during the loop instead of to one pull-back at the stop. Lateral and
//     trailing offsets (a start, where the capsule leads) are left alone. It runs before the continuity bound, so the bound still holds.
//     With UTPP_OFFSET_ROOT_FORWARD_LIMIT 2 the driver passes the limit only outside turning and start clips while standing (a turn
//     keeps the forward offset that absorbs it).
//  6. Moving-aim accumulate (Step::aimAccumulate, opt-in). Instead of the moving-aim lock the rotation accumulates as in locomotion
//     (the visible heading keeps its world yaw and turns with the clip's steered yaw). When it begins, V first squares up to the aim
//     like the lock does (half-life kAimEntryHalfLife, at most the lock rate) until the lag is within kAimEntryDone. From then on the
//     lag behind aimLagTarget is pulled back to the band edge aimLagMax. While a correction acts (the squaring up, the pull back to the
//     band edge) the heading's world turn (the clip's steered yaw plus the correction) is bounded by aimFollowRate (450 deg/s = 7.5 deg
//     per 60 Hz feed, under the 8 deg per feed that reads as a snap), so a camera turn faster than that lets the lag pass the band edge
//     for the time of the turn and it comes back at that rate once the camera slows. The hard edge aimLagHard is never passed (at any
//     rate): it keeps a long spin or a one-feed camera snap from taking the long way round; a lag beyond it when the aim begins never
//     grows. aimSquareUp squares up again for that step and holds the latch off (the driver passes it during start clips, which are
//     authored along the travel). The aim offset turns the upper body over the lag.
// (RootMontage.hpp: a reload that began on the spot is not montage once V moves.)
#pragma once
#include "MMMath.hpp"
#include <algorithm>
#include <limits>
#if defined(UTPP_MOTION_DRIVER_TEST_TRAV)
#include <cstdio>
#include <cstdlib>
#endif

#ifndef UTPP_ROOT_RELEASE_MUTATION
#define UTPP_ROOT_RELEASE_MUTATION 0 // 1 = unbounded montage rotation release (motion): tests must FAIL
#endif
#ifndef UTPP_ROOT_REST_MUTATION
#define UTPP_ROOT_REST_MUTATION 0 // 1 = rest recentering never runs: tests must FAIL
#endif
#ifndef UTPP_ROOT_CONTINUITY_MUTATION
#define UTPP_ROOT_CONTINUITY_MUTATION 0 // 1 = Step::offsetAccel is ignored (translation steps as before): tests must FAIL
#endif
#ifndef UTPP_ROOT_FORWARD_MUTATION
#define UTPP_ROOT_FORWARD_MUTATION 0 // 1 = Step::forwardLimit is ignored (the offset may sit forward at the radius): tests must FAIL
#endif
#ifndef UTPP_OFFSET_ROOT_FORWARD_LIMIT
#define UTPP_OFFSET_ROOT_FORWARD_LIMIT 2 // 1 = the driver passes kForwardLimitDriver while moving on the ground (header item 5); 2 = the same,
                                         // but not in a turning or start clip and not crouched (the default); 0 = off
#endif
#ifndef UTPP_OFFSET_ROOT_FORWARD_LIMIT_M
#define UTPP_OFFSET_ROOT_FORWARD_LIMIT_M .10f // m: value of kForwardLimit (a build may override it for offline comparisons)
#endif
#ifndef UTPP_OFFSET_ROOT_FORWARD_LIMIT_DRIVER_M
#define UTPP_OFFSET_ROOT_FORWARD_LIMIT_DRIVER_M .18f // m: the limit the driver passes (measured on recorded stops: walk stop overshoot 15 -> 8 cm)
#endif

namespace utpp::mm::motionRoot
{
inline constexpr float kDegToRad = math::kPi / 180.f;
// Authored standing turn-in-place footwork in the recording (visible yaw rate, capsule static, reload frames excluded):
// p50 45, p75 120, p90 210, p95 301, p99 357 deg/s.
inline constexpr float kReleaseMaxRate = 300.f * kDegToRad;  // p95: faster than any authored turn is a spin
inline constexpr float kRestRate = 120.f * kDegToRad;        // p75: the pace of a Turn_135 (mean 101-118 deg/s)
inline constexpr float kRestKneeLow = 40.f * kDegToRad;      // below ShouldTurnInPlace's 50 deg: AO / TIP own it, nothing moves
inline constexpr float kRestKneeHigh = 90.f * kDegToRad;     // full rate from here
inline constexpr float kRestRamp = 0.25f;                    // s: speed ramp-up, no jerk at the start
inline constexpr float kRestExit = 0.12f;                    // s: speed ramp-down when the permission is lost
inline constexpr float kRestFallbackDelay = 0.5f;            // s: the matcher's turn-in-place gets this long to take the offset
inline constexpr float kRestTurnGrace = 1.6f;                // s: a turn-in-place clip may idle this long (Turn_180 ~1.7 s, turn in the first 0.5 s)
inline constexpr float kRestAuthoredRate = 10.f * kDegToRad; // idle loops drift <= 3 deg/s, TIP clips are far above
inline constexpr float kRestAuthoredHold = 0.25f;            // s after the last authored turn: the clip owns the yaw
#ifndef UTPP_OFFSET_ROOT_RADIUS
#define UTPP_OFFSET_ROOT_RADIUS .30f // m: default radius of the translation offset (a build may override it for offline comparisons)
#endif
inline constexpr float kMaxOffset = UTPP_OFFSET_ROOT_RADIUS; // m: default radius of the translation offset (Step::maxOffset)
// Translation continuity bound (m/s^2). Recorded runs: authored starts change the root speed by <= ~10 m/s^2, a capsule dash or a one-frame
// reversal by 400+ m/s^2. At 60 fps 20 m/s^2 is 0.6 cm of change per frame; the starts' 0.2 s displacement stays within 0.2 cm of the
// unbounded law.
inline constexpr float kOffsetAccel = 20.f;
// Forward limit along travel (header item 5): metres of offset allowed ahead of the capsule while moving, the half-life of the pull
// towards it (s) and the capsule speed below which the travel direction is not trusted (m/s).
inline constexpr float kForwardLimit = UTPP_OFFSET_ROOT_FORWARD_LIMIT_M;
inline constexpr float kForwardLimitDriver = UTPP_OFFSET_ROOT_FORWARD_LIMIT_DRIVER_M;
inline constexpr float kForwardHalflife = .15f;
inline constexpr float kForwardMinSpeed = .5f;
// Rate of the moving-aim lock (ADS while moving) and of the squaring up of the moving-aim accumulate (header item 6).
inline constexpr float kAimLockRate = 540.f * math::kPi / 180.f; // the original expression (bit-identical lock)
// Moving-aim accumulate (header item 6): half-life of the squaring up (the moving-aim lock's), the lag at which it is done.
inline constexpr float kAimEntryHalfLife = .1f;
inline constexpr float kAimEntryDone = 2.f * math::kPi / 180.f;
// Moving-aim accumulate (header item 6): bound of the heading's world turn while a correction acts (rad/s), the default hard edge (rad).
inline constexpr float kAimFollowRate = 450.f * math::kPi / 180.f;
inline constexpr float kAimLagHardDefault = 90.f * math::kPi / 180.f;
struct Step
{
    float dt = 0;
    math::Vec3 capsuleDeltaCurrent{}; // actual displacement in CURRENT capsule axes, metres
    float capsuleYawDelta = 0;
    math::Vec3 animationDeltaVisual{}; // extracted delta in PREVIOUS visual-root axes
    float animationYawDelta = 0;
    bool movingGround = false, montage = false;
    // Explicit gameplay aim owns facing, independently of montage translation.
    bool aimFacing = false;
    // UTPP policy (see the header comment). restRecenter is the caller's "grounded, standing or crouching, no traversal" permission.
    bool restRecenter = false;
    // The matcher plays from a turn-in-place database (also in the still phases of a clip: standing clips put the whole root turn into
    // the first 0.5 s and idle on): it owns the yaw for kRestTurnGrace without authored progress, the fallback stays out of its way.
    // Longer than that the "turn" is only the database (e.g. aim state with a stale camera: no turn is asked) and the fallback runs.
    bool turnPlaying = false;
    float releaseMaxRate = kReleaseMaxRate; // rad/s; <= 0 or non-finite = unbounded (the motion contract)
    // Rate bound of the moving-aim lock (rad/s). 0 / non-finite = the original 540 deg/s (ADS while moving). Shooter mode / H2 safeguard
    // pass their own, lower bound (MotionDriver kShooterModeLockRate) so a root left far from the capsule is not thrown onto it in one step.
    float lockMaxRate = 0.f;
    // Shooter mode in the air (no ground contact, no slide / traversal): the visual root follows the actor with the same bounded-follow law at
    // lockMaxRate (motion: rotation in the air 200 deg/s), so the offset at touchdown stays small. Needs lockMaxRate > 0.
    bool airFollow = false;
    // Translation continuity (header item 3): bound of the change of the offset's velocity, m/s^2. <= 0 / non-finite = off (the contract).
    float offsetAccel = 0.f;
    // Radius of the translation offset (m). Non-finite / negative = kMaxOffset; 0 = the visual root stays on the capsule.
    float maxOffset = kMaxOffset;
    // Yaw alignment (header item 4): the yaw offset moves toward yawAlignTarget (rad, visual minus capsule) at half-life yawAlignHalfLife,
    // at most yawAlignMaxRate (rad/s) per second. Rotation only; the moving-aim lock keeps priority.
    bool yawAlign = false;
    float yawAlignTarget = 0.f, yawAlignHalfLife = .05f, yawAlignMaxRate = 0.f;
    // Forward limit along travel (header item 5), metres; < 0 / non-finite = off (the contract). Applies only while translation
    // interpolates (moving on the ground, no montage) and the capsule moves faster than kForwardMinSpeed.
    float forwardLimit = -1.f;
    float forwardHalflife = kForwardHalflife; // s
    // Follow the capsule (turn exit, mm/TurnExit.hpp): the yaw offset decays to zero at followCapsuleHalfLife (s), at most at
    // releaseMaxRate, and the clip's root turn is not added: the drawn heading rides the capsule. The moving-aim modes, the yaw
    // alignment and the montage release keep priority. Off (the default) = the contract.
    bool followCapsule = false;
    float followCapsuleHalfLife = .06f;
    // Moving-aim accumulate (header item 6): replaces the moving-aim lock while aimFacing and movingGround. aimLagTarget = the aimed
    // heading relative to the capsule (rad, visual minus capsule convention), aimLagMax = the band edge the lag is pulled back to (rad,
    // > 0), aimLagHard = the edge it never passes (rad, >= aimLagMax), aimFollowRate = the bound of the heading's world turn while a
    // correction acts (rad/s, > 0).
    // aimSquareUp = square up again on this step (as when the accumulate begins), the band latch is held off.
    bool aimAccumulate = false, aimSquareUp = false;
    float aimLagTarget = 0.f, aimLagMax = 60.f * kDegToRad, aimLagHard = kAimLagHardDefault, aimFollowRate = kAimFollowRate;
};
struct State
{
    float x = 0, y = 0, yaw = 0; // visual minus capsule, CURRENT capsule axes
    float vx = 0, vy = 0;        // m/s: velocity of the offset over the last step in world space, in the capsule axes of (x, y)
    float correction = 0, maxCorrection = 0;
    bool translationRelease = true, rotationRelease = false;
    // rest recentering: speed (rad/s, towards zero), seconds the offset waited for a turn, authored-yaw hold (s), yaw moved this step (rad)
    float restSpeed = 0, restIdle = 0, restHold = 0, restStep = 0, turnAge = 0;
    // moving-aim accumulate (header item 6): it ran on the last step, the squaring up is done, the lag after the step (rad, continuous
    // across steps: the band side is never flipped by a wrap)
    bool aimActive = false, aimLatched = false;
    float aimLag = 0;
};
class OffsetRoot
{
  public:
    void Reset()
    {
        m = {};
    }
#if defined(UTPP_MOTION_DRIVER_TEST_TRAV)
    // Offline measurement hooks (test builds only). UTPP_TEST_OFFSET_ROOT_RADIUS = metres: replaces the default radius (a Step that keeps
    // kMaxOffset). UTPP_TEST_ROOT_REST_STATS = 1: at exit, prints the yaw turned while resting (authored clip yaw vs the fallback).
    struct TestHooks
    {
        float radius = -1.f;
        bool stats = false;
        double restAuthored = 0, restFallback = 0, restCapsule = 0, restTime = 0, fallbackTime = 0;
        // every standing step (not moving, no aim, no montage), with or without the permission
        double standTime = 0, standAuthored = 0, standCapsule = 0, standBeyondKnee = 0, standYawSum = 0;
        TestHooks()
        {
            if (const char *e = std::getenv("UTPP_TEST_OFFSET_ROOT_RADIUS"))
            {
                const float r = std::strtof(e, nullptr);
                if (std::isfinite(r) && r >= 0)
                    radius = r;
            }
            const char *s = std::getenv("UTPP_TEST_ROOT_REST_STATS");
            stats = s && s[0] == '1';
        }
        ~TestHooks()
        {
            if (stats)
                std::fprintf(stderr, "ROOTREST t=%.3f fallback_t=%.3f authored_deg=%.2f fallback_deg=%.2f capsule_deg=%.2f\n", restTime,
                             fallbackTime, restAuthored / kDegToRad, restFallback / kDegToRad, restCapsule / kDegToRad);
            if (stats)
                std::fprintf(stderr, "ROOTSTAND t=%.3f beyond_knee_t=%.3f authored_deg=%.2f capsule_deg=%.2f mean_abs_offset_deg=%.2f\n",
                             standTime, standBeyondKnee, standAuthored / kDegToRad, standCapsule / kDegToRad,
                             standTime > 0 ? standYawSum / standTime / kDegToRad : 0.0);
        }
    };
    static TestHooks &Hooks()
    {
        static TestHooks h;
        return h;
    }
#endif
    bool Seed(float x, float y, float yaw)
    {
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw))
            return false;
        m = {};
        m.x = x;
        m.y = y;
        m.yaw = math::WrapAngle(yaw);
        return true;
    }
    float X() const
    {
        return m.x;
    }
    float Y() const
    {
        return m.y;
    }
    float Yaw() const
    {
        return m.yaw;
    }
    const State &Output() const
    {
        return m;
    }
    bool Update(float dt, float capCurrentX, float capCurrentY, float capYaw, float animPreviousVisualX,
                float animPreviousVisualY, float animYaw, bool movingGround, bool montage, bool aimFacing = false)
    {
        return Update(Step{dt,
                           {capCurrentX, capCurrentY, 0},
                           capYaw,
                           {animPreviousVisualX, animPreviousVisualY, 0},
                           animYaw,
                           movingGround,
                           montage,
                           aimFacing});
    }
    // Exposed for deterministic replay, not an engine installation/tuning interface.
    static float DampingAlpha(float halfLife, float dt)
    {
        if (!(std::isfinite(dt) && dt > 0))
            return 0;
        const float x = math::kLn2 * dt / (std::fmax(halfLife, dt) + 1e-8f);
        const float denominator = 1 + 1.00746054f * x + .45053901f * x * x + .25724632f * x * x * x;
        return std::clamp(1 - 1 / denominator, 0.f, 1.f);
    }
    // Bounded follow of the actor: the visual root turns with the capsule (zero lag while the capsule turns slower than aRate) and pulls the
    // remaining offset to zero (half-life 0.1 s), but its WORLD turn per step never exceeds aRate * dt. A capsule that jumps (a mouse flick, a
    // one-feed 180) leaves the excess in the offset (visual minus capsule), which the pull then resolves at the bounded rate. Returns the new offset.
    static float BoundedFollow(float aOffset, float aCapsuleDelta, float aDt, float aRate)
    {
        const float lim = aRate * aDt;
        const float step = std::clamp(aCapsuleDelta - aOffset * DampingAlpha(.1f, aDt), -lim, lim);
        return math::WrapAngle(aOffset + step - aCapsuleDelta);
    }
    bool Update(const Step &s)
    {
        if (!std::isfinite(s.dt) || s.dt < 0)
            return false;
        if (s.dt == 0)
            return true;
        if (!math::IsFinite(s.capsuleDeltaCurrent) || !math::IsFinite(s.animationDeltaVisual) ||
            !std::isfinite(s.capsuleYawDelta) || !std::isfinite(s.animationYawDelta))
            return false;
        State next = m;
        next.restStep = 0;
        next.restSpeed = 0; // kept only by the accumulate branch below (aim-moving / release have their own damped rotation)
        next.restIdle = 0;
        // An authored turn (TIP, idle break, start clip) in progress, or one that ended <= 0.25 s ago, owns the yaw.
        const bool authoredYaw = std::fabs(s.animationYawDelta) > kRestAuthoredRate * s.dt;
        next.turnAge = s.turnPlaying && !authoredYaw ? m.turnAge + s.dt : 0.f; // seconds a turn database has played without turning
        next.restHold = authoredYaw || (s.turnPlaying && next.turnAge <= kRestTurnGrace) ? kRestAuthoredHold
                                                                                         : std::fmax(0.f, m.restHold - s.dt);
        next.translationRelease = !s.movingGround || s.montage;
        const bool aimMoving = s.aimFacing && s.movingGround;
        next.rotationRelease = aimMoving || (s.montage && !s.aimFacing);
        float radius = std::isfinite(s.maxOffset) && s.maxOffset >= 0 ? s.maxOffset : kMaxOffset;
#if defined(UTPP_MOTION_DRIVER_TEST_TRAV)
        if (Hooks().radius >= 0 && s.maxOffset == kMaxOffset)
            radius = Hooks().radius;
#endif
        float x = m.x, y = m.y;
        if (!next.translationRelease)
        {
            float ax = 0, ay = 0;
            math::Rot2(m.yaw, s.animationDeltaVisual.x, s.animationDeltaVisual.y, ax, ay);
            x += ax;
            y += ay;
        }
        float nx = 0, ny = 0;
        math::Rot2(-s.capsuleYawDelta, x, y, nx, ny);
        // Release follows component displacement in world space; no subtraction of
        // capsule delta remains in the relative offset. Interpolate consumes animation.
        if (!next.translationRelease)
        {
            nx -= s.capsuleDeltaCurrent.x;
            ny -= s.capsuleDeltaCurrent.y;
        }
        const float alpha = DampingAlpha(next.translationRelease ? .1f : .3f, s.dt);
        float dx = -nx * alpha, dy = -ny * alpha;
        next.maxCorrection = std::numeric_limits<float>::infinity();
        if (s.movingGround)
        {
            next.maxCorrection = .5f * std::sqrt(s.animationDeltaVisual.x * s.animationDeltaVisual.x +
                                                 s.animationDeltaVisual.y * s.animationDeltaVisual.y);
            const float distance = std::sqrt(dx * dx + dy * dy);
            if (distance > next.maxCorrection && distance > 0)
            {
                const float k = next.maxCorrection / distance;
                dx *= k;
                dy *= k;
            }
        }
        next.correction = std::sqrt(dx * dx + dy * dy);
        nx += dx;
        ny += dy;
#if UTPP_ROOT_FORWARD_MUTATION != 1
        if (!next.translationRelease && std::isfinite(s.forwardLimit) && s.forwardLimit >= 0)
        {
            // header item 5: only the part of the offset ahead of the capsule along its travel is bounded. It may not grow past the limit,
            // and what the previous offset carried beyond it decays with forwardHalflife (a soft pull alone would settle above the limit
            // by drift / pull rate while the legs keep outrunning the capsule).
            const float cx = s.capsuleDeltaCurrent.x, cy = s.capsuleDeltaCurrent.y;
            const float travel = std::sqrt(cx * cx + cy * cy);
            if (travel > kForwardMinSpeed * s.dt)
            {
                const float ux = cx / travel, uy = cy / travel;
                float px = 0, py = 0;
                math::Rot2(-s.capsuleYawDelta, m.x, m.y, px, py); // previous offset in the current axes
                const float carried = std::fmax(0.f, px * ux + py * uy - s.forwardLimit);
                const float allowed = s.forwardLimit + carried * (1.f - DampingAlpha(s.forwardHalflife, s.dt));
                const float ahead = nx * ux + ny * uy;
                if (ahead > allowed)
                {
                    nx -= (ahead - allowed) * ux;
                    ny -= (ahead - allowed) * uy;
                }
            }
        }
#endif
#if UTPP_ROOT_CONTINUITY_MUTATION != 1
        if (std::isfinite(s.offsetAccel) && s.offsetAccel > 0)
            ContinuousStep(s.offsetAccel, s.dt, radius, s.capsuleYawDelta, nx, ny);
#endif
        const float distance = std::sqrt(nx * nx + ny * ny);
        if (distance > radius)
        {
            const float k = radius / distance;
            nx *= k;
            ny *= k;
        }
        float qx = 0, qy = 0;
        math::Rot2(-s.capsuleYawDelta, m.x, m.y, qx, qy); // previous offset in the current axes
        next.vx = (nx - qx) / s.dt;
        next.vy = (ny - qy) / s.dt;
        next.x = nx;
        next.y = ny;
        next.aimActive = next.aimLatched = false;
        next.aimLag = 0;
        if (aimMoving && s.aimAccumulate && std::isfinite(s.aimLagTarget) && std::isfinite(s.aimLagMax) && s.aimLagMax > 0)
        {
            // header item 6: square up to the aim first, then accumulate with the lag pulled back to the band edge; the world turn while a
            // correction acts is bounded by aimFollowRate, the hard edge never passed
            next.rotationRelease = false;
            const float clipYaw = s.animationYawDelta; // the heading's world turn without a correction
            const float yaw = math::WrapAngle(m.yaw + clipYaw - s.capsuleYawDelta);
            // the lag before this step (the first step: the offset so far against the current target) and after it, continuous
            const float prev = m.aimActive ? m.aimLag : math::WrapAngle(m.yaw - s.aimLagTarget);
            const float lag = prev + math::WrapAngle(yaw - s.aimLagTarget - prev);
            const float rate = std::isfinite(s.lockMaxRate) && s.lockMaxRate > 0 ? s.lockMaxRate : kAimLockRate;
            const float follow = (std::isfinite(s.aimFollowRate) && s.aimFollowRate > 0 ? s.aimFollowRate : kAimFollowRate) * s.dt;
            float hard = std::isfinite(s.aimLagHard) ? std::fmax(s.aimLagHard, s.aimLagMax) : s.aimLagMax;
            float want = lag;
            bool latched = m.aimLatched && !s.aimSquareUp;
            if (!latched)
            {
                const float mag = std::fmin(std::fabs(lag), std::fabs(prev));
                const float magNext = mag - std::fmin(mag * DampingAlpha(kAimEntryHalfLife, s.dt), rate * s.dt);
                want = std::copysign(magNext, lag);
                hard = std::fmax(hard, std::fabs(prev)); // a lag beyond the hard edge when the aim begins never grows
            }
            else if (std::fabs(lag) > s.aimLagMax)
                want = std::copysign(s.aimLagMax, lag);
            // the correction c goes from lag toward want (never past it) and the heading's world turn clipYaw + c stays within the follow
            // bound (or within the clip's own turn when that alone is larger: the correction then never adds to it)
            const float d = want - lag;
            float lagNext = lag;
            if (d != 0.f)
            {
                const float along = std::copysign(1.f, d) * clipYaw;
                const float cmax = std::fmax(0.f, std::fmax(follow, std::fabs(clipYaw)) - along);
                lagNext = std::fabs(d) <= cmax ? want : lag + std::copysign(cmax, d);
            }
            if (std::fabs(lagNext) > hard)
                lagNext = std::copysign(hard, lagNext);
            if (!latched)
                latched = !s.aimSquareUp && std::fabs(lagNext) <= kAimEntryDone;
            next.yaw = lagNext == lag ? yaw : math::WrapAngle(s.aimLagTarget + lagNext);
            next.aimActive = true;
            next.aimLatched = latched;
            next.aimLag = lagNext;
        }
        else if (aimMoving)
        {
            // Moving aim follows the actor. Stationary aim instead consumes
            // authored turn-in-place yaw and cancels capsule rotation below:
            // releasing it here would spin planted feet and erase the heading
            // error that requests the turn animation.
            const bool bounded = std::isfinite(s.lockMaxRate) && s.lockMaxRate > 0;
            const float maxRate = bounded ? s.lockMaxRate : kAimLockRate;
            if (bounded)
                next.yaw = BoundedFollow(m.yaw, s.capsuleYawDelta, s.dt, maxRate); // Shooter / H2: the whole world turn of the root is bounded
            else
            {
                const float correction = std::clamp(-m.yaw * DampingAlpha(.1f, s.dt),
                                                     -maxRate * s.dt, maxRate * s.dt);
                next.yaw = m.yaw + correction; // ADS while moving: the root follows the actor at once (the capsule turn is not subtracted)
            }
        }
        else if (s.yawAlign && std::isfinite(s.yawAlignTarget) && std::isfinite(s.yawAlignMaxRate) && s.yawAlignMaxRate > 0)
        {
            // from the accumulated offset (the visual heading kept in the world, as below) toward the target, the world turn bounded
            const float base = math::WrapAngle(m.yaw + s.animationYawDelta - s.capsuleYawDelta);
            const float lim = s.yawAlignMaxRate * s.dt;
            const float step = std::clamp(math::WrapAngle(s.yawAlignTarget - base) * DampingAlpha(s.yawAlignHalfLife, s.dt), -lim, lim);
            next.yaw = math::WrapAngle(base + step);
        }
        else if (s.followCapsule && !next.rotationRelease)
        {
            const float released = m.yaw * (1 - DampingAlpha(s.followCapsuleHalfLife, s.dt));
            const float bound = std::isfinite(s.releaseMaxRate) && s.releaseMaxRate > 0 ? s.releaseMaxRate * s.dt
                                                                                        : std::numeric_limits<float>::infinity();
            next.yaw = std::fabs(m.yaw - released) > bound ? m.yaw - std::copysign(bound, m.yaw) : released;
        }
        else if (s.airFollow && std::isfinite(s.lockMaxRate) && s.lockMaxRate > 0)
        {
            next.yaw = BoundedFollow(m.yaw, s.capsuleYawDelta, s.dt, s.lockMaxRate);
        }
        else if (next.rotationRelease)
        {
            const float released = m.yaw * (1 - DampingAlpha(.1f, s.dt));
#if UTPP_ROOT_RELEASE_MUTATION == 1
            next.yaw = released;
#else
            const float bound = std::isfinite(s.releaseMaxRate) && s.releaseMaxRate > 0 ? s.releaseMaxRate * s.dt
                                                                                        : std::numeric_limits<float>::infinity();
            next.yaw = std::fabs(m.yaw - released) > bound ? m.yaw - std::copysign(bound, m.yaw) : released;
#endif
        }
        else
        {
            next.yaw = math::WrapAngle(m.yaw + s.animationYawDelta - s.capsuleYawDelta);
            // Rest recentering (restHold above: the authored yaw owns the turn while it lasts).
            const bool rest = s.restRecenter && !s.movingGround && !s.aimFacing && !s.montage;
            const float restGate = UTPP_ROOT_REST_MUTATION == 1 ? -1.f : 0.f; // mutation 1: restHold is never < 0, nothing moves
            const float magnitude = std::fabs(next.yaw);
            const bool waiting = rest && next.restHold <= restGate && magnitude > kRestKneeLow;
            next.restIdle = waiting ? m.restIdle + s.dt : 0.f;
            float target = 0;
            if (waiting && next.restIdle >= kRestFallbackDelay)
            {
                const float u = std::clamp((magnitude - kRestKneeLow) / (kRestKneeHigh - kRestKneeLow), 0.f, 1.f);
                target = kRestRate * u * u * (3.f - 2.f * u); // smoothstep: the pull fades out towards the knee
            }
            // speed slew: ramp up over kRestRamp, ramp down over kRestExit (also when the permission is lost: no stop in one frame)
            next.restSpeed = target > m.restSpeed ? std::fmin(target, m.restSpeed + kRestRate / kRestRamp * s.dt)
                                                  : std::fmax(target, m.restSpeed - kRestRate / kRestExit * s.dt);
            const float step = std::fmin(next.restSpeed * s.dt, std::fmax(magnitude - kRestKneeLow, 0.f));
            if (step > 0)
            {
                next.restStep = std::copysign(step, next.yaw);
                next.yaw -= next.restStep;
            }
#if defined(UTPP_MOTION_DRIVER_TEST_TRAV)
            if (!s.movingGround && !s.aimFacing && !s.montage && Hooks().stats)
            {
                TestHooks &h = Hooks();
                h.standTime += s.dt;
                h.standAuthored += std::fabs(s.animationYawDelta);
                h.standCapsule += std::fabs(s.capsuleYawDelta);
                h.standBeyondKnee += std::fabs(next.yaw) > kRestKneeLow ? s.dt : 0.0;
                h.standYawSum += std::fabs(next.yaw) * s.dt;
            }
            if (rest && Hooks().stats)
            {
                TestHooks &h = Hooks();
                h.restTime += s.dt;
                h.restAuthored += std::fabs(s.animationYawDelta);
                h.restFallback += std::fabs(next.restStep);
                h.restCapsule += std::fabs(s.capsuleYawDelta);
                h.fallbackTime += next.restStep != 0 ? s.dt : 0.0;
            }
#endif
        }
        if (!std::isfinite(next.x) || !std::isfinite(next.y) || !std::isfinite(next.yaw))
            return false;
        m = next;
        return true;
    }

  private:
    // Header item 3: (nx, ny) proposed by the law -> the offset reached with the velocity change bounded by aAccel * dt and the outward
    // speed braked so it reaches zero at aRadius. The previous offset and its velocity are turned into the current capsule axes first
    // (aCapYaw = the capsule's turn in this step): a turn of the capsule alone does not move the offset in the world.
    void ContinuousStep(float aAccel, float aDt, float aRadius, float aCapYaw, float &nx, float &ny) const
    {
        float ox = 0, oy = 0, vx = 0, vy = 0;
        math::Rot2(-aCapYaw, m.x, m.y, ox, oy);
        math::Rot2(-aCapYaw, m.vx, m.vy, vx, vy);
        float wx = (nx - ox) / aDt, wy = (ny - oy) / aDt;
        float ex = wx - vx, ey = wy - vy;
        const float change = std::sqrt(ex * ex + ey * ey), limit = aAccel * aDt;
        if (change > limit)
        {
            ex *= limit / change;
            ey *= limit / change;
        }
        wx = vx + ex;
        wy = vy + ey;
        const float r = std::sqrt(ox * ox + oy * oy);
        if (r > 1e-6f)
        {
            const float ux = ox / r, uy = oy / r;
            const float radial = wx * ux + wy * uy;
            const float brake = std::sqrt(2.f * aAccel * std::fmax(0.f, aRadius - r));
            if (radial > brake)
            {
                wx -= (radial - brake) * ux;
                wy -= (radial - brake) * uy;
            }
        }
        nx = ox + wx * aDt;
        ny = oy + wy * aDt;
    }
    State m{};
};
} // namespace utpp::mm::motionRoot

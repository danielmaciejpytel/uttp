// UTPP motion matching runtime - contact-based foot locking with two-bone leg IK (Phase 4.5). Header-only, C++20,
// deterministic, no allocations in Update() after Init().
//
// Operates on the matcher output pose (game-local transforms, Root/Trajectory identity, so model space == character
// frame: x right, y forward, z up, metres). The character world transform is tracked by integrating the REAL capsule
// world velocity (planar x, y) over real dt and taking the measured player yaw (CCW about +Z; character -> world is
// Rot2(yaw)). No vertical tracking / ground raycast: the lock is planar, the target z is always the animated ankle z.
//
// Per foot (UpLeg -> Leg -> Foot, found by bone name, parent chain verified):
//   - contact hysteresis: on when contact > onThreshold (0.5), off when contact < offThreshold (0.3);
//   - lock point = the toe (LeftToeBase/RightToeBase, a descendant of the foot; falls back to the ankle if absent): in
//     the motion clips the toe stays planted through the whole contact while the ankle rises and moves ~10 cm forward
//     during the heel roll, so locking the ankle would fight the animation;
//   - contact rising: lock the toe world position (model-space FK of the pose + character transform). If the foot is
//     still blending out of a previous lock, the lock is placed at the currently displayed toe (FK of the blended
//     chain) and the weight is set to 1 (toe xy continuous, no re-blend);
//   - while locked: offset = locked toe (in the current character frame) - animated toe, horizontal only; if
//     |offset| > maxDrift (0.25 m; big capsule correction / teleport) the foot unlocks immediately and blends out
//     with the previous update's IK deltas (no jump to the far target); no relock until that contact ends;
//   - IK target (ankle) = animated ankle + weight * offset (the foot keeps its animated orientation, so the toe lands on
//     the lock), weight = smoothstep(s), s ramps 0->1 in blendInTime (0.08 s)
//     while locked and 1->0 in blendOutTime (0.15 s) after unlock. Blend-in is positional (target = animated ankle +
//     w * offset); the blend-out is in ROTATION space: the last IK local rotation deltas of UpLeg/Leg/Foot are faded
//     (local = nlerp(identity, delta, w) * animated), so the correction follows the animated joint motion (a frozen
//     positional offset during the swing made the knee rotate up to ~55 deg per update in tests);
//   - analytic two-bone IK in model space (mm/LegIk.hpp, shared): knee placed by the law of cosines on the pole side of the hip-target
//     line, thigh and shin rotated by minimal swings. Pole = animated knee offset from that line, with a foot-forward
//     bias that fades in only for an almost straight leg (no knee flips). Reach is limited softly from 0.97 to
//     maxExtension (0.995) of the leg length, never below the animated hip-ankle distance. The foot keeps its
//     ANIMATED orientation relative to the character (model space), so heel/toe roll of the clip is preserved; only
//     UpLeg/Leg/Foot local rotations change (translations untouched).
// Non-finite input or results reset the foot state and leave the animated pose (fail safe).
#pragma once

#include <cmath>
#include <cstdint>
#include <span>
#include <string_view>
#include <vector>

#include "../BaseDatabase.hpp"
#include "Inertializer.hpp"
#include "LegIk.hpp"
#include "MMMath.hpp"
#include "PelvisPlacement.hpp"
#include "Steering.hpp"
#include "StrideWarp.hpp"

namespace utpp::mm
{
struct FootLockConfig
{
    float onThreshold = 0.5f;   // contact rises above -> lock
    float offThreshold = 0.3f;  // contact falls below -> unlock (hysteresis)
    float blendInTime = 0.08f;  // s, lock start
    float blendOutTime = 0.15f; // s, after unlock
    float maxDrift = 0.25f;     // m, locked target vs animated ankle; beyond -> immediate unlock + blend out
    // m, bound of the ankle target offset of a soft-slip lock (slip on, 0.5.9 path): the ankle target stays at most this far from
    // the animated ankle, toward the lock point; the lock point itself (and so the maxDrift unlock and the release) is unchanged.
    // The exponential slip lags the toe by about halflife / ln 2 x its speed, so a toe running away at 3-8 m/s (a start clip swinging
    // a foot still in contact, a start clip over a capsule that does not move, a fast turn) held the leg 15-17 cm off its pose while
    // the lock point already slid at 90 % of the toe's speed. Never below the slip start in effect.
    float maxSlipOffset = 0.14f;
    float maxExtension = 0.995f; // fraction of (thigh + shin) length the IK may reach
    float softExtension = 0.97f; // above this fraction the reach is limited softly towards maxExtension
    float maxDt = 0.25f;        // s, larger steps are clamped
    // Settling: while the capsule is (nearly) stationary the lock point slides back towards the animated toe at most at
    // settleSpeed, so a stance left by a stop/start mismatch does not stay bent for the whole idle.
    float settleSpeed = 0.12f;       // m/s (0 = off)
    float settleCapsuleSpeed = 0.3f; // m/s, capsule speed below which settling is active
};

// loco C1b (2026-10-13) plant / replant: in replant mode (SetReplant) a planted foot stays planted - no 0.5.9 soft slip, no settle -
// and when it must move it makes one short lifted step to the animated toe (motion foot locking: UnplantRadius 20 / 40 cm, unplant
// speed 100 / 250 cm/s, replant ratio; radii scaled down to stay under the 15 cm foot-correction guard of the loco tests). Per foot:
//   PLANTED -> STEP when |locked toe - animated toe| > radius (radiusStops while the playing clip is idle / stop: Stops profile),
//              or the IK reach was limited (hard clamp, or the target missed by > reachError in the soft reach zone) for >=
//              clampTime, or (tidy) the capsule is below tidyCapsuleSpeed, the offset above tidyRadius for tidyDelay and the other
//              foot is PLANTED;
//   STEP: the remaining offset closes at stepSpeed relative to the animated toe (the lock point also follows the toe's own world
//         motion, so a step ends within (d0 - end) / stepSpeed whatever the capsule / animation mismatch), the ankle target is
//         lifted by min(lift, liftFraction * d0) * sin(pi * progress) (d0 = offset at the step start); the step ends (PLANTED
//         again, relock where the toe is shown) when the offset is <= ratio * radius (clamp / tidy / handover steps: <= tidyRelock);
//   one foot at a time: no step starts while the other foot steps (the running step closes at stepSpeed x hurry while the other
//   foot waits for its own step or is reach-limited); contact end -> the normal release (blend out); the maxDrift teleport guard
//   (FootLockConfig) applies unchanged.
// Mode changes: replant mode is taken by a foot when it locks; a replant -> off switch while planted (stance change) hands the foot
// over to the 0.5.9 path at once when its offset is within the slip start, otherwise after one handover step to the animated toe
// (a running step completes first); an off -> replant switch takes over the planted foot at once (its offset is kept).
// Defaults (offline loco C1b sweep, 2026-10-13): the design's 12 / 14 cm radii (motion 20 / 40 cm scaled) made the crouch walk / pivot /
// turn foot-correction p95 worse than the 0.5.9 slip (10.1-10.5 vs 7.1-7.4 cm on 5 databases) and the idle-family switch reach
// 16.2 cm (> the 15 cm loco guard); 7 / 10 cm keep the p95 below the slip (6.4-6.6 cm) and every correction <= 14 cm. The Stops
// ratio 0.75 left 2.5 cm steps (many short steps at an idle switch): 0.5.
// Step speed is RELATIVE to the animated toe (deviation from the design's absolute bound stepSpeed x dt + 0.5 cm per update): the
// displayed toe moves in world at the animated toe's speed plus stepSpeed (x hurry) - offline peaks 5-6 m/s (8-10 cm per 60 Hz
// update) in crouch starts / stops, vs <= 3.9 m/s planted-toe slide with replant off; without hurry the waiting foot
// passes 15 cm. Standing replant (driver mask bit 1) is experimental: run starts / flicks reach 20-23 cm corrections.
struct FootReplantConfig
{
    float radius = 0.07f;          // m, unplant radius (Default profile)
    float radiusStops = 0.10f;     // m, unplant radius while the playing clip is idle / stop (Stops profile)
    float ratio = 0.2f;            // a radius step ends at offset <= ratio * radius
    float ratioStops = 0.5f;
    float stepSpeed = 1.0f;        // m/s, the step closes the offset at this speed relative to the animated toe
    float stepSpeedStops = 2.5f;
    float lift = 0.03f;            // m, maximum step lift of the ankle target
    float liftFraction = 0.3f;     // lift = min(lift, liftFraction * d0)
    float clampTime = 0.1f;        // s, IK reach limited (clamp or reachError) this long -> step
    float reachError = 0.01f;      // m, an IK target missed by more than this (soft reach limit) counts as clamped
    float tidyRadius = 0.04f;      // m
    float tidyDelay = 0.3f;        // s
    float tidyCapsuleSpeed = 0.3f; // m/s
    float tidyRelock = 0.005f;     // m, a tidy / handover step ends at this offset
    float hurry = 3.0f;            // step speed factor while the other foot waits for its own step or is reach-limited

    static bool Valid(const FootReplantConfig& c)
    {
        auto in = [](float v, float lo, float hi) { return std::isfinite(v) && v >= lo && v <= hi; };
        return in(c.radius, 0.02f, 0.15f) && in(c.radiusStops, 0.02f, 0.15f) && in(c.ratio, 0.0f, 0.95f) && in(c.ratioStops, 0.0f, 0.95f) &&
               in(c.stepSpeed, 0.2f, 10.0f) && in(c.stepSpeedStops, 0.2f, 10.0f) && in(c.lift, 0.0f, 0.1f) && in(c.liftFraction, 0.0f, 1.0f) &&
               in(c.clampTime, 0.0f, 1.0f) && in(c.reachError, 0.001f, 0.1f) && in(c.tidyRadius, 0.005f, 0.15f) && in(c.tidyDelay, 0.0f, 5.0f) &&
               in(c.tidyCapsuleSpeed, 0.0f, 5.0f) && in(c.tidyRelock, 0.0f, 0.05f) && c.tidyRelock < c.tidyRadius && in(c.hurry, 1.0f, 4.0f);
    }
};

// Reference plant model (opt-in, default off; FootFeedPolicy::referencePlant / FootLocker::SetPlantReference). Standing and sprint
// feet use it instead of the soft slip and the radius steps; crouch keeps its own policy.
//   - a foot plants (locks its toe in world) only when its contact exceeds `contact`; the usual release threshold still unlocks it;
//   - a planted foot unplants when its toe is more than `radius` from the animated toe, or (yaw on) when its locked world yaw is more
//     than `unplantAngle` from the animated foot yaw;
//   - an unplanted foot follows the animated toe through a critically damped spring on the offset (closed form, the same result at any
//     update rate for the same animated motion), started with the velocity that keeps the displayed foot still at the unplant moment and
//     never further from the animated toe than the radius (or the offset it unplanted at);
//   - it plants again where it is shown once the offset is within ratio x radius (and the yaw offset within `replantAngle`);
//   - yaw lock: the foot keeps (1 - twistReduction) of the difference between its locked world yaw and the animated world yaw, rotated
//     about the toe (the toe stays on its lock point). The difference is taken against the pose the locker receives, so a foot rotation
//     already applied upstream is not applied a second time.
// The radius is never larger than FootLockConfig::maxDrift (the drift unlock fires first beyond it).
#ifndef UTPP_FOOT_PLANT_REFERENCE
#define UTPP_FOOT_PLANT_REFERENCE 0 // 0 off, 1 position, 2 position and planted yaw (measurement builds)
#endif
#ifndef UTPP_FOOT_PLANT_RADIUS
#define UTPP_FOOT_PLANT_RADIUS 0.20f
#endif
#ifndef UTPP_FOOT_PLANT_RADIUS_STOPS
#define UTPP_FOOT_PLANT_RADIUS_STOPS 0.40f
#endif
#ifndef UTPP_FOOT_PLANT_TWIST_REDUCTION
#define UTPP_FOOT_PLANT_TWIST_REDUCTION 0.75f
#endif
#ifndef UTPP_FOOT_PLANT_STOPS_ONLY
#define UTPP_FOOT_PLANT_STOPS_ONLY 0 // 1: the reference model only on the idle / stop databases, 2: only on the Stop / Idle clip classes
#endif
#ifndef UTPP_FOOT_PLANT_HANDOVER_SLIP
#define UTPP_FOOT_PLANT_HANDOVER_SLIP 0 // 1: a foot planted in the model is handed to the soft slip at once when the model turns off
#endif
struct FootPlantReferenceConfig
{
    float contact = 0.99f;          // plant when the contact exceeds this
    float radius = UTPP_FOOT_PLANT_RADIUS;            // m, unplant radius (Default profile)
    float radiusStops = UTPP_FOOT_PLANT_RADIUS_STOPS; // m, unplant radius while the playing clip is idle / stop (Stops profile)
    float ratio = 0.2f;             // replant at offset <= ratio x radius
    float ratioStops = 0.75f;
    float unplantAngle = 1.04719755f; // rad (60 deg)
    float replantAngle = 0.20943951f; // rad (12 deg)
    float twistReduction = UTPP_FOOT_PLANT_TWIST_REDUCTION; // share of the planted yaw difference left to the animation
    float linearStiffness = 100.0f; // 1/s^2, unplanted offset spring (critically damped)
    float linearStiffnessStops = 250.0f;
    float angularStiffness = 450.0f;
    bool yaw = UTPP_FOOT_PLANT_REFERENCE >= 2; // planted yaw lock
    // true: a foot planted in the model when it turns off (replant off) goes to the soft slip at once, without a step to the toe
    bool handoverSlip = UTPP_FOOT_PLANT_HANDOVER_SLIP != 0;

    static bool Valid(const FootPlantReferenceConfig& c)
    {
        auto in = [](float v, float lo, float hi) { return std::isfinite(v) && v >= lo && v <= hi; };
        return in(c.contact, 0.0f, 1.0f) && in(c.radius, 0.01f, 0.5f) && in(c.radiusStops, 0.01f, 0.5f) && in(c.ratio, 0.0f, 0.95f) &&
               in(c.ratioStops, 0.0f, 0.95f) && in(c.unplantAngle, 0.01f, 3.1f) && in(c.replantAngle, 0.0f, 3.1f) &&
               c.replantAngle < c.unplantAngle && in(c.twistReduction, 0.0f, 1.0f) && in(c.linearStiffness, 1.0f, 10000.0f) &&
               in(c.linearStiffnessStops, 1.0f, 10000.0f) && in(c.angularStiffness, 1.0f, 10000.0f);
    }
};

// Standing-stop firm plant (default on; FootLocker::SetStopFirmPlant, UTPP_FOOT_STOP_FIRM_PLANT=0 builds it off). During an ordinary
// standing stop (SetStandingStopSupport) on a standing capsule, a foot whose contact has passed onThreshold locks only once the contact is
// firm (>= kStopFirmContact) or after kStopFirmMaxDelay of contact without it; until then it shows the animated foot. A lock taken at the
// first contact crossing holds the toe where the clip's foot is still landing, and since a standing stop does not settle, that offset
// would stay as the stance correction. A partial crossfade contact that never gets firm does not plant at all. Landing toe: a fresh stop
// lock whose animated toe still moves faster than kStopFirmToeSpeed carries its lock point along with that toe (the shown foot follows
// its animation, no correction builds up) until the toe slows below it, at most kStopFirmMaxDelay after the lock; the lock, its
// blend-in and the swing-contact check keep their timing. Every other path (moving capsule, no stop episode, already firm contact) is
// unchanged.
#if defined(UTPP_FLRELOCK_MUTATION) && UTPP_FLRELOCK_MUTATION == 1 // mutation 1: no relock guard
#define UTPP_FOOT_RELOCK_GUARD 0
#else
#define UTPP_FOOT_RELOCK_GUARD 1
#endif
#ifndef UTPP_FOOT_STOP_FIRM_PLANT
#define UTPP_FOOT_STOP_FIRM_PLANT 1
#endif

// Firm feet in turns and stops (option, DLL default on; FootLocker::SetFirmFeet / SetFirmHold). While the driver reports a turn or stop clip
// (SetFirmHold) or an ordinary standing stop runs, a planted foot of the soft-slip path whose contact is firm (>= kStopFirmContact) is
// latched (a new latch only on a capsule at or below `latchSpeed`: running turns keep the soft slip, their larger hold bent the knee skin):
// until that contact ends the lock point stays fixed in the world up to `limit` from the animated toe (the soft slip starts there
// instead of at the slip start, the ankle target bound and the drift unlock follow it, no settle). Two leg limits lower the hold per
// update, along the direction of the offset: the ankle target stays within the reach the IK solves without its soft limit (max(animated
// hip-ankle distance, softExtension x leg length)) and the knee is not folded beyond max(animated flexion + knee margin, the free flexion)
// (the stride warp knee limit). An offset beyond the lowered hold slides with the usual soft slip (continuous, no release). Hand-back:
// the contact end releases the foot through the rotation-space blend-out; a latched foot on a standing capsule after the turn / stop
// clips lowers its hold at `handBackSpeed` to the slip start in effect (a foot inside the hold stays until the hold reaches it); the
// latch ends once the foot is back there. Defaults from the offline replay of the recorded sessions (both bodies): limit 0.30 (0.35 put
// the correction past 35 cm), hand-back 0.03 m/s (0.12 doubled the idle slide), latch at <= 2 m/s (keeps the knee skin at its off
// values). Off = the previous paths bit for bit.
// Turn in place pin: a latch that runs while a turn-in-place clip plays (SetFirmTurnInPlace; the standing turn clips put the whole
// turn into the root yaw and carry no root translation, so their planted foot sweeps around the root by up to ~30 cm in the drawn
// pose) may fold the knee up to `turnKneeMargin` above the animated flexion instead of `kneeMargin`, so the pivot foot stays where it
// planted while the other foot steps. The reach limit is unchanged. The larger margin stays with that latch while the capsule stands
// after the clip (a hold carried into the idle is handed back at handBackSpeed, not dropped at the clip end); a capsule that starts to
// move ends it. turnKneeMargin <= kneeMargin = the previous paths bit for bit.
#ifndef UTPP_FIRM_TURN_KNEE_MARGIN
#define UTPP_FIRM_TURN_KNEE_MARGIN 0.17453293f // 10 deg (offline replay sweep 5-30 deg: 10 is the smallest that pins every recorded aimed turn on both bodies)
#endif
struct FirmFeetConfig
{
    static constexpr float kLimitMax = 0.35f;
    float limit = 0.30f;         // m, largest held offset of a latched foot (<= kLimitMax); like strafeLimit in the length unit of the pose
    float driftMargin = 0.08f;   // m, drift unlock of a latched foot at max(maxDrift, hold + this)
    float handBackSpeed = 0.03f; // m/s, how fast a latched foot on a standing capsule outside the turn / stop clips lowers its hold
    float kneeMargin = 0.0052360f; // rad, knee fold bound: added flexion above the animated one (stridewarp::kKneeMargin)
    float kneeFree = 1.0472f;      // rad, knee fold bound: flexion up to which the hold is not limited (stridewarp::kKneeFreeFlexion)
    float turnKneeMargin = UTPP_FIRM_TURN_KNEE_MARGIN; // rad, knee fold margin of a latch in a turn-in-place clip (turn in place pin)
    // m/s, release of a latched foot: its blend-out takes at least the shown offset / this (never shorter than blendOutTime), so a large
    // hold fades over the swing instead of within the usual 0.15 s
    float releaseSpeed = 1.0f;
    float latchSpeed = 2.0f;   // m/s, a new latch needs a capsule at or below this (walking pace; running turns keep the soft slip)
    // m/s, the latch capsule speed while an aimed strafe pivot plays (SetFirmStrafe; never below latchSpeed). Aimed strafe taps reverse
    // the capsule at a jog (2.5 - 4 m/s): with latchSpeed the planted foot of the pivot kept the soft slip and slid 15 - 25 cm per
    // tap at its 14 cm bound. 0 = latchSpeed.
    float strafeLatchSpeed = 4.5f;
    // m, largest held offset of a latch taken while an aimed strafe pivot plays (<= limit). With `limit` the taps held a foot up to
    // 30 cm from its pose; 0.15 let the taps slide more again (Male rifle tap tail slide above the base), 0.2 kept the slide gain.
    float strafeLimit = 0.20f;
    // aimed strafing: a latched foot whose contact fades below onThreshold (a stop or pivot clip moving that foot to its next stance
    // while the contact hysteresis still holds the lock) lowers its hold at releaseSpeed instead of holding up to `limit`. Without it the
    // stops after aimed strafe taps held a stepping foot 18 - 23 cm from its pose with no slide gain. false = off.
    bool strafeFade = true;
    static bool Valid(const FirmFeetConfig& c)
    {
        auto in = [](float v, float lo, float hi) { return std::isfinite(v) && v >= lo && v <= hi; };
        return in(c.limit, 0.01f, kLimitMax) && in(c.driftMargin, 0.01f, 0.5f) && in(c.handBackSpeed, 0.01f, 10.0f) &&
               in(c.kneeMargin, 0.0f, 1.0f) && in(c.kneeFree, 0.0f, 3.1f) && in(c.releaseSpeed, 0.1f, 100.0f) &&
               in(c.latchSpeed, 0.0f, 100.0f) && in(c.turnKneeMargin, 0.0f, 1.0f) && in(c.strafeLatchSpeed, 0.0f, 100.0f) &&
               in(c.strafeLimit, 0.01f, kLimitMax);
    }
};

// Planted foot yaw lock (option, off in a fresh FootLocker, on by default in the host: CET mm.footYawLock; FootLocker::SetYawLock /
// FootFeedPolicy::yawLock). On a lock of the soft-slip path (the position handling is unchanged: soft slip, firm feet, settle, drift
// unlock) the foot keeps the world yaw it had when it locked, turned about its lock point (the toe), instead of following the animated
// foot yaw:
//   - planted: the foot is shown at (1 - twistReduction) x (locked yaw - animated yaw) from the animated yaw;
//   - more than unplantAngle between them: the yaw unplants and follows the animated yaw through a critically damped spring
//     (angularStiffness), started from the shown yaw and its rate, so the foot leaves its plant without a step;
//   - the spring within replantAngle: the yaw plants again where it is shown;
//   - the applied yaw is bounded so that the ankle correction (shown toe offset + the ankle turned about the toe) stays within
//     maxCorrection, or within the correction without the yaw where that is larger (a planted yaw beyond the bound slides with it).
// The difference is taken against the pose the locker receives (a foot turned upstream is not turned twice). Crouch contact policy,
// replant and reference plant locks keep their own handling. Off = the previous paths bit for bit.
struct FootYawLockConfig
{
    float unplantAngle = 1.04719755f; // rad (60 deg)
    float replantAngle = 0.20943951f; // rad (12 deg)
    float angularStiffness = 450.0f;  // 1/s^2, unplanted yaw spring (critically damped)
    float twistReduction = 0.0f;      // share of the planted yaw difference left to the animation (0 = the world yaw is held)
    float maxCorrection = 0.14f;      // m, bound of the ankle correction the yaw may lead to
    static bool Valid(const FootYawLockConfig& c)
    {
        auto in = [](float v, float lo, float hi) { return std::isfinite(v) && v >= lo && v <= hi; };
        return in(c.unplantAngle, 0.01f, 3.1f) && in(c.replantAngle, 0.0f, 3.1f) && c.replantAngle < c.unplantAngle &&
               in(c.angularStiffness, 1.0f, 10000.0f) && in(c.twistReduction, 0.0f, 0.99f) && in(c.maxCorrection, 0.0f, 0.35f);
    }
};

// Planted yaw bounds in stop clips with the knee-over-foot option (FootLocker::SetYawStopDrag): the extra ankle correction (m)
// the yaw may add and the largest held yaw (rad).
inline constexpr float kYawStopDragExtra = 0.02f;
inline constexpr float kYawStopMaxAngle = 0.10471976f; // 6 deg
// Settle of a planted yaw while V stands in the idle clip (FootLocker::SetYawSettle): the held yaw turns back to the animated foot at up to
// kYawSettleRate (the heel moves about as fast as a settling toe), reached and left at kYawSettleAccel and eased out over the last
// degrees at kYawSettleEase. It waits while the animated foot turns in the world (the body is turning over the planted foot).
inline constexpr float kYawSettleRate = 0.6f;   // rad/s
inline constexpr float kYawSettleAccel = 3.0f;  // rad/s^2
inline constexpr float kYawSettleEase = 4.0f;   // 1/s
inline constexpr float kYawSettleTurnRate = 0.1f; // rad/s, animated foot world yaw rate above which the settle waits
// A held yaw whose planted foot leaves the yaw lock (another foot model takes the standing foot over, the option is switched off) turns
// back at most at kYawHandOverRate, eased out at kYawHandOverEase, instead of in one update.
inline constexpr float kYawHandOverRate = 4.0f; // rad/s
inline constexpr float kYawHandOverEase = 8.0f; // 1/s

// Critically damped spring towards 0, exact for any step (x: value, v: its rate, w = sqrt(stiffness)).
inline void SpringCritical(float& aX, float& aV, float aOmega, float aDt)
{
    const float e = std::exp(-aOmega * aDt);
    const float j = aV + aOmega * aX;
    aX = (aX + j * aDt) * e;
    aV = (aV - aOmega * j * aDt) * e;
}

struct FootLockFootDiag
{
    bool contact = false;    // hysteresis state
    bool locked = false;
    bool clamped = false;    // IK target out of reach this update
    float weight = 0.0f;     // applied IK weight (smoothstep)
    float offset = 0.0f;     // m, |locked toe - animated toe| while locked (0 otherwise)
    float correction = 0.0f; // m, |final ankle - animated ankle| this update
    float error = 0.0f;      // m, |final ankle - IK target| this update
    float contactIn = 0.0f;  // loco C0: contact input of this update (sampled CONT, before the hysteresis)
    bool replant = false;    // loco C1b: locked in replant mode
    bool stepping = false;   // loco C1b: replant step in progress after this update (phase S)
    bool stepped = false;    // loco C1b: a step moved the lock point this update (also its last update)
    bool hurried = false;    // loco C1b: that step closed at stepSpeed x hurry (the other foot waits)
    float lift = 0.0f;       // loco C1b: m, step lift applied to the ankle target this update (before the IK weight)
    bool stopReleased = false; // loco-stop-knees: a standing-stop swing contact released this lock this update
    bool plantRef = false;     // reference plant model: this lock runs in it
    bool unplanted = false;    // reference plant model: the foot follows the animated toe through the spring (planted otherwise)
    float yawOffset = 0.0f;    // rad, reference plant model: yaw applied to the foot this update (before the IK weight)
    float yawLockOffset = 0.0f; // rad, yaw lock: yaw applied to the foot this update (before the IK weight)
    bool yawLockFree = false;   // yaw lock: the yaw follows the animated yaw through its spring (planted otherwise)
    bool firm = false;         // firm feet: this lock is latched after this update
    float firmHold = 0.0f;     // m, firm feet: offset held this update (latched hold after the leg limits; 0 when not latched)
    bool firmLegBound = false; // firm feet: a leg limit lowered the hold below the latched hold this update
};

// loco C0 (diagnostics only): foot events - drift unlocks and (loco C1b) replant steps by trigger. The driver writes one
// "UTPP MMTRACE footstep" line per new event (sequence numbers keep counting across Reset).
enum FootEventReason : uint8_t
{
    kFootEventNone = 0,
    kFootEventDrift = 1,    // |locked toe - animated toe| > maxDrift: unlocked, blends out, no relock until the contact ends
    kFootEventRadius = 2,   // loco C1b: step, offset beyond the unplant radius
    kFootEventClamp = 3,    // loco C1b: step, IK reach clamped for clampTime
    kFootEventTidy = 4,     // loco C1b: step, standing capsule with a small lasting offset
    kFootEventHandover = 5, // loco C1b: step, replant switched off while planted with an offset beyond the slip start
    kFootEventCount = 6,
};
inline const char* FootEventReasonName(uint8_t aReason)
{
    switch (aReason)
    {
    case kFootEventDrift: return "drift";
    case kFootEventRadius: return "radius";
    case kFootEventClamp: return "clamp";
    case kFootEventTidy: return "tidy";
    case kFootEventHandover: return "handover";
    default: return "none";
    }
}
struct FootLockEvent
{
    uint64_t seq = 0;   // 0 = none since Init / Reset; otherwise increasing over the FootLocker's lifetime
    uint8_t reason = kFootEventNone;
    float dist = 0.0f;  // m, horizontal offset of the lock from the animated toe when the event fired
};

struct FootLockDiagnostics
{
    FootLockFootDiag foot[2];
    uint64_t updates = 0;
    uint64_t locks = 0;
    uint64_t relocks = 0;      // lock started while still blending out
    uint64_t relockSkips = 0;  // relock guard: relocks skipped because the fading toe was beyond maxDrift
    uint64_t driftUnlocks = 0; // maxDrift exceeded
    uint64_t clamps = 0;       // updates with an unreachable target (per foot)
    uint64_t nonFiniteResets = 0;
    uint64_t settles = 0; // locked-foot updates with settling applied
    uint64_t slips = 0;   // 0.5.9: locked-foot updates with the soft slip applied
    uint64_t slipBounds = 0; // locked-foot updates whose soft-slip offset was bounded by FootLockConfig::maxSlipOffset
    float maxCorrection = 0.0f; // m, since Init/Reset
    // loco C0 (diagnostics only): per-foot counters (index kLeft / kRight; the sums equal the totals above) and last events
    uint64_t footSlips[2] = {0, 0};        // locked-foot updates with the soft slip applied
    uint64_t footDriftUnlocks[2] = {0, 0}; // maxDrift unlocks
    uint64_t footSteps[2] = {0, 0};        // replant steps started (loco C1b)
    FootLockEvent lastEvent[2];
    // loco C1b (replant mode only)
    uint64_t stepReasons[kFootEventCount] = {}; // steps started per trigger (radius / clamp / tidy / handover)
    uint64_t stepUpdates = 0;                   // foot updates in a step
    uint64_t handovers = 0;                     // feet handed over to the 0.5.9 path (replant switched off while planted)
    uint64_t simultaneousSteps = 0;             // updates with both feet stepping (one foot at a time: stays 0)
    uint64_t plantUnplants = 0;                 // reference plant model: planted -> unplanted (radius / angle / reach)
    uint64_t plantReplants = 0;                 // reference plant model: unplanted -> planted
    uint64_t plantBounds = 0;                   // reference plant model: updates with the unplanted offset held at the radius
    uint64_t plantTakeovers = 0;                // reference plant model: feet locked outside it taken over while planted
    float maxLift = 0.0f;                       // m, highest step lift since Init / Reset
    uint64_t blendOutLifts = 0;                 // foot updates where the blend-out sink bound lifted the ankle (loco-fix 2026-11-09)
    uint64_t stopSwingReleases = 0;             // standing-stop locks released as a swing contact (loco-stop-knees 2026-11-09)
    uint64_t stopLandFollows = 0;               // standing-stop lock point updates moved with a landing toe (FootLocker::kStopFirmToeSpeed)
    uint64_t stopFirmWaits = 0;                 // standing-stop firm plant: foot updates whose lock waited for a firm contact
    // firm feet (SetFirmFeet; zero while it is off)
    uint64_t firmLatches = 0;                   // locks latched
    uint64_t firmUpdates = 0;                   // locked-foot updates with a latched hold
    uint64_t firmLegBounds = 0;                 // ... of them with the hold lowered by a leg limit
    uint64_t firmHandBacks = 0;                 // latches ended by the hand-back on a standing capsule
    uint64_t firmStrafeLatches = 0;             // ... latched in an aimed strafe pivot (SetFirmStrafe: strafeLatchSpeed / strafeLimit)
    uint64_t firmStrafeFades = 0;               // latches ended by the aimed strafing fade (SetFirmStrafeFade, strafeFade)
    // yaw lock (SetYawLock; zero while it is off)
    uint64_t yawLockUpdates = 0;                // locked-foot updates of the yaw lock
    uint64_t yawLockUnplants = 0;               // planted -> following (angle)
    uint64_t yawLockReplants = 0;               // following -> planted
    uint64_t yawLockBounds = 0;                 // updates with the applied yaw held at the correction bound
    // pelvis stage (SetPelvisPlacement; zero / 0 while it is off)
    math::Vec3 pelvisOffset{};                  // m, pelvis offset applied this update (model space)
    math::Vec3 pelvisTarget{};                  // m, its unfiltered target this update
    uint64_t pelvisSolves = 0;                  // updates with a non-zero pelvis offset (legs solved again from the moved pelvis)
};

class FootLocker
{
public:
    static constexpr int kLeft = 0;
    static constexpr int kRight = 1;
    // Relock guard (FootLocker::UpdateFoot): false = a relock beyond maxDrift drift-unlocks at once and restarts the fade (mutation 1)
    static constexpr bool kRelockGuard = UTPP_FOOT_RELOCK_GUARD != 0;
    static constexpr float kBlendOutSinkMax = 0.03f; // m, the rotation-space blend-out may lower an ankle this far below the animated one
    // m, standing stop: a lock still blending in whose animated toe moves this far relative to the planted other foot's animated toe is a
    // swing contact and is released (loco-stop-knees 2026-11-09, see UpdateFoot)
    static constexpr float kStopSwingMax = 0.05f;
    // standing-stop firm plant (SetStopFirmPlant): contact a stop lock waits for, and the longest wait (s of contact above onThreshold)
    static constexpr float kStopFirmContact = 0.90f;
    static constexpr float kStopFirmMaxDelay = 0.10f;
    // m/s, standing-stop firm plant: a fresh stop lock follows its animated toe while that toe still moves faster than this (landing)
    static constexpr float kStopFirmToeSpeed = 0.10f;
    // firm feet hand-back: the latch ends when the foot is within this of the slip start, at the latest this long after its hold got there
    static constexpr float kFirmHandOverExcess = 0.0005f; // m
    static constexpr float kFirmHandOverTime = 0.25f;     // s

    // Finds LeftUpLeg/LeftLeg/LeftFoot and RightUpLeg/RightLeg/RightFoot, verifies the parent chain and allocates the
    // output buffer. Returns false (pass-through, Ready() == false) on failure.
    // aDb: any database type with Loaded / NumBones / BoneParent / BoneName (v1 Database, offline v2 MotionDatabase: same topology).
    template <class Db>
    bool Init(const Db& aDb, const FootLockConfig& aCfg = {})
    {
        m_ok = false;
        if (!aDb.Loaded() || !ValidConfig(aCfg))
            return false;
        static constexpr std::string_view kToeNames[2] = {"LeftToeBase", "RightToeBase"};
        static constexpr std::string_view kNames[2][3] = {{"LeftUpLeg", "LeftLeg", "LeftFoot"},
                                                          {"RightUpLeg", "RightLeg", "RightFoot"}};
        const uint32_t nb = aDb.NumBones();
        m_parents.assign(nb, -1);
        for (uint32_t b = 0; b < nb; ++b)
        {
            const int32_t p = aDb.BoneParent(b);
            if (p >= static_cast<int32_t>(b))
                return false; // parents must precede children
            m_parents[b] = p;
        }
        for (int s = 0; s < 2; ++s)
        {
            for (int k = 0; k < 3; ++k)
            {
                m_chain[s][k] = -1;
                for (uint32_t b = 0; b < nb; ++b)
                    if (aDb.BoneName(b) == kNames[s][k])
                        m_chain[s][k] = static_cast<int32_t>(b);
                if (m_chain[s][k] < 0)
                    return false;
            }
            if (m_parents[size_t(m_chain[s][1])] != m_chain[s][0] || m_parents[size_t(m_chain[s][2])] != m_chain[s][1] ||
                m_parents[size_t(m_chain[s][0])] < 0)
                return false;
            // ancestors of UpLeg (root first)
            int32_t tmp[kMaxDepth];
            int32_t n = 0;
            for (int32_t b = m_parents[size_t(m_chain[s][0])]; b >= 0; b = m_parents[size_t(b)])
            {
                if (n >= kMaxDepth)
                    return false;
                tmp[n++] = b;
            }
            m_pathLen[s] = n;
            for (int32_t i = 0; i < n; ++i)
                m_path[s][i] = tmp[n - 1 - i];
            // lock point: toe below the foot (path foot -> toe, foot exclusive); absent -> ankle
            m_toePathLen[s] = 0;
            int32_t toe = -1;
            for (uint32_t b = 0; b < nb; ++b)
                if (aDb.BoneName(b) == kToeNames[s])
                    toe = static_cast<int32_t>(b);
            n = 0;
            bool below = false;
            for (int32_t b = toe; b >= 0 && n < kMaxDepth; b = m_parents[size_t(b)])
            {
                if (b == m_chain[s][2])
                {
                    below = true;
                    break;
                }
                tmp[n++] = b;
            }
            if (below)
            {
                m_toePathLen[s] = n;
                for (int32_t i = 0; i < n; ++i)
                    m_toePath[s][i] = tmp[n - 1 - i];
            }
        }
        m_cfg = aCfg;
        m_nb = nb;
        m_out.assign(nb, BoneTransform{});
        m_ok = true;
        Reset();
        return true;
    }

    bool Ready() const { return m_ok; }
    void SetEnabled(bool aOn) { m_enabled = aOn; }
    bool Enabled() const { return m_enabled; }
    const FootLockConfig& Config() const { return m_cfg; }
    // 0.5.9 soft lock (UTPPSetMMOffsetCatchup): while locked, the part of |locked toe - animated toe| above aStart decays with
    // aHalflife (the lock point slides towards the animated toe), so a capsule / offset catch-up mismatch releases the foot
    // gradually instead of stretching the leg to maxDrift and snapping. aStart <= 0 = off (0.5.8).
    void SetSlip(float aStart, float aHalflife)
    {
        m_slipStart = (std::isfinite(aStart) && aStart > 0.0f) ? aStart : 0.0f;
        m_slipHalflife = (std::isfinite(aHalflife) && aHalflife > 0.005f) ? aHalflife : 0.04f;
        m_slipRampGoal = -1.0f; // a SetSlipRamp lowering in progress ends
    }
    // Per-state slip start (2026-11-06, FootSlipProfile): the soft slip start follows aTarget - raised at once (a larger offset is
    // simply allowed), lowered at most aDownRate m/s (a foot that is further off than the lowered start would otherwise decay its excess
    // with the fast half-life = a visible quick slide at a clip class change). aTarget <= 0 = slip off (as SetSlip(0, ..)).
    void SetSlipRamp(float aTarget, float aHalflife, float aDownRate)
    {
        const float t = (std::isfinite(aTarget) && aTarget > 0.0f) ? aTarget : 0.0f;
        m_slipHalflife = (std::isfinite(aHalflife) && aHalflife > 0.005f) ? aHalflife : 0.04f;
        m_slipDownRate = (std::isfinite(aDownRate) && aDownRate > 0.0f) ? aDownRate : 0.0f;
        if (t <= 0.0f || m_slipStart <= 0.0f || t >= m_slipStart || !(m_slipDownRate > 0.0f))
            m_slipRampGoal = -1.0f, m_slipStart = t;
        else
            m_slipRampGoal = t; // lowering: eased in Update (m_slipStart > goal)
    }
    // Only the bounded cancelled-start transition requests this. Capture an
    // already established support; never plant a new foot or retain a swing.
    // All drift/reach/contact guards still apply. The other foot keeps its
    // authored motion and the normal release path.
    void SetSupportHold(int aSide)
    {
        const int side = aSide == kLeft || aSide == kRight ? aSide : -1;
        if (side != m_supportHoldSide)
        {
            m_supportHoldSide = side;
            m_supportHoldEligible = side >= 0 && m_foot[side].locked &&
                                    m_foot[side].contact && m_foot[side].s >= 0.999f;
        }
    }
    // Ordinary standing stop only; a plain idle may continue an existing stop
    // episode, never start one. The driver clears this on movement, air, stance,
    // turns or ownership/gate changes. This does not acquire or prolong contacts.
    void SetStandingStopSupport(bool aStop, bool aIdle)
    {
        m_standingStopSupport = aStop || (aIdle && m_standingStopSupport);
    }
    // Standing-stop firm plant (see UTPP_FOOT_STOP_FIRM_PLANT). Off = the previous lock onset bit for bit.
    void SetStopFirmPlant(bool aOn) { m_stopFirmPlant = aOn; }
    bool StopFirmPlant() const { return m_stopFirmPlant; }
    // Firm feet in turns and stops (see FirmFeetConfig). Off (default) = the previous paths bit for bit; switching it off drops every
    // latch at once (the soft slip then takes the offset as it does after a slip start lowered by SetSlipRamp).
    void SetFirmFeet(bool aOn)
    {
        m_firmOn = aOn;
        if (!aOn)
            for (Foot& f : m_foot)
                f.firm = false;
    }
    bool FirmFeet() const { return m_firmOn; }
    // Per update from the driver: a turn / pivot / reface / turn in place or stop clip plays on ground locomotion (an ordinary standing
    // stop, SetStandingStopSupport, latches as well).
    void SetFirmHold(bool aHold) { m_firmHold = aHold; }
    // Per update from the driver: the firm hold of this update comes from a turn-in-place clip (turn in place pin, see FirmFeetConfig).
    void SetFirmTurnInPlace(bool aOn) { m_firmTurn = aOn; }
    // firm feet: an aimed strafe pivot plays this update (FirmFeetConfig::strafeLatchSpeed applies to a new latch)
    void SetFirmStrafe(bool aOn) { m_firmStrafe = aOn; }
    // firm feet: aimed strafing this update: a latched foot whose contact has fallen below onThreshold lowers its hold at releaseSpeed
    // from the shown offset to the slip start and the latch ends there (FirmFeetConfig::strafeFade)
    void SetFirmStrafeFade(bool aOn) { m_firmStrafeFade = aOn; }
    // False = invalid (FirmFeetConfig::Valid), previous kept. Applies from the next update.
    bool SetFirmFeetConfig(const FirmFeetConfig& aCfg)
    {
        if (!FirmFeetConfig::Valid(aCfg))
            return false;
        m_fcfg = aCfg;
        return true;
    }
    const FirmFeetConfig& FirmFeetConfiguration() const { return m_fcfg; }
    // loco C1b plant / replant (see FootReplantConfig): replant mode for the next updates (the driver sets it per feed from the
    // stance and the UTPPSetMMFootReplant mask) and the Stops profile (playing clip idle / stop). Off (default) = the 0.5.9 path,
    // bit for bit, for every foot not in a replant step / handover.
    void SetReplant(bool aOn, bool aStops)
    {
        m_replantOn = aOn;
        m_replantStops = aStops;
    }
    bool ReplantOn() const { return m_replantOn; }
    // V2 grounded crouch only. Authored contacts/heel roll own the step; a
    // capsule/animation mismatch may yield the planar lock smoothly, but must
    // not add repeated radius sine hops during the same support phase.
    void SetCrouchContactPolicy(bool aOn) { m_crouchContactPolicy = aOn; }
    // batch 2 knee fix (UTPPSetMMKneeFix bit 2): pole carried from the animated hip-ankle axis in the two-bone solve (see
    // legik::SolveTwoBone aPoleCarry). Off (default) = the loco batch 1 solve bit for bit.
    void SetPoleCarry(bool aOn) { m_poleCarry = aOn; }
    // False = invalid (FootReplantConfig::Valid), previous kept. Applies from the next step on.
    bool SetReplantConfig(const FootReplantConfig& aCfg)
    {
        if (!FootReplantConfig::Valid(aCfg))
            return false;
        m_rcfg = aCfg;
        return true;
    }
    const FootReplantConfig& ReplantConfig() const { return m_rcfg; }
    // Reference plant model (FootPlantReferenceConfig) for the feet that lock while it is on; the driver sets it per feed with the
    // replant mode (ApplyFootFeedPolicy). Off (default) = the previous paths bit for bit.
    // planted foot yaw lock (FootYawLockConfig); switched off, a yaw still held by a planted foot eases out (kYawHandOverRate)
    void SetYawLock(bool aOn) { m_yawLockOn = aOn; }
    bool YawLock() const { return m_yawLockOn; }
    // Settle of the planted yaw on a standing capsule (kYawSettleRate; FootFeedPolicy: the standing idle clip). Off (default) = the yaw is
    // held for as long as the foot stays planted, bit for bit.
    void SetYawSettle(bool aOn) { m_yawSettle = aOn; }
    bool YawSettle() const { return m_yawSettle; }
    bool SetYawLockConfig(const FootYawLockConfig& aCfg)
    {
        if (!FootYawLockConfig::Valid(aCfg))
            return false;
        m_ycfg = aCfg;
        return true;
    }
    const FootYawLockConfig& YawLockConfig() const { return m_ycfg; }
    // Yaw lock drag bound in stops (host option mm.kneeOverFoot; FootFeedPolicy::yawStopDrag): while it is >= 0 the planted yaw may
    // move the ankle at most this far (m) beyond the correction without the yaw (the shown toe offset); a held yaw beyond it slides
    // with the bound, so a foot the stop clip pivots on the ground follows the pivot instead of dragging the ankle about the
    // toe (measured on the female run stop: 27 deg held, the ankle dragged 6.3 cm against 1.2 cm without the yaw). The bound tightens
    // from FootYawLockConfig::maxCorrection at kYawDragTightenRate (no snap of a yaw already held when a stop clip starts) and returns at
    // once. < 0 (default) = FootYawLockConfig::maxCorrection only, bit for bit.
    // aMaxAngle: the held yaw itself is bounded the same way (rad; tightens at kYawAngleTightenRate).
    void SetYawStopDrag(float aExtra, float aMaxAngle = 1.0e9f)
    {
        m_yawStopDrag = std::isfinite(aExtra) ? aExtra : -1.0f;
        m_yawStopAngle = std::isfinite(aMaxAngle) && aMaxAngle >= 0.0f ? aMaxAngle : 1.0e9f;
    }
    float YawStopDrag() const { return m_yawStopDrag; }
    static constexpr float kYawDragTightenRate = 0.25f; // m/s
    static constexpr float kYawAngleTightenRate = 1.0471976f; // rad/s (60 deg/s)

    void SetPlantReference(bool aOn) { m_plantRef = aOn; }
    bool PlantReferenceOn() const { return m_plantRef; }
    // False = invalid (FootPlantReferenceConfig::Valid), previous kept.
    bool SetPlantReferenceConfig(const FootPlantReferenceConfig& aCfg)
    {
        if (!FootPlantReferenceConfig::Valid(aCfg))
            return false;
        m_pcfg = aCfg;
        return true;
    }
    const FootPlantReferenceConfig& PlantReferenceConfig() const { return m_pcfg; }

    // Pelvis stage (PelvisPlacement.hpp): after both feet are solved, the pelvis moves so that every ankle target is reachable and
    // both legs are solved again from the moved pelvis (a locked foot to its target, a free foot to the ankle of the foot pass, each
    // foot keeping its model-space rotation). Off (default) = no pelvis stage, bit for bit. aAllowed (per update): false -> the
    // offset springs back to zero (air, vehicle, scripted scenes, traversal).
    void SetPelvisPlacement(bool aOn, const PelvisPlacementConfig& aCfg = {})
    {
        if (aOn != m_pelvisOn)
            m_pelvis.Reset();
        m_pelvisOn = aOn;
        m_pelvis.SetConfig(aCfg);
    }
    void SetPelvisAllowed(bool aAllowed) { m_pelvisAllowed = aAllowed; }
    bool PelvisPlacementOn() const { return m_pelvisOn; }
    void ResetPelvis() { m_pelvis.Reset(); }

    // Instant reset (no blend): both feet unlocked, character transform at the origin, statistics cleared.
    void Reset()
    {
        m_pelvis.Reset();
        m_supportHoldSide = -1;
        m_supportHoldEligible = false;
        m_standingStopSupport = false;
        for (Foot& f : m_foot)
            f = Foot{};
        m_charX = m_charY = m_charYaw = 0.0f;
        m_capsuleSpeed = 0.0f;
        m_diag = FootLockDiagnostics{};
    }

    // aDt real seconds; aVelX/aVelY capsule world velocity (m/s); aYaw player yaw (rad); contacts in [0,1];
    // aIn = matcher output (NumBones entries). Output() receives the corrected pose.
    void Update(float aDt, float aVelX, float aVelY, float aYaw, float aContactL, float aContactR,
                std::span<const BoneTransform> aIn)
    {
        if (!m_ok || aIn.size() != m_nb)
            return;
        for (uint32_t b = 0; b < m_nb; ++b)
            m_out[b] = aIn[b];
        ++m_diag.updates;
        float dt = (std::isfinite(aDt) && aDt > 0.0f) ? aDt : 0.0f;
        dt = std::fmin(dt, m_cfg.maxDt);
        if (m_slipRampGoal >= 0.0f) // lowering slip start (SetSlipRamp)
        {
            m_slipStart = std::fmax(m_slipRampGoal, m_slipStart - m_slipDownRate * dt);
            if (m_slipStart <= m_slipRampGoal)
                m_slipRampGoal = -1.0f;
        }
        const float vx = std::isfinite(aVelX) ? aVelX : 0.0f;
        const float vy = std::isfinite(aVelY) ? aVelY : 0.0f;
        m_capsuleSpeed = std::sqrt(vx * vx + vy * vy);
        m_charX += vx * dt;
        m_charY += vy * dt;
        if (std::isfinite(aYaw))
            m_charYaw = math::WrapAngle(aYaw);
        if (!std::isfinite(m_charX) || !std::isfinite(m_charY) || std::fabs(m_charX) > 1e6f || std::fabs(m_charY) > 1e6f)
        {
            m_charX = m_charY = 0.0f; // also re-centres (precision); locks dropped
            ResetFeet();
            ++m_diag.nonFiniteResets;
        }
        m_cos = std::cos(m_charYaw);
        m_sin = std::sin(m_charYaw);
        // animated lock points (toes) of both feet before any correction: the standing-stop swing-contact check of a foot compares its
        // own toe with the other foot's animated toe (loco-stop-knees 2026-11-09)
        for (int s = 0; s < 2; ++s)
            m_animToe[s] = ModelSpace(m_out, LockBone(s)).p;
        const float contacts[2] = {aContactL, aContactR};
        for (int s = 0; s < 2; ++s)
            UpdateFoot(s, dt, std::isfinite(contacts[s]) ? contacts[s] : 0.0f);
        if (m_pelvisOn)
            ApplyPelvis(dt, aIn);
        if (m_diag.foot[0].stepped && m_diag.foot[1].stepped) // loco C1b invariant (one foot at a time, also within an update)
            ++m_diag.simultaneousSteps;
    }

    std::span<const BoneTransform> Output() const { return m_out; }
    const FootLockDiagnostics& Diagnostics() const { return m_diag; }
    // Bone whose position is locked (toe, or the foot if the database has no toe below the foot).
    int32_t LockBone(int aSide) const
    {
        return m_toePathLen[aSide & 1] > 0 ? m_toePath[aSide & 1][m_toePathLen[aSide & 1] - 1] : m_chain[aSide & 1][2];
    }
    int32_t ChainBone(int aSide, int aLink) const { return m_chain[aSide & 1][aLink < 0 ? 0 : (aLink > 2 ? 2 : aLink)]; }
    std::span<const int32_t> Parents() const { return m_parents; }

    // Contact value of the played frame, interpolated towards the next frame of the same clip.
    static float SampleContact(const Database& aDb, int32_t aFrame, float aAlpha, int aSide)
    {
        if (aFrame < 0 || static_cast<uint32_t>(aFrame) >= aDb.NumFrames())
            return 0.0f;
        const uint32_t f0 = static_cast<uint32_t>(aFrame);
        const uint32_t f1 = (f0 + 1 < aDb.NumFrames() && aDb.ClipOfFrame(f0 + 1) == aDb.ClipOfFrame(f0)) ? f0 + 1 : f0;
        const float a = (std::isfinite(aAlpha) ? std::fmin(std::fmax(aAlpha, 0.0f), 1.0f) : 0.0f);
        const float c0 = aDb.Contacts(f0)[size_t(aSide & 1)];
        const float c1 = aDb.Contacts(f1)[size_t(aSide & 1)];
        return c0 + (c1 - c0) * a;
    }

    // Model-space (character frame) transform of bone aBone in aPose (walks the parent chain; tests / tools).
    BoneTransform ModelSpace(std::span<const BoneTransform> aPose, int32_t aBone) const
    {
        int32_t path[kMaxDepth * 2];
        int32_t n = 0;
        for (int32_t b = aBone; b >= 0 && n < kMaxDepth * 2; b = m_parents[size_t(b)])
            path[n++] = b;
        BoneTransform g{};
        for (int32_t i = n - 1; i >= 0; --i)
            g = Mul(g, aPose[size_t(path[i])]);
        return g;
    }

    void CharacterToWorld(math::Vec3 aP, float& aX, float& aY) const
    {
        aX = m_charX + m_cos * aP.x - m_sin * aP.y;
        aY = m_charY + m_sin * aP.x + m_cos * aP.y;
    }

private:
    static constexpr int32_t kMaxDepth = 32;

    struct Foot
    {
        bool contact = false;
        bool locked = false;
        bool suppressed = false;  // drift unlock: no relock until the contact ends
        float firmWait = 0.0f;    // s, standing-stop firm plant: contact above onThreshold without a lock yet
        float landFollow = -1.0f; // s since a standing-stop lock whose lock point follows its landing toe; < 0 = not following
        float s = 0.0f;           // linear blend parameter
        float releaseWeight = 1.0f; // weight already baked into delta by the last positional solve
        math::Quat delta[3];      // last IK local rotation deltas (UpLeg, Leg, Foot): local = delta * animated
        float lockX = 0.0f, lockY = 0.0f; // world
        math::Vec3 offset{};      // character frame, target - animated ankle (z = 0)
        float targetScale = 1.0f; // this update: the ankle target takes offset x this (< 1 = soft-slip bound, FootLockConfig::maxSlipOffset)
        // loco C1b plant / replant (only while locked)
        bool replant = false;     // this lock runs in replant mode
        bool stepping = false;    // replant step in progress
        float stepD0 = 0.0f;      // m, offset at the step start
        float stepRem = 0.0f;     // m, offset left after the last advance (closes at stepSpeed)
        float stepEnd = 0.0f;     // m, the step ends at this offset
        float stepSpeed = 0.0f;   // m/s
        float lift = 0.0f;        // m, current ankle-target lift
        float tidyTime = 0.0f;    // s the tidy condition holds
        float clampTime = 0.0f;   // s the IK reach has been clamped in a row
        bool waiting = false;     // a radius / clamp step is held back while the other foot steps
        bool crouchContact = false; // retained through a smooth policy handover
        bool crouchTidy = false;
        math::Vec3 crouchVelocity{}; // planar WORLD velocity of the lock correction
        math::Vec3 crouchSourceWorld{}; // uncorrected toe, including capsule/yaw and prior pose stages
        bool crouchSourceValid = false;
        bool crouchSourceQuiet = false;
        math::Vec3 stopRel{};     // loco-stop-knees: at the lock, animated toe - the other foot's animated toe (character frame, z = 0)
        bool firm = false;        // firm feet: this lock is latched (until its contact ends)
        float firmHold = 0.0f;    // m, its latched hold (FirmFeetConfig::limit, lowered by the hand-back)
        float firmShown = 0.0f;   // m, shown offset of the latched foot in its last locked update
        bool firmTurn = false;    // the latch ran in a turn-in-place clip: knee fold bound at turnKneeMargin until the latch ends
        float releaseTime = 0.0f; // s, blend-out time of a released latched foot (0 = FootLockConfig::blendOutTime)
        // reference plant model (only while locked in it)
        bool plantRef = false;    // this lock runs in the reference plant model
        bool unplanted = false;   // following the animated toe through the spring
        math::Vec3 springX{};     // world, displayed toe - animated toe while unplanted (z = 0)
        math::Vec3 springV{};     // world, its rate
        float springMax = 0.0f;   // m, bound of |springX| (the radius, or the offset at the unplant if larger)
        float yawLock = 0.0f;     // rad, world yaw of the planted foot
        float yawX = 0.0f, yawV = 0.0f; // rad, rad/s: displayed - animated world yaw while unplanted, and its rate
        float yawApply = 0.0f;    // rad, yaw applied to the foot this update (before the IK weight)
        // yaw lock (SetYawLock), separate from the reference plant model's yaw state
        bool ylFree = false;      // the yaw follows the animated yaw through its spring
        float ylLock = 0.0f;      // rad, locked planar heel - toe world heading
        float ylPrev = 0.0f;      // rad, animated planar heel - toe world heading of the previous update
        float ylX = 0.0f, ylV = 0.0f; // rad, rad/s: shown - animated world yaw while following, and its rate
        float ylApply = 0.0f;     // rad, yaw applied to the foot this update (before the IK weight)
        float ylShown = 0.0f;     // rad, applied yaw x IK weight of the last locked update (relock during the blend-out)
        float ylDrag = -1.0f;     // m, SetYawStopDrag: extra ankle correction the yaw may add now (< 0: not tracked yet)
        float ylAngle = -1.0f;    // rad, SetYawStopDrag: largest held yaw now (< 0: not tracked yet)
        float ylSettle = 0.0f;    // rad/s, SetYawSettle: current settle rate
        // animated toe world position / foot world yaw of the previous update (unplant start velocity)
        float prevToeX = 0.0f, prevToeY = 0.0f, prevYaw = 0.0f;
        bool prevValid = false;
    };

    static bool ValidConfig(const FootLockConfig& c)
    {
        auto pos = [](float v) { return std::isfinite(v) && v > 0.0f; };
        return std::isfinite(c.onThreshold) && std::isfinite(c.offThreshold) && c.offThreshold <= c.onThreshold &&
               pos(c.blendInTime) && pos(c.blendOutTime) && pos(c.maxDrift) && pos(c.maxSlipOffset) && c.maxSlipOffset < c.maxDrift &&
               pos(c.maxExtension) && c.maxExtension < 1.0f &&
               pos(c.softExtension) && c.softExtension <= c.maxExtension &&
               pos(c.maxDt) &&
               std::isfinite(c.settleSpeed) && c.settleSpeed >= 0.0f && std::isfinite(c.settleCapsuleSpeed) && c.settleCapsuleSpeed >= 0.0f;
    }

    static BoneTransform Mul(const BoneTransform& aParent, const BoneTransform& aLocal)
    {
        return BoneTransform{aParent.p + math::QuatRotate(aParent.q, aLocal.p), math::QuatMul(aParent.q, aLocal.q)};
    }
    static float Len(math::Vec3 v) { return std::sqrt(math::Dot(v, v)); }
    static float Smoothstep(float s) { return s * s * (3.0f - 2.0f * s); }

    void ResetFeet()
    {
        m_supportHoldSide = -1;
        m_supportHoldEligible = false;
        m_standingStopSupport = false;
        for (Foot& f : m_foot)
            f = Foot{};
    }

    // loco C0: records a foot event (diagnostics only; the pose is not affected)
    void FootEvent(int aSide, uint8_t aReason, float aDist)
    {
        FootLockEvent& e = m_diag.lastEvent[aSide & 1];
        e.seq = ++m_eventSeq;
        e.reason = aReason;
        e.dist = aDist;
    }

    void WorldToCharacter(float aX, float aY, float& aCx, float& aCy) const
    {
        const float dx = aX - m_charX, dy = aY - m_charY;
        aCx = m_cos * dx + m_sin * dy;
        aCy = -m_sin * dx + m_cos * dy;
    }

    // loco C1b: a locked foot in replant mode (aOff = locked toe - animated toe, character frame, |aOff| <= maxDrift). Starts /
    // advances a step, or hands the foot over to the 0.5.9 path after a replant -> off switch. Sets f.offset, the lock point and
    // f.lift (see FootReplantConfig).
    void UpdateReplant(int aSide, float aDt, math::Vec3 aToe, math::Vec3 aOff)
    {
        Foot& f = m_foot[aSide];
        if (m_crouchContactPolicy || f.crouchContact)
        {
            UpdateCrouchContact(aSide, aDt, aToe, aOff);
            return;
        }
        if (f.plantRef)
        {
            if (PlantRefActive())
            {
                UpdatePlantReference(aSide, aDt, aToe, aOff);
                return;
            }
            // the reference model was switched off while planted: the radius-step path continues from the shown offset
            f.plantRef = f.unplanted = false;
            f.yawApply = 0.0f;
            if (m_pcfg.handoverSlip && !m_replantOn)
            {
                f.replant = false; // the soft slip (and its bound) takes the shown offset from the next update
                f.offset = aOff;
                f.lift = f.tidyTime = 0.0f;
                f.waiting = false;
                ++m_diag.handovers;
                return;
            }
        }
        else if (PlantRefActive() && !f.stepping)
        {
            // switched on while this foot is locked outside it (a start lock running into a stop clip): taken over where it is shown,
            // planted at the animated foot yaw (no yaw was applied outside the model)
            f.plantRef = true;
            f.unplanted = false;
            f.springX = f.springV = math::Vec3{};
            f.yawLock = m_animYawW[aSide];
            f.yawX = f.yawV = f.yawApply = 0.0f;
            f.lift = f.tidyTime = 0.0f;
            f.waiting = false;
            ++m_diag.plantTakeovers;
            UpdatePlantReference(aSide, aDt, aToe, aOff);
            return;
        }
        const Foot& o = m_foot[aSide ^ 1];
        const FootReplantConfig& rc = m_rcfg;
        const float len = Len(aOff);
        f.offset = aOff;
        if (!f.stepping)
        {
            const bool stops = m_replantStops;
            const float radius = stops ? rc.radiusStops : rc.radius;
            if (m_replantOn && m_capsuleSpeed < rc.tidyCapsuleSpeed && len > rc.tidyRadius)
                f.tidyTime += aDt;
            else
                f.tidyTime = 0.0f;
            uint8_t reason = kFootEventNone;
            if (!m_replantOn)
            {
                // replant switched off while planted: hand over at once when the 0.5.9 path keeps this offset (slip start; slip
                // off: anything up to maxDrift), otherwise one step to the animated toe first
                const float keep = m_slipStart > 0.0f ? m_slipStart : m_cfg.maxDrift;
                if (len <= keep)
                {
                    f.replant = false;
                    f.lift = f.tidyTime = 0.0f;
                    f.waiting = false;
                    ++m_diag.handovers;
                    return;
                }
                reason = kFootEventHandover;
            }
            else if (len > radius)
                reason = kFootEventRadius;
            else if (f.clampTime >= rc.clampTime)
                reason = kFootEventClamp;
            else if (f.tidyTime >= rc.tidyDelay && o.locked && !o.stepping)
                reason = kFootEventTidy;
            // one foot at a time (the right foot also waits for a left step that ended in this very update); a foot held back from a
            // radius / clamp step, or already reach-limited (dragged), makes the other foot's step hurry
            const bool otherBusy = (o.locked && o.stepping) || (aSide == kRight && m_diag.foot[kLeft].stepped);
            f.waiting = (reason == kFootEventRadius || reason == kFootEventClamp || f.clampTime > 0.0f) && otherBusy;
            if (reason == kFootEventNone || otherBusy)
            {
                f.lift = 0.0f;
                return;
            }
            // tidy / handover / clamp steps go to the animated toe (a reach-limited foot is only reachable again near it)
            const bool toToe = reason == kFootEventTidy || reason == kFootEventHandover || reason == kFootEventClamp;
            f.stepping = true;
            f.stepD0 = len;
            f.stepRem = len;
            f.stepEnd = toToe ? rc.tidyRelock : (stops ? rc.ratioStops : rc.ratio) * radius;
            if (!(f.stepEnd < len))
                f.stepEnd = std::fmin(rc.tidyRelock, 0.5f * len);
            f.stepSpeed = stops ? rc.stepSpeedStops : rc.stepSpeed;
            f.tidyTime = f.clampTime = 0.0f;
            ++m_diag.footSteps[aSide];
            ++m_diag.stepReasons[reason];
            FootEvent(aSide, reason, len);
        }
        // advance: the remaining offset closes at stepSpeed relative to the animated toe (the lock point also follows the toe's own
        // world motion, so a step ends within (d0 - stepEnd) / stepSpeed whatever the capsule / animation mismatch), never past stepEnd
        ++m_diag.stepUpdates;
        m_diag.foot[aSide].stepped = true;
        f.waiting = false;
        const bool hurry = o.locked && o.waiting;
        m_diag.foot[aSide].hurried = hurry;
        const float speed = hurry ? f.stepSpeed * rc.hurry : f.stepSpeed;
        const float from = std::fmin(len, f.stepRem);
        const float newLen = from > f.stepEnd ? std::fmax(from - speed * aDt, f.stepEnd) : from;
        const float k = len > 1e-6f ? newLen / len : 0.0f;
        f.stepRem = newLen;
        f.offset = math::Vec3{aOff.x * k, aOff.y * k, 0.0f};
        CharacterToWorld(math::Vec3{aToe.x + f.offset.x, aToe.y + f.offset.y, aToe.z}, f.lockX, f.lockY);
        if (newLen <= f.stepEnd)
        {
            f.stepping = false; // planted again where the toe is shown
            f.lift = 0.0f;
            return;
        }
        const float span = f.stepD0 - f.stepEnd;
        const float progress = span > 1e-6f ? std::fmin(1.0f, std::fmax(0.0f, (f.stepD0 - newLen) / span)) : 1.0f;
        const float h = std::fmin(rc.lift, rc.liftFraction * f.stepD0);
        f.lift = std::fmax(0.0f, h * std::sin(math::kPi * progress));
        if (f.lift > m_diag.maxLift)
            m_diag.maxLift = f.lift;
    }

    bool PlantRefActive() const { return m_plantRef && m_replantOn && !m_crouchContactPolicy; }

    // Reference plant model of a locked foot (see FootPlantReferenceConfig). aOff = locked toe - animated toe (character frame).
    void UpdatePlantReference(int aSide, float aDt, math::Vec3 aToe, math::Vec3 aOff)
    {
        Foot& f = m_foot[aSide];
        const FootPlantReferenceConfig& pc = m_pcfg;
        const bool stops = m_replantStops;
        const float radius = std::fmin(stops ? pc.radiusStops : pc.radius, m_cfg.maxDrift);
        const float ratio = stops ? pc.ratioStops : pc.ratio;
        const float wl = std::sqrt(stops ? pc.linearStiffnessStops : pc.linearStiffness);
        const float wa = std::sqrt(pc.angularStiffness);
        const bool yawOn = pc.yaw && m_toePathLen[aSide] > 0;
        const float keep = 1.0f - pc.twistReduction; // share of the planted yaw difference applied to the foot
        const float animYaw = m_animYawW[aSide];
        f.offset = aOff;
        f.lift = 0.0f;
        if (!f.unplanted)
        {
            const float yawErr = yawOn ? math::WrapAngle(f.yawLock - animYaw) : 0.0f;
            const float len = Len(aOff);
            uint8_t reason = kFootEventNone;
            if (len > radius || (yawOn && std::fabs(yawErr) > pc.unplantAngle))
                reason = kFootEventRadius;
            else if (f.clampTime >= m_rcfg.clampTime)
                reason = kFootEventClamp;
            if (reason == kFootEventNone)
            {
                f.yawApply = yawErr * keep;
                return;
            }
            // unplant: the spring starts from the shown foot of the previous update (still: offset rate = -animated toe velocity) and runs this
            // update's dt, so the shown foot leaves its plant without a velocity step
            const math::Vec3 u = m_animToeVel[aSide];
            f.unplanted = true;
            f.springX = math::Vec3{m_cos * aOff.x - m_sin * aOff.y + u.x * aDt, m_sin * aOff.x + m_cos * aOff.y + u.y * aDt, 0.0f};
            f.springV = math::Vec3{-u.x, -u.y, 0.0f};
            f.springMax = std::fmax(radius, Len(f.springX));
            f.yawX = (yawErr + m_animYawRate[aSide] * aDt) * keep;
            f.yawV = -m_animYawRate[aSide] * keep;
            f.clampTime = 0.0f;
            ++m_diag.footSteps[aSide];
            ++m_diag.stepReasons[reason];
            ++m_diag.plantUnplants;
            FootEvent(aSide, reason, len);
        }
        SpringCritical(f.springX.x, f.springV.x, wl, aDt);
        SpringCritical(f.springX.y, f.springV.y, wl, aDt);
        // the spring never takes the foot further from the animated toe than the radius (or the offset it unplanted at): a fast animated
        // toe would otherwise drag the still-started foot far behind it (IK correction beyond the radius); the outward rate is dropped
        const float lx = Len(f.springX);
        if (lx > f.springMax && lx > 1e-6f)
        {
            const math::Vec3 n{f.springX.x / lx, f.springX.y / lx, 0.0f};
            f.springX = n * f.springMax;
            const float vr = math::Dot(f.springV, n);
            if (vr > 0.0f)
                f.springV = f.springV - n * vr;
            ++m_diag.plantBounds;
        }
        if (yawOn)
            SpringCritical(f.yawX, f.yawV, wa, aDt);
        else
            f.yawX = f.yawV = 0.0f;
        f.offset = math::Vec3{m_cos * f.springX.x + m_sin * f.springX.y, -m_sin * f.springX.x + m_cos * f.springX.y, 0.0f};
        CharacterToWorld(math::Vec3{aToe.x + f.offset.x, aToe.y + f.offset.y, aToe.z}, f.lockX, f.lockY);
        f.yawApply = f.yawX;
        if (Len(f.springX) <= ratio * radius && (!yawOn || std::fabs(f.yawX) <= pc.replantAngle))
        {
            // plant again where the foot is shown (position and yaw)
            f.unplanted = false;
            f.yawLock = keep > 1e-4f ? animYaw + f.yawX / keep : animYaw;
            ++m_diag.plantReplants;
        }
    }

    // Planted foot yaw lock of a soft-slip lock (see FootYawLockConfig). aOx, aOy = shown toe offset, aFx, aFy = animated ankle - toe
    // (planar, character frame).
    void UpdateYawLock(int aSide, float aDt, float aOx, float aOy, float aFx, float aFy)
    {
        Foot& f = m_foot[aSide];
        const FootYawLockConfig& c = m_ycfg;
        const float keep = 1.0f - c.twistReduction;
        const float animTw = m_animHeadingW[aSide];
        // bound: the ankle correction with the yaw (shown toe offset + the ankle turned about the toe) stays within maxCorrection, or within
        // the correction without the yaw where that is larger; a yaw beyond it is scaled down (bisection, the correction is 0-yaw bounded)
        const float noYaw = std::sqrt(aOx * aOx + aOy * aOy);
        float limit = std::fmax(c.maxCorrection, noYaw);
        float angMax = 1.0e9f; // rad, held yaw bound (SetYawStopDrag)
        if (m_yawStopDrag >= 0.0f)
        {
            // stop bound of the extra drag beyond the no-yaw correction, reached from the current extra at the tighten rate; never looser
            // than the bound above (outside stops: exactly that bound, tracked)
            const float loose = limit - noYaw;
            float& cur = f.ylDrag;
            if (m_yawStopDrag >= loose)
                cur = loose;
            else
            {
                if (!(cur >= 0.0f) || m_yawStopDrag >= cur)
                    cur = m_yawStopDrag;
                else
                    cur = std::fmax(m_yawStopDrag, cur - kYawDragTightenRate * std::fmax(0.0f, aDt));
                cur = std::fmin(cur, loose);
                limit = noYaw + cur;
            }
            // the held yaw itself, bounded the same way (outside stops: no bound beyond the unplant angle)
            float& ca = f.ylAngle;
            if (m_yawStopAngle >= c.unplantAngle && !(ca >= 0.0f && ca < c.unplantAngle))
                ca = c.unplantAngle;
            else
            {
                const float wantA = std::fmin(m_yawStopAngle, c.unplantAngle);
                if (!(ca >= 0.0f) || wantA >= ca)
                    ca = wantA;
                else
                    ca = std::fmax(wantA, ca - kYawAngleTightenRate * std::fmax(0.0f, aDt));
                if (ca < c.unplantAngle)
                    angMax = ca;
            }
        }
        else
            f.ylDrag = f.ylAngle = -1.0f;
        auto corr = [&](float aYaw) {
            const float cs = std::cos(aYaw), sn = std::sin(aYaw);
            const float x = aOx + cs * aFx - sn * aFy - aFx, y = aOy + sn * aFx + cs * aFy - aFy;
            return std::sqrt(x * x + y * y);
        };
        auto bound = [&](float aYaw) {
            if (std::fabs(aYaw) > angMax)
            {
                aYaw = std::copysign(angMax, aYaw);
                ++m_diag.yawLockBounds;
            }
            if (!(corr(aYaw) > limit + 1e-5f))
                return aYaw;
            float lo = 0.0f, hi = 1.0f;
            for (int i = 0; i < 12; ++i)
            {
                const float mid = 0.5f * (lo + hi);
                (corr(aYaw * mid) > limit ? hi : lo) = mid;
            }
            ++m_diag.yawLockBounds;
            return aYaw * lo;
        };
        ++m_diag.yawLockUpdates;
        if (!f.ylFree)
        {
            // a rotation of the foot about +Z adds to its heading exactly, so the held yaw is the heading difference
            float err = math::WrapAngle(f.ylLock - animTw);
            if (std::fabs(err) <= c.unplantAngle)
            {
                const bool settle = m_yawSettle && m_capsuleSpeed < m_cfg.settleCapsuleSpeed &&
                                    std::fabs(m_animHeadingRate[aSide]) < kYawSettleTurnRate;
                const float dv = kYawSettleAccel * std::fmax(0.0f, aDt);
                f.ylSettle = settle ? std::fmin(kYawSettleRate, f.ylSettle + dv) : std::fmax(0.0f, f.ylSettle - dv);
                if (f.ylSettle > 0.0f && err != 0.0f)
                {
                    const float left = std::fabs(err);
                    const float step = std::fmin(f.ylSettle * aDt, left * (1.0f - std::exp(-kYawSettleEase * aDt)));
                    err = left - step > 1.0e-4f ? std::copysign(left - step, err) : 0.0f;
                    f.ylLock = math::WrapAngle(animTw + err);
                }
#if defined(UTPP_FLYAW_MUTATION) && UTPP_FLYAW_MUTATION == 1 // mutation 1: nothing held while planted
                float apply = 0.0f;
#else
                float apply = err * keep;
#endif
                const float bounded = bound(apply);
                if (bounded != apply)
                {
                    apply = bounded;
                    f.ylLock = math::WrapAngle(animTw + apply / keep); // the planted yaw slides with the bound
                }
                f.ylApply = apply;
                return;
            }
            // unplant: the spring starts from the shown yaw of the previous update and runs this update's dt (no step)
            f.ylFree = true;
            f.ylSettle = 0.0f;
            f.ylX = (err + m_animHeadingRate[aSide] * aDt) * keep;
            f.ylV = -m_animHeadingRate[aSide] * keep;
            ++m_diag.yawLockUnplants;
        }
        SpringCritical(f.ylX, f.ylV, std::sqrt(c.angularStiffness), aDt);
        const float bx = bound(f.ylX);
        if (bx != f.ylX)
        {
            f.ylX = bx;
            if (f.ylV * f.ylX > 0.0f)
                f.ylV = 0.0f;
        }
        f.ylApply = f.ylX;
        if (std::fabs(f.ylX) <= c.replantAngle)
        {
            f.ylFree = false; // plant again where the foot is shown
            f.ylLock = math::WrapAngle(animTw + f.ylX / keep);
            ++m_diag.yawLockReplants;
        }
    }

    void UpdateCrouchContact(int aSide, float dt, math::Vec3 toe, math::Vec3 off)
    {
        Foot& f = m_foot[aSide];
        const Foot& other = m_foot[aSide ^ 1];
        const FootReplantConfig& rc = m_rcfg;
        const float len = Len(off);
        const bool active = m_crouchContactPolicy && m_replantOn;
        // Capsule braking can finish before the authored stop. Do not apply
        // an idle rate while its source toe is still closing at walking speed.
        const bool still = m_capsuleSpeed < rc.tidyCapsuleSpeed && f.crouchSourceQuiet;
        const bool reach = f.clampTime >= rc.clampTime;
        if (!f.crouchContact)
        {
            // A legacy step may be in flight when stance changes. Retain its
            // current planar lock and fade only the existing lift below.
            f.crouchContact = true;
            f.stepping = f.waiting = false;
            f.tidyTime = 0.0f;
        }
        if (!active || !still || !(m_cfg.settleSpeed > 0.0f))
        {
            f.crouchTidy = false;
            f.tidyTime = 0.0f;
        }
        else if (!f.crouchTidy)
        {
            f.tidyTime = len > rc.tidyRadius ? f.tidyTime + dt : 0.0f;
            const bool busy = other.crouchTidy || other.stepping ||
                              (aSide == kRight && m_diag.foot[kLeft].stepped);
            if (f.tidyTime >= rc.tidyDelay && other.locked && !busy)
            {
                f.crouchTidy = true;
                ++m_diag.footSteps[aSide];
                ++m_diag.stepReasons[kFootEventTidy];
                FootEvent(aSide, kFootEventTidy, len);
            }
        }
        // Hold all safe support; only give the excess, or the bounded idle
        // tidy. A reach-limited leg can give earlier, never bypassing IK or
        // the maxDrift guard in UpdateFoot. No hurry and no generated lift.
        const float keep = m_slipStart > 0.0f ? m_slipStart : m_cfg.maxDrift;
        const float radius = m_replantStops ? rc.radiusStops : rc.radius;
        const bool gentle = still && !reach;
        // Use the existing soft-lock range for a moving support. A fixed 1m/s
        // correction cap accumulated >20cm during fast rotating starts and
        // caused maxDrift to release a still-planted foot. Exponential give of
        // only the excess is bounded by that excess, with no invented step/Z.
        const float movingRadius = m_slipStart > 0.0f ? std::fmin(radius, m_slipStart) : radius;
        const float target = !active ? keep : (f.crouchTidy || reach ? rc.tidyRelock :
                                              (gentle ? radius : movingRadius));
        const float excess = std::fmax(0.0f, len - target);
        const float cap = std::fmin(rc.stepSpeedStops, m_cfg.settleSpeed);
        const float speed = gentle ? std::fmin(cap, 4.0f * excess) :
            (dt > 0.0f ? excess * (1.0f - std::exp2(-dt / m_slipHalflife)) / dt : 0.0f);
        const float inv = len > 1e-6f ? 1.0f / len : 0.0f;
        const math::Vec3 goal{(-m_cos * off.x + m_sin * off.y) * inv * speed,
                              (-m_sin * off.x - m_cos * off.y) * inv * speed, 0.0f};
        const float alpha = dt > 0.0f ? (gentle ? 1.0f - std::exp(-dt / 0.06f) : 1.0f) : 0.0f;
        f.crouchVelocity = f.crouchVelocity + (goal - f.crouchVelocity) * alpha;
        // Entering idle must not carry a fast moving correction into tidy.
        // Keep its direction, but honor the same displacement limit immediately.
        const float velocity = Len(f.crouchVelocity);
        if (gentle && dt > 0.0f && velocity > cap && velocity > 1e-8f)
            f.crouchVelocity = f.crouchVelocity * (cap / velocity);
        math::Vec3 move = f.crouchVelocity * dt;
        const float travel = Len(move);
        if (travel > excess && travel > 1e-8f)
        {
            move = move * (excess / travel);
            if (dt > 0.0f)
                f.crouchVelocity = move * (1.0f / dt);
        }
        f.lockX += move.x;
        f.lockY += move.y;
        float x = 0.0f, y = 0.0f;
        WorldToCharacter(f.lockX, f.lockY, x, y);
        f.offset = {x - toe.x, y - toe.y, 0.0f};
        f.lift = std::fmax(0.0f, f.lift - 0.2f * dt);
        f.waiting = false;
        f.stepping = f.crouchTidy;
        if (travel > 1e-8f && excess > 0.0f)
        {
            if (f.crouchTidy)
            {
                ++m_diag.stepUpdates;
                m_diag.foot[aSide].stepped = true;
            }
            else
            {
                ++m_diag.slips;
                ++m_diag.footSlips[aSide];
            }
        }
        if (f.crouchTidy && Len(f.offset) <= rc.tidyRelock + 0.001f && Len(f.crouchVelocity) < 0.01f)
        {
            f.crouchTidy = f.stepping = false;
            f.tidyTime = 0.0f;
        }
        if (!active && len <= keep + 0.001f && Len(f.crouchVelocity) < 0.01f && f.lift <= 0.0f)
        {
            f.crouchContact = f.crouchTidy = f.stepping = f.replant = false;
            f.crouchVelocity = {};
            ++m_diag.handovers;
        }
    }

    void UpdateFoot(int aSide, float aDt, float aContact)
    {
        Foot& f = m_foot[aSide];
        FootLockFootDiag& d = m_diag.foot[aSide];
        d.clamped = false;
        d.correction = 0.0f;
        d.error = 0.0f;
        d.contactIn = aContact; // loco C0
        d.stepped = d.hurried = false; // loco C1b
        d.stopReleased = false;        // loco-stop-knees
        d.firmHold = 0.0f;             // firm feet
        d.firmLegBound = false;
        m_solveLocked[aSide] = false;  // pelvis stage: no locked solve yet this update

        // contact hysteresis (disabled -> contact off -> blend out)
        if (!m_enabled)
            f.contact = false;
        else if (!f.contact && aContact > m_cfg.onThreshold)
            f.contact = true;
        else if (f.contact && aContact < m_cfg.offThreshold)
            f.contact = false;
        if (!f.contact)
        {
            f.suppressed = false;
            if (m_supportHoldSide == aSide)
                m_supportHoldEligible = false;
        }

        // animated chain (model space)
        const int32_t ia = m_chain[aSide][0], ib = m_chain[aSide][1], ic = m_chain[aSide][2];
        BoneTransform gp{};
        for (int32_t i = 0; i < m_pathLen[aSide]; ++i)
            gp = Mul(gp, m_out[size_t(m_path[aSide][i])]);
        const BoneTransform ga = Mul(gp, m_out[size_t(ia)]);
        const BoneTransform gb = Mul(ga, m_out[size_t(ib)]);
        const BoneTransform gc = Mul(gb, m_out[size_t(ic)]);
        if (!math::IsFinite(gc.p) || !math::IsFinite(gc.q) || !math::IsFinite(gb.p) || !math::IsFinite(ga.q))
        {
            f = Foot{};
            if (m_supportHoldSide == aSide)
                m_supportHoldEligible = false;
            ++m_diag.nonFiniteResets;
            d = FootLockFootDiag{};
            return;
        }

        BoneTransform gl = gc; // lock point (toe)
        for (int32_t i = 0; i < m_toePathLen[aSide]; ++i)
            gl = Mul(gl, m_out[size_t(m_toePath[aSide][i])]);
        if (!math::IsFinite(gl.p))
        {
            f = Foot{};
            if (m_supportHoldSide == aSide)
                m_supportHoldEligible = false;
            ++m_diag.nonFiniteResets;
            d = FootLockFootDiag{};
            return;
        }

        {
            // animated toe world position and planar foot world yaw (toe - ankle) of this update, and their rates (reference plant model)
            float tx = 0.0f, ty = 0.0f;
            CharacterToWorld(gl.p, tx, ty);
            const float dx = gl.p.x - gc.p.x, dy = gl.p.y - gc.p.y;
            const float yawW = math::WrapAngle(std::atan2(dy, dx) + m_charYaw);
            const bool rate = f.prevValid && aDt > 0.0f;
            m_animToeVel[aSide] = rate ? math::Vec3{(tx - f.prevToeX) / aDt, (ty - f.prevToeY) / aDt, 0.0f} : math::Vec3{};
            m_animYawRate[aSide] = rate ? math::WrapAngle(yawW - f.prevYaw) / aDt : 0.0f;
            m_animYawW[aSide] = yawW;
            // yaw lock: animated planar heel - toe world heading (the sole line on the ground; the toe - ankle direction above also turns
            // with the foot's roll) and its rate; a rotation of the foot about +Z adds to it exactly. A sole too steep to give a heading
            // keeps the previous one.
            float twW = f.ylPrev;
            {
                const math::Vec3 heel = m_toePathLen[aSide] >= 2 ? Mul(gc, m_out[size_t(m_toePath[aSide][0])]).p : gc.p;
                const float hx = gl.p.x - heel.x, hy = gl.p.y - heel.y;
                if (hx * hx + hy * hy > kYawLockMinSole * kYawLockMinSole || !f.prevValid)
                    twW = math::WrapAngle(std::atan2(hy, hx) + m_charYaw);
            }
            m_animHeadingW[aSide] = twW;
            m_animHeadingRate[aSide] = rate ? math::WrapAngle(twW - f.ylPrev) / aDt : 0.0f;
            f.ylPrev = twW;
            f.prevToeX = tx;
            f.prevToeY = ty;
            f.prevYaw = yawW;
            f.prevValid = true;
        }
        if (m_crouchContactPolicy || f.crouchContact)
        {
            if (aDt > 0.0f)
            {
                math::Vec3 source{};
                CharacterToWorld(gl.p, source.x, source.y);
                const float allowed = m_rcfg.tidyCapsuleSpeed * aDt;
                const math::Vec3 delta = source - f.crouchSourceWorld;
                f.crouchSourceQuiet = f.crouchSourceValid && f.locked &&
                    math::Dot(delta, delta) < allowed * allowed;
                f.crouchSourceWorld = source;
                f.crouchSourceValid = true;
            }
        }
        else
            f.crouchSourceValid = f.crouchSourceQuiet = false;

        const float wPrev = Smoothstep(f.s);
        f.targetScale = 1.0f; // set below by the soft-slip bound only
        // standing-stop firm plant: a new lock waits for a firm contact (bounded by kStopFirmMaxDelay)
        bool firmWait = false, justLocked = false;
        if (!f.contact || f.locked)
            f.firmWait = 0.0f;
#if !(defined(UTPP_FLFIRM_MUTATION) && UTPP_FLFIRM_MUTATION == 1) // mutation 1: the firm plant never waits
        else if (m_stopFirmPlant && m_standingStopSupport && m_capsuleSpeed < m_cfg.settleCapsuleSpeed && !f.suppressed &&
                 !(aContact >= kStopFirmContact) && f.firmWait < kStopFirmMaxDelay)
        {
            f.firmWait += aDt;
            firmWait = true;
            ++m_diag.stopFirmWaits;
        }
#endif
        math::Vec3 shown = gl.p;
        const float relockRelease = ReleaseWeight(f, wPrev); // yaw lock: share of the faded yaw still shown
        if (f.contact && !f.locked && !f.suppressed && !firmWait && !(PlantRefActive() && !(aContact > m_pcfg.contact)) && wPrev > 0.0f)
        {
            // still blending out (rotation space): the relock takes the point where the toe is displayed. Relock guard: a fade of a large
            // hold (a firm foot released at its contact end whose contact comes back mid-fade) shows the toe beyond maxDrift; that lock
            // would drift-unlock in the same update and restart the fade from full weight with the stale deltas on a leg the clip has
            // moved on (reface starts / run stops: 38-43 cm). The fade goes on instead, and as after that drift unlock the foot does not
            // relock until this contact ends.
            shown = BlendedLockPoint(aSide, gp, ReleaseWeight(f, wPrev));
            if (kRelockGuard && !(Len(math::Vec3{shown.x - gl.p.x, shown.y - gl.p.y, 0.0f}) <= m_cfg.maxDrift))
            {
                f.suppressed = true;
                ++m_diag.relockSkips;
            }
        }
        if (f.contact && !f.locked && !f.suppressed && !firmWait && !(PlantRefActive() && !(aContact > m_pcfg.contact)))
        {
            if (wPrev > 0.0f)
            {
                // still blending out (rotation space): lock where the toe is displayed, full weight, no re-blend
                f.s = 1.0f;
                ++m_diag.relocks;
            }
            CharacterToWorld(shown, f.lockX, f.lockY);
            f.offset = math::Vec3{shown.x - gl.p.x, shown.y - gl.p.y, 0.0f};
            f.locked = true;
            f.releaseWeight = 1.0f;
            ++m_diag.locks;
            // loco C1b: the mode is taken at the lock; no step / lift / timers carried over
            f.replant = m_replantOn;
            f.stepping = false;
            f.crouchContact = f.crouchTidy = false;
            f.crouchVelocity = {};
            f.lift = f.tidyTime = f.clampTime = 0.0f;
            f.waiting = false;
            const math::Vec3 rel = gl.p - m_animToe[aSide ^ 1]; // loco-stop-knees: reference of the standing-stop swing-contact check
            f.stopRel = math::Vec3{rel.x, rel.y, 0.0f};
            f.plantRef = PlantRefActive(); // reference plant model: planted at the animated foot yaw
            f.unplanted = false;
            f.springX = f.springV = math::Vec3{};
            f.yawLock = m_animYawW[aSide];
            f.yawX = f.yawV = f.yawApply = 0.0f;
            // yaw lock: planted at the shown foot yaw (a relock during the blend-out keeps the faded yaw)
            f.ylFree = false;
            f.ylLock = math::WrapAngle(m_animHeadingW[aSide] +
                                       (wPrev > 0.0f ? f.ylShown * relockRelease / (1.0f - m_ycfg.twistReduction) : 0.0f));
            f.ylX = f.ylV = f.ylApply = f.ylSettle = 0.0f;
            f.firm = false; // firm feet: latched in the locked update below
            f.firmTurn = false;
            f.firmHold = f.firmShown = f.releaseTime = 0.0f;
            // standing-stop firm plant, landing toe: a fresh lock (not a relock during a blend-out) follows a toe still moving
            f.landFollow = m_stopFirmPlant && m_standingStopSupport && m_capsuleSpeed < m_cfg.settleCapsuleSpeed && !(wPrev > 0.0f) &&
                    Len(m_animToeVel[aSide]) > kStopFirmToeSpeed
                ? 0.0f
                : -1.0f;
            justLocked = true;
        }
        // yaw lock: set by the soft-slip path below; ylHeld = the yaw shown until now
        const float ylKeep = 1.0f - m_ycfg.twistReduction;
        const float ylHeld = justLocked ? math::WrapAngle(f.ylLock - m_animHeadingW[aSide]) * ylKeep : f.ylApply;
        f.ylApply = 0.0f;
        bool ylOn = false;
        if (f.locked && !justLocked && !(f.landFollow < 0.0f))
        {
            // landing toe: the lock point moves with the animated toe this update (its world displacement); ends once the toe is slow,
            // the stop episode or the standing capsule ends, or kStopFirmMaxDelay after the lock
            f.landFollow += aDt;
            if (f.contact && m_standingStopSupport && m_capsuleSpeed < m_cfg.settleCapsuleSpeed && f.landFollow <= kStopFirmMaxDelay &&
                Len(m_animToeVel[aSide]) > kStopFirmToeSpeed)
            {
                f.lockX += m_animToeVel[aSide].x * aDt;
                f.lockY += m_animToeVel[aSide].y * aDt;
                ++m_diag.stopLandFollows;
            }
            else
                f.landFollow = -1.0f;
        }
        else if (!f.locked)
            f.landFollow = -1.0f;
        if (f.locked)
        {
            if (!f.contact)
            {
                f.releaseWeight = wPrev;
                f.locked = false; // blend out with the last IK rotation deltas
                f.stepping = f.waiting = false; // loco C1b
                f.lift = 0.0f;
            }
            else
            {
                float tx = 0.0f, ty = 0.0f;
                WorldToCharacter(f.lockX, f.lockY, tx, ty);
                const math::Vec3 off{tx - gl.p.x, ty - gl.p.y, 0.0f};
                // firm feet: a latched foot unlocks beyond its hold plus the margin (never below maxDrift)
                const float maxDrift = f.firm ? std::fmax(m_cfg.maxDrift, f.firmHold + m_fcfg.driftMargin) : m_cfg.maxDrift;
                if (!(Len(off) <= maxDrift))
                {
                    f.releaseWeight = wPrev;
                    f.locked = false; // teleport / big correction: blend out with the previous update's deltas
                    f.suppressed = true;
                    f.stepping = f.waiting = false; // loco C1b
                    f.lift = 0.0f;
                    ++m_diag.driftUnlocks;
                    ++m_diag.footDriftUnlocks[aSide]; // loco C0
                    FootEvent(aSide, kFootEventDrift, Len(off));
                }
                else if (f.replant || f.stepping || m_replantOn)
                {
                    f.replant = true; // loco C1b (an off -> replant switch takes the planted foot over at once)
                    f.firm = false;   // firm feet: the soft-slip path only
                    UpdateReplant(aSide, aDt, gl.p, off);
                }
#if !(defined(UTPP_FLSTOP_MUTATION) && UTPP_FLSTOP_MUTATION == 1) // mutation 1: no standing-stop swing-contact release
                else if (StopSwingContact(aSide, gl.p))
                {
                    // a swing, not a plant: fades out from its small blend-in weight with the previous update's deltas (as a drift
                    // unlock), no relock until this contact ends
                    f.releaseWeight = wPrev;
                    f.locked = false;
                    f.suppressed = true;
                    f.stepping = f.waiting = false;
                    f.lift = 0.0f;
                    d.stopReleased = true;
                    ++m_diag.stopSwingReleases;
                }
#endif
                else
                {
                    f.offset = off;
                    // A valid support during a short start cancellation should
                    // not be dragged along by idle settling. Stop protecting it
                    // before a large correction or a near-straight reach would
                    // fight the new pose. No bone lengths or IK limits change.
                    bool holdSupport = false, holdStopSettle = false;
                    const bool cancelledSupport = m_supportHoldEligible && m_supportHoldSide == aSide;
                    const bool standingSupport = m_standingStopSupport && f.s >= 0.999f;
                    if ((cancelledSupport || standingSupport) && aContact > m_cfg.onThreshold &&
                        m_capsuleSpeed < m_cfg.settleCapsuleSpeed && Len(off) <= 0.08f)
                    {
                        const float length = Len(gb.p - ga.p) + Len(gc.p - gb.p);
                        const float safeReach = std::fmax(Len(gc.p - ga.p), length * m_cfg.softExtension);
                        const bool reachable = Len(gc.p + off - ga.p) <= safeReach;
                        holdSupport = cancelledSupport && reachable;
                        holdStopSettle = standingSupport && reachable;
                    }
                    // firm feet: latch a firm contact in a turn / stop clip; a latched foot on a standing capsule outside them hands its
                    // hold back to the slip start at handBackSpeed. The held offset of this update is the latched hold lowered by the
                    // leg limits along this offset (see FirmFeetConfig).
                    float firmStart = 0.0f;
                    if (m_firmOn && !f.firm && m_firmHold && m_slipStart > 0.0f && aContact >= kStopFirmContact && !f.plantRef &&
                        !f.crouchContact &&
                        m_capsuleSpeed <= (m_firmStrafe && m_fcfg.strafeLatchSpeed > 0.0f ? std::fmax(m_fcfg.latchSpeed, m_fcfg.strafeLatchSpeed)
                                                                                           : m_fcfg.latchSpeed))
                    {
                        f.firm = true;
                        f.firmHold = m_firmStrafe ? std::fmin(m_fcfg.limit, m_fcfg.strafeLimit) : m_fcfg.limit;
                        m_diag.firmStrafeLatches += m_firmStrafe ? 1u : 0u;
                        ++m_diag.firmLatches;
                    }
                    if (f.firm && !m_firmHold && m_capsuleSpeed < m_cfg.settleCapsuleSpeed)
                    {
                        // the latch ends once the foot itself is back at the slip start (the slip has taken up its lag behind the
                        // lowered hold), or kFirmHandOverTime after the hold got there, so the settle does not add to that catch-up.
                        // The hold is lowered from the latched one: a foot inside it stays where it is until the hold reaches it
                        // (lowering it from the foot's own offset made the feet creep back through the idle: idle slide x3).
                        f.firmHold = std::fmax(m_slipStart - m_fcfg.handBackSpeed * kFirmHandOverTime,
                                               f.firmHold - m_fcfg.handBackSpeed * aDt);
                        if (!(f.firmHold > m_slipStart) &&
                            (!(Len(off) > m_slipStart + kFirmHandOverExcess) ||
                             !(f.firmHold > m_slipStart - m_fcfg.handBackSpeed * kFirmHandOverTime)))
                        {
                            f.firm = false;
                            ++m_diag.firmHandBacks;
                        }
                    }
                    // aimed strafing (SetFirmStrafeFade): a fading contact (below onThreshold, the lock kept by the hysteresis) lowers the
                    // hold from the shown offset at releaseSpeed; the latch ends at the slip start
                    if (f.firm && m_firmStrafeFade && m_fcfg.strafeFade && aContact < m_cfg.onThreshold)
                    {
                        f.firmHold = std::fmax(m_slipStart, std::fmin(f.firmHold, f.firmShown) - m_fcfg.releaseSpeed * aDt);
                        if (!(f.firmHold > m_slipStart))
                        {
                            f.firm = false;
                            ++m_diag.firmStrafeFades;
                        }
                    }
                    if (f.firm && !(m_slipStart > 0.0f))
                        f.firm = false; // the soft slip was switched off: a plain lock again
                    // turn in place pin: held with the turn knee margin while the turn clip plays and, after it, for the rest of this
                    // latch while the capsule stands (a capsule that starts to move ends it: the moving clips keep the usual bound)
                    if (f.firm && m_firmHold && m_firmTurn)
                        f.firmTurn = true;
                    else if (!f.firm || !(m_capsuleSpeed < m_cfg.settleCapsuleSpeed))
                        f.firmTurn = false;
                    if (f.firm)
                    {
                        const float lo = Len(off);
                        const float kneeMargin = f.firmTurn ? std::fmax(m_fcfg.kneeMargin, m_fcfg.turnKneeMargin) : m_fcfg.kneeMargin;
                        const float leg = lo > 1e-5f ? FirmLegLimit(ga, gb, gc, math::Vec3{off.x / lo, off.y / lo, 0.0f}, kneeMargin)
                                                     : f.firmHold;
                        const float hold = std::fmin(f.firmHold, leg);
                        firmStart = std::fmax(m_slipStart, hold);
                        d.firmHold = hold;
                        d.firmLegBound = hold < f.firmHold;
                        ++m_diag.firmUpdates;
                        if (d.firmLegBound)
                            ++m_diag.firmLegBounds;
                    }
                    // settling towards the animated toe while the capsule stands (world-space lock moves)
                    const float len = Len(off);
                    const float step = m_cfg.settleSpeed * aDt;
                    if (!f.firm && !holdSupport && !holdStopSettle && m_capsuleSpeed < m_cfg.settleCapsuleSpeed && step > 0.0f &&
                        len > 1e-5f)
                    {
                        const float k = std::fmin(1.0f, step / len);
                        f.offset = math::Vec3{off.x * (1.0f - k), off.y * (1.0f - k), 0.0f};
                        CharacterToWorld(math::Vec3{gl.p.x + f.offset.x, gl.p.y + f.offset.y, gl.p.z}, f.lockX, f.lockY);
                        ++m_diag.settles;
                    }
                    const float ls = Len(f.offset);
                    // The ordinary-stop hold suppresses cosmetic settling only.
                    // Necessary excess still uses the proven soft-slip path.
                    // firm feet: the slip starts at the held offset
                    const float slipStart = f.firm ? firmStart : m_slipStart;
                    if (!holdSupport && m_slipStart > 0.0f && ls > slipStart)
                    {
                        const float ex = (ls - slipStart) * std::exp2(-aDt / m_slipHalflife);
                        const float k = (slipStart + ex) / ls;
                        f.offset = math::Vec3{f.offset.x * k, f.offset.y * k, 0.0f};
                        CharacterToWorld(math::Vec3{gl.p.x + f.offset.x, gl.p.y + f.offset.y, gl.p.z}, f.lockX, f.lockY);
                        ++m_diag.slips;
                        ++m_diag.footSlips[aSide]; // loco C0
                    }
                    // the slip lags a fast toe: beyond the bound the ankle target stays at the bound toward the lock point (the shown
                    // foot moves with the toe, the leg is not stretched further). The lock point itself is unchanged, so the drift
                    // unlock and the release happen exactly when they did without the bound.
                    // (firm feet: at the held offset, never below the bound without the latch)
                    const float bound = std::fmax(m_cfg.maxSlipOffset, f.firm ? firmStart : m_slipStart);
                    const float lb = Len(f.offset);
                    if (!holdSupport && m_slipStart > 0.0f && lb > bound)
                    {
                        f.targetScale = bound / lb;
                        ++m_diag.slipBounds;
                    }
                    if (f.firm)
                        f.firmShown = Len(f.offset) * f.targetScale;
                    // yaw lock about the toe (soft-slip locks only)
                    if (m_yawLockOn && m_toePathLen[aSide] > 0 && !m_crouchContactPolicy && !f.crouchContact)
                    {
                        ylOn = true;
                        UpdateYawLock(aSide, aDt, f.offset.x * f.targetScale, f.offset.y * f.targetScale, gc.p.x - gl.p.x, gc.p.y - gl.p.y);
                    }
                }
            }
        }
        if (f.locked && !ylOn && !f.plantRef && m_toePathLen[aSide] > 0)
        {
            // planted without the yaw lock (crouch contact policy, replant, option off): the held yaw eases out, and the planted yaw follows
            // the shown foot, so the lock never comes back with a heading from before
            const float left = std::fabs(ylHeld);
            const float step = std::fmin(kYawHandOverRate * aDt, left * (1.0f - std::exp(-kYawHandOverEase * aDt)));
            f.ylApply = left - step > 1.0e-3f ? std::copysign(left - step, ylHeld) : 0.0f;
            f.ylLock = math::WrapAngle(m_animHeadingW[aSide] + f.ylApply / ylKeep);
            f.ylFree = false;
            f.ylX = f.ylV = f.ylSettle = 0.0f;
        }
        if (!f.locked)
        {
            f.crouchContact = f.crouchTidy = false;
            f.crouchVelocity = {};
            f.plantRef = f.unplanted = false;
            f.yawApply = 0.0f;
            f.ylFree = false; // yaw lock: f.ylShown stays for a relock during the blend-out
            if (f.firm) // firm feet: the latch ends with the lock; a large shown offset fades at releaseSpeed
                f.releaseTime = std::fmax(m_cfg.blendOutTime, f.firmShown / m_fcfg.releaseSpeed);
            f.firm = false;
        }
        d.firm = f.locked && f.firm;
        const float blendOut = f.releaseTime > 0.0f ? f.releaseTime : m_cfg.blendOutTime;
        f.s = f.locked ? std::fmin(1.0f, f.s + aDt / m_cfg.blendInTime) : std::fmax(0.0f, f.s - aDt / blendOut);
        const float w = Smoothstep(f.s);
        d.contact = f.contact;
        d.locked = f.locked;
        d.weight = w;
        d.offset = f.locked ? Len(f.offset) : 0.0f;
        d.replant = f.locked && f.replant; // loco C1b
        d.stepping = f.locked && f.stepping;
        d.lift = f.locked ? f.lift : 0.0f;
        d.plantRef = f.locked && f.plantRef;
        d.unplanted = d.plantRef && f.unplanted;
        d.yawOffset = d.plantRef ? f.yawApply : 0.0f;
        d.yawLockOffset = f.locked ? f.ylApply : 0.0f;
        d.yawLockFree = f.locked && ylOn && f.ylFree;
        if (f.locked)
            f.ylShown = f.ylApply * w;
        if (w <= 0.0f)
        {
            f.offset = {};
            f.releaseTime = 0.0f;
            for (math::Quat& q : f.delta)
                q = math::Quat{};
            return;
        }
        if (f.locked)
        {
            math::Vec3 target = gc.p + f.offset * (w * f.targetScale);
            if (f.lift > 0.0f) // loco C1b replant step: lifted ankle target (never in the 0.5.9 path)
                target.z += f.lift * w;
            m_solveLocked[aSide] = true;
            m_prevClampTime[aSide] = f.clampTime;
            const float yawApply = f.plantRef ? f.yawApply : f.ylApply; // reference plant model / yaw lock
            if (yawApply != 0.0f && m_toePathLen[aSide] > 0)
            {
                // planted yaw: the foot turns about its locked toe (the ankle target goes round it), weight as the position
                const math::Quat rz = legik::AxisAngle(math::Vec3{0.0f, 0.0f, 1.0f}, yawApply * w);
                const math::Vec3 toe = gl.p + f.offset * (w * f.targetScale);
                const math::Vec3 rel = math::QuatRotate(rz, gc.p - gl.p);
                const math::Vec3 yawTarget{toe.x + rel.x, toe.y + rel.y, target.z};
                const BoneTransform gcYaw{gc.p, math::QuatNormalize(math::QuatMul(rz, gc.q))};
                m_solveTarget[aSide] = yawTarget;
                Solve(aSide, gp, ga, gb, gcYaw, yawTarget, toe, d);
            }
            else
            {
                m_solveTarget[aSide] = target;
                Solve(aSide, gp, ga, gb, gc, target, gl.p, d);
            }
            // loco C1b clamp trigger (read only in replant mode): hard clamp or a target missed in the soft reach zone
            f.clampTime = (d.clamped || d.error > m_rcfg.reachError) ? f.clampTime + aDt : 0.0f;
            return;
        }
        // Blend-out in rotation space: local = nlerp(identity, delta, w) * animated local. The correction fades with
        // the animation's own joint motion, relative to its weight at release (a frozen positional offset would be amplified by the leg geometry during
        // the swing).
        const float release = ReleaseWeight(f, w);
        const int32_t bones[3] = {ia, ib, ic};
        for (int k = 0; k < 3; ++k)
        {
            BoneTransform& o = m_out[size_t(bones[k])];
            o.q = math::QuatNormalize(math::QuatMul(math::QuatNlerpShortest(math::Quat{}, f.delta[k], release), o.q));
        }
        const BoneTransform fa = Mul(gp, m_out[size_t(ia)]);
        BoneTransform fc = Mul(Mul(fa, m_out[size_t(ib)]), m_out[size_t(ic)]);
        // Sink bound of the blend-out (loco-fix 2026-11-09): the faded rotation deltas belong to
        // the leg as it was at the release; on a leg the animation folds fast (sprint -> slide entry) they took the ankle 6.5 cm below the
        // animated one (sole -3.2 cm). The lock never moves the ankle vertically (the target z is the animated ankle z), so the fade may
        // not take it more than kBlendOutSinkMax below that either: beyond, the FADED leg is lifted to that bound by the relative two-bone
        // solve (pole carried from the faded knee and preserved, foot rotation kept): identity as the lift tends to zero, so the bound
        // switches on / off without a rotation step (a solve from the animated leg did: footlock (d) leg step 25 -> 42 deg). The stored
        // deltas are untouched (the fade goes on as before) and a fade within the bound is unchanged.
#if !(defined(UTPP_FLSINK_MUTATION) && UTPP_FLSINK_MUTATION == 1) // mutation 1: no sink bound
        if (std::isfinite(fc.p.z) && fc.p.z < gc.p.z - kBlendOutSinkMax)
        {
            const BoneTransform fb = Mul(fa, m_out[size_t(ib)]);
            const legik::TwoBoneSolution s = legik::SolveTwoBone(gp, fa, fb, fc, math::Vec3{fc.p.x, fc.p.y, gc.p.z - kBlendOutSinkMax},
                                                                 gl.p, m_cfg.maxExtension, m_cfg.softExtension, true, true);
            if (s.status == legik::TwoBoneStatus::kOk && math::IsFinite(s.ankle))
            {
                for (int k = 0; k < 3; ++k)
                    m_out[size_t(bones[k])].q = s.local[k];
                fc.p = s.ankle;
                ++m_diag.blendOutLifts;
            }
        }
#endif
        d.correction = Len(fc.p - gc.p);
        if (d.correction > m_diag.maxCorrection)
            m_diag.maxCorrection = d.correction;
    }

    // Standing-stop swing contact (loco-stop-knees 2026-11-09). In an ordinary standing stop
    // the blended contact of a crossfade can rise on the SWING foot (loco film walk stop f1559: contact 0.85 while that foot is 9 cm up and
    // passes the planted foot at 3 m/s). Locked, the soft slip dragged it ~12 cm behind its animation and the blend-out carried that lag
    // straight into the other foot, which its lock holds ~10 cm ahead of its animation: both ankles in one point (0.9 cm apart). A lock still
    // blending in (a fresh lock; a relock while blending out starts at full weight and is not checked) while the other foot is planted at
    // full weight is released when its animated toe has moved more than kStopSwingMax relative to that foot's animated toe since the lock:
    // both toes of a double support move together in the character frame (also under a capsule / animation mismatch, which moves both), the
    // toe of a passing swing foot does not (offline: swing 5.0 / 11.2 cm after 1 / 2 updates, real plants <= 2 cm over the blend-in).
    bool StopSwingContact(int aSide, math::Vec3 aToe) const
    {
        const Foot& f = m_foot[aSide];
        const Foot& o = m_foot[aSide ^ 1];
        if (!m_standingStopSupport || !(f.s < 1.0f) || !o.locked || !(o.s >= 0.999f))
            return false;
        const math::Vec3 rel = aToe - m_animToe[aSide ^ 1];
        const float dx = rel.x - f.stopRel.x, dy = rel.y - f.stopRel.y;
        return dx * dx + dy * dy > kStopSwingMax * kStopSwingMax;
    }

    // Firm feet leg limits (FirmFeetConfig): the largest planar offset along aDir (unit, z = 0) from the animated ankle gc that keeps the
    // ankle target within max(animated hip-ankle distance, softExtension x leg length) of the hip ga and the knee flexion at or below
    // max(animated flexion + kneeMargin, kneeFree). Degenerate legs return 0 (no hold beyond the slip start).
    float FirmLegLimit(const BoneTransform& ga, const BoneTransform& gb, const BoneTransform& gc, math::Vec3 aDir, float aKneeMargin) const
    {
        const float thigh = Len(gb.p - ga.p), shin = Len(gc.p - gb.p);
        const math::Vec3 v = gc.p - ga.p;
        const float vv = math::Dot(v, v);
        const float d0 = std::sqrt(vv);
        if (!(thigh > 1e-4f) || !(shin > 1e-4f) || !std::isfinite(d0))
            return 0.0f;
        const float b = math::Dot(v, aDir);
        // reach: |v + s dir| <= dMax, the larger root of s^2 + 2 b s + vv - dMax^2 (vv <= dMax^2, so it is >= 0)
        const float dMax = std::fmax(d0, (thigh + shin) * m_cfg.softExtension);
        float s = -b + std::sqrt(std::fmax(0.0f, b * b - (vv - dMax * dMax)));
        // knee fold: |v + s dir| >= dMin; moving towards the hip (b < 0) the distance first reaches dMin at the smaller root
        const float flexMax = std::fmax(stridewarp::KneeFlexion(d0, thigh, shin) + aKneeMargin, m_fcfg.kneeFree);
        if (flexMax < 3.14159265f)
        {
            const float dMin2 = std::fmax(0.0f, thigh * thigh + shin * shin + 2.0f * thigh * shin * std::cos(flexMax));
            const float c = vv - dMin2;
            const float disc = b * b - c;
            if (c >= 0.0f && b < 0.0f && disc > 0.0f)
                s = std::fmin(s, -b - std::sqrt(disc));
        }
        return std::isfinite(s) ? std::fmax(s, 0.0f) : 0.0f;
    }

    static constexpr float kYawLockMinSole = 0.02f; // m, yaw lock: shortest planar heel - toe line that gives a heading

    // Displayed lock point (model space) when the stored deltas are applied with weight aW (pose not modified).
    // Delta already contains the positional blend-in weight: release it relative
    // to its captured weight, otherwise a partial contact loss applies the weight twice.
    static float ReleaseWeight(const Foot& f, float w)
    {
        return f.releaseWeight > 0.0f ? std::fmin(1.0f, w / f.releaseWeight) : 0.0f;
    }

    math::Vec3 BlendedLockPoint(int aSide, const BoneTransform& gp, float aW) const
    {
        const Foot& f = m_foot[aSide];
        BoneTransform g = gp;
        for (int k = 0; k < 3; ++k)
        {
            BoneTransform l = m_out[size_t(m_chain[aSide][k])];
            l.q = math::QuatNormalize(math::QuatMul(math::QuatNlerpShortest(math::Quat{}, f.delta[k], aW), l.q));
            g = Mul(g, l);
        }
        for (int32_t i = 0; i < m_toePathLen[aSide]; ++i)
            g = Mul(g, m_out[size_t(m_toePath[aSide][i])]);
        return g.p;
    }

    // Pelvis stage (SetPelvisPlacement). Leg data from the animated pose aIn (hips, ankles, lengths) and the foot pass (targets);
    // the pelvis bone is the common parent of both UpLegs. A zero offset leaves the foot pass output untouched.
    void ApplyPelvis(float aDt, std::span<const BoneTransform> aIn)
    {
        m_diag.pelvisOffset = m_diag.pelvisTarget = math::Vec3{};
        if (m_pathLen[0] <= 0 || m_pathLen[1] <= 0 || m_path[0][m_pathLen[0] - 1] != m_path[1][m_pathLen[1] - 1])
            return;
        const int32_t pel = m_path[0][m_pathLen[0] - 1];
        PelvisLeg legs[2];
        math::Vec3 passAnkle[2], animAnkle[2];
        for (int s = 0; s < 2; ++s)
        {
            BoneTransform gp{};
            for (int32_t i = 0; i < m_pathLen[s]; ++i)
                gp = Mul(gp, aIn[size_t(m_path[s][i])]);
            const BoneTransform ga = Mul(gp, aIn[size_t(m_chain[s][0])]);
            const BoneTransform gb = Mul(ga, aIn[size_t(m_chain[s][1])]);
            const BoneTransform gc = Mul(gb, aIn[size_t(m_chain[s][2])]);
            BoneTransform gl = gc;
            for (int32_t i = 0; i < m_toePathLen[s]; ++i)
                gl = Mul(gl, aIn[size_t(m_toePath[s][i])]);
            BoneTransform pp{};
            for (int32_t i = 0; i < m_pathLen[s]; ++i)
                pp = Mul(pp, m_out[size_t(m_path[s][i])]);
            const BoneTransform pc = Mul(Mul(Mul(pp, m_out[size_t(m_chain[s][0])]), m_out[size_t(m_chain[s][1])]), m_out[size_t(m_chain[s][2])]);
            passAnkle[s] = pc.p;
            animAnkle[s] = gc.p;
            legs[s].hip = ga.p;
            legs[s].ankle = gc.p;
            legs[s].target = m_solveLocked[s] ? m_solveTarget[s] : pc.p;
            legs[s].length = Len(gb.p - ga.p) + Len(gc.p - gb.p);
            legs[s].footLength = m_toePathLen[s] > 0 ? Len(gl.p - gc.p) : 0.0f;
        }
        const math::Vec3 off = m_pelvis.Update(aDt, legs, m_pelvisAllowed);
        m_diag.pelvisTarget = m_pelvis.Target();
        if (!(math::Dot(off, off) > 1e-10f))
            return;
        m_diag.pelvisOffset = off;
        ++m_diag.pelvisSolves;
        BoneTransform par{}; // pelvis parent (model space)
        for (int32_t i = 0; i + 1 < m_pathLen[0]; ++i)
            par = Mul(par, m_out[size_t(m_path[0][i])]);
        m_out[size_t(pel)].p = m_out[size_t(pel)].p + math::QuatRotate(math::QuatInv(par.q), off);
        for (int s = 0; s < 2; ++s)
        {
            BoneTransform gp{};
            for (int32_t i = 0; i < m_pathLen[s]; ++i)
                gp = Mul(gp, m_out[size_t(m_path[s][i])]);
            const BoneTransform ga = Mul(gp, m_out[size_t(m_chain[s][0])]);
            const BoneTransform gb = Mul(ga, m_out[size_t(m_chain[s][1])]);
            const BoneTransform gc = Mul(gb, m_out[size_t(m_chain[s][2])]);
            BoneTransform gl = gc;
            for (int32_t i = 0; i < m_toePathLen[s]; ++i)
                gl = Mul(gl, m_out[size_t(m_toePath[s][i])]);
            const bool locked = m_solveLocked[s];
            const math::Vec3 want = locked ? m_solveTarget[s] : passAnkle[s];
            const legik::TwoBoneSolution r =
                legik::SolveTwoBone(gp, ga, gb, gc, want, gl.p, m_cfg.maxExtension, m_cfg.softExtension, m_poleCarry, !locked);
            if (r.status != legik::TwoBoneStatus::kOk || !math::IsFinite(r.ankle))
                continue; // the leg follows the pelvis (fail safe: no new rotation)
            for (int k = 0; k < 3; ++k)
                m_out[size_t(m_chain[s][k])].q = r.local[k];
            if (!locked)
                continue;
            // reach diagnostics of a locked foot come from this final solve
            FootLockFootDiag& d = m_diag.foot[s];
            if (d.clamped && m_diag.clamps > 0)
                --m_diag.clamps;
            d.clamped = r.clamped;
            if (r.clamped)
                ++m_diag.clamps;
            d.correction = Len(r.ankle - animAnkle[s]);
            d.error = Len(r.ankle - want);
            if (d.correction > m_diag.maxCorrection)
                m_diag.maxCorrection = d.correction;
            Foot& f = m_foot[s];
            f.clampTime = (d.clamped || d.error > m_rcfg.reachError) ? m_prevClampTime[s] + aDt : 0.0f;
        }
    }

    // Two-bone IK in model space (shared analytic solver mm/LegIk.hpp, extracted bit-exactly from this function); writes
    // UpLeg/Leg/Foot local rotations of m_out (foot keeps its animated model-space rotation). Leaves the animated pose on any
    // non-finite result.
    void Solve(int aSide, const BoneTransform& gp, const BoneTransform& ga, const BoneTransform& gb, const BoneTransform& gc,
               math::Vec3 t, math::Vec3 aToe, FootLockFootDiag& d)
    {
        const legik::TwoBoneSolution s = legik::SolveTwoBone(gp, ga, gb, gc, t, aToe, m_cfg.maxExtension, m_cfg.softExtension, m_poleCarry);
        if (s.status == legik::TwoBoneStatus::kBadLegLength)
            return;
        if (s.clamped)
        {
            d.clamped = true;
            ++m_diag.clamps;
        }
        if (s.status == legik::TwoBoneStatus::kBadTarget)
            return;
        if (s.status == legik::TwoBoneStatus::kNonFinite)
        {
            m_foot[aSide] = Foot{};
            if (m_supportHoldSide == aSide)
                m_supportHoldEligible = false;
            ++m_diag.nonFiniteResets;
            return;
        }
        Foot& f = m_foot[aSide];
        for (int k = 0; k < 3; ++k)
        {
            math::Quat& o = m_out[size_t(m_chain[aSide][k])].q;
            f.delta[k] = math::QuatNormalize(math::QuatMul(s.local[k], math::QuatInv(o))); // local = delta * animated
            o = s.local[k];
        }
        d.correction = Len(s.ankle - gc.p);
        d.error = Len(s.ankle - t);
        if (d.correction > m_diag.maxCorrection)
            m_diag.maxCorrection = d.correction;
    }

    bool m_ok = false;
    bool m_enabled = true;
    FootLockConfig m_cfg{};
    float m_slipStart = 0.0f, m_slipHalflife = 0.04f; // 0.5.9
    float m_slipRampGoal = -1.0f, m_slipDownRate = 0.0f; // SetSlipRamp (goal < 0 = no ramp running)
    bool m_replantOn = false, m_replantStops = false;  // loco C1b
    bool m_crouchContactPolicy = false;               // explicit V2 crouch policy, off preserves legacy path
    bool m_poleCarry = false;                          // batch 2 knee fix
    bool m_plantRef = false;                           // reference plant model for new locks (SetPlantReference)
    FootPlantReferenceConfig m_pcfg{};
    bool m_yawLockOn = false; // planted foot yaw lock (SetYawLock)
    bool m_yawSettle = false; // its settle on a standing capsule (SetYawSettle)
    float m_yawStopDrag = -1.0f; // SetYawStopDrag (< 0 = off)
    float m_yawStopAngle = 1.0e9f; // SetYawStopDrag: held yaw bound (rad)
    FootYawLockConfig m_ycfg{};
    int m_supportHoldSide = -1;
    bool m_supportHoldEligible = false;
    bool m_standingStopSupport = false;
    bool m_stopFirmPlant = UTPP_FOOT_STOP_FIRM_PLANT != 0; // standing-stop firm plant (SetStopFirmPlant)
    bool m_firmOn = false;   // firm feet (SetFirmFeet)
    bool m_firmHold = false; // this update: turn / stop clip (SetFirmHold)
    bool m_firmTurn = false; // this update: the firm hold comes from a turn-in-place clip (SetFirmTurnInPlace)
    bool m_firmStrafe = false; // this update: an aimed strafe pivot plays (SetFirmStrafe)
    bool m_firmStrafeFade = false; // this update: aimed strafing (SetFirmStrafeFade)
    FirmFeetConfig m_fcfg{};
    FootReplantConfig m_rcfg{};
    uint32_t m_nb = 0;
    std::vector<int32_t> m_parents;
    std::vector<BoneTransform> m_out;
    int32_t m_chain[2][3] = {{-1, -1, -1}, {-1, -1, -1}};
    int32_t m_path[2][kMaxDepth] = {};
    int32_t m_pathLen[2] = {0, 0};
    int32_t m_toePath[2][kMaxDepth] = {};
    int32_t m_toePathLen[2] = {0, 0};
    Foot m_foot[2];
    float m_charX = 0.0f, m_charY = 0.0f, m_charYaw = 0.0f;
    float m_capsuleSpeed = 0.0f;
    float m_cos = 1.0f, m_sin = 0.0f;
    math::Vec3 m_animToe[2] = {};  // animated lock points of this update (character frame), before any correction
    math::Vec3 m_animToeVel[2] = {}; // reference plant model: animated toe world velocity of this update
    float m_animYawRate[2] = {0.0f, 0.0f}; // rad/s, animated planar foot world yaw rate of this update
    float m_animYawW[2] = {0.0f, 0.0f};    // rad, animated planar foot world yaw of this update
    float m_animHeadingW[2] = {0.0f, 0.0f};   // rad, yaw lock: animated planar heel - toe world heading of this update
    float m_animHeadingRate[2] = {0.0f, 0.0f}; // rad/s, yaw lock: its rate
    FootLockDiagnostics m_diag{};
    PelvisPlacement m_pelvis;            // pelvis stage (SetPelvisPlacement)
    bool m_pelvisOn = false;
    bool m_pelvisAllowed = false;
    bool m_solveLocked[2] = {false, false}; // this update: the foot pass solved a locked target
    math::Vec3 m_solveTarget[2] = {};       // that target (model space)
    float m_prevClampTime[2] = {0.0f, 0.0f}; // clampTime before that solve
    uint64_t m_eventSeq = 0; // loco C0: foot event sequence (not cleared by Reset, so a reader never misses a new event)
};

// Per-feed mode selection of the driver's leg tail (MotionHost.cpp ApplyLegPipelineLocked) in one place, shared with the offline replay
// (tests/FeedReplayMotion.cpp --footlock) so that both run the same policy. Stance bits: 1 = stand / sprint, 2 = crouch (kReplantStand /
// kReplantCrouch of the driver).
struct FootFeedPolicy
{
    int32_t stance = 0;              // kLocoStand 1, kLocoCrouch 2, kLocoSprint 3
    bool stops = false;              // clip class idle / stop (replant Stops profile)
    bool v2 = false;
    bool airborne = false;
    float contactScale = 1.0f;       // air area landing ramp
    int32_t replantMask = 2;
    bool airHoldGroundReplant = false;
    bool poleCarry = true;
    int32_t cancelStartSupport = -1;
    bool standingStopGate = false;   // gate open, no hold, tpp, stick <= 0.15 (driver side)
    bool classStop = false, classIdle = false;
    bool classTurn = false;          // turn / pivot / reface / turn in place (FootSlipGroup 2)
    bool classTurnInPlace = false;   // turn in place (steer::kClassTurnInPlace): firm latches pinned (FirmFeetConfig::turnKneeMargin)
    bool firmFeet = false;           // firm feet option (FootLocker::SetFirmFeet)
    bool firmGate = false;           // gate open, no hold, tpp (driver side)
    bool aimStrafePivot = false;     // a pivot clip plays in aimed strafing (MotionSetFrame::aimStrafePivot)
    bool aimStrafe = false;          // aimed strafing (MotionSetFrame::aimStrafe)
    bool yawLock = false;            // planted foot yaw lock option (FootLocker::SetYawLock)
    bool yawStopDrag = false;        // its drag bound in stop clips (FootLocker::SetYawStopDrag, host option mm.kneeOverFoot)
    bool referencePlant = UTPP_FOOT_PLANT_REFERENCE != 0; // reference plant model for stand / sprint (FootPlantReferenceConfig)
    int32_t referencePlantStopsOnly = UTPP_FOOT_PLANT_STOPS_ONLY; // ... only while 1: `stops` (idle / stop databases), 2: classStop / classIdle
};
// Per clip-class slip start of the locked toe (soft slip of the 0.5.9 path; the crouch contact policy takes min(radius, slip start) as its
// moving radius): starts (Start / StartSprint classes) and turns / pivots / refaces may drift further from the animated toe before the lock
// slides, which trades a larger ankle correction for a shorter visible slide. active = false (default) = the single slip of SetSlip.
struct FootSlipProfile
{
    bool active = false;
    float base = 0.05f;   // m, every other class (the global slip start, UTPPSetMMOffsetCatchupParams)
    float start = 0.05f;  // m, Start / StartSprint
    float turn = 0.05f;   // m, Reface / Pivot* / MoveTurn / Turn* / TurnInPlace
    float halflife = 0.02f;
    float downRate = 0.15f; // m/s, how fast the slip start may be lowered after a class change
};
// 0 = other, 1 = start, 2 = turn / pivot / reface
inline int FootSlipGroup(uint8_t aClipClass)
{
    switch (aClipClass)
    {
    case steer::kClassStart:
    case steer::kClassStartSprint: return 1;
    case steer::kClassReface:
    case steer::kClassPivot:
    case steer::kClassPivotWalk:
    case steer::kClassPivotRun:
    case steer::kClassPivotSprint:
    case steer::kClassMoveTurn:
    case steer::kClassTurnWalk:
    case steer::kClassTurnRun:
    case steer::kClassTurnSprint:
    case steer::kClassTurnInPlace: return 2;
    default: return 0;
    }
}
inline void ApplyFootSlipProfile(FootLocker& aLocker, const FootSlipProfile& aProfile, uint8_t aClipClass)
{
    if (!aProfile.active)
        return;
    const int g = FootSlipGroup(aClipClass);
    aLocker.SetSlipRamp(g == 1 ? aProfile.start : (g == 2 ? aProfile.turn : aProfile.base), aProfile.halflife, aProfile.downRate);
}
inline void ApplyFootFeedPolicy(FootLocker& aLocker, const FootFeedPolicy& p)
{
    const int32_t stanceBit = p.stance == 2 ? 2 : ((p.stance == 1 || p.stance == 3) ? 1 : 0);
    const bool stopsOk = p.referencePlantStopsOnly == 0 || (p.referencePlantStopsOnly == 1 ? p.stops : (p.classStop || p.classIdle));
    const bool reference = p.referencePlant && stopsOk && !p.airborne && p.contactScale > 0.0f && stanceBit == 1;
    aLocker.SetReplant(reference || (!p.airborne && p.contactScale > 0.0f && ((p.replantMask & stanceBit) != 0 || p.airHoldGroundReplant)),
                       p.stops);
    aLocker.SetPlantReference(reference);
    aLocker.SetCrouchContactPolicy(p.v2 && !p.airborne && p.contactScale > 0.f && p.stance == 2 && (p.replantMask & 2) != 0);
    aLocker.SetPoleCarry(p.poleCarry);
    const float k = p.airborne ? 0.0f : p.contactScale;
    aLocker.SetSupportHold(p.v2 && !p.airborne && k > 0.f && p.stance == 1 ? p.cancelStartSupport : -1);
    const bool standingStop = p.v2 && !p.airborne && k == 1.f && p.stance == 1 && p.standingStopGate;
    aLocker.SetStandingStopSupport(standingStop && p.classStop, standingStop && p.classIdle);
    // firm feet: stand / sprint on the ground in a turn or stop clip (crouch keeps its replant / contact policy)
    aLocker.SetFirmFeet(p.firmFeet);
    aLocker.SetYawLock(p.yawLock);
    // standing idle: a yaw left from a stop, a landing or a body turn returns to the stance of the clip. The other standing clips keep it:
    // turns in place hold the pivot foot, stops have their own bound below, and the idle follows them.
    aLocker.SetYawSettle(p.yawLock && p.classIdle && p.stance == 1 && !p.airborne);
    // knee over the planted foot: the 2 cm extra drag bound in stop clips (the clip pivots the planted foot on the ground); elsewhere,
    // idle clips included, the U28 bound (maxCorrection, tracked so the bound tightens smoothly when a stop starts). The bound slides
    // the stored planted yaw, so a foot bounded in the stop keeps that yaw into the idle (no snap back at the clip change); a body
    // turn over the planted foot in the idle is held as before.
    const bool stopClip = p.classStop;
    aLocker.SetYawStopDrag(!p.yawStopDrag ? -1.0f : (stopClip ? kYawStopDragExtra : 1.0e9f), stopClip ? kYawStopMaxAngle : 1.0e9f);
    const bool firmHold = p.firmFeet && p.firmGate && !p.airborne && k == 1.f && (p.stance == 1 || p.stance == 3) &&
                          (p.classTurn || p.classStop);
    aLocker.SetFirmHold(firmHold);
    aLocker.SetFirmTurnInPlace(firmHold && p.classTurnInPlace);
    aLocker.SetFirmStrafe(p.aimStrafePivot && p.classTurn);
    aLocker.SetFirmStrafeFade(p.aimStrafe);
}
} // namespace utpp::mm

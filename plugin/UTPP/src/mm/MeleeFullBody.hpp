#pragma once
// Melee full body (2026-11-09: melee goes full body; masks while moving maybe later) and the melee guard
// (2026-11-09 round 3, option a'). Header-only, no RED4ext types; unit-tested
// offline (tests/MeleeFullBodyTest.cpp). Runtime: MotionHost.cpp Feed (decisions + fades) and PublishLocked (PoseSnapshot::
// lowerScale = 1 - full-body fade weight; the guard folds into the existing upper-mask / full-body / tilt fades, no new field).
//
// The 0.6.2 upper-body mask keeps Hips, Spine and the legs (integ::IsMaskLowerBone) on MM during melee because the vanilla
// first-person melee clips have a static, crouched lower body. With the UTPP melee clips (standing lower body, planted feet,
// registered on the player root and gated by the anim wrapper variable utpp_foot_tpp) the lower body may come from the game
// too. Full body = those lower-body bones ALSO fade to the game pose, only while every condition below holds:
//   1. the script flag (UTPPSetMeleeFullBody: UTPP third person on foot and the equipped weapon's anim variable is covered by
//      the UTPP clips, arm cyberware excluded) and the user setting (UTPPSetMeleeFullBodySetting) are both on;
//   2. the v1 melee mask reason is active with the upper body on the game pose (attack / block / targeting + release hold),
//      or the guard holds the upper body with its own full-body setting on (stage 2);
//   3. the PSM.MeleeWeapon state of the feed is one whose third-person clips exist (allowed-state mask, UTPPSetMeleeFullBody
//      States; default kFullBodyDefaultStates = the attack states without ThrowAttack). Block, targeting, hold, parried,
//      deflect, the 0.3 s release hold (Idle), equipping and throws play clips that were never rebuilt (vanilla first-person
//      legs; final-mb7 coverage.txt "FOR THE DLL") -> legs stay on MM. Stage 2 of the guard adds Idle 2 only;
//   4. v1 owns the pose of the feed, third person, no release reason;
//   5. standing: stance Stand (the conditioned stance: block / targeting AimWalk = locoState 0 maps to the last stance),
//      LocomotionDetailed not reported / NotInBase / Stand / AimWalk (jump, fall, land, dodge, slide... end it at once);
//   6. on the ground: with the air feed of the frame, ungrounded for kAirSeconds ends it (debounced); without an air feed,
//      |vz| >= maxVertical ends it;
//   7. not moving: the stick is not held (move intent ends it on the same feed - block while walking keeps the legs on MM),
//      and the capsule has not been faster than kOffSpeed for kSustainSeconds of fast time (pushed / carried; dips shorter
//      than kBridgeSeconds are bridged: the pilot capsule speed alternated ~0.2 / ~0.97 m/s); after such a stretch it comes
//      back once below kOnSpeed for kBridgeSeconds. The attacks themselves move the capsule briefly (in-game pilot
//      2026-11-09: 33-66 ms at ~0.97 m/s per punch, ~0.18 s at ~3.9 m/s in combo finishers): no flicker of the legs to MM.
// The fade (integ::UpperMaskBlend, kFadeSeconds) runs both ways; with the effective gate closed (the whole body fading out) it
// holds, so the legs never flash back to MM during a full close. Root / Trajectory are never written (firstBone) as before.
// Flag off (default at DLL load): Update never returns true, the fade stays 0, lowerScale stays 1 = the previous output bit for bit.
//
// Guard: while a guard-capable melee weapon is drawn (script flag UTPPSetMeleeGuard: the fists, and the strong arms after their first
// melee action since the draw)
// and the user setting melee.guard is on, the upper body stays on the game pose (the graph's Ready / Idle pose = the guard
// once the third-person melee_idlepose is installed) between strikes too, so the mask does not drop and rise on every strike.
// Conditions (GuardGate): TPP, v1 owns the pose, the effective gate open, PSM.MeleeWeapon Idle 2 or Parried..EquipAttack 5..21
// (attack states keep it: no gap at the strike start, MeleeGate debounce), PSM.UpperBody not reported / Default / Aim
// (SwitchItems / holster end it), standing or walking / jogging (stance Stand, StandingDetail), on the ground. Fades 0.15 s
// (the upper mask's own fade). Stage 2 (melee.guardFullBody): the legs on the game pose while standing in the guard. The
// melee aim tilt may keep working through the guard (melee.guardAimTilt) so it does not fade in and out at every strike.
// All guard settings default off: then GuardGate never reports on and the driver terms are the previous ones bit for bit.

#include <cmath>
#include <cstdint>

namespace utpp::mm::melee
{
inline constexpr float kOnSpeed = 0.35f;        // m/s planar capsule speed: a sustained-speed stop ends below this ...
inline constexpr float kOffSpeed = 0.60f;       // m/s: above this ...
inline constexpr float kSustainSeconds = 0.35f; // ... for this much fast time (stick or not) -> off until below kOnSpeed
inline constexpr float kBridgeSeconds = 0.15f;  // s: a dip shorter than this neither resets the fast time nor ends the stop
inline constexpr float kAirSeconds = 0.10f;     // ungrounded (air feed) this long -> off
inline constexpr float kMaxStepDt = 0.10f;      // s: one feed advances the timers by at most this (a hitch alone trips nothing)
inline constexpr float kFadeSeconds = 0.2f;     // lower-body fade game <-> MM (smoothstep through integ::UpperMaskBlend)
inline constexpr float kReleaseFadeSeconds = 0.35f; // lower-body fade OUT after a melee weapon state ended (Why state / melee), see LegFadeOutSeconds
inline constexpr int32_t kStanceStand = 1;      // integ::kLocoStand

// ------------------------------------------------------------------------------------------------ PSM.MeleeWeapon states

// gamePSMMeleeWeapon (game 2.31 orphans.script:6830-6854; scripts/utpp.reds reports it in the PSM block, -1 = not reported)
enum PsmMeleeWeapon : int32_t
{
    kMwNotReady = 0,
    kMwEquipping = 1,
    kMwIdle = 2,
    kMwSafe = 3,
    kMwPublicSafe = 4,
    kMwParried = 5,
    kMwHold = 6,
    kMwChargedHold = 7,
    kMwBlock = 8,
    kMwTargeting = 9,
    kMwDeflect = 10,
    kMwComboAttack = 11,
    kMwFinalAttack = 12,
    kMwStrongAttack = 13,
    kMwSafeAttack = 14,
    kMwBlockAttack = 15,
    kMwSprintAttack = 16,
    kMwCrouchAttack = 17,
    kMwJumpAttack = 18,
    kMwThrowAttack = 19,
    kMwDeflectAttack = 20,
    kMwEquipAttack = 21,
    kMwLastState = 21, // Default 22 is no state of its own
};

inline constexpr uint32_t StateBit(int32_t aState) { return (aState >= 0 && aState <= kMwLastState) ? (1u << aState) : 0u; }
inline constexpr uint32_t kStatesValid = (1u << (kMwLastState + 1)) - 1u; // bits 0..21
// Attack states 11..21 without ThrowAttack 19 (the throw clips were rejected by the export gate and stay vanilla, final-mb7
// coverage.txt). Block 8 / Hold 6 / ... are added by the script (UTPPSetMeleeFullBodyStates) once their clips are installed.
inline constexpr uint32_t kFullBodyDefaultStates =
    StateBit(kMwComboAttack) | StateBit(kMwFinalAttack) | StateBit(kMwStrongAttack) | StateBit(kMwSafeAttack) |
    StateBit(kMwBlockAttack) | StateBit(kMwSprintAttack) | StateBit(kMwCrouchAttack) | StateBit(kMwJumpAttack) |
    StateBit(kMwDeflectAttack) | StateBit(kMwEquipAttack);
static_assert(kFullBodyDefaultStates == 0x37F800u);
inline constexpr bool StateAllowed(uint32_t aMask, int32_t aState) { return (StateBit(aState) & aMask) != 0; }
// UTPPSetMeleeFullBodyStates: bits 0..21 only (Int32 from the script; negative / higher bits rejected)
inline constexpr bool ValidStates(int64_t aMask) { return aMask >= 0 && (static_cast<uint64_t>(aMask) & ~uint64_t(kStatesValid)) == 0; }

// ------------------------------------------------------------------------------------------------ full body

// First condition that keeps the full body off (kWhyOn = every condition holds). Names: WhyName.
enum Why : uint8_t
{
    kWhyOn = 0,
    kWhyFlag,    // script flag or user setting off
    kWhyMelee,   // no melee mask reason / upper body not on the game pose (and no stage-2 guard)
    kWhyOwner,   // v1 does not own the pose, not third person, or a release reason
    kWhyStance,  // crouch / sprint / unknown stance
    kWhyDetail,  // LocomotionDetailed: jump, fall, land, slide, dodge, climb, ladder, crouch, sprint...
    kWhyAir,     // ungrounded >= kAirSeconds (air feed) or, without an air feed, |vz| >= maxVertical
    kWhySpeed,   // stick held (same feed) or sustained capsule speed
    kWhyState,   // PSM.MeleeWeapon state without third-person clips (not in the allowed-state mask)
    kWhyTurn,    // block held and the capsule turned while V stands: the legs go back to motion matching (turn-in-place steps)
    kWhyRagdoll, // a ragdoll episode or the native get-up (plus its settle time) owns the body
};

inline const char* WhyName(Why aWhy)
{
    switch (aWhy)
    {
    case kWhyOn: return "on";
    case kWhyFlag: return "flag";
    case kWhyMelee: return "melee";
    case kWhyOwner: return "owner";
    case kWhyStance: return "stance";
    case kWhyDetail: return "detail";
    case kWhyAir: return "air";
    case kWhySpeed: return "speed";
    case kWhyState: return "state";
    case kWhyTurn: return "turn";
    case kWhyRagdoll: return "ragdoll";
    }
    return "?";
}

struct Input
{
    bool flag = false;        // script flag AND user setting
    bool meleeMask = false;   // (mask reasons & kMaskStateMelee) && upper body from the game
    bool guard = false;       // stage 2: the guard holds the upper body AND melee.guardFullBody is on (adds Idle 2 only)
    int32_t meleeState = -1;  // PSM.MeleeWeapon of the feed (-1 = not reported -> not allowed)
    uint32_t allowedStates = kFullBodyDefaultStates; // UTPPSetMeleeFullBodyStates
    bool owner = false;       // v1 owns the feed pose && TPP && no release reason
    int32_t stance = 0;       // conditioned Locomotion state (1 stand, 2 crouch, 3 sprint)
    int32_t psmDetail = -1;   // PSM LocomotionDetailed (-1 = not reported)
    bool stickHeld = false;   // move intent (steer::StickFilter held, or |move| > its press threshold with the filter off)
    bool haveAir = false;     // the air feed of this frame arrived
    bool onGround = true;
    float vz = 0.0f;          // m/s world vertical velocity (judged only without an air feed)
    float maxVertical = 1.0f; // m/s (GateDebounceConfig::maxVertical, the mask's own limit)
    float planarSpeed = 0.0f; // m/s capsule
    float dt = 0.0f;          // s since the previous feed (timers; capped at kMaxStepDt)
    bool guardTurned = false; // GuardTurn::Latched() on a held-block state (GuardTurnReleases): the planted block legs let go
    bool ragdollHold = false; // RagdollHold::Held(): ragdoll episode / get-up running or just ended; keeps the layer off
};

// ------------------------------------------------------------------------------------------------ turning while blocking

// A standing block takes the whole body, so a capsule turned by the camera would rotate V with her feet planted. Once the capsule
// has turned kGuardTurnDeg (signed, so mouse jitter cancels out) while the block is held and V stands, the full body lets the
// legs go for the rest of that standing block: motion matching then holds the visible facing and steps round in place, as it
// does while aiming a ranged weapon. Releasing the block or moving clears it (the next standing block starts planted again).
inline constexpr float kGuardTurnDeg = 10.0f;
// Held-block states the release applies to; attacks thrown out of the block keep the full body.
inline constexpr bool GuardTurnReleases(int32_t aState)
{
    return aState == kMwIdle || aState == kMwParried || aState == kMwBlock || aState == kMwDeflect;
}
class GuardTurn
{
public:
    void Reset()
    {
        m_turnRad = 0.0f;
        m_latched = false;
    }
    // aBlockHeld = fists guard weapon drawn, UpperBody Aim; aMoving = stick held or sustained capsule speed;
    // aYawStepRad = capsule yaw change since the previous feed (wrapped).
    bool Update(bool aBlockHeld, bool aMoving, float aYawStepRad)
    {
        if (!aBlockHeld || aMoving)
        {
            Reset();
            return false;
        }
        if (std::isfinite(aYawStepRad))
            m_turnRad += aYawStepRad;
        if (std::fabs(m_turnRad) >= kGuardTurnDeg * 0.017453292f)
            m_latched = true;
        return m_latched;
    }
    bool Latched() const { return m_latched; }

private:
    float m_turnRad = 0.0f;
    bool m_latched = false;
};

// LocomotionDetailed values that still count as standing: not reported (-1), NotInBaseLocomotion 0, Stand 1 (also walking /
// jogging), AimWalk 2 (fists block / targeting raise AimWalk). Everything else (Crouch 3, Sprint 4, Slide 5, Dodge 7, Climb 8,
// Vault 9, ladder 10..13, air 14..22, lands 23..28, Knockdown 29, CrouchSprint 30, Felled 31) keeps the legs on MM. Which melee
// states may take the full body is decided by the allowed-state mask (block / targeting AimWalk only once their clips exist).
inline constexpr bool StandingDetail(int32_t aDetail) { return aDetail >= -1 && aDetail <= 2; }

// Air rule shared by the full body and the guard: with the air feed of the frame ungrounded for kAirSeconds (debounced, the
// timer is the caller's), without it |vz| >= maxVertical (or a non-finite vz).
inline bool AirStep(bool aHaveAir, bool aOnGround, float aVz, float aMaxVertical, float aDt, float& aAirT)
{
    if (aHaveAir)
    {
        aAirT = aOnGround ? 0.0f : aAirT + aDt;
        return aAirT >= kAirSeconds;
    }
    return !std::isfinite(aVz) || !(std::fabs(aVz) < aMaxVertical);
}

inline float StepDt(float aDt) { return (std::isfinite(aDt) && aDt > 0.0f) ? (aDt < kMaxStepDt ? aDt : kMaxStepDt) : 0.0f; }

class Gate
{
public:
    void Reset()
    {
        m_fastT = 0.0f;
        m_dipT = 0.0f;
        m_slowT = 0.0f;
        m_fastOff = false;
        m_airT = 0.0f;
        m_why = kWhyFlag;
        m_standing = false;
        m_onWithoutOwner = false;
    }
    // Once per feed. The speed and air timers are tracked on every call, whatever the other conditions say.
    bool Update(const Input& aIn)
    {
        const float dt = StepDt(aIn.dt);
        const float s = aIn.planarSpeed;
        const bool fast = !std::isfinite(s) || s > kOffSpeed; // a non-finite speed counts as fast (sustained rule only)
        const bool slow = std::isfinite(s) && s < kOnSpeed;
        // fast time with a short peak hold: a dip below kOffSpeed shorter than kBridgeSeconds keeps the accumulated time (the
        // dip itself does not count); a longer dip clears it
        if (fast)
        {
            m_fastT += dt;
            m_dipT = 0.0f;
        }
        else
        {
            m_dipT += dt;
            if (m_dipT >= kBridgeSeconds)
                m_fastT = 0.0f;
        }
        m_slowT = slow ? m_slowT + dt : 0.0f;
        if (m_fastOff && m_slowT >= kBridgeSeconds)
            m_fastOff = false; // below kOnSpeed for the bridge time (one slow feed of an alternation does not end the stop)
        else if (m_fastT >= kSustainSeconds)
            m_fastOff = true;
        const bool air = AirStep(aIn.haveAir, aIn.onGround, aIn.vz, aIn.maxVertical, dt, m_airT);
        const bool stateOk = StateAllowed(aIn.allowedStates, aIn.meleeState) || (aIn.guard && aIn.meleeState == kMwIdle);
        // standing and on the ground, evaluated on its own (m_why only keeps the FIRST failing reason, so Stance / Detail / Air are not
        // visible there when the flag, the melee mask, the state or the owner fails first): the chest base correction reads this
        m_standing = aIn.stance == kStanceStand && StandingDetail(aIn.psmDetail) && !air;
        m_why = !aIn.flag                        ? kWhyFlag
                : aIn.ragdollHold                ? kWhyRagdoll
                : !(aIn.meleeMask || aIn.guard)  ? kWhyMelee
                : !stateOk                       ? kWhyState
                : !aIn.owner                     ? kWhyOwner
                : aIn.stance != kStanceStand     ? kWhyStance
                : !StandingDetail(aIn.psmDetail) ? kWhyDetail
                : air                            ? kWhyAir
                : aIn.stickHeld || m_fastOff     ? kWhySpeed
                : aIn.guardTurned                ? kWhyTurn
                                                 : kWhyOn;
        // the same decision without the ownership term: whether the full body would take the body if the base pose owned it
        // (the motion driver yields on this, so the full-body layer can start while the driver runs)
        m_onWithoutOwner = aIn.flag && (aIn.meleeMask || aIn.guard) && stateOk && aIn.stance == kStanceStand &&
                           StandingDetail(aIn.psmDetail) && !air && !(aIn.stickHeld || m_fastOff) && !aIn.guardTurned &&
                           !aIn.ragdollHold;
        return m_why == kWhyOn;
    }
    bool OnWithoutOwner() const { return m_onWithoutOwner; }
    Why LastWhy() const { return m_why; }
    bool StandingGrounded() const { return m_standing; } // stance Stand + standing LocomotionDetailed + grounded, whatever else holds
    float FastSeconds() const { return m_fastT; } // s of fast time (dips < kBridgeSeconds bridged)
    bool FastOff() const { return m_fastOff; }    // sustained-speed stop active (until below kOnSpeed for kBridgeSeconds)
    float AirSeconds() const { return m_airT; }   // s ungrounded (air feed)

private:
    float m_fastT = 0.0f;
    float m_dipT = 0.0f;  // s continuously at or below kOffSpeed
    float m_slowT = 0.0f; // s continuously below kOnSpeed
    bool m_fastOff = false;
    float m_airT = 0.0f;
    Why m_why = kWhyFlag;
    bool m_standing = false;
    bool m_onWithoutOwner = false;
};

// Fade-out time of the lower body (2026-11-12): the legs leave the game pose slowly (eased kReleaseFadeSeconds) only when the
// melee state itself ended (Why state / melee) after a melee WEAPON (aLongRelease = MeleeGate::LongRelease); every other reason
// (stick, speed, air, detail, stance, owner, flag) keeps the quick kFadeSeconds - walking off must bring the legs back fast. With
// the 0.55 s mask hold the legs (0.35 s) are back on MM before the arms start to fade out: no leg / arm pop in the same moment.
inline float LegFadeOutSeconds(Why aWhy, bool aLongRelease)
{
    return (aLongRelease && (aWhy == kWhyState || aWhy == kWhyMelee)) ? kReleaseFadeSeconds : kFadeSeconds;
}

// ------------------------------------------------------------------------------------------------ ragdoll hold

// After a ragdoll episode or the native get-up the standing guard / full body wait this long before they may engage, so the last
// get-up frames and the hand-off are not shared with the guard legs.
inline constexpr float kRagdollSettleSeconds = 0.30f;

// The melee full body and the guard stay off while a ragdoll episode or the native get-up owns the body (PSM melee state can return
// to Idle as soon as the knockdown effect ends, while the get-up clip is still playing) and for kRagdollSettleSeconds afterwards.
class RagdollHold
{
public:
    void Reset() { m_left = 0.0f; m_held = false; }
    // Once per feed. aBusy = episode running / get-up owns the body. Returns whether the layers must stay off.
    bool Update(bool aBusy, float aDt)
    {
        if (aBusy)
            m_left = kRagdollSettleSeconds;
        else
            m_left = m_left > StepDt(aDt) ? m_left - StepDt(aDt) : 0.0f;
        m_held = aBusy || m_left > 0.0f;
        return m_held;
    }
    bool Held() const { return m_held; }

private:
    float m_left = 0.0f;
    bool m_held = false;
};

// ------------------------------------------------------------------------------------------------ guard

// PSM.MeleeWeapon states that keep the guard: Idle 2, Safe 3 (a friendly NPC in reach: the graph plays the lowered third-person
// melee_safepose, 17-18 cm under the guard, so the hands do not fall to the locomotion arms and come back whenever a civilian walks
// by) and Parried..EquipAttack 5..21 (attacks keep it, so the MeleeGate debounce at the strike start leaves no gap). Not: NotReady 0,
// Equipping 1 (the first draw plays the first-person melee_first_equip), PublicSafe 4 (blocked for fists by the game), not reported -1.
inline constexpr bool GuardMeleeState(int32_t aState)
{
    return aState == kMwIdle || aState == kMwSafe || (aState >= kMwParried && aState <= kMwEquipAttack);
}
// PSM.UpperBody (orphans.script:6663-6671): not reported -1, Default 0, Aim 6 keep it; SwitchItems 1 (draw / holster / swap),
// SwitchCyberware 2, Reload 3, TemporaryUnequip 4, ForceEmptyHands 5 end it.
inline constexpr bool GuardUpperBody(int32_t aUpper) { return aUpper == -1 || aUpper == 0 || aUpper == 6; }

enum GuardWhy : uint8_t
{
    kGuardOn = 0,
    kGuardFlag,   // script flag (guard-capable weapon drawn) or the user setting melee.guard off
    kGuardMask,   // upper-body mask off / not resolved
    kGuardOwner,  // v1 does not own the pose, not third person, or a release reason
    kGuardGate,   // effective gate closed (no AIR hold) or an exit-release PSM bit
    kGuardState,  // PSM.MeleeWeapon outside GuardMeleeState
    kGuardUpper,  // PSM.UpperBody outside GuardUpperBody
    kGuardStance, // conditioned stance not Stand (crouch, sprint, unknown)
    kGuardDetail, // LocomotionDetailed not standing (sprint, crouch, slide, dodge, jump, fall, land...)
    kGuardAir,    // ungrounded (same rule as the full body)
    kGuardRagdoll, // a ragdoll episode or the native get-up (plus its settle time) owns the body
};

// LocomotionDetailed values that end the guard for a SOFT reason: the player is still on the ground and the arms just belong to
// another stance (Crouch 3, Sprint 4, CrouchSprint 30). Slide, dodge, climb, vault, ladder, air, land, knockdown ... are hard ends.
inline constexpr bool SoftGuardDetail(int32_t aDetail) { return aDetail == 3 || aDetail == 4 || aDetail == 30; }

// Guard fade timing (2026-11-13, fists guard). A raise out of the locomotion arms (the draw ends in Idle, a sprint / crouch ends) is
// slower than the strike-time fade: the hands rise 66-76 cm (path 80-95 cm); 0.45 s keeps the peak hand speed near 9-10 cm per frame
// at 37 Hz instead of a 0.25 s pop (2026-12-02). The end of the guard for a SOFT reason (see GuardGate::LastSoft) uses
// the eased melee release fade (0.35 s) instead of 0.15 s, the same "no drop in 3-4 frames" rule as the release after a strike.
inline constexpr float kGuardFadeInSeconds = 0.45f;

inline const char* GuardWhyName(GuardWhy aWhy)
{
    switch (aWhy)
    {
    case kGuardOn: return "on";
    case kGuardFlag: return "flag";
    case kGuardMask: return "mask";
    case kGuardOwner: return "owner";
    case kGuardGate: return "gate";
    case kGuardState: return "state";
    case kGuardUpper: return "upper";
    case kGuardStance: return "stance";
    case kGuardDetail: return "detail";
    case kGuardAir: return "air";
    case kGuardRagdoll: return "ragdoll";
    }
    return "?";
}

struct GuardInput
{
    bool flag = false;        // UTPPSetMeleeGuard (script: guard-capable weapon drawn, UTPP third person on foot)
    bool setting = false;     // UTPPSetMeleeGuardSetting (melee.guard, default off)
    bool maskOk = false;      // upper-body mask on and resolved
    bool owner = false;       // v1 owns the feed pose && TPP && no release reason
    bool gateOpen = false;    // (effective gate 0 || AIR hold) && no exit-release PSM bit
    int32_t meleeState = -1;  // PSM.MeleeWeapon
    int32_t upperBody = -1;   // PSM.UpperBody
    int32_t stance = 0;       // conditioned Locomotion state
    int32_t psmDetail = -1;   // PSM LocomotionDetailed
    bool haveAir = false;
    bool onGround = true;
    float vz = 0.0f;
    float maxVertical = 1.0f;
    float dt = 0.0f;
    bool ragdollHold = false; // RagdollHold::Held()
};

class GuardGate
{
public:
    void Reset()
    {
        m_airT = 0.0f;
        m_why = kGuardFlag;
        m_soft = false;
        m_onWithoutOwner = false;
    }
    // Once per feed (the air timer is tracked on every call).
    GuardWhy Update(const GuardInput& aIn)
    {
        const bool air = AirStep(aIn.haveAir, aIn.onGround, aIn.vz, aIn.maxVertical, StepDt(aIn.dt), m_airT);
        m_why = !(aIn.flag && aIn.setting)          ? kGuardFlag
                : aIn.ragdollHold                   ? kGuardRagdoll
                : !aIn.maskOk                       ? kGuardMask
                : !aIn.owner                        ? kGuardOwner
                : !aIn.gateOpen                     ? kGuardGate
                : !GuardMeleeState(aIn.meleeState)  ? kGuardState
                : !GuardUpperBody(aIn.upperBody)    ? kGuardUpper
                : aIn.stance != kStanceStand        ? kGuardStance
                : !StandingDetail(aIn.psmDetail)    ? kGuardDetail
                : air                               ? kGuardAir
                                                    : kGuardOn;
        m_soft = m_why == kGuardState || m_why == kGuardStance || (m_why == kGuardDetail && SoftGuardDetail(aIn.psmDetail));
        // the same decision without the ownership term: whether the guard would hold the body if the base pose owned it (the
        // motion driver yields on this, so the guard can take the body without an ownership loop)
        m_onWithoutOwner = aIn.flag && aIn.setting && aIn.maskOk && aIn.gateOpen && GuardMeleeState(aIn.meleeState) &&
                           GuardUpperBody(aIn.upperBody) && aIn.stance == kStanceStand && StandingDetail(aIn.psmDetail) && !air &&
                           !aIn.ragdollHold;
        return m_why;
    }
    bool OnWithoutOwner() const { return m_onWithoutOwner; }
    GuardWhy LastWhy() const { return m_why; }
    // The guard is off for a soft reason (the weapon state left the guard states: holstered / drawn anew, or a crouch / sprint
    // stance): the mask may ease out slowly. False for on and for every hard reason (flag, mask, owner, closed gate, UpperBody
    // swap, air, slide, dodge, climb ...): there the arms go back to the locomotion at the quick fade, as before.
    bool LastSoft() const { return m_soft; }
    float AirSeconds() const { return m_airT; }

private:
    float m_airT = 0.0f;
    GuardWhy m_why = kGuardFlag;
    bool m_soft = false;
    bool m_onWithoutOwner = false;
};

// ------------------------------------------------------------------------------------------------ driver terms

// The terms the MMDriver Feed feeds into its fades. The guard folds into the existing ones (upper mask, full body, tilt); with
// guardWanted false every term equals the pre-guard expression (tests/MeleeFullBodyTest.cpp checks all input combinations).
struct DriverIn
{
    bool maskReasonsUpper = false; // g_maskReasons != 0 && g_maskUpperFromGame
    bool weaponMaskWanted = false; // mm.weaponUpper path
    bool aimFadeEligible = false;  // g_aimUpperFadeOn && g_maskFadeFromAim && g_maskReasons == 0
    bool meleeMask = false;        // melee mask reason with the upper body from the game, mask on and resolved
    bool guardWanted = false;      // GuardGate on
    bool guardFullSetting = false; // melee.guardFullBody
    bool guardTiltSetting = false; // melee.guardAimTilt
};

struct DriverTerms
{
    bool maskWanted = false;  // g_maskBlend wanted
    bool aimFadeLong = false; // mask fade 0.25 s (aim fade) instead of kMaskFadeSeconds
    bool fullMelee = false;   // Input::meleeMask of the full-body gate
    bool fullGuard = false;   // Input::guard of the full-body gate (stage 2)
    bool tiltWanted = false;  // g_meleeAimBlend wanted
    bool guardOnly = false;   // the guard alone holds the mask (no melee reason, no weapon mask): the raise uses kGuardFadeInSeconds
};

inline DriverTerms CombineDriverTerms(const DriverIn& aIn)
{
    DriverTerms t;
    t.maskWanted = aIn.maskReasonsUpper || aIn.weaponMaskWanted || aIn.guardWanted;
    t.aimFadeLong = aIn.aimFadeEligible && !aIn.weaponMaskWanted && !aIn.guardWanted;
    t.fullMelee = aIn.meleeMask;
    t.fullGuard = aIn.guardWanted && aIn.guardFullSetting;
    t.tiltWanted = aIn.meleeMask || (aIn.guardWanted && aIn.guardTiltSetting);
    t.guardOnly = aIn.guardWanted && !aIn.maskReasonsUpper && !aIn.weaponMaskWanted;
    return t;
}

// The two durations of the upper-mask fade (integ::UpperMaskBlend::UpdateInOut): in while the mask is wanted, out while it is not.
// aFade = integ::kMaskFadeSeconds, aAimFade = the aim fade (0.25 s), aReleaseOut = integ::kMeleeReleaseFadeOutSeconds.
// aLongOut = the melee release is armed (MotionHost g_maskLongOut: only the melee reason holds the mask, a melee weapon state ended);
// aGuardSoftOut = the guard ended for a soft reason (GuardGate::LastSoft, latched by the caller until the mask is back at 0).
// With no guard (guardOnly false, aGuardSoftOut false) this is the pre-guard pair bit for bit: in = out = aimFadeLong ? aAimFade :
// aFade, out = aReleaseOut when the melee release is armed.
struct MaskTimes
{
    float in = 0.0f;
    float out = 0.0f;
    float tiltOut = 0.0f; // the aim tilt's fade out (see aTiltLong)
};

// aTiltLong = the tilt was last wanted by the melee reason of a melee weapon (MaskTimeTracker latch). While the guard alone holds the
// mask the tilt (melee.guardAimTilt off) would otherwise unwind with the quick 0.15 s of the held mask: up to 25 deg of lean in
// 0.15 s, the fast unwind the eased release (2026-11-12) removed. It eases out over aReleaseOut instead. Without the guard tiltOut == out.
inline MaskTimes ComputeMaskTimes(const DriverTerms& aT, bool aLongOut, bool aGuardSoftOut, float aFade, float aAimFade, float aReleaseOut,
                                  bool aTiltLong = false)
{
    MaskTimes m;
    const float base = aT.aimFadeLong ? aAimFade : aFade;
    m.in = aT.guardOnly ? kGuardFadeInSeconds : base;
    m.out = (!aT.maskWanted && (aLongOut || aGuardSoftOut) && !aT.aimFadeLong) ? aReleaseOut : base;
    m.tiltOut = (!aT.tiltWanted && aT.guardOnly && aTiltLong) ? aReleaseOut : m.out;
    return m;
}

// The per-feed state of the mask fade times (MotionHost Feed owns one; tests/MeleeFullBodyTest.cpp drives the same class):
//   longOut  = the mask was last wanted by a melee WEAPON release hold only (melee reason alone, no weapon mask, no guard) -> the
//              fade out after it is the eased aReleaseOut (2026-11-12); any other holder disarms it;
//   softOut  = the guard ended for a soft reason (GuardGate::LastSoft) -> the fade out after it is eased as well (2026-11-13).
// Both latches clear once the mask is back at 0 (progress <= 0) and not wanted; softOut also when the guard is wanted again.
struct MaskTimeIn
{
    bool meleeReasonOnly = false; // g_maskReasons has the melee reason and no reason besides melee / aim
    bool weaponMaskWanted = false;
    bool guardWanted = false;
    bool guardSoft = false;       // GuardGate::LastSoft() of this feed (read when the guard has just ended)
    bool longRelease = false;     // MeleeGate::LongRelease()
    float maskProgress = 0.0f;    // UpperMaskBlend::Progress() before this feed's update
};

class MaskTimeTracker
{
public:
    void Reset()
    {
        m_longOut = false;
        m_softOut = false;
        m_guardWas = false;
        m_tiltLong = false;
    }
    MaskTimes Update(const DriverTerms& aT, const MaskTimeIn& aIn, float aFade, float aAimFade, float aReleaseOut)
    {
        if (aT.maskWanted)
            m_longOut = aIn.meleeReasonOnly && !aIn.weaponMaskWanted && !aIn.guardWanted && aIn.longRelease;
        else if (aIn.maskProgress <= 0.0f)
            m_longOut = false;
        if (aIn.guardWanted)
            m_softOut = false;
        else if (m_guardWas)
            m_softOut = aIn.guardSoft;
        else if (!aT.maskWanted && aIn.maskProgress <= 0.0f)
            m_softOut = false;
        m_guardWas = aIn.guardWanted;
        if (aT.tiltWanted)
            m_tiltLong = aIn.meleeReasonOnly && !aIn.weaponMaskWanted && aIn.longRelease;
        return ComputeMaskTimes(aT, m_longOut, m_softOut, aFade, aAimFade, aReleaseOut, m_tiltLong);
    }
    bool LongOut() const { return m_longOut; }
    bool SoftOut() const { return m_softOut; }

private:
    bool m_longOut = false;
    bool m_softOut = false;
    bool m_guardWas = false;
    bool m_tiltLong = false;
};

// ------------------------------------------------------------------------------------------------ strike out of a sprint

// A strike pressed while sprinting enters PSM.MeleeWeapon Hold 6 (ChargedHold 7 when charged) with the stance still Sprint, but the game
// graph stays in its Ready / Sprint state - the game's own first-person sprint clip - until the attack state starts (SprintAttack 16:
// the third-person attack clip from its first frame). Recorded with the katana and the two-handed blunt on both bodies: Hold 6 + Sprint
// for 7 feeds, the melee mask raised (debounced) 3 feeds before the attack state, so its fade-in showed that first-person clip at about
// 4 / 15 / 26 % on 3 frames, followed by a one-frame jump to the attack clip.
// While the upper mask has not started yet (progress 0), only the melee reason holds it, the weapon has third-person clips (script flag
// UTPPSetMeleeFullBody) and the feed reports Hold / ChargedHold with the stance Sprint, the upper body stays on MM: the mask reason
// keeps covering the gate (the legs on MM as before), the upper body and the melee aim tilt wait for the next state. Every other feed
// (standing / walking hold, a mask already up, the attack states) is the previous decision bit for bit.
inline constexpr int32_t kStanceSprint = 3; // integ::kLocoSprint

inline bool SprintHoldDefersMask(bool aCoveredWeapon, bool aMeleeReasonOnly, int32_t aMeleeState, int32_t aRawStance, float aMaskProgress)
{
#if defined(UTPP_MELEE_EDGES_MUTATION) && UTPP_MELEE_EDGES_MUTATION == 1
    // mutation check only (tests/MeleeFullBodyTest.cpp TestSprintHold): the mask rises on the hold state as before
    (void)aCoveredWeapon, (void)aMeleeReasonOnly, (void)aMeleeState, (void)aRawStance, (void)aMaskProgress;
    return false;
#else
    return aCoveredWeapon && aMeleeReasonOnly && (aMeleeState == kMwHold || aMeleeState == kMwChargedHold) &&
           aRawStance == kStanceSprint && !(aMaskProgress > 0.0f);
#endif
}

} // namespace utpp::mm::melee

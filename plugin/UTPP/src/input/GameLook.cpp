// UTPP 0.6.5 game look write: the game's FPP look = the UTPP world camera direction.
//
// Evidence (2.31, exe 3.0.80.51928 SHA-256 a7de8294...0991, Ghidra decompile;
// scripts Source\tools\ghidra\DecompileAt / RefsTo / StringXrefs / DumpPtrs /
// FuncsByDisps.java):
//  1. gameFPPCameraComponent ctor FUN_14069cff0 (vtable 0x142b031d0), param set apply FUN_14069d4e0 (headingLocked +0x3F6,
//     maintainWorldSpaceHeading +0x409, sensitivityMultX/Y +0x498/+0x49C, heading reference quaternion +0x3B0). A change of
//     headingLocked calls RotateEntityToCamera FUN_14080404c (unlock) or FUN_140804320 (lock, "OnHeadingLocked" CName).
//  2. The look is NOT stored in the component: the per-tick input update FUN_1404e1638(comp, dt, inX, inY, extX, extY, flag)
//     reads the animation graph outputs "YawInput" -> +0x42C and "PitchInput" -> +0x430 (FUN_1404e2968 via the graph
//     variable source at +0x380; 999.0 when missing), scales the input by sensitivityMult, applies
//     maintainWorldSpaceHeading (subtracts the entity's turn since +0x3B0) and calls FUN_1404e0d88(comp, dt, yawDelta,
//     pitchDelta, extYaw, extPitch), which writes the deltas into the AnimFeature_FPPCamera at +0x360 (deltaYaw +0x44,
//     deltaYawExternal +0x48, deltaPitch +0x60, deltaPitchExternal +0x64, yawMultiplier +0xC4 = rubber band factor; the
//     clamp there is "yawMultiplier * yawDelta + YawInput" against the yaw limits -> the graph integrates
//     YawInput += yawMultiplier * deltaYaw). The graph node (animAnimNode_FPPCamera) drives the camera bones.
//  3. RotateEntityToCamera: new entity yaw = quatYaw(entity world orientation) + YawInput (FUN_1402d057c = atan2(2(wz-xy),
//     1-2(x^2+z^2)) in degrees, the CET convention atan2(-x, y)); entity world orientation = *(entity+0xB0)+0xF0
//     (FUN_140520f84). So world look yaw = entity yaw + YawInput; pitch up positive (ForceDownwardPitch: -70/-70).
//  4. Why headingLocked / VehicleCombat did not hold the look: the lock only makes YawInput relative to the entity (it
//     turns with V); maintainWorldSpaceHeading subtracts the entity turn scaled by sensitivityMultX and only on the
//     mouse-input branch, and the whole update is skipped while +0x4B8 (unlock blend) > 0.
//  5. (round 2) The apply itself can change the delta: FUN_1404e32c8 reads the
//     graph variables PitchInput / PitchRef / YawInput / YawRef; when they exist, the rubber band FUN_1404e12f0 (params
//     +0x444..+0x460, limits +0x3E8 / +0x3EC / +0x3E0 / +0x3E4) returns the multiplier (+0xC4 / +0xC8) and a delta that
//     REPLACES deltaYaw / deltaPitch when it is non-zero; yawMultiplier * delta + YawInput is clamped to the yaw limits.
//     FUN_1404e1638 writes resetYawSpeed / resetPitchSpeed (+0x78 / +0x7C) before the apply (10 / 10 with external input,
//     else 0). In game they are set in exactly the ticks in which an adjustTransform turn of V lands (extZeroed ==
//     resetTicks == aheadUsed), the ticks whose look is pulled to V's heading and pitch 0 (tau ~0.1 s): a written tick
//     clears them together with the external deltas.
// Fix: detour FUN_1404e0d88. While a target is set (UTPPSetGameLook, game thread, expires after 0.25 s) and the heading is
// locked, the yaw / pitch delta of the player's FPP camera component is replaced by the delta that brings YawInput /
// PitchInput to (targetYaw - entityYaw, targetPitch) (0.6.5b: feed-forward + low-gain feedback, stable for a graph delay
// of 0 or 1 tick, divergence trip on unexplained error growth: GameLookCore.hpp); the external deltas are zeroed.
// Otherwise the call passes through unchanged. Hot path: atomics, a try-lock and SEH reads.
// 0.6.5b: UTPPSetGameLook(yaw, pitch, entityYawAheadDeg): the entity turn utpp_bodyturn requested for the coming tick (its
// adjustTransform lands after this camera update in the same tick - measured, GameLookCore.hpp "ahead order"); used once by
// the next write (one-shot), so the look does not turn with V for a tick and then get pulled back (in game: up to 18 deg /
// frame at 60 fps while aim align ran). Round 2 (2026-10-13 review): a call with ahead 0 no longer clears a pending,
// unconsumed ahead (the camera's own call later in the same CET frame used to drop utpp_bodyturn's step); non-zero
// aheads add up until the next write consumes them (stale after the target TTL). The ticks around an ahead are override
// ticks for the controller (the game overrides the FPP look while adjustTransform turns V: log 01:05 / 01:25).
// Round 2 diagnostics (read only, after the game's apply): the feature delta / multipliers the graph integrates (fed back to
// the controller's prediction: Controller::NoteApplied), how often the apply changed our delta (rubber band / yaw clamp),
// resetYawSpeed / resetPitchSpeed (+0x78 / +0x7C) as the input update set them (before the write cleared them) and the override
// weight (+0xDC) - to identify the mechanism of the override in game. A trip turns the write off for kTripCooldown s, then
// SetTarget re-arms it (at most kMaxTrips per game session; was: off for the session).
// Install checks (fail closed): the code places of the selected layout (the apply prologue, its only call site in the per-tick
// update with feature +0x360, the YawInput / PitchInput refresh, the graph variable read with +0x380 and the entity
// orientation +0xB0 / +0xF0) are checked by GameLookCore.hpp sites::Check; the guard on RotateEntityToCamera is optional.
// 2026-10-28 vehicle edge zeroing (OnFeed, GameLookCore.hpp EdgeZero): after the PSM vehicle bit clears in third person the
// hook drives YawInput to 0 for 0.3 s (no heading lock or target needed; pitch untouched), so the on-foot controller has no
// look offset to turn V onto (unmount swivel, feed yaw +10.9 -> -8.3 in 0.2 s). The component is resolved at the edge.
// Traversal look hold (setting traversal.keepFacing, default on; GameLookCore.hpp TravLook): while the game's own vault or
// climb runs in third person the normal write pauses and the look is held along V (YawInput driven to 0, the
// RotateEntityToCamera read zeroed), so the game does not turn V onto the camera direction; the write resumes as a first
// write at the end. A per-frame trace of the traversal (mm.trace, throttled) shows the mechanism with the setting on or off.
// The RotateEntityToCamera read is also zeroed while the look write is live and UTPP Locomotion steers V's heading
// (RotateZeroGate aOwnHeading): a heading unlock in that state (slide end) does not swing V onto the camera direction. With
// Locomotion off (aiming, body carry, workspots) the game's turn onto the look stays.
// Runtime checks (per SetTarget): RTTI sizes / property offsets, the component of the player (GetFPPCameraComponent, owner
// +0x50), the feature type at +0x360, the graph source at +0x380, and the raw entity yaw against GetWorldOrientation.

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>

#include <intrin.h>

#include <RED4ext/RED4ext.hpp>
#include <RED4ext/Scripting/CProperty.hpp>
#include <RED4ext/Scripting/Natives/Quaternion.hpp>
#include <RED4ext/Scripting/Utils.hpp>

#include "../CommonUtil.hpp"
#include "../PluginLog.hpp"
#include "../Arming.hpp"
#include "../GameBuild.hpp"
#include "GameLook.hpp"
#include "GameLookCore.hpp"
#include "Locomotion.hpp"

namespace utpp::gamelook
{
namespace
{
// gameFPPCameraComponent (size 0x510)
constexpr uint32_t kCompSize = 0x510;
constexpr uint32_t kOffOwner = 0x50;          // entIComponent owner (RED4ext.SDK entIComponent.hpp)
constexpr uint32_t kOffFeature = 0x360;       // AnimFeature_FPPCamera* (unreflected)
constexpr uint32_t kOffVarSource = 0x380;     // graph variable source (unreflected)
constexpr uint32_t kOffPitchMin = 0x3E0;      // reflected
constexpr uint32_t kOffPitchMax = 0x3E4;      // reflected
constexpr uint32_t kOffYawMaxLeft = 0x3E8;    // reflected
constexpr uint32_t kOffYawMaxRight = 0x3EC;   // reflected
constexpr uint32_t kOffHeadingLocked = 0x3F6; // reflected
constexpr uint32_t kOffYawInput = 0x42C;      // unreflected: graph output YawInput
constexpr uint32_t kOffPitchInput = 0x430;    // unreflected: graph output PitchInput
constexpr uint32_t kOffSensX = 0x498;         // reflected
constexpr uint32_t kOffUnlockBlend = 0x4B8;   // unreflected: unlock blend (the apply skips the update while > 0)
// entEntity / entIPlacedComponent
constexpr uint32_t kOffTransformComp = 0xB0; // entEntity transformComponent (SDK entEntity.hpp)
constexpr uint32_t kOffWorldRot = 0xF0;      // IPlacedComponent world orientation (FUN_140520f84)
// animAnimFeature_FPPCamera
constexpr uint32_t kFeatSize = 0x100;
constexpr uint32_t kOffFeatDeltaYaw = 0x44;
constexpr uint32_t kOffFeatDeltaPitch = 0x60;
constexpr uint32_t kOffFeatResetYaw = 0x78;   // resetYawSpeed (written by FUN_1404e1638 before the apply)
constexpr uint32_t kOffFeatResetPitch = 0x7C; // resetPitchSpeed
constexpr uint32_t kOffFeatYawMult = 0xC4;
constexpr uint32_t kOffFeatPitchMult = 0xC8;
constexpr uint32_t kOffFeatOverride = 0xDC;   // override (weight)

constexpr int64_t kTtlNs = 250'000'000; // a target (and a pending ahead) older than this is not written
constexpr float kEntityYawTolerance = 1.0f;

using Apply_t = void (*)(void*, float, float, float, float, float);
using LookVars_t = bool (*)(void*, float*); // round 3: graph look read (comp, out[4])

const RED4ext::v1::Sdk* g_sdk = nullptr;
RED4ext::v1::PluginHandle g_handle = nullptr;
Apply_t g_origApply = nullptr;
// round 3: RotateEntityToCamera's look read (GameLookCore.hpp sites::Addresses::lookRead / rotateRet)
LookVars_t g_origLookVars = nullptr;
void* g_targetLookVars = nullptr;
uintptr_t g_rotRet = 0; // absolute return address of the read call inside RotateEntityToCamera
std::atomic<bool> g_rotHook{false};
std::atomic<uint64_t> g_rotCalls{0}, g_rotZeroed{0}, g_rotPassed{0}, g_rotNotValue{0};
std::atomic<float> g_rotLastYaw{0}, g_rotLastEntYaw{0};
std::atomic<int64_t> g_rotLastNs{0};
std::atomic<bool> g_rotLastZeroed{false};
void* g_target = nullptr;

std::atomic<bool> g_installed{false};
std::atomic<void*> g_comp{nullptr};
std::atomic<void*> g_owner{nullptr};
std::atomic<bool> g_active{false};
std::atomic<float> g_targetYaw{0.0f};
std::atomic<float> g_targetPitch{0.0f};
std::atomic<float> g_ahead{0.0f}; // 0.6.5b: entity yaw turn expected in the next tick (consumed by a write; round 2: summed)
std::atomic<int64_t> g_aheadStampNs{0}; // round 2: time of the last non-zero ahead (a pending one older than kTtlNs is dropped)
std::atomic<int64_t> g_stampNs{0};
std::atomic<bool> g_resetReq{false};
std::atomic<bool> g_rearmReq{false}; // round 2: SetTarget re-armed the write after a trip (Controller::Rearm on the next write)
std::atomic_flag g_busy = ATOMIC_FLAG_INIT;
Controller g_ctl; // only inside g_busy

// counters / last values (relaxed)
std::atomic<uint64_t> g_calls{0}, g_callsComp{0}, g_writes{0}, g_stale{0}, g_busyCount{0}, g_faults{0}, g_ownerMismatch{0},
    g_skipNotLocked{0}, g_skipSentinel{0}, g_skipNonFinite{0}, g_skipTripped{0}, g_extZeroed{0}, g_featFaults{0},
    g_aheadUsed{0}, g_aheadN{0}, g_aheadDiscN{0}, g_aheadStale{0}, g_ovrTicks{0}, g_releases{0}, g_featYawRepl{0},
    g_featPitchRepl{0}, g_featReplOvr{0}, g_resetTicks{0}, g_overrideTicks{0};
std::atomic<float> g_lastEntYaw{0}, g_lastYawIn{0}, g_lastPitchIn{0}, g_lastYawDelta{0}, g_lastPitchDelta{0},
    g_lastDesiredYaw{0}, g_lastDesiredPitch{0}, g_lastFeatYaw{0}, g_lastFeatPitch{0}, g_lastYawMult{1}, g_lastPitchMult{1},
    g_maxAbsYawDelta{0}, g_lastErrYaw{0}, g_lastErrPitch{0}, g_lastRawErrYaw{0}, g_lastRawErrPitch{0}, g_lastFfYaw{0},
    g_lastFfPitch{0}, g_lastAhead{0}, g_lastAheadEff{0}, g_maxAbsErr{0}, g_lastRelease{0}, g_maxRelease{0},
    g_lastResetYaw{0}, g_lastResetPitch{0}, g_lastOverride{0}, g_maxFeatYawDiff{0}, g_maxFeatPitchDiff{0},
    g_yawMaxLeft{0}, g_yawMaxRight{0};
std::atomic<double> g_aheadAbs{0}, g_aheadNoFeed{0}, g_resAfter{0}, g_resBefore{0}, g_resLate{0};
std::atomic<int> g_lag{0}; // diagnostic hint only (0.6.5b: never used for the command)
std::atomic<int> g_aheadOrder{0};
std::atomic<uint32_t> g_lagSwitches{0}, g_aheadOrderSwitches{0};
std::atomic<bool> g_tripped{false};
std::atomic<float> g_tripErr{0}, g_tripFrom{0}, g_tripChurn{0};
std::atomic<int> g_tripKind{0}, g_tripCount{0};
std::atomic<int64_t> g_tripAtNs{0};

// 2026-10-28 vehicle edge zeroing (GameLookCore.hpp EdgeZero). Published by OnFeed (game thread): the edge values, then
// the sequence, then the arm time (0 = no window). Hook state only inside g_busy.
std::atomic<int64_t> g_edgeArmNs{0};
std::atomic<int64_t> g_exitArmNs{0}; // round 2: PSM exit start in third person (0 = no exit phase)
std::atomic<uint64_t> g_exitExpired{0};
std::atomic<uint32_t> g_edgeSeq{0};
std::atomic<float> g_edgeEntYaw0{0};
EdgeZero g_edge;            // only inside g_busy
uint32_t g_edgeSeenSeq = 0; // only inside g_busy
bool g_edgeEnded = false;   // only inside g_busy
// window results (written by the hook, read by the report on the game thread)
std::atomic<int> g_edgeTicks{0}, g_edgeWrites{0}, g_edgeCorr{0}, g_edgeLocked{0}, g_edgeSentinel{0}, g_edgeNonFinite{0},
    g_edgeBlend{0}, g_edgeFeatRepl{0}, g_edgeOwnerMiss{0}, g_edgeBusy{0};
std::atomic<float> g_edgeFirstYawIn{0}, g_edgeLastYawIn{0}, g_edgeLastEntYaw{0}, g_edgeMaxDrift{0}, g_edgeFirstMs{-1},
    g_edgeMaxDelta{0};
std::atomic<uint64_t> g_edgeArms{0}, g_edgeWritesTotal{0};

// Traversal look hold (GameLookCore.hpp TravLook; setting traversal.keepFacing, default on). Published by the game thread
// (state enter / feed): the sequence, then the hold flag. Hook state only inside g_busy.
std::atomic<bool> g_travKeep{true};   // the setting (default on)
std::atomic<bool> g_travHold{false};  // hold window open
TravStick g_travStick;                 // hook side: the stick turn of the hold and the way back
std::atomic<float> g_travStickDeg{0.0f};
std::atomic<int64_t> g_travStickNs{0};
std::atomic<bool> g_travSprint{false}; // game thread: the feed's locomotion state is a sprint
std::atomic<int64_t> g_travFeedNs{0}; // last locomotion feed or hold start; a hold without feeds ends (kTravStaleNs)
std::atomic<bool> g_travTrace{false}; // diagnostic trace window (traversal in third person while mm.trace is on)
std::atomic<uint32_t> g_travSeq{0};
EdgeZero g_travZero;        // only inside g_busy
uint32_t g_travSeenSeq = 0; // only inside g_busy
// hook values for the trace and the window summary (relaxed)
std::atomic<uint64_t> g_travTicks{0}, g_travWritesTotal{0}, g_travRotZeroed{0}, g_travOwnerMiss{0};
std::atomic<float> g_travEntYaw{0}, g_travYawIn{0}, g_travBlend{0}, g_travLastDelta{0};
std::atomic<bool> g_travLocked{false};
std::atomic<int64_t> g_travTickNs{0};

// cold (game thread)
std::mutex g_coldMutex;
std::string g_installWhy = "not installed (Install not called)";
std::string g_lastWhy = "-";        // last SetTarget failure (or "ok")
uint64_t g_sets = 0, g_setFails = 0, g_stops = 0, g_onLogs = 0, g_aheadSets = 0, g_aheadBad = 0, g_lagLogs = 0,
         g_rearms = 0;
bool g_rttiChecked = false;
bool g_rttiOk = false;
std::string g_rttiWhy;
RED4ext::CClass* g_fppCls = nullptr;
uint64_t g_featHash = 0;
float g_lastEntYawCheck = 0.0f; // |raw - RTTI| of the last SetTarget
int g_loggedLag = 0;
int g_loggedOrder = 0;
bool g_loggedTrip = false;
VehicleEdge g_vehEdge;        // feed edge detection
uint64_t g_edgeCallsAtArm = 0; // g_callsComp at the arm (hook calls for the component during the window)
uint64_t g_edgeNoTpp = 0, g_edgeCancels = 0, g_edgeArmFails = 0, g_edgeLogs = 0;
std::string g_edgeLast = "-"; // last edge result (status)
uint64_t g_exitStarts = 0, g_exitNoTpp = 0;       // round 2: exit starts seen / not in third person
float g_exitEntYaw0 = 0.0f, g_exitYawIn0 = 0.0f; // at the exit start
// traversal look hold, game thread (g_coldMutex)
TravLook g_travLook;
uint64_t g_travLogs = 0, g_travArmFails = 0;
float g_travEntYaw0 = 0.0f;              // entity yaw at the window start (hook read)
uint64_t g_travTicksAt = 0, g_travWritesAt = 0, g_travRotZeroedAt = 0; // counters at the window start
// diagnostic trace (mm.trace): one line per kTravTraceStepNs at most, kTravTraceMaxLines per window
constexpr int64_t kTravTraceStepNs = 50'000'000;
constexpr int kTravTraceMaxLines = 60;
bool g_travTraceOn = false;
int64_t g_travTraceT0 = 0, g_travTraceLastNs = 0;
int g_travTraceLines = 0;
uint64_t g_travTraceRotAt = 0;
int g_travTraceLocked = -1; // heading lock seen by the last trace line (-1 = none yet)

using pluginlog::LogInfo;
using pluginlog::LogWarn;

int64_t NowNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

// Hook side: the hold flag, ended when no locomotion feed came for kTravStaleNs (the feed alone closes the window, so a
// stopped feed - motion switched off during a climb - must not hold the look for the rest of the session).
constexpr int64_t kTravStaleNs = 1000000000; // 1 s
bool TravHoldLive()
{
    if (!g_travHold.load(std::memory_order_acquire))
        return false;
    if (NowNs() - g_travFeedNs.load(std::memory_order_relaxed) <= kTravStaleNs)
        return true;
    if (g_travHold.exchange(false, std::memory_order_acq_rel))
        g_resetReq.store(true, std::memory_order_relaxed); // the normal write restarts as a first write
    return false;
}

// Hook side, g_busy held: the stick turn of this look tick for the input reader.
void PublishTravStick(bool aHold, bool aTarget, float aEntityYaw, float aYawInput, float aDelta)
{
    if (!aHold && !g_travStick.open)
        return;
    g_travStickDeg.store(g_travStick.Step(aHold, aTarget, g_targetYaw.load(std::memory_order_relaxed), aEntityYaw, aYawInput, aDelta),
                         std::memory_order_relaxed);
    g_travStickNs.store(NowNs(), std::memory_order_release);
}

struct CompRead
{
    float yawIn, pitchIn, pitchMin, pitchMax, yawMaxLeft, yawMaxRight, unlockBlend;
    bool locked;
    void* owner;
    float q[4];
    bool hasRot;
};

// No C++ objects with destructors in the SEH helpers.
bool SehReadComp(const uint8_t* aComp, CompRead* aOut)
{
    __try
    {
        aOut->yawIn = *reinterpret_cast<const float*>(aComp + kOffYawInput);
        aOut->pitchIn = *reinterpret_cast<const float*>(aComp + kOffPitchInput);
        aOut->pitchMin = *reinterpret_cast<const float*>(aComp + kOffPitchMin);
        aOut->pitchMax = *reinterpret_cast<const float*>(aComp + kOffPitchMax);
        aOut->yawMaxLeft = *reinterpret_cast<const float*>(aComp + kOffYawMaxLeft);
        aOut->yawMaxRight = *reinterpret_cast<const float*>(aComp + kOffYawMaxRight);
        aOut->unlockBlend = *reinterpret_cast<const float*>(aComp + kOffUnlockBlend);
        aOut->locked = *reinterpret_cast<const uint8_t*>(aComp + kOffHeadingLocked) != 0;
        aOut->owner = *reinterpret_cast<void* const*>(aComp + kOffOwner);
        aOut->hasRot = false;
        if (aOut->owner)
        {
            const uint8_t* tc = *reinterpret_cast<const uint8_t* const*>(static_cast<const uint8_t*>(aOut->owner) +
                                                                         kOffTransformComp);
            if (tc)
            {
                std::memcpy(aOut->q, tc + kOffWorldRot, sizeof(aOut->q));
                aOut->hasRot = true;
            }
        }
        return true;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return false;
    }
}

struct FeatRead
{
    float yaw, pitch, yawMult, pitchMult, resetYaw, resetPitch, ovr;
};

bool SehReadFeature(const uint8_t* aComp, FeatRead* aOut)
{
    __try
    {
        const uint8_t* feat = *reinterpret_cast<const uint8_t* const*>(aComp + kOffFeature);
        if (!feat)
            return false;
        aOut->yaw = *reinterpret_cast<const float*>(feat + kOffFeatDeltaYaw);
        aOut->pitch = *reinterpret_cast<const float*>(feat + kOffFeatDeltaPitch);
        aOut->yawMult = *reinterpret_cast<const float*>(feat + kOffFeatYawMult);
        aOut->pitchMult = *reinterpret_cast<const float*>(feat + kOffFeatPitchMult);
        aOut->resetYaw = *reinterpret_cast<const float*>(feat + kOffFeatResetYaw);
        aOut->resetPitch = *reinterpret_cast<const float*>(feat + kOffFeatResetPitch);
        aOut->ovr = *reinterpret_cast<const float*>(feat + kOffFeatOverride);
        return true;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return false;
    }
}

// resetYawSpeed / resetPitchSpeed of this tick -> 0 (a written tick, before the game's apply); aYaw / aPitch: the values the
// input update had set (unchanged on a failure).
bool SehClearReset(uint8_t* aComp, float* aYaw, float* aPitch)
{
    __try
    {
        uint8_t* feat = *reinterpret_cast<uint8_t**>(aComp + kOffFeature);
        if (!feat)
            return false;
        float* yaw = reinterpret_cast<float*>(feat + kOffFeatResetYaw);
        float* pitch = reinterpret_cast<float*>(feat + kOffFeatResetPitch);
        *aYaw = *yaw;
        *aPitch = *pitch;
        *yaw = 0.0f;
        *pitch = 0.0f;
        return true;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return false;
    }
}

// 0 ok, 1 owner != player, 2 no feature, 3 feature type, 4 no graph source, 5 no entity transform, -1 fault
int SehCheckComp(uint8_t* aComp, void* aPlayer, uint64_t aFeatHash, float* aRawYaw)
{
    __try
    {
        if (*reinterpret_cast<void**>(aComp + kOffOwner) != aPlayer)
            return 1;
        auto* feat = *reinterpret_cast<RED4ext::IScriptable**>(aComp + kOffFeature);
        if (!feat)
            return 2;
        RED4ext::CClass* t = feat->GetType();
        if (!t || t->name.hash != aFeatHash)
            return 3;
        if (!*reinterpret_cast<void**>(aComp + kOffVarSource))
            return 4;
        const uint8_t* tc = *reinterpret_cast<const uint8_t* const*>(static_cast<const uint8_t*>(aPlayer) + kOffTransformComp);
        if (!tc)
            return 5;
        float q[4];
        std::memcpy(q, tc + kOffWorldRot, sizeof(q));
        *aRawYaw = YawFromQuat(q[0], q[1], q[2], q[3]);
        return 0;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return -1;
    }
}

using util::HexAt;
using util::SehBytesEqual;
using util::SehCopy;

void StoreMax(std::atomic<float>& aMax, float aV)
{
    float cur = aMax.load(std::memory_order_relaxed);
    while (aV > cur && !aMax.compare_exchange_weak(cur, aV, std::memory_order_relaxed))
    {
    }
}

void DetourApply(void* aComp, float aDt, float aYaw, float aPitch, float aExtYaw, float aExtPitch)
{
    g_calls.fetch_add(1, std::memory_order_relaxed);
    bool wrote = false;
    bool locked = false; // g_busy held (round 2: until the feature after the game's apply went to the controller)
    bool wroteOvr = false;
    float wroteYaw = 0.0f, wrotePitch = 0.0f;
    void* comp = g_comp.load(std::memory_order_acquire);
    // traversal look hold (traversal.keepFacing): the normal write pauses, the block below holds the look along V
    const bool travHold = TravHoldLive();
    if (comp && aComp == comp)
    {
        g_callsComp.fetch_add(1, std::memory_order_relaxed);
        if (g_active.load(std::memory_order_acquire) && !travHold)
        {
            const int64_t now = NowNs();
            if (now - g_stampNs.load(std::memory_order_relaxed) > kTtlNs)
            {
                g_stale.fetch_add(1, std::memory_order_relaxed);
                g_resetReq.store(true, std::memory_order_relaxed);
                g_ahead.store(0.0f, std::memory_order_relaxed);
            }
            else if (!g_busy.test_and_set(std::memory_order_acquire))
            {
                locked = true;
                if (g_rearmReq.exchange(false, std::memory_order_relaxed))
                    g_ctl.Rearm(); // round 2: re-armed by SetTarget after the trip cooldown (history reset too)
                if (g_resetReq.exchange(false, std::memory_order_relaxed))
                    g_ctl.ResetHistory();
                CompRead r{};
                if (!SehReadComp(static_cast<const uint8_t*>(aComp), &r))
                    g_faults.fetch_add(1, std::memory_order_relaxed);
                else if (r.owner != g_owner.load(std::memory_order_relaxed) || !r.hasRot)
                    g_ownerMismatch.fetch_add(1, std::memory_order_relaxed);
                else
                {
                    Inputs in;
                    in.targetYaw = g_targetYaw.load(std::memory_order_relaxed);
                    in.targetPitch = g_targetPitch.load(std::memory_order_relaxed);
                    in.entityYaw = YawFromQuat(r.q[0], r.q[1], r.q[2], r.q[3]);
                    in.yawInput = r.yawIn;
                    in.pitchInput = r.pitchIn;
                    in.pitchMin = r.pitchMin;
                    in.pitchMax = r.pitchMax;
                    in.yawMaxLeft = r.yawMaxLeft;
                    in.yawMaxRight = r.yawMaxRight;
                    in.headingLocked = r.locked;
                    // 0.6.5b: the entity turn requested for this tick (consumed; round 2: dropped when older than the
                    // target TTL - no write consumed it) and the tick time (divergence window)
                    in.aheadYaw = g_ahead.exchange(0.0f, std::memory_order_relaxed);
                    if (in.aheadYaw != 0.0f && now - g_aheadStampNs.load(std::memory_order_relaxed) > kTtlNs)
                    {
                        g_aheadStale.fetch_add(1, std::memory_order_relaxed);
                        in.aheadYaw = 0.0f;
                    }
                    in.dt = aDt;
                    // round 2: the rubber band factors of the last apply (compensated by the controller)
                    in.yawMult = g_lastYawMult.load(std::memory_order_relaxed);
                    in.pitchMult = g_lastPitchMult.load(std::memory_order_relaxed);
                    g_yawMaxLeft.store(r.yawMaxLeft, std::memory_order_relaxed);
                    g_yawMaxRight.store(r.yawMaxRight, std::memory_order_relaxed);
                    const Output o = g_ctl.Step(in);
                    PublishTravStick(false, true, in.entityYaw, r.yawIn, o.write ? o.yawDelta : 0.0f);
                    g_lastEntYaw.store(in.entityYaw, std::memory_order_relaxed);
                    g_lastYawIn.store(r.yawIn, std::memory_order_relaxed);
                    g_lastPitchIn.store(r.pitchIn, std::memory_order_relaxed);
                    g_lag.store(g_ctl.lag, std::memory_order_relaxed);
                    g_lagSwitches.store(g_ctl.lagSwitches, std::memory_order_relaxed);
                    g_aheadN.store(g_ctl.aheadN, std::memory_order_relaxed);
                    g_aheadDiscN.store(g_ctl.aheadDiscN, std::memory_order_relaxed);
                    g_aheadAbs.store(g_ctl.aheadAbs, std::memory_order_relaxed);
                    g_aheadNoFeed.store(g_ctl.aheadNoFeed, std::memory_order_relaxed);
                    g_resAfter.store(g_ctl.resAfter, std::memory_order_relaxed);
                    g_resBefore.store(g_ctl.resBefore, std::memory_order_relaxed);
                    g_resLate.store(g_ctl.resLate, std::memory_order_relaxed);
                    g_aheadOrder.store(static_cast<int>(g_ctl.aheadOrder), std::memory_order_relaxed);
                    g_aheadOrderSwitches.store(g_ctl.aheadOrderSwitches, std::memory_order_relaxed);
                    g_ovrTicks.store(g_ctl.ovrTicks, std::memory_order_relaxed);
                    g_releases.store(g_ctl.releases, std::memory_order_relaxed);
                    g_lastRelease.store(g_ctl.lastRelease, std::memory_order_relaxed);
                    g_maxRelease.store(g_ctl.maxRelease, std::memory_order_relaxed);
                    StoreMax(g_maxAbsErr, g_ctl.TakeMaxErr());
                    if (o.trippedNow)
                    {
                        g_tripErr.store(g_ctl.tripErr, std::memory_order_relaxed);
                        g_tripFrom.store(g_ctl.tripFrom, std::memory_order_relaxed);
                        g_tripChurn.store(g_ctl.tripChurn, std::memory_order_relaxed);
                        g_tripKind.store(g_ctl.tripKind, std::memory_order_relaxed);
                        g_tripCount.store(g_ctl.tripCount, std::memory_order_relaxed);
                        g_tripAtNs.store(now, std::memory_order_relaxed);
                        g_tripped.store(true, std::memory_order_relaxed);
                    }
                    if (o.write)
                    {
                        aYaw = o.yawDelta;
                        aPitch = o.pitchDelta;
                        if (aExtYaw != 0.0f || aExtPitch != 0.0f)
                            g_extZeroed.fetch_add(1, std::memory_order_relaxed);
                        aExtYaw = 0.0f;
                        aExtPitch = 0.0f;
                        g_lastYawDelta.store(o.yawDelta, std::memory_order_relaxed);
                        g_lastPitchDelta.store(o.pitchDelta, std::memory_order_relaxed);
                        g_lastDesiredYaw.store(o.desiredYaw, std::memory_order_relaxed);
                        g_lastDesiredPitch.store(o.desiredPitch, std::memory_order_relaxed);
                        g_lastErrYaw.store(o.errYaw, std::memory_order_relaxed);
                        g_lastErrPitch.store(o.errPitch, std::memory_order_relaxed);
                        g_lastRawErrYaw.store(o.rawErrYaw, std::memory_order_relaxed);
                        g_lastRawErrPitch.store(o.rawErrPitch, std::memory_order_relaxed);
                        g_lastFfYaw.store(o.ffYaw, std::memory_order_relaxed);
                        g_lastFfPitch.store(o.ffPitch, std::memory_order_relaxed);
                        g_lastAhead.store(in.aheadYaw, std::memory_order_relaxed);
                        g_lastAheadEff.store(o.aheadEff, std::memory_order_relaxed);
                        if (in.aheadYaw != 0.0f)
                            g_aheadUsed.fetch_add(1, std::memory_order_relaxed);
                        StoreMax(g_maxAbsYawDelta, std::fabs(o.yawDelta));
                        g_writes.fetch_add(1, std::memory_order_relaxed);
                        wrote = true;
                        wroteOvr = o.ovr;
                        wroteYaw = o.yawDelta;
                        wrotePitch = o.pitchDelta;
                    }
                    else
                    {
                        switch (o.skip)
                        {
                        case Skip::NotLocked:
                            g_skipNotLocked.fetch_add(1, std::memory_order_relaxed);
                            break;
                        case Skip::Sentinel:
                            g_skipSentinel.fetch_add(1, std::memory_order_relaxed);
                            break;
                        case Skip::NonFinite:
                            g_skipNonFinite.fetch_add(1, std::memory_order_relaxed);
                            break;
                        default:
                            g_skipTripped.fetch_add(1, std::memory_order_relaxed);
                            break;
                        }
                    }
                }
            }
            else
                g_busyCount.fetch_add(1, std::memory_order_relaxed);
        }
    }
    // 2026-10-28 vehicle edge zeroing: from the PSM exit start (VehicleExitStart, third person) through the exit and for
    // kEdgeZeroSeconds after the vehicle edge the yaw delta drives YawInput to 0 (no write when the normal write already
    // wrote this tick), so RotateEntityToCamera at the unmount finds no look offset; the entity yaw drift is tracked from
    // the edge until the report (kEdgeReportSeconds, OnFeed clears the edge arm time). Pitch and the external pitch pass
    // unchanged.
    // Traversal look hold (GameLookCore.hpp TravLook): YawInput driven to 0 like the vehicle edge (EdgeZero step, own
    // instance, reset at each window); the trace window only reads (entity yaw, YawInput, heading lock, unlock blend).
    bool travWrote = false;
    const bool travTrace = g_travTrace.load(std::memory_order_relaxed);
    if ((travHold || travTrace) && comp && aComp == comp)
    {
        if (travHold) // turns announced during the hold are done: not the feed-forward of the first write after it
            g_ahead.store(0.0f, std::memory_order_relaxed);
        if (!locked && !g_busy.test_and_set(std::memory_order_acquire))
            locked = true;
        if (locked)
        {
            const uint32_t seq = g_travSeq.load(std::memory_order_acquire);
            if (seq != g_travSeenSeq)
            {
                g_travSeenSeq = seq;
                g_travZero.Reset();
            }
            CompRead r{};
            if (!SehReadComp(static_cast<const uint8_t*>(aComp), &r) ||
                r.owner != g_owner.load(std::memory_order_relaxed) || !r.hasRot)
                g_travOwnerMiss.fetch_add(1, std::memory_order_relaxed);
            else
            {
                g_travEntYaw.store(YawFromQuat(r.q[0], r.q[1], r.q[2], r.q[3]), std::memory_order_relaxed);
                g_travYawIn.store(r.yawIn, std::memory_order_relaxed);
                g_travLocked.store(r.locked, std::memory_order_relaxed);
                g_travBlend.store(r.unlockBlend, std::memory_order_relaxed);
                g_travTickNs.store(NowNs(), std::memory_order_relaxed);
                g_travTicks.fetch_add(1, std::memory_order_relaxed);
                if (travHold && !wrote)
                {
                    const EdgeZeroOut o = g_travZero.Step(r.yawIn, r.locked, g_lastYawMult.load(std::memory_order_relaxed));
                    if (o.write)
                    {
                        aYaw = o.yawDelta;
                        aExtYaw = 0.0f;
                        travWrote = true;
                        g_travLastDelta.store(o.yawDelta, std::memory_order_relaxed);
                        g_travWritesTotal.fetch_add(1, std::memory_order_relaxed);
                    }
                    PublishTravStick(true,
                                     g_active.load(std::memory_order_acquire) &&
                                         NowNs() - g_stampNs.load(std::memory_order_relaxed) <= kTtlNs,
                                     YawFromQuat(r.q[0], r.q[1], r.q[2], r.q[3]), r.yawIn, o.write ? o.yawDelta : 0.0f);
                }
            }
        }
    }
    bool edgeWrote = false;
    float edgeYaw = 0.0f;
    const int64_t edgeArm = g_edgeArmNs.load(std::memory_order_acquire);
    int64_t exitArm = g_exitArmNs.load(std::memory_order_acquire);
    if ((edgeArm != 0 || exitArm != 0) && comp && aComp == comp)
    {
        if (!locked)
        {
            if (!g_busy.test_and_set(std::memory_order_acquire))
                locked = true;
            else
                g_edgeBusy.fetch_add(1, std::memory_order_relaxed);
        }
        if (locked)
        {
            const uint32_t seq = g_edgeSeq.load(std::memory_order_acquire);
            if (seq != g_edgeSeenSeq)
            {
                g_edgeSeenSeq = seq;
                g_edge.Reset();
                g_edgeEnded = false;
            }
            const int64_t now = NowNs();
            const double exitAge = exitArm != 0 ? static_cast<double>(now - exitArm) * 1e-9 : -1.0;
            const double edgeAge = edgeArm != 0 ? static_cast<double>(now - edgeArm) * 1e-9 : -1.0;
            const bool inWindow = EdgeZeroWanted(exitAge, edgeAge);
            if (exitArm != 0 && exitAge > static_cast<double>(kExitMaxSeconds) &&
                now - g_travFeedNs.load(std::memory_order_relaxed) <= kFeedGapNs && // after a pause OnFeed moves the start first
                g_exitArmNs.compare_exchange_strong(exitArm, 0, std::memory_order_acq_rel))
                g_exitExpired.fetch_add(1, std::memory_order_relaxed); // an exit that never reached the edge
            const int64_t age = now - (edgeArm != 0 ? edgeArm : exitArm); // since the arm of this window
            CompRead r{};
            if (!SehReadComp(static_cast<const uint8_t*>(aComp), &r) ||
                r.owner != g_owner.load(std::memory_order_relaxed) || !r.hasRot)
                g_edgeOwnerMiss.fetch_add(1, std::memory_order_relaxed);
            else
            {
                const float entYaw = YawFromQuat(r.q[0], r.q[1], r.q[2], r.q[3]);
                if (edgeArm != 0)
                {
                    const float drift = std::fabs(Wrap180(entYaw - g_edgeEntYaw0.load(std::memory_order_relaxed)));
                    if (Finite(drift))
                        StoreMax(g_edgeMaxDrift, drift);
                }
                g_edgeLastEntYaw.store(entYaw, std::memory_order_relaxed);
                if (inWindow && !wrote && !travWrote)
                {
                    if (r.unlockBlend > 0.0f)
                        g_edgeBlend.fetch_add(1, std::memory_order_relaxed);
                    const EdgeZeroOut o = g_edge.Step(r.yawIn, r.locked, g_lastYawMult.load(std::memory_order_relaxed));
                    if (o.write)
                    {
                        aYaw = o.yawDelta;
                        aExtYaw = 0.0f;
                        edgeWrote = true;
                        edgeYaw = o.yawDelta;
                        g_edgeWritesTotal.fetch_add(1, std::memory_order_relaxed);
                        StoreMax(g_edgeMaxDelta, std::fabs(o.yawDelta));
                        if (g_edge.writes == 1)
                            g_edgeFirstMs.store(static_cast<float>(static_cast<double>(age) * 1e-6), std::memory_order_relaxed);
                    }
                    g_edgeTicks.store(g_edge.ticks, std::memory_order_relaxed);
                    g_edgeWrites.store(g_edge.writes, std::memory_order_relaxed);
                    g_edgeCorr.store(g_edge.corrections, std::memory_order_relaxed);
                    g_edgeLocked.store(g_edge.locked, std::memory_order_relaxed);
                    g_edgeSentinel.store(g_edge.sentinel, std::memory_order_relaxed);
                    g_edgeNonFinite.store(g_edge.nonFinite, std::memory_order_relaxed);
                    g_edgeFirstYawIn.store(g_edge.firstYawIn, std::memory_order_relaxed);
                    g_edgeLastYawIn.store(r.yawIn, std::memory_order_relaxed);
                }
            }
            if (!inWindow && !g_edgeEnded && g_edge.writes > 0)
            {
                // hand back after a window that wrote (not before the exit phase delay): the normal write (if any)
                // starts again as a first write
                g_edgeEnded = true;
                g_resetReq.store(true, std::memory_order_relaxed);
            }
        }
    }
    // the reset speeds belong to the external deltas the write replaced: left set, the graph pulls the look to V's heading and
    // pitch 0 in every tick in which a turn of V lands. The hold and the vehicle edge want YawInput 0: untouched there.
    float resetYaw = 0.0f, resetPitch = 0.0f;
    if (wrote)
        SehClearReset(static_cast<uint8_t*>(aComp), &resetYaw, &resetPitch);
    g_origApply(aComp, aDt, aYaw, aPitch, aExtYaw, aExtPitch);
    if (travWrote)
    {
        // the game's rubber band factor for the next correction of the hold
        FeatRead f{0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f};
        if (SehReadFeature(static_cast<const uint8_t*>(aComp), &f) && Finite(f.yawMult) && f.yawMult > 0.0f &&
            f.yawMult <= 2.0f)
            g_lastYawMult.store(f.yawMult, std::memory_order_relaxed);
    }
    if (edgeWrote)
    {
        // the game's rubber band factor for the next correction; did the apply replace the yaw delta (diagnostic)
        FeatRead f{0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f};
        if (SehReadFeature(static_cast<const uint8_t*>(aComp), &f))
        {
            if (Finite(f.yawMult) && f.yawMult > 0.0f && f.yawMult <= 2.0f)
                g_lastYawMult.store(f.yawMult, std::memory_order_relaxed);
            const float dy = std::fabs(f.yaw - edgeYaw);
            if (Finite(dy) && dy > 1e-3f)
                g_edgeFeatRepl.fetch_add(1, std::memory_order_relaxed);
        }
    }
    if (wrote)
    {
        FeatRead f{0.0f, 0.0f, 1.0f, 1.0f, 0.0f, 0.0f, 0.0f};
        if (SehReadFeature(static_cast<const uint8_t*>(aComp), &f))
        {
            g_lastFeatYaw.store(f.yaw, std::memory_order_relaxed);
            g_lastFeatPitch.store(f.pitch, std::memory_order_relaxed);
            // the multipliers feed the next step's compensation (sane values only)
            const bool ym = Finite(f.yawMult) && f.yawMult > 0.0f && f.yawMult <= 2.0f;
            const bool pm = Finite(f.pitchMult) && f.pitchMult > 0.0f && f.pitchMult <= 2.0f;
            g_lastYawMult.store(ym ? f.yawMult : 1.0f, std::memory_order_relaxed);
            g_lastPitchMult.store(pm ? f.pitchMult : 1.0f, std::memory_order_relaxed);
            // round 2: what the graph integrates goes to the controller's prediction (override ticks)
            g_ctl.NoteApplied(f.yaw * (ym ? f.yawMult : 1.0f), f.pitch * (pm ? f.pitchMult : 1.0f));
            // round 2 diagnostics: the game's apply changed our delta (rubber band return / yaw clamp), the reset speeds the
            // write cleared and the override weight of this tick
            const float dy = std::fabs(f.yaw - wroteYaw), dp = std::fabs(f.pitch - wrotePitch);
            if (Finite(dy) && dy > 1e-3f)
            {
                g_featYawRepl.fetch_add(1, std::memory_order_relaxed);
                StoreMax(g_maxFeatYawDiff, dy);
            }
            if (Finite(dp) && dp > 1e-3f)
            {
                g_featPitchRepl.fetch_add(1, std::memory_order_relaxed);
                StoreMax(g_maxFeatPitchDiff, dp);
            }
            if (wroteOvr && ((Finite(dy) && dy > 1e-3f) || (Finite(dp) && dp > 1e-3f)))
                g_featReplOvr.fetch_add(1, std::memory_order_relaxed);
            if (resetYaw != 0.0f || resetPitch != 0.0f)
            {
                g_resetTicks.fetch_add(1, std::memory_order_relaxed);
                g_lastResetYaw.store(resetYaw, std::memory_order_relaxed);
                g_lastResetPitch.store(resetPitch, std::memory_order_relaxed);
            }
            if (f.ovr != 0.0f)
            {
                g_overrideTicks.fetch_add(1, std::memory_order_relaxed);
                g_lastOverride.store(f.ovr, std::memory_order_relaxed);
            }
        }
        else
            g_featFaults.fetch_add(1, std::memory_order_relaxed);
    }
    if (locked)
        g_busy.clear(std::memory_order_release);
}

// Round 3: the graph look read (called every camera tick and by RotateEntityToCamera). Only the call from
// RotateEntityToCamera (return address g_rotRet) is looked at: inside RotateZeroGate the YawInput it reads is
// replaced by 0, so the game does not turn V onto its look at the unmount and its unlock blend starts at V's heading.
// Hot path: one compare for every other caller.
__declspec(noinline) bool DetourLookVars(void* aComp, float* aOut)
{
    const bool r = g_origLookVars(aComp, aOut);
    if (reinterpret_cast<uintptr_t>(_ReturnAddress()) != g_rotRet || !aOut)
        return r;
    g_rotCalls.fetch_add(1, std::memory_order_relaxed);
    const int64_t now = NowNs();
    const int64_t exitArm = g_exitArmNs.load(std::memory_order_acquire);
    const int64_t edgeArm = g_edgeArmNs.load(std::memory_order_acquire);
    const double exitAge = exitArm != 0 ? static_cast<double>(now - exitArm) * 1e-9 : -1.0;
    const double edgeAge = edgeArm != 0 ? static_cast<double>(now - edgeArm) * 1e-9 : -1.0;
    const bool playerComp = aComp != nullptr && aComp == g_comp.load(std::memory_order_acquire);
    const float yaw = aOut[kLookVarsYawOffset / sizeof(float)];
    CompRead c{};
    if (playerComp && SehReadComp(static_cast<const uint8_t*>(aComp), &c) && c.hasRot)
        g_rotLastEntYaw.store(YawFromQuat(c.q[0], c.q[1], c.q[2], c.q[3]), std::memory_order_relaxed);
    g_rotLastYaw.store(yaw, std::memory_order_relaxed);
    g_rotLastNs.store(now, std::memory_order_relaxed);
    bool zeroed = false;
    const bool travHold = TravHoldLive(); // traversal look hold (traversal.keepFacing)
    const bool ownHeading = playerComp && g_active.load(std::memory_order_acquire) &&
                            now - g_stampNs.load(std::memory_order_relaxed) <= kTtlNs && locomotion::CurrentReasons() == 0;
    if (!RotateZeroGate(playerComp, exitAge, edgeAge, travHold, ownHeading))
        g_rotPassed.fetch_add(1, std::memory_order_relaxed);
    else if (!RotateYawZeroable(yaw))
        g_rotNotValue.fetch_add(1, std::memory_order_relaxed);
    else
    {
        aOut[kLookVarsYawOffset / sizeof(float)] = 0.0f;
        g_rotZeroed.fetch_add(1, std::memory_order_relaxed);
        if (travHold)
            g_travRotZeroed.fetch_add(1, std::memory_order_relaxed);
        zeroed = true;
    }
    g_rotLastZeroed.store(zeroed, std::memory_order_relaxed);
    return r;
}

// Game thread, g_coldMutex held.
bool CheckRttiLocked(std::string& aWhy)
{
    if (g_rttiChecked)
    {
        aWhy = g_rttiWhy;
        return g_rttiOk;
    }
    g_rttiChecked = true;
    g_rttiOk = false;
    auto* rtti = RED4ext::CRTTISystem::Get();
    RED4ext::CClass* cls = rtti ? rtti->GetClass("gameFPPCameraComponent") : nullptr;
    RED4ext::CClass* feat = rtti ? rtti->GetClass("animAnimFeature_FPPCamera") : nullptr;
    char buf[160];
    if (!cls || !feat)
    {
        g_rttiWhy = "RTTI class gameFPPCameraComponent / animAnimFeature_FPPCamera not found";
    }
    else if (cls->GetSize() != kCompSize || feat->GetSize() != kFeatSize)
    {
        std::snprintf(buf, sizeof(buf), "RTTI size: gameFPPCameraComponent 0x%X (want 0x%X), feature 0x%X (want 0x%X)",
                      cls->GetSize(), kCompSize, feat->GetSize(), kFeatSize);
        g_rttiWhy = buf;
    }
    else
    {
        struct P
        {
            RED4ext::CClass* cls;
            const char* name;
            uint32_t off;
        };
        const P props[] = {{cls, "headingLocked", kOffHeadingLocked},     {cls, "pitchMin", kOffPitchMin},
                           {cls, "pitchMax", kOffPitchMax},               {cls, "yawMaxLeft", kOffYawMaxLeft},
                           {cls, "yawMaxRight", kOffYawMaxRight},         {cls, "sensitivityMultX", kOffSensX},
                           {feat, "deltaYaw", kOffFeatDeltaYaw},          {feat, "deltaPitch", kOffFeatDeltaPitch},
                           {feat, "yawMultiplier", kOffFeatYawMult},      {feat, "pitchMultiplier", kOffFeatPitchMult},
                           {feat, "resetYawSpeed", kOffFeatResetYaw},     {feat, "resetPitchSpeed", kOffFeatResetPitch},
                           {feat, "override", kOffFeatOverride}};
        g_rttiWhy.clear();
        for (const P& p : props)
        {
            RED4ext::CProperty* prop = p.cls->GetProperty(p.name);
            if (!prop || prop->valueOffset != p.off)
            {
                std::snprintf(buf, sizeof(buf), "RTTI property %s: %s0x%X (want 0x%X)", p.name, prop ? "" : "missing ",
                              prop ? prop->valueOffset : 0u, p.off);
                g_rttiWhy = buf;
                break;
            }
        }
        if (g_rttiWhy.empty())
        {
            g_rttiOk = true;
            g_rttiWhy = "ok";
            g_fppCls = cls;
            g_featHash = feat->name.hash;
        }
    }
    aWhy = g_rttiWhy;
    return g_rttiOk;
}

// Game thread, g_coldMutex held. Resolves and validates the player's FPP camera component; returns it or nullptr.
void* ResolveLocked(void*& aPlayerOut, std::string& aWhy)
{
    aPlayerOut = nullptr;
    auto* player = static_cast<RED4ext::IScriptable*>(GetPlayerEntityRaw());
    if (!player)
    {
        aWhy = "no player";
        return nullptr;
    }
    RED4ext::CClass* pcls = player->GetType();
    RED4ext::CClassFunction* getFpp = pcls ? pcls->GetFunction("GetFPPCameraComponent") : nullptr;
    RED4ext::CClassFunction* getRot = pcls ? pcls->GetFunction("GetWorldOrientation") : nullptr;
    if (!getFpp || !getRot)
    {
        aWhy = "player class without GetFPPCameraComponent / GetWorldOrientation";
        return nullptr;
    }
    RED4ext::Handle<RED4ext::IScriptable> h;
    if (!RED4ext::ExecuteFunction(player, getFpp, &h) || !h)
    {
        aWhy = "GetFPPCameraComponent returned nothing";
        return nullptr;
    }
    RED4ext::CClass* ccls = h->GetType();
    if (!ccls || !ccls->IsA(g_fppCls))
    {
        aWhy = "GetFPPCameraComponent: not a gameFPPCameraComponent";
        return nullptr;
    }
    auto* comp = reinterpret_cast<uint8_t*>(h.instance);
    float rawYaw = 0.0f;
    const int rc = SehCheckComp(comp, player, g_featHash, &rawYaw);
    if (rc != 0)
    {
        static const char* kWhy[] = {"ok", "component owner +0x50 is not the player", "no AnimFeature_FPPCamera at +0x360",
                                     "+0x360 is not an animAnimFeature_FPPCamera", "no graph variable source at +0x380",
                                     "player without transform component (+0xB0)"};
        aWhy = rc < 0 ? std::string("fault while reading the component") : std::string(kWhy[rc]);
        return nullptr;
    }
    RED4ext::Quaternion q{};
    if (!RED4ext::ExecuteFunction(player, getRot, &q))
    {
        aWhy = "GetWorldOrientation failed";
        return nullptr;
    }
    const float rttiYaw = YawFromQuat(q.i, q.j, q.k, q.r);
    g_lastEntYawCheck = std::fabs(Wrap180(rawYaw - rttiYaw));
    if (!Finite(g_lastEntYawCheck) || g_lastEntYawCheck > kEntityYawTolerance)
    {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "entity yaw +0xB0/+0xF0 %.2f != GetWorldOrientation %.2f", static_cast<double>(rawYaw),
                      static_cast<double>(rttiYaw));
        aWhy = buf;
        return nullptr;
    }
    aPlayerOut = player;
    return comp;
}

uint64_t g_failLogs = 0;
void NoteWhyLocked(const std::string& aWhy, bool aFail)
{
    if (aWhy == g_lastWhy)
        return;
    g_lastWhy = aWhy;
    // once per change of the reason (the first 30 changes, then every 500th)
    if (aFail && (g_failLogs++ < 30 || (g_failLogs % 500) == 0))
        LogWarn("UTPP gamelook: write not possible: %s (no write)", aWhy.c_str());
}
} // namespace

void Install(const RED4ext::v1::Sdk* aSdk, RED4ext::v1::PluginHandle aHandle)
{
    g_sdk = aSdk;
    g_handle = aHandle;
    std::lock_guard lock(g_coldMutex);
    const gamebuild::Env& env = gamebuild::Running();
    const gamebuild::Selected build = gamebuild::Active();
    if (!env.base || !g_sdk || !g_sdk->hooking)
    {
        g_installWhy = "no image base / hooking API";
        LogWarn("UTPP gamelook: hook not installed (%s); game look write inert", g_installWhy.c_str());
        return;
    }
    // every place of the apply group (the apply, its call site, the graph refresh, the entity orientation) is checked under
    // the selected layout; the guard group (RotateEntityToCamera and the look read) is optional
    sites::Addresses addr;
    std::string why;
    if (!sites::Check(env, build, addr, why))
    {
        g_installWhy = why;
        LogWarn("UTPP gamelook: hook not installed (layout %s: %s); game look write inert", gamebuild::Name(build.layout),
                g_installWhy.c_str());
        return;
    }
    uint8_t* target = reinterpret_cast<uint8_t*>(addr.apply);
    char what[96];
    if (!g_sdk->hooking->Attach(g_handle, target, reinterpret_cast<void*>(&DetourApply),
                                reinterpret_cast<void**>(&g_origApply)) ||
        !g_origApply)
    {
        g_origApply = nullptr;
        std::snprintf(what, sizeof(what), "hooking->Attach failed on the apply (rva 0x%X)", gamebuild::Rva(env, addr.apply));
        g_installWhy = what;
        LogWarn("UTPP gamelook: %s; game look write inert", g_installWhy.c_str());
        return;
    }
    g_target = target;
    g_installed.store(true, std::memory_order_release);
    std::snprintf(what, sizeof(what), "installed (FPP look delta apply, layout %s, rva 0x%X)", gamebuild::Name(build.layout),
                  gamebuild::Rva(env, addr.apply));
    g_installWhy = what;
    LogInfo("UTPP gamelook: hook attached (FPP look delta apply @%p, layout %s); no write until UTPPSetGameLook",
            static_cast<void*>(target), gamebuild::Name(build.layout));
    // round 3: the look read of RotateEntityToCamera (fail closed: every site checked, the read call must target it)
    std::string rotWhy = addr.rotate ? std::string() : addr.rotateWhy;
    if (rotWhy.empty())
    {
        g_rotRet = addr.rotateRet;
        uint8_t* rt = reinterpret_cast<uint8_t*>(addr.lookRead);
        if (g_sdk->hooking->Attach(g_handle, rt, reinterpret_cast<void*>(&DetourLookVars),
                                   reinterpret_cast<void**>(&g_origLookVars)) &&
            g_origLookVars)
        {
            g_targetLookVars = rt;
            g_rotHook.store(true, std::memory_order_release);
            LogInfo("UTPP gamelook: rotate-to-camera guard attached (look read @%p, caller RotateEntityToCamera @%p): the "
                    "turn of V onto the look is zeroed in the third-person vehicle exit, in the traversal hold and while UTPP "
                    "Locomotion steers V with the look write on",
                    static_cast<void*>(rt), reinterpret_cast<void*>(addr.rotateFn));
        }
        else
        {
            g_origLookVars = nullptr;
            std::snprintf(what, sizeof(what), "hooking->Attach failed on the look read (rva 0x%X)",
                          gamebuild::Rva(env, addr.lookRead));
            rotWhy = what;
        }
    }
    if (!rotWhy.empty())
        LogWarn("UTPP gamelook: rotate-to-camera guard not installed (layout %s: %s); the unmount may turn V onto the look",
                gamebuild::Name(build.layout), rotWhy.c_str());
}

bool Installed()
{
    return g_installed.load(std::memory_order_acquire);
}

void Shutdown()
{
    std::lock_guard lock(g_coldMutex);
    g_active.store(false);
    g_comp.store(nullptr);
    if (g_sdk && g_sdk->hooking && g_targetLookVars)
        LogInfo("UTPP gamelook unload: rotate guard detach %s",
                g_sdk->hooking->Detach(g_handle, g_targetLookVars) ? "ok" : "FAILED");
    g_targetLookVars = nullptr;
    g_rotHook.store(false);
    if (g_sdk && g_sdk->hooking && g_target)
        LogInfo("UTPP gamelook unload: detach %s", g_sdk->hooking->Detach(g_handle, g_target) ? "ok" : "FAILED");
    g_target = nullptr;
    g_installed.store(false);
}

bool SetTarget(float aWorldYawDeg, float aPitchDeg, float aEntityYawAheadDeg)
{
    std::lock_guard lock(g_coldMutex);
    ++g_sets;
    std::string why;
    bool ok = false;
    bool blocked = false;
    if (!g_installed.load(std::memory_order_acquire))
    {
        why = "hook not installed: " + g_installWhy;
        blocked = true;
    }
    else if (g_tripped.load(std::memory_order_relaxed))
    {
        // round 2: off for kTripCooldown s after a trip, then re-armed (at most kMaxTrips per game session)
        const int count = g_tripCount.load(std::memory_order_relaxed);
        const float off = static_cast<float>(static_cast<double>(NowNs() - g_tripAtNs.load(std::memory_order_relaxed)) * 1e-9);
        if (RearmDue(off, count))
        {
            g_tripped.store(false, std::memory_order_relaxed);
            g_rearmReq.store(true, std::memory_order_relaxed);
            g_loggedTrip = false;
            ++g_rearms;
            LogInfo("UTPP gamelook: re-armed after a trip (%.1f s off, trip %d of %d)", static_cast<double>(off), count,
                    kMaxTrips);
        }
        else
        {
            const bool forever = count >= kMaxTrips;
            char buf[400];
            std::snprintf(buf, sizeof(buf), "tripped: the look loop diverged (%s: |error| %.1f -> %.1f deg, read-back beyond "
                          "the target %.0f deg in the last %.1f s, target < %.0f deg/s; trip %d of %d) -> %s",
                          g_tripKind.load() == 1 ? "the error grew in 2 windows" : "the read-back spun without converging",
                          static_cast<double>(g_tripFrom.load()), static_cast<double>(g_tripErr.load()),
                          static_cast<double>(g_tripChurn.load()), static_cast<double>(kDivergeWindow),
                          static_cast<double>(kDivergeSlowRate), count, kMaxTrips,
                          forever ? "off for this session" : "off, re-armed after the cooldown");
            why = buf;
            if (!g_loggedTrip)
            {
                g_loggedTrip = true;
                LogWarn("UTPP gamelook: %s (writes=%llu lagHint=%d cooldown=%.0f s)", why.c_str(),
                        static_cast<unsigned long long>(g_writes.load()), g_lag.load(), static_cast<double>(kTripCooldown));
            }
            blocked = true;
        }
    }
    if (!blocked && (!Finite(aWorldYawDeg) || !Finite(aPitchDeg)))
        why = "non-finite target";
    else if (!blocked && !CheckRttiLocked(why))
        why = "RTTI layout: " + why;
    else if (!blocked)
    {
        void* player = nullptr;
        void* comp = ResolveLocked(player, why);
        if (comp)
        {
            if (comp != g_comp.load(std::memory_order_relaxed) || player != g_owner.load(std::memory_order_relaxed))
            {
                g_owner.store(player, std::memory_order_relaxed);
                g_resetReq.store(true, std::memory_order_relaxed);
                g_comp.store(comp, std::memory_order_release);
            }
            // 0.6.5b: the entity turn expected in the coming tick (a bad value is ignored, never written). Round 2: added
            // to a pending one (consumed by the next write); a 0 never clears it - the camera's own call (ahead 0) may come
            // after utpp_bodyturn's call (its step) in the same CET frame
            float ahead = 0.0f;
            if (Finite(aEntityYawAheadDeg) && std::fabs(aEntityYawAheadDeg) <= 180.0f)
                ahead = aEntityYawAheadDeg;
            else
                ++g_aheadBad;
            const int64_t now = NowNs();
            if (ahead != 0.0f)
            {
                ++g_aheadSets;
                // a pending ahead older than the TTL was never consumed: replaced, not added to (CAS: the hook may
                // consume it meanwhile)
                const bool old = now - g_aheadStampNs.load(std::memory_order_relaxed) > kTtlNs;
                float cur = g_ahead.load(std::memory_order_relaxed);
                while (!g_ahead.compare_exchange_weak(cur, ClampAbs((old ? 0.0f : cur) + ahead, 180.0f),
                                                      std::memory_order_relaxed))
                {
                }
                g_aheadStampNs.store(now, std::memory_order_relaxed);
            }
            g_targetYaw.store(Wrap180(aWorldYawDeg), std::memory_order_relaxed);
            g_targetPitch.store(aPitchDeg, std::memory_order_relaxed);
            g_stampNs.store(now, std::memory_order_relaxed);
            if (!g_active.exchange(true, std::memory_order_acq_rel))
            {
                g_resetReq.store(true, std::memory_order_relaxed);
                if (g_onLogs++ < 20 || (g_onLogs % 100) == 0)
                    LogInfo("UTPP gamelook: write ON (comp=%p yaw=%.1f pitch=%.1f ahead=%.2f entYawCheck=%.2f writes=%llu; "
                            "feed-forward + feedback k=%.2f, override ticks on the prediction + release, ahead order %s)",
                            comp, static_cast<double>(aWorldYawDeg), static_cast<double>(aPitchDeg),
                            static_cast<double>(ahead), static_cast<double>(g_lastEntYawCheck),
                            static_cast<unsigned long long>(g_writes.load()), static_cast<double>(kGain),
                            AheadOrderName(static_cast<AheadOrder>(g_aheadOrder.load())));
            }
            why = "ok";
            ok = true;
        }
    }
    // 0.6.5b: the lag is a diagnostic hint only (the controller does not use it); logged on change, rate limited
    const int lag = g_lag.load(std::memory_order_relaxed);
    if (lag != g_loggedLag)
    {
        g_loggedLag = lag;
        if (g_lagLogs++ < 20 || (g_lagLogs % 100) == 0)
            LogInfo("UTPP gamelook: graph lag hint -> %d tick(s) (switches=%u; diagnostic only, the command does not use it)",
                    lag, g_lagSwitches.load());
    }
    // round 2: the measured order of V's turn and the camera update (used for the ahead) - logged on change
    const int order = g_aheadOrder.load(std::memory_order_relaxed);
    if (order != g_loggedOrder)
    {
        g_loggedOrder = order;
        const uint64_t dn = g_aheadDiscN.load();
        const double div = dn ? static_cast<double>(dn) : 1.0;
        LogInfo("UTPP gamelook: ahead order -> %s (switches=%u, %llu samples: mean |turn - ahead| after %.3f before %.3f "
                "late %.3f deg)", AheadOrderName(static_cast<AheadOrder>(order)), g_aheadOrderSwitches.load(),
                static_cast<unsigned long long>(dn), g_resAfter.load() / div, g_resBefore.load() / div,
                g_resLate.load() / div);
    }
    if (!ok)
    {
        ++g_setFails;
        g_ahead.store(0.0f, std::memory_order_relaxed);
        if (g_active.exchange(false, std::memory_order_acq_rel))
            g_resetReq.store(true, std::memory_order_relaxed);
    }
    NoteWhyLocked(why, !ok);
    return ok;
}

bool Stop()
{
    std::lock_guard lock(g_coldMutex);
    const bool was = g_active.exchange(false, std::memory_order_acq_rel);
    g_ahead.store(0.0f, std::memory_order_relaxed);
    if (was)
    {
        ++g_stops;
        g_resetReq.store(true, std::memory_order_relaxed);
    }
    return was;
}

namespace
{
// Game thread, g_coldMutex held: the player's FPP camera component for the zeroing (g_comp / g_owner updated) and its
// read now; nullptr with aWhy on failure.
void* ResolveForZeroLocked(CompRead& aRead, std::string& aWhy)
{
    void* player = nullptr;
    void* comp = nullptr;
    if (!g_installed.load(std::memory_order_acquire))
        aWhy = "hook not installed: " + g_installWhy;
    else if (!CheckRttiLocked(aWhy))
        aWhy = "RTTI layout: " + aWhy;
    else
        comp = ResolveLocked(player, aWhy);
    if (comp && (!SehReadComp(static_cast<const uint8_t*>(comp), &aRead) || !aRead.hasRot))
    {
        aWhy = "component read failed";
        comp = nullptr;
    }
    if (comp && (comp != g_comp.load(std::memory_order_relaxed) || player != g_owner.load(std::memory_order_relaxed)))
    {
        g_owner.store(player, std::memory_order_relaxed);
        g_resetReq.store(true, std::memory_order_relaxed);
        g_comp.store(comp, std::memory_order_release);
    }
    return comp;
}

// Game thread, g_coldMutex held: window results reset before a new window is published (sequence bump).
void ResetWindowStatsLocked(float aEntYaw, float aYawIn)
{
    g_edgeEntYaw0.store(aEntYaw, std::memory_order_relaxed);
    g_edgeLastEntYaw.store(aEntYaw, std::memory_order_relaxed);
    g_edgeTicks.store(0, std::memory_order_relaxed);
    g_edgeWrites.store(0, std::memory_order_relaxed);
    g_edgeCorr.store(0, std::memory_order_relaxed);
    g_edgeLocked.store(0, std::memory_order_relaxed);
    g_edgeSentinel.store(0, std::memory_order_relaxed);
    g_edgeNonFinite.store(0, std::memory_order_relaxed);
    g_edgeBlend.store(0, std::memory_order_relaxed);
    g_edgeFeatRepl.store(0, std::memory_order_relaxed);
    g_edgeOwnerMiss.store(0, std::memory_order_relaxed);
    g_edgeBusy.store(0, std::memory_order_relaxed);
    g_edgeFirstYawIn.store(0.0f, std::memory_order_relaxed);
    g_edgeLastYawIn.store(aYawIn, std::memory_order_relaxed);
    g_edgeMaxDrift.store(0.0f, std::memory_order_relaxed);
    g_edgeMaxDelta.store(0.0f, std::memory_order_relaxed);
    g_edgeFirstMs.store(-1.0f, std::memory_order_relaxed);
    g_edgeCallsAtArm = g_callsComp.load(std::memory_order_relaxed);
}
} // namespace

bool VehicleExitStart(bool aUtppTpp, int aRideTpp)
{
    std::lock_guard lock(g_coldMutex);
    ++g_exitStarts;
    if (!ExitZeroAllowed(aUtppTpp, aRideTpp))
    {
        ++g_exitNoTpp;
        g_exitArmNs.store(0, std::memory_order_release);
        g_edgeLast = "exit start not in third person (no exit zeroing)";
        if (g_edgeLogs++ < 50)
            LogInfo("UTPP gamelook: vehicle exit start -> no look zeroing (utppTpp=%d rideCamera=%s)", aUtppTpp ? 1 : 0,
                    aRideTpp == 1 ? "tpp" : (aRideTpp == 0 ? "fpp" : "unknown"));
        return false;
    }
    std::string why;
    CompRead r{};
    if (!ResolveForZeroLocked(r, why))
    {
        ++g_edgeArmFails;
        g_exitArmNs.store(0, std::memory_order_release);
        g_edgeLast = "exit arm failed: " + why;
        if (g_edgeLogs++ < 50)
            LogWarn("UTPP gamelook: vehicle exit start -> look zeroing not possible: %s", why.c_str());
        return false;
    }
    const int64_t now = NowNs();
    const float entYaw = YawFromQuat(r.q[0], r.q[1], r.q[2], r.q[3]);
    ResetWindowStatsLocked(entYaw, r.yawIn);
    g_exitEntYaw0 = entYaw;
    g_exitYawIn0 = r.yawIn;
    g_edgeSeq.fetch_add(1, std::memory_order_acq_rel);
    g_exitArmNs.store(now, std::memory_order_release);
    g_edgeLast = "exit phase armed";
    if (g_edgeLogs++ < 50)
        LogInfo("UTPP gamelook: vehicle exit start -> look zeroing through the exit (entYaw=%.2f yawIn=%.2f lookYaw=%.2f "
                "headingLocked=%d unlockBlend=%.3f lookWrite=%d)",
                static_cast<double>(entYaw), static_cast<double>(r.yawIn), static_cast<double>(Wrap180(entYaw + r.yawIn)),
                r.locked ? 1 : 0, static_cast<double>(r.unlockBlend), g_active.load() ? 1 : 0);
    return true;
}

namespace
{
// Game thread, g_coldMutex held: "last RotateEntityToCamera read <age> ms ago: yawIn <v> -> <0 (zeroed) | kept> (entYaw <e>)"
std::string RotLastLocked(int64_t aNow)
{
    char buf[200];
    const int64_t rn = g_rotLastNs.load(std::memory_order_relaxed);
    if (!g_rotHook.load(std::memory_order_relaxed))
        std::snprintf(buf, sizeof(buf), "rotate guard not installed");
    else if (rn == 0)
        std::snprintf(buf, sizeof(buf), "no RotateEntityToCamera read yet");
    else
        std::snprintf(buf, sizeof(buf), "last RotateEntityToCamera read %.0f ms ago: yawIn %.2f -> %s (entYaw %.2f)",
                      static_cast<double>(aNow - rn) * 1e-6, static_cast<double>(g_rotLastYaw.load()),
                      g_rotLastZeroed.load() ? "0 (zeroed)" : "kept", static_cast<double>(g_rotLastEntYaw.load()));
    return buf;
}

// Game thread, g_coldMutex held: a TravLook Start / End event is published to the hooks.
void TravEventLocked(TravEvent aEv, bool aEarly, int64_t aNow)
{
    if (aEv == TravEvent::Start)
    {
        std::string why;
        CompRead r{};
        if (!ResolveForZeroLocked(r, why))
        {
            ++g_travArmFails;
            g_travLook.Close(); // nothing to hold: the game look stays with the normal write
            if (g_travLogs++ < 100)
                LogWarn("UTPP gamelook: traversal look hold not possible: %s", why.c_str());
            return;
        }
        const float entYaw = YawFromQuat(r.q[0], r.q[1], r.q[2], r.q[3]);
        g_travEntYaw0 = entYaw;
        g_travTicksAt = g_travTicks.load(std::memory_order_relaxed);
        g_travWritesAt = g_travWritesTotal.load(std::memory_order_relaxed);
        g_travRotZeroedAt = g_travRotZeroed.load(std::memory_order_relaxed);
        g_travSeq.fetch_add(1, std::memory_order_acq_rel);
        g_resetReq.store(true, std::memory_order_relaxed); // the paused normal write restarts as a first write
        g_travFeedNs.store(aNow, std::memory_order_relaxed);
        g_travHold.store(true, std::memory_order_release);
        if (g_travLogs++ < 100)
            LogInfo("UTPP gamelook: traversal look hold ON (%s; entYaw=%.2f yawIn=%.2f lookYaw=%.2f headingLocked=%d "
                    "unlockBlend=%.3f lookWrite=%d target=%.1f; %s)",
                    aEarly ? "state enter" : "traversal feed", static_cast<double>(entYaw), static_cast<double>(r.yawIn),
                    static_cast<double>(Wrap180(entYaw + r.yawIn)), r.locked ? 1 : 0, static_cast<double>(r.unlockBlend),
                    g_active.load() ? 1 : 0, static_cast<double>(g_targetYaw.load()), RotLastLocked(aNow).c_str());
    }
    else if (aEv == TravEvent::End && g_travHold.exchange(false, std::memory_order_acq_rel))
    {
        // the normal write starts again as a first write: feedback only, so the look returns to the camera direction
        // over a few ticks (no one-tick jump)
        g_resetReq.store(true, std::memory_order_relaxed);
        if (g_travLogs++ < 100)
            LogInfo("UTPP gamelook: traversal look hold OFF (entYaw %.2f -> %.2f, yawIn last %.2f, hook ticks=%llu writes=%llu "
                    "rotateZeroed=%llu ownerMiss=%llu; the look write resumes)",
                    static_cast<double>(g_travEntYaw0), static_cast<double>(g_travEntYaw.load()),
                    static_cast<double>(g_travYawIn.load()),
                    static_cast<unsigned long long>(g_travTicks.load() - g_travTicksAt),
                    static_cast<unsigned long long>(g_travWritesTotal.load() - g_travWritesAt),
                    static_cast<unsigned long long>(g_travRotZeroed.load() - g_travRotZeroedAt),
                    static_cast<unsigned long long>(g_travOwnerMiss.load()));
    }
}

// Game thread, g_coldMutex held: diagnostic trace of a traversal in third person (mm.trace on, the setting on or off), so an
// in-game A/B shows whether the game turns V onto the look: entity yaw (feed and hook), YawInput, the look yaw the game
// holds (entity + YawInput), the written target, heading lock, unlock blend and the RotateEntityToCamera reads.
void TravTraceLocked(bool aWant, bool aTraversal, float aFeedYaw, float aCamYaw, int64_t aNow)
{
    g_travTrace.store(aWant, std::memory_order_relaxed);
    if (!aWant)
    {
        g_travTraceOn = false;
        return;
    }
    const uint64_t rot = g_rotCalls.load(std::memory_order_relaxed);
    if (!g_travTraceOn)
    {
        g_travTraceOn = true;
        g_travTraceT0 = aNow;
        g_travTraceLastNs = 0;
        g_travTraceLines = 0;
        g_travTraceRotAt = rot;
        g_travTraceLocked = -1;
        LogInfo("UTPP gamelook trav: trace start (setting=%d hold=%d feedEnt=%.1f cam=%.1f lookWrite=%d target=%.1f; %s)",
                g_travKeep.load() ? 1 : 0, g_travHold.load() ? 1 : 0, static_cast<double>(aFeedYaw),
                static_cast<double>(aCamYaw), g_active.load() ? 1 : 0, static_cast<double>(g_targetYaw.load()),
                RotLastLocked(aNow).c_str());
    }
    const int lockedNow = g_travLocked.load(std::memory_order_relaxed) ? 1 : 0;
    const bool lockFlip = g_travTraceLocked >= 0 && lockedNow != g_travTraceLocked; // heading lock change: never throttled
    if (g_travTraceLines >= kTravTraceMaxLines || (!lockFlip && aNow - g_travTraceLastNs < kTravTraceStepNs))
        return;
    ++g_travTraceLines;
    g_travTraceLastNs = aNow;
    g_travTraceLocked = lockedNow;
    const float ent = g_travEntYaw.load(), yawIn = g_travYawIn.load();
    const int64_t tick = g_travTickNs.load(std::memory_order_relaxed);
    LogInfo("UTPP gamelook trav: t=+%.3f detail=%d hold=%d feedEnt=%.1f cam=%.1f hookEnt=%.1f yawIn=%.1f look=%.1f "
            "target=%.1f locked=%d unlockBlend=%.3f hookTickAge=%.0fms holdDelta=%.2f rotReads=+%llu rotYaw=%.2f rotZeroed=%d",
            static_cast<double>(aNow - g_travTraceT0) * 1e-9, aTraversal ? 1 : 0, g_travHold.load() ? 1 : 0,
            static_cast<double>(aFeedYaw), static_cast<double>(aCamYaw), static_cast<double>(ent),
            static_cast<double>(yawIn), static_cast<double>(Wrap180(ent + yawIn)), static_cast<double>(g_targetYaw.load()),
            lockedNow, static_cast<double>(g_travBlend.load()),
            tick != 0 ? static_cast<double>(aNow - tick) * 1e-6 : -1.0, static_cast<double>(g_travLastDelta.load()),
            static_cast<unsigned long long>(rot - g_travTraceRotAt), static_cast<double>(g_rotLastYaw.load()),
            g_rotLastZeroed.load() ? 1 : 0);
}
} // namespace

bool SetTraversalKeepFacing(bool aOn)
{
    std::lock_guard lock(g_coldMutex);
    g_travKeep.store(aOn, std::memory_order_relaxed);
    if (!aOn)
        TravEventLocked(g_travLook.Close(), false, NowNs());
    return true;
}

bool TraversalKeepFacing()
{
    return g_travKeep.load(std::memory_order_relaxed);
}

bool TraversalStart(bool aUtppTpp)
{
    std::lock_guard lock(g_coldMutex);
    const int64_t now = NowNs();
    const TravEvent ev = g_travLook.Arm(g_travKeep.load(std::memory_order_relaxed), aUtppTpp, static_cast<double>(now) * 1e-9);
    TravEventLocked(ev, true, now);
    return g_travHold.load(std::memory_order_relaxed);
}

float TraversalStickTurn()
{
    constexpr int64_t kFreshNs = 100000000; // 0.1 s: older = the look hook no longer runs for V
    if (NowNs() - g_travStickNs.load(std::memory_order_acquire) > kFreshNs)
        return 0.0f;
    return TravStickFor(g_travStickDeg.load(std::memory_order_relaxed), g_travSprint.load(std::memory_order_relaxed));
}

void OnFeed(bool aVehicleBit, bool aTpp, bool aTraversal, bool aSprint, bool aTrace, float aEntityYaw, float aCameraYaw)
{
    g_travSprint.store(aSprint, std::memory_order_relaxed);
    std::lock_guard lock(g_coldMutex);
    const int64_t now = NowNs();
    const int64_t prevFeed = g_travFeedNs.exchange(now, std::memory_order_relaxed);
    int64_t exitAt = g_exitArmNs.load(std::memory_order_acquire);
    const int64_t exitMoved = ExitStartAfterGap(exitAt, prevFeed, now); // a pause during the exit does not use up its time
    if (exitMoved != exitAt)
        g_exitArmNs.compare_exchange_strong(exitAt, exitMoved, std::memory_order_acq_rel);
    {
        // traversal look hold: opened by a traversal feed (unless a state enter opened it already), closed after the tail
        const TravEvent tev = g_travLook.Feed(g_travKeep.load(std::memory_order_relaxed), aTraversal, aTpp,
                                              static_cast<double>(now) * 1e-9);
        TravEventLocked(tev, false, now);
        TravTraceLocked(aTrace && aTpp && (aTraversal || g_travHold.load(std::memory_order_relaxed)), aTraversal, aEntityYaw,
                        aCameraYaw, now);
    }
    const EdgeEvent ev = g_vehEdge.Feed(aVehicleBit, aTpp);
    if (ev == EdgeEvent::Cancel)
    {
        const int64_t arm = g_edgeArmNs.load(std::memory_order_relaxed);
        if (arm != 0)
        {
            g_edgeArmNs.store(0, std::memory_order_release);
            ++g_edgeCancels;
            g_edgeLast = "cancelled (vehicle bit back)";
            LogInfo("UTPP gamelook: vehicle edge zeroing cancelled after %.3f s (vehicle bit back; writes=%d)",
                    static_cast<double>(now - arm) * 1e-9, g_edgeWrites.load());
        }
    }
    else if (ev == EdgeEvent::NoTpp)
    {
        // round 2: an exit phase armed in third person ends here too (no zeroing on foot in first person)
        const int64_t exitArm = g_exitArmNs.exchange(0, std::memory_order_acq_rel);
        ++g_edgeNoTpp;
        g_edgeLast = "edge in first person (no zeroing)";
        if (g_edgeLogs++ < 50)
            LogInfo("UTPP gamelook: vehicle edge in first person -> no look zeroing (the game look is the view; exit phase "
                    "%s, writes=%d)", exitArm != 0 ? "ended" : "none", g_edgeWrites.load());
    }
    else if (ev == EdgeEvent::Arm)
    {
        // round 2: the exit phase (if any) ends here; its result goes into the edge line
        const int64_t exitArm = g_exitArmNs.exchange(0, std::memory_order_acq_rel);
        char exitBuf[400] = "exit phase: none (no exit start seen in third person)";
        if (exitArm != 0)
            std::snprintf(exitBuf, sizeof(exitBuf),
                          "exit phase %.2f s: entYaw %.2f -> %.2f, yawIn %.2f -> %.2f, ticks=%d writes=%d corrections=%d "
                          "maxDelta=%.2f locked=%d sentinel=%d unlockBlendTicks=%d featRepl=%d ownerMiss=%d",
                          static_cast<double>(now - exitArm) * 1e-9, static_cast<double>(g_exitEntYaw0),
                          static_cast<double>(g_edgeLastEntYaw.load()), static_cast<double>(g_exitYawIn0),
                          static_cast<double>(g_edgeLastYawIn.load()), g_edgeTicks.load(), g_edgeWrites.load(),
                          g_edgeCorr.load(), static_cast<double>(g_edgeMaxDelta.load()), g_edgeLocked.load(),
                          g_edgeSentinel.load(), g_edgeBlend.load(), g_edgeFeatRepl.load(), g_edgeOwnerMiss.load());
        // round 3: the last RotateEntityToCamera look read (normally ~0.13 s before this edge)
        char rotBuf[240];
        {
            const int64_t rn = g_rotLastNs.load(std::memory_order_relaxed);
            if (!g_rotHook.load(std::memory_order_relaxed))
                std::snprintf(rotBuf, sizeof(rotBuf), "rotate guard: not installed");
            else if (rn == 0)
                std::snprintf(rotBuf, sizeof(rotBuf), "rotate guard: no RotateEntityToCamera call yet");
            else
                std::snprintf(rotBuf, sizeof(rotBuf),
                              "rotate guard: last call %.0f ms before the edge, yawIn read %.2f -> %s (entYaw %.2f), "
                              "zeroed=%llu passed=%llu notValue=%llu",
                              static_cast<double>(now - rn) * 1e-6, static_cast<double>(g_rotLastYaw.load()),
                              g_rotLastZeroed.load() ? "0 (zeroed)" : "kept", static_cast<double>(g_rotLastEntYaw.load()),
                              static_cast<unsigned long long>(g_rotZeroed.load()),
                              static_cast<unsigned long long>(g_rotPassed.load()),
                              static_cast<unsigned long long>(g_rotNotValue.load()));
        }
        std::string why;
        CompRead r{};
        if (!ResolveForZeroLocked(r, why))
        {
            ++g_edgeArmFails;
            g_edgeLast = "arm failed: " + why;
            if (g_edgeLogs++ < 50)
                LogWarn("UTPP gamelook: vehicle edge -> look zeroing not possible: %s (the game may turn V onto its look; %s; "
                        "%s)", why.c_str(), exitBuf, rotBuf);
        }
        else
        {
            const float entYaw = YawFromQuat(r.q[0], r.q[1], r.q[2], r.q[3]);
            ResetWindowStatsLocked(entYaw, r.yawIn);
            g_edgeSeq.fetch_add(1, std::memory_order_acq_rel);
            g_edgeArmNs.store(now, std::memory_order_release);
            g_edgeArms.fetch_add(1, std::memory_order_relaxed);
            g_edgeLast = "armed";
            if (g_edgeLogs++ < 50)
                LogInfo("UTPP gamelook: vehicle edge -> look zeroing for %.2f s (entYaw=%.2f yawIn=%.2f lookYaw=%.2f "
                        "headingLocked=%d unlockBlend=%.3f lookWrite=%d; %s; %s)",
                        static_cast<double>(kEdgeZeroSeconds), static_cast<double>(entYaw), static_cast<double>(r.yawIn),
                        static_cast<double>(Wrap180(entYaw + r.yawIn)), r.locked ? 1 : 0,
                        static_cast<double>(r.unlockBlend), g_active.load() ? 1 : 0, exitBuf, rotBuf);
        }
    }
    // summary once the drift window is over (game thread; the hook only stores values)
    const int64_t arm = g_edgeArmNs.load(std::memory_order_relaxed);
    if (arm != 0 && static_cast<double>(now - arm) * 1e-9 >= static_cast<double>(kEdgeReportSeconds))
    {
        g_edgeArmNs.store(0, std::memory_order_release);
        const float drift = g_edgeMaxDrift.load();
        const int ticks = g_edgeTicks.load();
        char buf[160];
        std::snprintf(buf, sizeof(buf), "done: drift %.2f deg, writes %d", static_cast<double>(drift), g_edgeWrites.load());
        g_edgeLast = buf;
        if (g_edgeLogs++ < 50)
            LogInfo("UTPP gamelook: vehicle edge zeroing done (+%.2f s): entity yaw drift max %.2f deg (%s 2 deg; edge %.2f -> "
                    "%.2f), yawIn first %.2f last %.2f, first write %.1f ms after the edge, ticks=%d writes=%d corrections=%d "
                    "maxDelta=%.2f locked=%d sentinel=%d nonFinite=%d unlockBlendTicks=%d featRepl=%d ownerMiss=%d busy=%d "
                    "componentCalls=%llu, entYaw at the rotate call %.2f%s",
                    static_cast<double>(now - arm) * 1e-9, static_cast<double>(drift), drift < 2.0f ? "<" : ">=",
                    static_cast<double>(g_edgeEntYaw0.load()), static_cast<double>(g_edgeLastEntYaw.load()),
                    static_cast<double>(g_edgeFirstYawIn.load()), static_cast<double>(g_edgeLastYawIn.load()),
                    static_cast<double>(g_edgeFirstMs.load()), ticks, g_edgeWrites.load(), g_edgeCorr.load(),
                    static_cast<double>(g_edgeMaxDelta.load()), g_edgeLocked.load(), g_edgeSentinel.load(),
                    g_edgeNonFinite.load(), g_edgeBlend.load(), g_edgeFeatRepl.load(), g_edgeOwnerMiss.load(),
                    g_edgeBusy.load(), static_cast<unsigned long long>(g_callsComp.load() - g_edgeCallsAtArm),
                    static_cast<double>(g_rotLastEntYaw.load()), ticks == 0 ? " (no hook tick in the window: the component update did not run)" : "");
    }
}

std::string Status()
{
    std::string why, inst, edgeLast;
    uint64_t sets, fails, stops, aheadSets, aheadBad, rearms, edgeNoTpp, edgeCancels, edgeArmFails, exitStarts, exitNoTpp;
    uint64_t travWindows, travEarly, travUnconfirmed, travArmFails;
    float entCheck;
    {
        std::lock_guard lock(g_coldMutex);
        travWindows = g_travLook.windows;
        travEarly = g_travLook.earlyArms;
        travUnconfirmed = g_travLook.unconfirmed;
        travArmFails = g_travArmFails;
        edgeLast = g_edgeLast;
        edgeNoTpp = g_edgeNoTpp;
        edgeCancels = g_edgeCancels;
        edgeArmFails = g_edgeArmFails;
        exitStarts = g_exitStarts;
        exitNoTpp = g_exitNoTpp;
        why = g_lastWhy;
        inst = g_installWhy;
        sets = g_sets;
        fails = g_setFails;
        stops = g_stops;
        aheadSets = g_aheadSets;
        aheadBad = g_aheadBad;
        rearms = g_rearms;
        entCheck = g_lastEntYawCheck;
    }
    auto u = [](const std::atomic<uint64_t>& a) { return static_cast<unsigned long long>(a.load()); };
    auto d = [](const std::atomic<float>& a) { return static_cast<double>(a.load()); };
    // 0.6.5b ahead check, round 2: three order hypotheses (mean |entity turn between two reads - ahead|): after (the
    // ahead of the last tick: the turn lands after the camera update, assumed), before (this tick's: it landed before the
    // read), late (two ticks ago). The true order has ~0 and is clearly below the other two (aheadOrder = the one used).
    const unsigned long long an = u(g_aheadN), dn = u(g_aheadDiscN);
    const double aDiv = an ? static_cast<double>(an) : 1.0;
    const double dDiv = dn ? static_cast<double>(dn) : 1.0;
    const bool tripped = g_tripped.load();
    const int tripCount = g_tripCount.load();
    const double tripOff = tripped ? static_cast<double>(NowNs() - g_tripAtNs.load()) * 1e-9 : 0.0;
    std::string s;
    s.reserve(3000);
    char buf[1024];
    std::snprintf(buf, sizeof(buf),
                  "gamelook hook=%d active=%d tripped=%d tripCount=%d tripPermanent=%d tripOff=%.1f rearms=%llu comp=%p "
                  "target=%.1f/%.1f sets=%llu setFails=%llu stops=%llu calls=%llu callsComp=%llu writes=%llu stale=%llu "
                  "busy=%llu faults=%llu ownerMismatch=%llu notLocked=%llu sentinel=%llu nonFinite=%llu trippedSkips=%llu "
                  "extZeroed=%llu featFaults=%llu ",
                  g_installed.load() ? 1 : 0, g_active.load() ? 1 : 0, tripped ? 1 : 0, tripCount,
                  (tripped && tripCount >= kMaxTrips) ? 1 : 0, tripOff, static_cast<unsigned long long>(rearms),
                  g_comp.load(), d(g_targetYaw), d(g_targetPitch), static_cast<unsigned long long>(sets),
                  static_cast<unsigned long long>(fails), static_cast<unsigned long long>(stops), u(g_calls),
                  u(g_callsComp), u(g_writes), u(g_stale), u(g_busyCount), u(g_faults), u(g_ownerMismatch),
                  u(g_skipNotLocked), u(g_skipSentinel), u(g_skipNonFinite), u(g_skipTripped), u(g_extZeroed),
                  u(g_featFaults));
    s += buf;
    std::snprintf(buf, sizeof(buf),
                  "k=%.2f err=%.2f/%.2f rawErr=%.2f/%.2f maxAbsErr=%.2f ff=%.3f/%.3f ovrTicks=%llu releases=%llu "
                  "lastRelease=%.2f maxRelease=%.2f ",
                  static_cast<double>(kGain), d(g_lastErrYaw), d(g_lastErrPitch), d(g_lastRawErrYaw), d(g_lastRawErrPitch),
                  d(g_maxAbsErr), d(g_lastFfYaw), d(g_lastFfPitch), u(g_ovrTicks), u(g_releases), d(g_lastRelease),
                  d(g_maxRelease));
    s += buf;
    std::snprintf(buf, sizeof(buf),
                  "aheadSets=%llu aheadBad=%llu aheadStale=%llu aheadUsed=%llu ahead=%.2f aheadEff=%.2f aheadN=%llu "
                  "aheadMean=%.2f aheadNoFeed=%.3f aheadDiscN=%llu aheadAfter=%.3f aheadBefore=%.3f aheadLate=%.3f "
                  "aheadOrder=%s aheadOrderSwitches=%u lagHint=%d lagHintSwitches=%u ",
                  static_cast<unsigned long long>(aheadSets), static_cast<unsigned long long>(aheadBad), u(g_aheadStale),
                  u(g_aheadUsed), d(g_lastAhead), d(g_lastAheadEff), an, g_aheadAbs.load() / aDiv,
                  g_aheadNoFeed.load() / aDiv, dn, g_resAfter.load() / dDiv, g_resBefore.load() / dDiv,
                  g_resLate.load() / dDiv, AheadOrderName(static_cast<AheadOrder>(g_aheadOrder.load())),
                  g_aheadOrderSwitches.load(), g_lag.load(), g_lagSwitches.load());
    s += buf;
    std::snprintf(buf, sizeof(buf),
                  "entYaw=%.2f yawIn=%.2f pitchIn=%.2f yawLimits=%.1f/%.1f desired=%.2f/%.2f delta=%.3f/%.3f "
                  "feat=%.3f/%.3f featRepl=%llu/%llu featReplOvr=%llu maxFeatDiff=%.2f/%.2f yawMult=%.3f pitchMult=%.3f "
                  "resetTicks=%llu reset=%.2f/%.2f overrideTicks=%llu override=%.3f maxAbsDelta=%.2f entYawCheck=%.3f ",
                  d(g_lastEntYaw), d(g_lastYawIn), d(g_lastPitchIn), d(g_yawMaxLeft), d(g_yawMaxRight),
                  d(g_lastDesiredYaw), d(g_lastDesiredPitch), d(g_lastYawDelta), d(g_lastPitchDelta), d(g_lastFeatYaw),
                  d(g_lastFeatPitch), u(g_featYawRepl), u(g_featPitchRepl), u(g_featReplOvr), d(g_maxFeatYawDiff),
                  d(g_maxFeatPitchDiff), d(g_lastYawMult), d(g_lastPitchMult), u(g_resetTicks), d(g_lastResetYaw),
                  d(g_lastResetPitch), u(g_overrideTicks), d(g_lastOverride), d(g_maxAbsYawDelta),
                  static_cast<double>(entCheck));
    s += buf;
    std::snprintf(buf, sizeof(buf),
                  "edgeArms=%llu edgeWrites=%llu edgeNoTpp=%llu edgeCancels=%llu edgeArmFails=%llu exitStarts=%llu "
                  "exitNoTpp=%llu exitExpired=%llu exitOn=%d rotHook=%d rotCalls=%llu rotZeroed=%llu rotPassed=%llu "
                  "rotNotValue=%llu ",
                  u(g_edgeArms), u(g_edgeWritesTotal), static_cast<unsigned long long>(edgeNoTpp),
                  static_cast<unsigned long long>(edgeCancels), static_cast<unsigned long long>(edgeArmFails),
                  static_cast<unsigned long long>(exitStarts), static_cast<unsigned long long>(exitNoTpp),
                  u(g_exitExpired), g_exitArmNs.load() != 0 ? 1 : 0, g_rotHook.load() ? 1 : 0, u(g_rotCalls),
                  u(g_rotZeroed), u(g_rotPassed), u(g_rotNotValue));
    s += buf;
    std::snprintf(buf, sizeof(buf),
                  "travKeep=%d travHold=%d travWindows=%llu travEarlyArms=%llu travUnconfirmed=%llu travArmFails=%llu "
                  "travWrites=%llu travRotZeroed=%llu ",
                  g_travKeep.load() ? 1 : 0, g_travHold.load() ? 1 : 0, static_cast<unsigned long long>(travWindows),
                  static_cast<unsigned long long>(travEarly), static_cast<unsigned long long>(travUnconfirmed),
                  static_cast<unsigned long long>(travArmFails), u(g_travWritesTotal), u(g_travRotZeroed));
    s += buf;
    s += "edge=\"" + edgeLast + "\" last=\"" + why + "\" install=\"" + inst + "\"";
    g_maxAbsYawDelta.store(0.0f, std::memory_order_relaxed); // per status interval
    g_maxAbsErr.store(0.0f, std::memory_order_relaxed);
    g_maxFeatYawDiff.store(0.0f, std::memory_order_relaxed);
    g_maxFeatPitchDiff.store(0.0f, std::memory_order_relaxed);
    return s;
}
} // namespace utpp::gamelook

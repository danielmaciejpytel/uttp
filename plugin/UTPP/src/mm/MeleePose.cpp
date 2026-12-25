// UTPP melee full pose runtime, see mm/MeleePose.hpp. Hot path (Apply): atomics + a seqlock read + the table match on stack data; no
// allocation, no locks, no logging.

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include <atomic>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <span>

#include "GameIntegration.hpp"
#include "HookClock.hpp"
#include "MeleeBaseRuntime.hpp"
#include "MeleeBodyId.hpp"
#include "MeleePose.hpp"
#include "MeleePoseGuard.hpp"
#include "MeleePoseRuntime.hpp"

namespace utpp::meleepose
{
namespace
{
using namespace utpp::mm;
namespace core = utpp::mm::meleepose;

struct RigMsg
{
    mm::meleebase::Rig keyRig;
    core::LowerRig lower;
    core::UpperRig upper; // switch blend
    uint64_t rigPtr = 0;
};

integ::SeqlockBuffer<RigMsg> g_rig;
std::atomic<bool> g_rigOk{false};
core::PoseTables g_tables[2];   // written once by Load (before any FK call), read-only afterwards
std::atomic<bool> g_loaded[2] = {{false}, {false}};
std::atomic<uint64_t> g_weapon{0};
std::atomic<bool> g_enabled{true};
std::atomic<bool> g_switchBlend{false}; // developer setting melee.switchBlend (default off)
std::atomic<bool> g_guardLegs{false};   // the full-body gate holds the legs for the standing guard (feed, see SetGuardLegs)
const uint64_t kFistsHash = integ::CNameHash("w_melee_fists");

// Every "too old" of this layer is measured on the hook clock (HookClock.hpp): one long picture keeps the clip clock, the planted feet and
// the last good engine pose. The steps run on real time, at most kMaxDt a call.
static_assert(hookclock::kMaxStepSeconds <= core::kGuardMaxHoldSeconds); // the pose of the previous picture is never too old for the guard

// detour-side state (single entrant via g_busy)
std::atomic_flag g_busy = ATOMIC_FLAG_INIT;
core::State g_state;
core::GuardIdleState g_guardIdle; // guard idle loop between strikes (detour side, owned through g_busy)
std::atomic<float> g_lastIdle{0.0f};
std::atomic<uint64_t> g_clipSteps{0}, g_corrSteps{0};
core::SwitchBlendState g_upper; // switch blend of the arms and the spine above the layer (detour side, owned through g_busy)
int32_t g_stateBody = -1;
int64_t g_lastTicks = 0;
int64_t g_lastHook = 0; // hook clock of that call

// the last write, for a concurrent animation job of the same frame
struct LastWrite
{
    core::LowerPose pose;
    float weight = 0.0f;
    int64_t hookTicks = 0; // hook clock of that write, 0 = none
    float clipShare = 1.0f; // StepInfo::clipShare of that write
};
integ::SeqlockBuffer<LastWrite> g_last;

std::atomic<uint64_t> g_calls{0}, g_written{0}, g_held{0}, g_relocks{0}, g_noTable{0}, g_noWeapon{0}, g_busySkips{0};
std::atomic<uint64_t> g_frozen{0}, g_toBase{0};
std::atomic<int32_t> g_meleeState{-1}; // PSM melee weapon state of the last feed (-1 = not reported)
std::atomic<float> g_capsuleSpeed{0.0f}; // planar capsule speed of the last feed (m/s)

// borders (feet plant, Hips height in the fades): detour side, owned through g_busy like g_state
core::BorderState g_border;
int64_t g_borderTicks = 0;
int64_t g_borderHook = 0; // hook clock of that call
std::atomic<bool> g_borderActive{false};
std::atomic<uint64_t> g_borderCalls{0}, g_planted{0}, g_steps{0}, g_hipsLimited{0}, g_tailCalls{0};
std::atomic<uint64_t> g_kneeHinge{0};
// knee guard of the borders (setting body.kneeGuard, mm/KneeGuard.hpp limits): detour side, owned through g_busy
core::BorderKneeGuardState g_borderKnee;
std::atomic<uint64_t> g_kneeClamps{0}, g_kneeRate{0};
uint64_t g_loggedCalls = 0, g_loggedGuardCalls = 0, g_loggedBorderCalls = 0; // game thread (FormatLogLine)
std::atomic<int64_t> g_costTicks{0}, g_costMax{0};
std::atomic<int32_t> g_lastClip{-1};
std::atomic<float> g_lastWeight{0.0f}, g_lastRms{0.0f}, g_lastClock{0.0f}, g_lastHipsOffset{0.0f}, g_lastClipShare{1.0f};
std::atomic<int32_t> g_lastBody{-1};
std::atomic<bool> g_lastMatched{false}, g_lastHeld{false};

// reference pose guard (mm/MeleePoseGuard.hpp): its own rig message, state and entrant flag
struct GuardRigMsg
{
    core::GuardRig rig;
    uint64_t rigPtr = 0;
};
integ::SeqlockBuffer<GuardRigMsg> g_guardRig;
std::atomic<bool> g_guardRigOk{false};
std::atomic_flag g_guardBusy = ATOMIC_FLAG_INIT;
core::GuardState g_guard;
std::atomic<uint64_t> g_guardCalls{0}, g_guardHeld{0}, g_guardPassed{0}, g_guardBusySkips{0};
// first-person girdle hold (MeleePoseGuard.hpp GirdleStep): its own stored frame, owned through g_guardBusy like g_guard
core::GuardState g_girdle;
std::atomic<uint64_t> g_girdleHeld{0}, g_girdlePassed{0};

void GuardReset()
{
    utpp::meleebase::TakeForReset(g_guardBusy);
    g_guard.have = false;
    g_guard.held = 0;
    g_guard.ticks = 0;
    g_girdle.have = false;
    g_girdle.held = 0;
    g_girdle.ticks = 0;
    g_guardBusy.clear(std::memory_order_release);
}

double Freq()
{
    static const double f = [] {
        LARGE_INTEGER q;
        QueryPerformanceFrequency(&q);
        return q.QuadPart > 0 ? static_cast<double>(q.QuadPart) : 1.0;
    }();
    return f;
}

float Age(int64_t aNow, int64_t aThen)
{
    if (aThen == 0)
        return 1e9f;
    return static_cast<float>(static_cast<double>(aNow - aThen) / Freq());
}

// held melee weapon states: hold, charged hold, block, targeting, deflect (a held block reports deflect from its start); the clip clock
// stands there while the upper body is still
bool HoldState(int32_t aState) { return aState >= 6 && aState <= 10; }
constexpr int32_t kMeleeIdle = 2; // PSM melee weapon Idle (the guard between strikes)

void HardReset()
{
    utpp::meleebase::TakeForReset(g_busy);
    g_state = core::State{};
    g_guardIdle = core::GuardIdleState{};
    g_upper = core::SwitchBlendState{};
    g_stateBody = -1;
    g_lastTicks = 0;
    g_border = core::BorderState{};
    g_borderKnee = core::BorderKneeGuardState{};
    g_borderTicks = 0;
    g_borderActive.store(false, std::memory_order_relaxed);
    g_last.Publish(LastWrite{});
    g_busy.clear(std::memory_order_release);
}

void Track(int64_t aStart)
{
    LARGE_INTEGER e;
    QueryPerformanceCounter(&e);
    const int64_t d = e.QuadPart - aStart;
    g_costTicks.fetch_add(d, std::memory_order_relaxed);
    int64_t m = g_costMax.load(std::memory_order_relaxed);
    while (d > m && !g_costMax.compare_exchange_weak(m, d, std::memory_order_relaxed))
    {
    }
}
} // namespace

void Load(const std::wstring& aDataDir)
{
    const wchar_t* names[2] = {L"utpp_melee_pose_female.bin", L"utpp_melee_pose_male.bin"};
    for (int b = 0; b < 2; ++b)
    {
        std::ifstream f(aDataDir + names[b], std::ios::binary);
        std::vector<uint8_t> bytes;
        if (f)
            bytes.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
        const bool ok = !bytes.empty() && core::ParseTables(std::move(bytes), g_tables[b]) && g_tables[b].body == uint32_t(b);
        g_loaded[b].store(ok, std::memory_order_release);
    }
}

void OnArmed(void* aRig, const std::vector<uint64_t>& aHashes, const std::vector<int16_t>& aParents)
{
    RigMsg m;
    m.keyRig = mm::meleebase::ResolveRig(std::span<const uint64_t>(aHashes), std::span<const int16_t>(aParents));
    m.lower = core::ResolveLowerRig(std::span<const uint64_t>(aHashes), std::span<const int16_t>(aParents));
    m.upper = core::ResolveUpperRig(std::span<const uint64_t>(aHashes));
    m.rigPtr = reinterpret_cast<uint64_t>(aRig);
    g_rig.Publish(m);
    g_rigOk.store(m.keyRig.ok != 0 && m.lower.ok != 0, std::memory_order_release);
    HardReset();
    GuardRigMsg g;
    g.rig = core::ResolveGuardRig(std::span<const uint64_t>(aHashes), std::span<const int16_t>(aParents));
    g.rigPtr = reinterpret_cast<uint64_t>(aRig);
    g_guardRig.Publish(g);
    g_guardRigOk.store(g.rig.ok != 0, std::memory_order_release);
    GuardReset();
}

void OnDisarmed()
{
    g_rig.Publish(RigMsg{});
    g_rigOk.store(false, std::memory_order_release);
    HardReset();
    g_guardRig.Publish(GuardRigMsg{});
    g_guardRigOk.store(false, std::memory_order_release);
    GuardReset();
}

void GuardEngine(uint8_t* aBones, uint32_t aCount, void* aRig, float aMeleeWeight)
{
    const bool active = std::isfinite(aMeleeWeight) && aMeleeWeight > 0.0f && aBones && g_guardRigOk.load(std::memory_order_acquire);
    if (!active)
    {
        if ((g_guard.have || g_girdle.have) && !g_guardBusy.test_and_set(std::memory_order_acquire))
        {
            g_guard.have = false; // the melee reason ended: the next episode starts without a stored pose
            g_guard.held = 0;
            g_girdle.have = false;
            g_girdle.held = 0;
            g_guardBusy.clear(std::memory_order_release);
        }
        return;
    }
    GuardRigMsg gm;
    if (!g_guardRig.Read(gm) || gm.rigPtr != reinterpret_cast<uint64_t>(aRig))
        return;
    if (g_guardBusy.test_and_set(std::memory_order_acquire))
    {
        g_guardBusySkips.fetch_add(1, std::memory_order_relaxed); // another animation job owns the stored pose: this call is left alone
        return;
    }
    g_guardCalls.fetch_add(1, std::memory_order_relaxed);
    const int64_t hookNow = hookclock::Read();
    const float age = g_guard.have ? hookclock::Age(hookNow, g_guard.ticks) : 1e9f;
    const core::GuardResult r = core::GuardStep(g_guard, gm.rig, aBones, aCount, true, hookNow, age);
    if (r == core::GuardResult::Held)
        g_guardHeld.fetch_add(1, std::memory_order_relaxed);
    else if (r == core::GuardResult::Passed)
        g_guardPassed.fetch_add(1, std::memory_order_relaxed);
    // first-person girdle hold: a weapon with a section in the pose tables (third-person clips) in one of its attack states
    {
        const int32_t body = mm::meleebase::ArmedBody();
        const uint64_t wh = g_weapon.load(std::memory_order_relaxed);
        const bool covered = body >= 0 && body <= 1 && g_loaded[body].load(std::memory_order_acquire) && wh != 0 &&
                             g_tables[body].Find(wh) != nullptr;
        const bool allowed = covered && core::GirdleStateAllowed(g_meleeState.load(std::memory_order_relaxed));
        const float girdleAge = g_girdle.have ? hookclock::Age(hookNow, g_girdle.ticks) : 1e9f;
        const core::GuardResult gr = core::GirdleStep(g_girdle, gm.rig, aBones, aCount, true, allowed, hookNow, girdleAge);
        if (gr == core::GuardResult::Held)
            g_girdleHeld.fetch_add(1, std::memory_order_relaxed);
        else if (gr == core::GuardResult::Passed)
            g_girdlePassed.fetch_add(1, std::memory_order_relaxed);
    }
    g_guardBusy.clear(std::memory_order_release);
}

void SetWeapon(uint64_t aVariableHash) { g_weapon.store(aVariableHash, std::memory_order_relaxed); }
void SetMeleeState(int32_t aState, float aPlanarSpeed)
{
    g_meleeState.store(aState, std::memory_order_relaxed);
    g_capsuleSpeed.store(std::isfinite(aPlanarSpeed) ? aPlanarSpeed : 0.0f, std::memory_order_relaxed);
}

namespace
{
// Knee guard after BorderStep (aRef = the lower body before it); off or inactive borders reset its state.
void BorderKnee(uint8_t* aBones, uint32_t aCount, const core::LowerRig& aRig, const core::LowerModel* aRef, float aDt)
{
    if (!aRef || !g_border.active || !mm::kneeguard::Enabled())
    {
        g_borderKnee = core::BorderKneeGuardState{};
        return;
    }
    core::BorderKneeGuardInfo ki;
    core::BorderKneeGuard(g_borderKnee, g_border, aBones, aCount, aRig, *aRef, aDt, mm::kneeguard::g_stageMax.load(std::memory_order_relaxed),
                          mm::kneeguard::g_stageRate.load(std::memory_order_relaxed), &ki);
    if (ki.clamped > 0)
        g_kneeClamps.fetch_add(1, std::memory_order_relaxed);
    if (ki.rateLimited > 0)
        g_kneeRate.fetch_add(1, std::memory_order_relaxed);
}

// Borders after the layer stopped writing (the incoming pose of the following calls): a planted foot steps to it or is released, the
// Hips height offset decays. Ends by itself (BorderState::active = false). aMMWeight: see Apply.
void BorderTail(uint8_t* aBones, uint32_t aCount, void* aRig, float aMMWeight, int64_t aNowTicks)
{
    if (!g_borderActive.load(std::memory_order_relaxed) || !aBones)
        return;
    if (g_busy.test_and_set(std::memory_order_acquire))
        return;
    RigMsg rm;
    const int64_t hookNow = hookclock::Read();
    if (!g_rig.Read(rm) || rm.rigPtr != reinterpret_cast<uint64_t>(aRig) ||
        !(hookclock::Age(hookNow, g_borderHook) <= mm::meleebase::kMaxGapSeconds))
    {
        g_border = core::BorderState{};
        g_borderKnee = core::BorderKneeGuardState{};
        g_borderActive.store(false, std::memory_order_relaxed);
        g_busy.clear(std::memory_order_release);
        return;
    }
    const float dt = g_borderTicks != 0 ? Age(aNowTicks, g_borderTicks) : 0.0f;
    g_borderTicks = aNowTicks;
    g_borderHook = hookNow;
    core::BorderInfo bi;
    core::LowerModel ref;
    const bool haveRef = core::ComputeLowerModel(aBones, aCount, rm.lower, ref);
    core::LowerPose incoming;
    const bool ease = aMMWeight < 1.0f && core::ReadLower(aBones, aCount, rm.lower, incoming);
    core::BorderStep(g_border, aBones, aCount, rm.lower, nullptr, false, 0.0f, dt, &bi,
                     g_capsuleSpeed.load(std::memory_order_relaxed) > core::kCapsuleMoveSpeed);
    BorderKnee(aBones, aCount, rm.lower, haveRef ? &ref : nullptr, dt);
    if (ease)
        core::WriteLower(aBones, aCount, rm.lower, incoming, 1.0f - aMMWeight);
    g_tailCalls.fetch_add(1, std::memory_order_relaxed);
    if (bi.planted > 0)
        g_planted.fetch_add(1, std::memory_order_relaxed);
    if (bi.stepStarted)
        g_steps.fetch_add(1, std::memory_order_relaxed);
    g_clipSteps.fetch_add(uint64_t(bi.clipSteps), std::memory_order_relaxed);
    g_corrSteps.fetch_add(uint64_t(bi.corrSteps), std::memory_order_relaxed);
    if (bi.hipsLimited)
        g_hipsLimited.fetch_add(1, std::memory_order_relaxed);
    if (bi.hingeLegs > 0)
        g_kneeHinge.fetch_add(1, std::memory_order_relaxed);
    g_borderActive.store(g_border.active, std::memory_order_relaxed);
    g_busy.clear(std::memory_order_release);
}
} // namespace
void SetEnabled(bool aOn) { g_enabled.store(aOn, std::memory_order_relaxed); }
void SetSwitchBlend(bool aOn) { g_switchBlend.store(aOn, std::memory_order_relaxed); }
void SetGuardLegs(bool aOn) { g_guardLegs.store(aOn, std::memory_order_relaxed); }

void Apply(uint8_t* aBones, uint32_t aCount, void* aRig, float aLowerScale, float aMMWeight, int64_t aNowTicks)
{
    utpp::meleebase::SetFullPoseShare(0.0f);
    const float fade = std::isfinite(aLowerScale) ? 1.0f - aim::Clampf(aLowerScale, 0.0f, 1.0f) : 0.0f;
    if (!(fade > 0.0f) || !g_enabled.load(std::memory_order_relaxed) || !g_rigOk.load(std::memory_order_acquire) || !aBones)
    {
        if (g_lastTicks != 0 && !g_busy.test_and_set(std::memory_order_acquire))
        {
            g_state = core::State{}; // the standing gate / switch closed: the next episode starts clean
            g_guardIdle = core::GuardIdleState{};
            g_upper = core::SwitchBlendState{};
            g_lastTicks = 0;
            g_busy.clear(std::memory_order_release);
        }
        if (g_rigOk.load(std::memory_order_acquire))
            BorderTail(aBones, aCount, aRig, aMMWeight, aNowTicks);
        return;
    }
    LARGE_INTEGER start;
    QueryPerformanceCounter(&start);
    g_calls.fetch_add(1, std::memory_order_relaxed);
    const int32_t body = mm::meleebase::ArmedBody();
    RigMsg rm;
    if (body < 0 || body > 1 || !g_loaded[body].load(std::memory_order_acquire))
    {
        g_noTable.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    if (!g_rig.Read(rm) || rm.rigPtr != reinterpret_cast<uint64_t>(aRig))
        return;
    for (int k = 0; k < core::kLowerBones; ++k)
        if (uint32_t(rm.lower.bone[k]) >= aCount)
            return;
    const core::PoseTables& t = g_tables[body];
    const int64_t hookNow = hookclock::Read();
    if (g_busy.test_and_set(std::memory_order_acquire))
    {
        // another animation job owns the state: the same pose as its last call (when fresh), no step
        g_busySkips.fetch_add(1, std::memory_order_relaxed);
        LastWrite lw;
        if (g_last.Read(lw) && lw.hookTicks != 0 && hookclock::Age(hookNow, lw.hookTicks) <= float(hookclock::kMaxStepSeconds) && lw.weight > 0.0f)
        {
            const float w = lw.weight * fade;
            if (core::WriteLower(aBones, aCount, rm.lower, lw.pose, aMMWeight < 1.0f ? w * aMMWeight : w))
                utpp::meleebase::SetFullPoseShare(w * lw.clipShare);
        }
        return;
    }
    // the detour left this layer out for longer while the pictures went on: the clip clock and the plants are stale
    if (g_stateBody != body || (g_lastTicks != 0 && !(hookclock::Age(hookNow, g_lastHook) <= mm::meleebase::kMaxGapSeconds)))
    {
        g_state = core::State{};
        g_guardIdle = core::GuardIdleState{};
        g_upper = core::SwitchBlendState{};
        g_stateBody = body;
        g_lastTicks = 0;
    }
    if (g_borderTicks != 0 && !(hookclock::Age(hookNow, g_borderHook) <= mm::meleebase::kMaxGapSeconds))
    {
        g_border = core::BorderState{};
        g_borderKnee = core::BorderKneeGuardState{};
        g_borderTicks = 0;
    }
    const float dt = g_lastTicks != 0 ? Age(aNowTicks, g_lastTicks) : 0.0f;
    g_lastTicks = aNowTicks;
    g_lastHook = hookNow;
    uint64_t wh = g_weapon.load(std::memory_order_relaxed);
    const core::Weapon* weapon = t.Find(wh != 0 ? wh : kFistsHash);
    if (!weapon)
        g_noWeapon.fetch_add(1, std::memory_order_relaxed);
    // the key bones of the game pose of this call (read before the MM blend by the chest correction's capture)
    math::Quat key[mm::meleebase::kKeyBones];
    const bool haveKeys = utpp::meleebase::PeekEngineKeys(aRig, key) || mm::meleebase::ReadKeys(aBones, aCount, rm.keyRig, key);
    core::LowerPose pose;
    core::StepInfo si;
    const int32_t clipBefore = g_state.clip; // a relock with a running clock is a clip switch
    const float w = core::Step(g_state, t, weapon, haveKeys ? key : nullptr, 1.0f, dt, pose, &si,
                               HoldState(g_meleeState.load(std::memory_order_relaxed)));
    // standing guard legs: the full-body fade blends the guard stance of the game pose in Idle; the borders take it as a write of
    // the fade's weight, so the feet are planted at its start and step into the stance (and back out of it with the return)
    const bool guardHold = g_guardLegs.load(std::memory_order_relaxed) && g_meleeState.load(std::memory_order_relaxed) == kMeleeIdle;
    // between strikes the guard's own idle loop moves the legs (bounce, weight shift) instead of the strike's frozen last row
    const float idleW = core::GuardIdleStep(g_guardIdle, g_state, t, weapon,
                                            guardHold && !(g_capsuleSpeed.load(std::memory_order_relaxed) > core::kCapsuleMoveSpeed), dt, pose);
    g_lastIdle.store(idleW, std::memory_order_relaxed);
    // the full-body fade multiplies the write (the state keeps easing on its own timeline)
    const float wEff = w * fade;
    core::LowerPose incoming; // the records before the layer's first write: the pose it hands back while the MM weight is below 1
    const bool ease = aMMWeight < 1.0f && core::ReadLower(aBones, aCount, rm.lower, incoming);
    core::LowerModel pre;
    const bool havePre = (wEff > 0.0f || guardHold) && !g_border.active && core::ComputeLowerModel(aBones, aCount, rm.lower, pre);
    bool wrote = false;
    if (wEff > 0.0f && core::WriteLower(aBones, aCount, rm.lower, pose, wEff))
    {
        wrote = true;
        g_written.fetch_add(1, std::memory_order_relaxed);
        // the chest correction covers what the layer does not write of the clip the upper body plays: the fade and a relock's cross-fade
        utpp::meleebase::SetFullPoseShare(wEff * si.clipShare);
    }
    // borders: feet planted / short steps and the Hips height speed limit, on the written pose (and after it, see BorderTail)
    {
        const float bdt = g_borderTicks != 0 ? Age(aNowTicks, g_borderTicks) : 0.0f;
        g_borderTicks = aNowTicks;
        g_borderHook = hookNow;
        // in the standing guard the whole lower body is shown at the fade (the game's stance with what the layer wrote of the clip's
        // guard ends over it): the borders take the fade as the weight
        const bool hold = guardHold;
        const float bw = hold ? std::fmax(fade, wEff) : wEff;
        core::BorderInfo bi;
        core::LowerModel ref;
        const bool haveRef = (wrote || hold || g_border.active) && core::ComputeLowerModel(aBones, aCount, rm.lower, ref);
        const bool border = core::BorderStep(g_border, aBones, aCount, rm.lower, havePre ? &pre : nullptr, wrote || hold, bw, bdt, &bi,
                                             g_capsuleSpeed.load(std::memory_order_relaxed) > core::kCapsuleMoveSpeed, true, true, fade,
                                             hold && fade >= 0.999f);
        BorderKnee(aBones, aCount, rm.lower, haveRef ? &ref : nullptr, bdt);
        g_lastHipsOffset.store(bi.hipsOffset, std::memory_order_relaxed);
        if (border)
        {
            g_borderCalls.fetch_add(1, std::memory_order_relaxed);
            if (bi.planted > 0)
                g_planted.fetch_add(1, std::memory_order_relaxed);
            if (bi.stepStarted)
                g_steps.fetch_add(1, std::memory_order_relaxed);
            g_clipSteps.fetch_add(uint64_t(bi.clipSteps), std::memory_order_relaxed);
            g_corrSteps.fetch_add(uint64_t(bi.corrSteps), std::memory_order_relaxed);
            if (bi.hipsLimited)
                g_hipsLimited.fetch_add(1, std::memory_order_relaxed);
            if (bi.hingeLegs > 0)
                g_kneeHinge.fetch_add(1, std::memory_order_relaxed);
        }
        g_borderActive.store(g_border.active, std::memory_order_relaxed);
    }
    if (ease)
        core::WriteLower(aBones, aCount, rm.lower, incoming, 1.0f - aMMWeight);
    // switch blend (developer option): a hard cut of the game at a clip switch becomes a short blend of the arms and the spine above
    if (g_switchBlend.load(std::memory_order_relaxed))
        core::SwitchBlendStep(g_upper, aBones, aCount, rm.upper, si.relocked && clipBefore >= 0, dt);
    else if (g_upper.have)
        g_upper = core::SwitchBlendState{};
    if (si.frozen)
        g_frozen.fetch_add(1, std::memory_order_relaxed);
    if (si.toBase)
        g_toBase.fetch_add(1, std::memory_order_relaxed);
    if (si.held)
        g_held.fetch_add(1, std::memory_order_relaxed);
    if (si.relocked)
        g_relocks.fetch_add(1, std::memory_order_relaxed);
    g_lastClip.store(si.clip, std::memory_order_relaxed);
    g_lastWeight.store(wEff, std::memory_order_relaxed);
    g_lastRms.store(si.rmsDeg, std::memory_order_relaxed);
    g_lastClock.store(si.clockRow, std::memory_order_relaxed);
    g_lastClipShare.store(si.clipShare, std::memory_order_relaxed);
    g_lastBody.store(body, std::memory_order_relaxed);
    g_lastMatched.store(si.matched, std::memory_order_relaxed);
    g_lastHeld.store(si.held, std::memory_order_relaxed);
    g_last.Publish(LastWrite{pose, w, hookNow, si.clipShare});
    g_busy.clear(std::memory_order_release);
    Track(start.QuadPart);
}

Counters GetCounters()
{
    Counters c;
    c.calls = g_calls.load();
    c.written = g_written.load();
    c.held = g_held.load();
    c.relocks = g_relocks.load();
    c.noTable = g_noTable.load();
    c.noWeapon = g_noWeapon.load();
    c.busy = g_busySkips.load();
    c.guardCalls = g_guardCalls.load();
    c.guardHeld = g_guardHeld.load();
    c.guardPassed = g_guardPassed.load();
    c.guardBusy = g_guardBusySkips.load();
    c.frozen = g_frozen.load();
    c.toBase = g_toBase.load();
    c.borderCalls = g_borderCalls.load();
    c.tailCalls = g_tailCalls.load();
    c.planted = g_planted.load();
    c.steps = g_steps.load();
    c.hipsLimited = g_hipsLimited.load();
    c.kneeHinge = g_kneeHinge.load();
    c.kneeClamps = g_kneeClamps.load();
    c.kneeRate = g_kneeRate.load();
    c.girdleHeld = g_girdleHeld.load();
    c.girdlePassed = g_girdlePassed.load();
    const double us = 1e6 / Freq();
    c.meanMicros = c.calls ? double(g_costTicks.load()) * us / double(c.calls) : 0.0;
    c.maxMicros = double(g_costMax.load()) * us;
    return c;
}

LastStep GetLastStep()
{
    LastStep s;
    s.body = g_lastBody.load();
    s.clip = g_lastClip.load();
    s.clockRow = g_lastClock.load();
    s.weight = g_lastWeight.load();
    s.clipShare = g_lastClipShare.load();
    s.rmsDeg = g_lastRms.load();
    s.hipsOffset = g_lastHipsOffset.load();
    s.matched = g_lastMatched.load();
    s.held = g_lastHeld.load();
    return s;
}

bool FormatLogLine(char* aBuf, size_t aLen)
{
    if (!aBuf || aLen == 0)
        return false;
    const uint64_t calls = g_calls.load(std::memory_order_relaxed), guardCalls = g_guardCalls.load(std::memory_order_relaxed),
                   borderCalls = g_borderCalls.load(std::memory_order_relaxed) + g_tailCalls.load(std::memory_order_relaxed);
    if (calls == g_loggedCalls && guardCalls == g_loggedGuardCalls && borderCalls == g_loggedBorderCalls)
        return false; // nothing ran since the last line
    g_loggedCalls = calls;
    g_loggedGuardCalls = guardCalls;
    g_loggedBorderCalls = borderCalls;
    const Counters c = GetCounters();
    const int n = std::snprintf(
        aBuf, aLen,
        "UTPP MELEEPOSE calls=%llu written=%llu held=%llu relocks=%llu frozen=%llu toBase=%llu busy=%llu noTable=%llu noWeapon=%llu "
        "border=%llu tail=%llu planted=%llu steps=%llu hipsLimited=%llu guardCalls=%llu guardReplaced=%llu guardPassed=%llu "
        "guardBusy=%llu w=%.2f state=%d kneeHinge=%llu girdleHeld=%llu girdlePassed=%llu kneeClamp=%llu kneeRate=%llu clipSteps=%llu "
        "corrSteps=%llu idle=%.2f",
        static_cast<unsigned long long>(c.calls), static_cast<unsigned long long>(c.written), static_cast<unsigned long long>(c.held),
        static_cast<unsigned long long>(c.relocks), static_cast<unsigned long long>(c.frozen), static_cast<unsigned long long>(c.toBase),
        static_cast<unsigned long long>(c.busy), static_cast<unsigned long long>(c.noTable), static_cast<unsigned long long>(c.noWeapon),
        static_cast<unsigned long long>(c.borderCalls), static_cast<unsigned long long>(c.tailCalls),
        static_cast<unsigned long long>(c.planted), static_cast<unsigned long long>(c.steps),
        static_cast<unsigned long long>(c.hipsLimited), static_cast<unsigned long long>(c.guardCalls),
        static_cast<unsigned long long>(c.guardHeld), static_cast<unsigned long long>(c.guardPassed),
        static_cast<unsigned long long>(c.guardBusy), static_cast<double>(g_lastWeight.load()), g_meleeState.load(),
        static_cast<unsigned long long>(c.kneeHinge), static_cast<unsigned long long>(c.girdleHeld),
        static_cast<unsigned long long>(c.girdlePassed), static_cast<unsigned long long>(c.kneeClamps),
        static_cast<unsigned long long>(c.kneeRate), static_cast<unsigned long long>(g_clipSteps.load(std::memory_order_relaxed)),
        static_cast<unsigned long long>(g_corrSteps.load(std::memory_order_relaxed)), static_cast<double>(g_lastIdle.load(std::memory_order_relaxed)));
    return n > 0 && size_t(n) < aLen;
}

std::string Status()
{
    const Counters c = GetCounters();
    const int32_t body = mm::meleebase::ArmedBody();
    const int32_t clip = g_lastClip.load();
    const char* name = (body >= 0 && body <= 1 && g_loaded[body].load() && clip >= 0 && size_t(clip) < g_tables[body].clipNames.size())
        ? g_tables[body].clipNames[size_t(clip)]
        : "-";
    char buf[512];
    std::snprintf(buf, sizeof(buf),
                  "meleepose on=%d tables=%d/%d rig=%d calls=%llu written=%llu held=%llu relocks=%llu noTable=%llu noWeapon=%llu busy=%llu "
                  "clip=%s w=%.2f rms=%.1f cost=%.1f/%.1fus refguard rig=%d calls=%llu held=%llu passed=%llu busy=%llu",
                  g_enabled.load() ? 1 : 0, g_loaded[0].load() ? 1 : 0, g_loaded[1].load() ? 1 : 0, g_rigOk.load() ? 1 : 0,
                  static_cast<unsigned long long>(c.calls), static_cast<unsigned long long>(c.written), static_cast<unsigned long long>(c.held),
                  static_cast<unsigned long long>(c.relocks), static_cast<unsigned long long>(c.noTable),
                  static_cast<unsigned long long>(c.noWeapon), static_cast<unsigned long long>(c.busy), name,
                  static_cast<double>(g_lastWeight.load()), static_cast<double>(g_lastRms.load()), c.meanMicros, c.maxMicros,
                  g_guardRigOk.load() ? 1 : 0, static_cast<unsigned long long>(c.guardCalls), static_cast<unsigned long long>(c.guardHeld),
                  static_cast<unsigned long long>(c.guardPassed), static_cast<unsigned long long>(c.guardBusy));
    return buf;
}
} // namespace utpp::meleepose

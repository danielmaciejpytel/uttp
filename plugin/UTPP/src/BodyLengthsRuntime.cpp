// Bone lengths of the drawn body on the pose thread (BodyLengthsRuntime.hpp): no allocation, no logging, no waiting.
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include "BodyLengthsRuntime.hpp"

#include "BodyHelperRuntime.hpp"
#include "CommonUtil.hpp"
#include "FaultReport.hpp"
#include "FkHook.hpp"
#include "State.hpp"
#include "mm/CoreWriteRecord.hpp"
#include "mm/Overlay.hpp"
#include "mm/TickAge.hpp"
#include "mm/VehicleTransition.hpp"

#include <cstdio>

namespace utpp::bodylengthsruntime
{
namespace
{
namespace bl = mm::bodylengths;
namespace bf = mm::bodyfigure;
using bodyhelperruntime::MeshLengths;

struct Table
{
    uint64_t rig = 0; // 0 = off
    uint32_t armed = 0; // counts the arms
    bl::Bones bones;
};
// One consistent table per read (a kinematics call on another thread may run while the arm path replaces it).
mm::integ::SeqlockBuffer<Table> g_table;

// The player's kinematics calls run one after another, on changing threads. A call that finds the state busy only leaves the pose alone.
struct State
{
    bl::Gate gate;
    bl::Memory memory;
    bl::GameHands game;
    int64_t last = 0;    // last call with something to do
    int64_t mounted = 0; // last call on a vehicle
    int32_t body = -1;
    uint32_t armed = 0, misfits = 0;
    bool fits = false;   // a pose of this body had its lengths
};
State g_state;
std::atomic_flag g_busy = ATOMIC_FLAG_INIT;
constexpr double kNewViewSeconds = 0.25;  // without a call for this long the next one starts a view
constexpr double kDismountSeconds = 0.25; // the camera's permission comes three frames after the vehicle's end: enough down to 15 fps
constexpr int32_t kReloadAction = 2;      // of the published pose: the game's reload has the arms

struct Status
{
    bf::Shares shares;
    bl::Hands hands;
    float gate = 0.0f, jointsBefore = 0.0f, jointsAfter = 0.0f, armBack[2] = {}, trunkBack = 0.0f, miss[2] = {}, gunAlong = 0.0f;
    uint32_t answer = 0, written = 0;
};
mm::integ::SeqlockBuffer<Status> g_status;
std::atomic<uint64_t> g_written{0}, g_marked{0}, g_refused{0}, g_gateFalls{0}, g_busyCalls{0};

bl::Helpers HelpersOf(MeshLengths aAnswer)
{
    switch (aAnswer)
    {
    case MeshLengths::Ready: return bl::Helpers::Ready;
    case MeshLengths::HelpersNotWritten: return bl::Helpers::Waiting;
    case MeshLengths::Ragdoll: return bl::Helpers::Quick;
    case MeshLengths::Perspective: return bl::Helpers::Closed;
    default: return bl::Helpers::No;
    }
}

// What the hands hold. The motion pose's own weights count for its share of the arms (0 when it is not the drawn pose), the last weapon
// it held for the rest. A motion pose that is drawn without its arms has lent them to a reload or a strike of the game.
bl::Hands HandsNow(const float* aRecords, uint32_t aCount, const bl::Bones& aBones, uint64_t aRig, int64_t aNow, bool aAllowed,
                   bool aVehicle, float aDt, bl::GameHands& aGame)
{
    bl::HandInputs in;
    bool longGun = false, pistol = false, reload = false;
    mm::integ::PoseSnapshot snap;
    if (g_mmPose.Read(snap) && snap.rig == aRig)
    {
        const auto overlay = static_cast<mm::ov::PoseOverlay>(snap.traceOverlay);
        longGun = overlay == mm::ov::PoseOverlay::Rifle;
        pistol = overlay == mm::ov::PoseOverlay::Pistol1H || overlay == mm::ov::PoseOverlay::Pistol2H;
        if (aAllowed && g_hot.mmActive.load(std::memory_order_acquire) &&
            mm::TicksNotStale(aNow, snap.publishTicks, g_hot.mmStaleTicks.load(std::memory_order_relaxed)))
        {
            in.motion = snap.weight * snap.upperScale;
            in.lent = snap.weight * (1.0f - snap.upperScale);
            reload = snap.traceAction == kReloadAction;
            in.longGun = snap.longGunWeight;
            in.pistol = snap.pistolWeight;
            in.two = snap.twoHandWeight;
            in.ledge[0] = snap.ledgeHand[0];
            in.ledge[1] = snap.ledgeHand[1];
        }
    }
    // at every pose: its share can rise in the next one
    aGame.Step(bl::PlaceOfHands(aRecords, aCount, aBones), longGun, pistol, aVehicle, reload, aDt, in);
    return bl::Combine(in);
}

void StageLocked(uint8_t* aDesc, uint64_t aRig, int64_t aNow, const bf::Shares& aShares, const Table& aTable, bool& aWritten)
{
    State& s = g_state;
    const bl::Bones& bones = aTable.bones;
    const bool woman = aShares.body == 0;
    const double since = double(aNow - s.last) / double(util::QpcFrequency());
    const bool newView = s.last == 0 || s.body != aShares.body || s.armed != aTable.armed || !(since >= 0.0 && since <= kNewViewSeconds);
    if (newView)
    {
        s.gate.Restart();
        s.memory = {};
        s.game = {};
    }
    if (s.body != aShares.body || s.armed != aTable.armed)
        s.fits = false, s.misfits = 0;
    s.armed = aTable.armed;
    s.body = aShares.body;
    s.last = aNow;
    const float dt = newView ? 0.0f : static_cast<float>(std::clamp(since, 0.0, 0.1)); // the time before a view belongs to none

    float* const records = *reinterpret_cast<float* const*>(aDesc + kDescBonesOff);
    const uint32_t count = *reinterpret_cast<const uint32_t*>(aDesc + kDescCountOff);
    if (!s.fits)
    {
        s.fits = bl::LengthsFit(records, count, bones, aShares.body);
        if (!s.fits)
        {
            if (++s.misfits >= kFitCalls)
                g_off.store(OffReason::Lengths, std::memory_order_release);
            return;
        }
    }

    // The permission of the helper stage: the camera's, or the vehicle camera with the third-person body. On the way out the vehicle's ends
    // before the camera's comes: the call between them still belongs to the vehicle.
    const bool allowed = g_hot.perspectiveWrite.Allows(aNow, g_hot.perspectiveWriteMaxAge.load(std::memory_order_relaxed));
    const bool mounted = mm::vehtrans::Wanted() && mm::vehtrans::g_mountTpp.load(std::memory_order_acquire);
    if (mounted)
        s.mounted = aNow;
    const bool vehicle = mounted || (!allowed && s.mounted != 0 && double(aNow - s.mounted) <= kDismountSeconds * double(util::QpcFrequency()));
    const MeshLengths answer = bodyhelperruntime::QueryDrawnLengths(aRig, aShares.body, allowed || vehicle, woman, aNow);
    const float gate = s.gate.Step(HelpersOf(answer), dt);
    if (s.gate.Fell())
        g_gateFalls.fetch_add(1, std::memory_order_relaxed);
    if (woman || gate > 0.0f || answer == MeshLengths::HelpersNotWritten)
    {
        mm::corewrite::Mark(mm::corewrite::kBodyLengths);
        if ((allowed || vehicle) && bodyhelperruntime::Enabled() && bodyhelperruntime::ZeroWriterRecompute())
            mm::corewrite::MarkZeroWindow(vehicle);
        g_marked.fetch_add(1, std::memory_order_relaxed);
    }

    Status status;
    status.shares = aShares;
    status.gate = gate;
    status.answer = static_cast<uint32_t>(answer);
    if (gate > 0.0f)
    {
        status.hands = HandsNow(records, count, bones, aRig, aNow, allowed, vehicle, dt, s.game);
        bl::Result r;
        bl::Apply(records, count, bones, aShares, gate, status.hands, dt, s.memory, r);
        aWritten = r.written;
        g_written.fetch_add(r.written ? 1 : 0, std::memory_order_relaxed);
        g_refused.fetch_add(r.refused ? 1 : 0, std::memory_order_relaxed);
        status.written = r.written ? 1u : 0u;
        status.jointsBefore = r.jointsBefore, status.jointsAfter = r.jointsAfter, status.trunkBack = r.trunkBack, status.gunAlong = r.gunAlongM;
        for (int i = 0; i < 2; ++i)
            status.armBack[i] = r.armBack[i], status.miss[i] = r.missM[i];
    }
    else
        s.game = {}; // no pose was looked at
    g_status.Publish(status);
}

void StageUnguarded(uint8_t* aDesc, void* aRig, int64_t aNow, bool& aWritten)
{
    bf::Shares shares;
    Table table;
    if (!bf::g_shares.Read(shares) || !g_table.Read(table))
        return;
    const uint64_t rig = reinterpret_cast<uint64_t>(aRig);
    if (!table.rig || rig != table.rig || (shares.body == 0 ? !(shares.arm > 0.0f || shares.trunk > 0.0f)
                                                            : shares.body != 1 || !(shares.trunk > 0.0f) || shares.shoulderCm == 0.0f))
        return;
    if (g_busy.test_and_set(std::memory_order_acquire))
    {
        g_busyCalls.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    StageLocked(aDesc, rig, aNow, shares, table, aWritten);
    g_busy.clear(std::memory_order_release);
}
} // namespace

bool OnArmed(uint64_t aRig, std::span<const uint64_t> aNameHashes, std::span<const int16_t> aParents)
{
    static uint32_t armed = 0;
    Table table;
    table.armed = ++armed;
    table.bones = bl::FindBones(aNameHashes, aParents);
    const bool ready = aRig != 0 && table.bones.ok;
    table.rig = ready ? aRig : 0;
    g_table.Publish(table);
    if (Off() != OffReason::Exception)
        g_off.store(ready ? OffReason::None : OffReason::Skeleton, std::memory_order_release);
    return ready;
}

void OnDisarmed()
{
    g_table.Publish(Table{});
    if (Off() != OffReason::Exception)
        g_off.store(OffReason::None, std::memory_order_release);
}

__declspec(noinline) bool Stage(void* aDesc, void* aRig, int64_t aNow) noexcept
{
    if (!bf::g_active.load(std::memory_order_relaxed) || Off() != OffReason::None)
        return false;
    bool written = false, faulted = false;
    faultreport::Enter(faultreport::Layer::BodyLengths);
    __try
    {
        StageUnguarded(static_cast<uint8_t*>(aDesc), aRig, aNow, written);
    }
    __except (faultreport::Filter(GetExceptionInformation(), faultreport::Stage::FK, faultreport::g_bodyLengthsSlot))
    {
        faulted = true; // nothing but the flag (BodyShapeRuntime.cpp Draw)
    }
    if (faulted)
    {
        g_off.store(OffReason::Exception, std::memory_order_release); // only this stage ends, for this session
        faultreport::Finish(); // outside the handler block: a stack overflow gets its guard page back
        return false;
    }
    return written;
}

void Describe(char* aOut, size_t aSize)
{
    if (!aOut || !aSize)
        return;
    Status s;
    const bool any = g_status.Read(s);
    const uint32_t answer = s.answer < static_cast<uint32_t>(MeshLengths::Count) ? s.answer : 0u;
    std::snprintf(aOut, aSize,
                  "own=%.2f arm=%.2f trunk=%.2f longArms=%.2f shoulders=%+.1fcm body=%d active=%d stage=%s helpers=%s gate=%.2f "
                  "hands=%.2f/%.2f/%.2f ledge=%.2f/%.2f joints=%.1f->%.1fcm armBack=%.1f/%.1f%% trunkBack=%.2f gunAlong=%+.1fcm miss=%.2f/%.2fcm "
                  "written=%llu marked=%llu refused=%llu gateFalls=%llu busy=%llu",
                  bf::g_ownShare.load(std::memory_order_relaxed), s.shares.arm, s.shares.trunk, s.shares.longArms, s.shares.shoulderCm, s.shares.body,
                  bf::g_active.load(std::memory_order_relaxed) ? 1 : 0, kOffNames[static_cast<uint32_t>(Off())],
                  any ? bodyhelperruntime::kMeshLengthsNames[answer] : "-", s.gate, s.hands.longGun, s.hands.pistol, s.hands.two, s.hands.ledge[0],
                  s.hands.ledge[1], 100.0f * s.jointsBefore, 100.0f * s.jointsAfter, 100.0f * s.armBack[0], 100.0f * s.armBack[1], s.trunkBack,
                  100.0f * s.gunAlong, 100.0f * s.miss[0], 100.0f * s.miss[1], static_cast<unsigned long long>(g_written.load()),
                  static_cast<unsigned long long>(g_marked.load()), static_cast<unsigned long long>(g_refused.load()),
                  static_cast<unsigned long long>(g_gateFalls.load()), static_cast<unsigned long long>(g_busyCalls.load()));
}
} // namespace utpp::bodylengthsruntime

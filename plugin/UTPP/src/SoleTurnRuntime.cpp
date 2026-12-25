// Soles of the drawn body on the ground, on the pose thread (SoleTurnRuntime.hpp): no allocation, no logging, no waiting.
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include "SoleTurnRuntime.hpp"

#include "CommonUtil.hpp"
#include "FaultReport.hpp"
#include "FkHook.hpp"
#include "State.hpp"
#include "mm/GameIntegration.hpp"
#include "mm/GroundFeetRuntime.hpp"
#include "mm/TickAge.hpp"
#include "mm/VehicleTransition.hpp"

#include <cstdio>

namespace utpp::soleturnruntime
{
namespace
{
namespace st = mm::soleturn;

struct Table
{
    uint64_t rig = 0; // 0 = off
    uint32_t armed = 0; // counts the arms
    st::Bones bones;
    uint32_t pad = 0;
};
// One consistent table per read (a kinematics call on another thread may run while the arm path replaces it).
mm::integ::SeqlockBuffer<Table> g_table;

struct Shoes
{
    st::Shoe of[2];
};
mm::integ::SeqlockBuffer<Shoes> g_shoes; // the numbers of one shoe belong together
Shoes g_sent;                            // game thread: the last ones published
std::atomic<bool> g_on{true};
// Bit 0: there is something to do. The bits above count the changes: the pose thread takes bit 0 back only from the value it worked with.
std::atomic<uint32_t> g_work{0};
std::atomic<int64_t> g_touched{0}; // clock of the last change that came while the body was in view, 0 = it came at another time
std::atomic<int32_t> g_sentBody{-1}; // body of the last shoes, -1 = none were sent
bool Permitted(int64_t aNow) { return g_hot.perspectiveWrite.Allows(aNow, g_hot.perspectiveWriteMaxAge.load(std::memory_order_relaxed)); }
bool Mounted() { return mm::vehtrans::Wanted() && mm::vehtrans::g_mountTpp.load(std::memory_order_acquire); }
void Touch()
{
    const int64_t now = util::QpcTicks();
    g_touched.store(Permitted(now) || Mounted() ? now : 0, std::memory_order_relaxed);
    uint32_t w = g_work.load(std::memory_order_relaxed);
    while (!g_work.compare_exchange_weak(w, (((w >> 1) + 1u) << 1) | 1u, std::memory_order_acq_rel))
    {
    }
}

// The player's kinematics calls run one after another, on changing threads. A call that finds the state busy only leaves the pose alone.
struct State
{
    st::Memory memory;
    Shoes shoes;         // the last ones read
    int64_t last = 0;    // last call that was allowed to write
    int64_t mounted = 0; // last call on a vehicle
    int32_t body = -1;
    uint32_t armed = 0;
    bool idle = true;    // the calls stopped at the first load: nothing is known about the time since the last one
};
State g_state;
std::atomic_flag g_busy = ATOMIC_FLAG_INIT;
constexpr double kDismountSeconds = 0.25; // the camera's permission comes three frames after the vehicle's end: enough down to 15 fps

struct Status
{
    int32_t body = -1;
    float turn[2] = {}, pitch[2] = {}, ballCm[2] = {};
    uint32_t ground[2] = {};
};
mm::integ::SeqlockBuffer<Status> g_status;
std::atomic<uint64_t> g_written{0}, g_refused{0};

constexpr float kSeatReachCm = 3.0f; // in a seat the ground counts for a foot this near to it, the others are on the vehicle
st::Plane PlaneOf(const mm::groundfeet::rt::Underfoot::Foot& f, float aReachCm) { return {f.known, f.x, f.y, f.h, f.nx, f.ny, f.nz, aReachCm}; }

void StageLocked(uint8_t* aDesc, int64_t aNow, const Table& aTable, uint32_t aWork, Place aPlace)
{
    State& s = g_state;
    const int64_t second = util::QpcFrequency();
    // The permission of the bone length stage: the camera's, or the vehicle camera with the third-person body. On the way out the vehicle's
    // ends before the camera's comes: the call between them still belongs to the vehicle.
    const bool allowed = Permitted(aNow), mounted = Mounted();
    if (mounted)
        s.mounted = aNow;
    if (!allowed && !mounted && (s.mounted == 0 || double(aNow - s.mounted) > kDismountSeconds * double(second)))
        return;
    int32_t body = mm::integ::KnownBody();
    if (body < 0) // nothing drives the motion pose (the game's own animations): the shoes name the body
        body = g_sentBody.load(std::memory_order_relaxed);
    if (body != 0 && body != 1)
        return;

    double since = double(aNow - s.last) / double(second);
    if (s.idle)
    {
        s.memory = {};
        // Shoes that ask for a turn after a time without one: eased in when they came while the body was in view, else at once.
        const int64_t touched = g_touched.load(std::memory_order_relaxed);
        s.memory.started = touched != 0 && double(aNow - touched) / double(second) <= st::kNewViewSeconds;
        since = 0.0;
    }
    else if (s.armed != aTable.armed || s.body != body || !(since >= 0.0 && since <= st::kNewViewSeconds))
        s.memory.started = false; // what the feet held stays known: the buffer of the pose may come back once more
    s.idle = false;
    s.armed = aTable.armed;
    s.body = body;
    s.last = aNow;

    mm::groundfeet::rt::Underfoot under;
    st::Plane planes[2];
    const bool seat = mounted || !allowed;
    float place[7] = {};
    const bool seated = seat && aPlace && aPlace(place) &&
                        mm::groundfeet::rt::UnderfootInSeat(aNow, second, {place[0], place[1], place[2]}, {place[3], place[4], place[5], place[6]}, under);
    const bool fresh = seated || (mm::groundfeet::rt::g_underfoot.Read(under) && mm::TicksFresh(aNow, under.ticks, int64_t(st::kGroundMaxAgeSeconds * double(second))));
    for (int f = 0; f < 2 && fresh; ++f)
        planes[f] = PlaneOf(under.foot[f], seated ? kSeatReachCm : 0.0f);

    float* const records = *reinterpret_cast<float* const*>(aDesc + kDescBonesOff);
    const uint32_t count = *reinterpret_cast<const uint32_t*>(aDesc + kDescCountOff);
    const bool on = g_on.load(std::memory_order_relaxed);
    const bool read = g_shoes.Read(s.shoes);
    const st::Shoe shoe = on ? s.shoes.of[body] : st::Shoe{};
    const st::Result r = st::Apply(records, count, aTable.bones, body, shoe, fresh ? planes : nullptr, static_cast<float>(since), s.memory);
    g_written.fetch_add(r.written ? 1 : 0, std::memory_order_relaxed);
    g_refused.fetch_add(r.refused ? 1 : 0, std::memory_order_relaxed);
    if (seat && !r.refused && shoe.angle > 0.0f) // the ground under these feet is traced for the next frames
        mm::groundfeet::rt::PublishSeatFeet(r.ball[0], r.ball[1]);

    Status status;
    status.body = body;
    for (int f = 0; f < 2; ++f)
    {
        status.turn[f] = s.memory.turn[f];
        status.pitch[f] = r.reading[f].pitch;
        status.ballCm[f] = r.reading[f].ballCm;
        status.ground[f] = r.traced[f] ? 1u : 0u;
    }
    g_status.Publish(status);

    // Nothing left of the last turn and no shoes that ask for one: the next calls stop at the first load.
    const bool unread = !read && g_sentBody.load(std::memory_order_relaxed) >= 0; // sent, but written just now
    const bool asked = on && (unread || s.shoes.of[0].angle > 0.0f || s.shoes.of[1].angle > 0.0f);
    if (!asked && !r.refused && s.memory.angle.now == 0.0f)
        s.idle = g_work.compare_exchange_strong(aWork, aWork & ~1u, std::memory_order_acq_rel);
}

void StageUnguarded(uint8_t* aDesc, void* aRig, int64_t aNow, uint32_t aWork, Place aPlace)
{
    Table table;
    const uint64_t rig = reinterpret_cast<uint64_t>(aRig);
    if (!g_table.Read(table) || !table.rig || rig != table.rig || g_busy.test_and_set(std::memory_order_acquire))
        return;
    StageLocked(aDesc, aNow, table, aWork, aPlace);
    g_busy.clear(std::memory_order_release);
}
} // namespace

bool OnArmed(uint64_t aRig, std::span<const uint64_t> aNameHashes, std::span<const int16_t> aParents)
{
    static uint32_t armed = 0;
    Table table;
    table.armed = ++armed;
    table.bones = st::FindBones(aNameHashes, aParents);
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
        g_off.store(OffReason::NotArmed, std::memory_order_release);
}

Set SetShoe(int32_t aBody, const st::Shoe& aShoe)
{
    if ((aBody != 0 && aBody != 1) || !std::isfinite(aShoe.angle) || !std::isfinite(aShoe.flat) || !std::isfinite(aShoe.tipCm))
        return Set::Refused;
    g_sentBody.store(aBody, std::memory_order_relaxed);
    st::Shoe shoe;
    shoe.angle = std::clamp(aShoe.angle, 0.0f, st::kMaxAngleDeg);
    shoe.flat = std::clamp(aShoe.flat, shoe.angle, st::kMaxAngleDeg);
    shoe.tipCm = std::max(aShoe.tipCm, 0.0f);
    st::Shoe& last = g_sent.of[aBody];
    if (last.angle == shoe.angle && last.flat == shoe.flat && last.tipCm == shoe.tipCm)
        return Set::Same;
    last = shoe;
    g_shoes.Publish(g_sent);
    Touch();
    return Set::Changed;
}
st::Shoe ShoeOf(int32_t aBody)
{
    Shoes shoes;
    return (aBody == 0 || aBody == 1) && g_shoes.Read(shoes) ? shoes.of[aBody] : st::Shoe{};
}

bool SetOn(bool aOn)
{
    if (g_on.exchange(aOn, std::memory_order_acq_rel) == aOn)
        return false;
    Touch();
    return true;
}
bool On() { return g_on.load(std::memory_order_relaxed); }

__declspec(noinline) void Stage(void* aDesc, void* aRig, int64_t aNow, Place aPlace) noexcept
{
    const uint32_t work = g_work.load(std::memory_order_relaxed);
    if (!(work & 1u) || Off() != OffReason::None)
        return;
    bool faulted = false;
    faultreport::Enter(faultreport::Layer::SoleTurn);
    __try
    {
        StageUnguarded(static_cast<uint8_t*>(aDesc), aRig, aNow, work, aPlace);
    }
    __except (faultreport::Filter(GetExceptionInformation(), faultreport::Stage::FK, faultreport::g_soleTurnSlot))
    {
        faulted = true; // nothing but the flag (BodyShapeRuntime.cpp Draw)
    }
    if (faulted)
    {
        g_off.store(OffReason::Exception, std::memory_order_release); // only this stage ends, for this session
        faultreport::Finish(); // outside the handler block: a stack overflow gets its guard page back
    }
}

void Describe(char* aOut, size_t aSize)
{
    if (!aOut || !aSize)
        return;
    Status s;
    g_status.Read(s);
    const st::Shoe woman = ShoeOf(0), man = ShoeOf(1);
    std::snprintf(aOut, aSize, "on=%d angle=%.2f/%.2f flat=%.2f/%.2f tip=%.2f/%.2f body=%d stage=%s turn=%.1f/%.1f pitch=%.1f/%.1f ball=%.2f/%.2f ground=%u/%u written=%llu refused=%llu",
                  On() ? 1 : 0, woman.angle, man.angle, woman.flat, man.flat, woman.tipCm, man.tipCm, s.body, kStageNames[static_cast<uint32_t>(Off())], s.turn[0], s.turn[1], s.pitch[0], s.pitch[1],
                  s.ballCm[0], s.ballCm[1], s.ground[0], s.ground[1], static_cast<unsigned long long>(g_written.load(std::memory_order_relaxed)),
                  static_cast<unsigned long long>(g_refused.load(std::memory_order_relaxed)));
}
} // namespace utpp::soleturnruntime

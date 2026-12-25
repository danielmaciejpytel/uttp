// Body shape on the pose thread (BodyShapeRuntime.hpp): atomics and one table read, no lock, no allocation, no logging.
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include "BodyShapeRuntime.hpp"

#include "BodyHelperRuntime.hpp"
#include "FaultReport.hpp"
#include "FkHook.hpp"
#include "State.hpp"

#include <cstdio>

namespace utpp::bodyshaperuntime
{
namespace
{
struct Table
{
    uint64_t rig = 0; // 0 = off
    bsh::Plan plan;
};
static_assert(sizeof(Table) % 4 == 0);
// One consistent table per read (a kinematics call on another thread may run while the arm path replaces it).
mm::integ::SeqlockBuffer<Table> g_table;
// Of the last arm, for the log (game thread).
bsh::RigStatus g_status = bsh::RigStatus::Off;
int32_t g_held = 0, g_detail = -1;
std::atomic<bool> g_failed{false};

void DrawUnguarded(uint8_t* aDesc, void* aRig, int64_t aNow, float& aRoot, bool& aWritten)
{
    State state;
    Table table; // about 0.8 kB
    if (!g_state.Read(state) || !g_table.Read(table))
        return;
    const uint64_t rig = reinterpret_cast<uint64_t>(aRig);
    uint8_t* const bones = *reinterpret_cast<uint8_t* const*>(aDesc + kDescBonesOff);
    const uint32_t count = *reinterpret_cast<const uint32_t*>(aDesc + kDescCountOff);
    if (!table.rig || rig != table.rig)
    {
        g_refused.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    const bsh::Result result = bsh::Apply(reinterpret_cast<float*>(bones), count, table.plan, state.factors, state.body);
    if (result == bsh::Result::Neutral)
        return;
    if (result != bsh::Result::Written)
    {
        g_refused.fetch_add(1, std::memory_order_relaxed);
        return;
    }
    aRoot = state.root;
    aWritten = true;
    g_written.fetch_add(1, std::memory_order_relaxed);
    // The shadow skeleton was set before this stage: once more, so the shadow has the same body.
    faultreport::Enter(faultreport::Layer::ShadowCopy);
    shadowcopy::Apply(bones, count, rig);
    faultreport::Enter(faultreport::Layer::BodyShape);
    bodyhelperruntime::NoteAfterShape(aDesc, bones, count, rig, aNow);
}
} // namespace

bsh::RigStatus OnArmed(uint64_t aRig, std::span<const uint64_t> aNames, std::span<const int16_t> aParents)
{
    Table table;
    table.plan = bsh::Resolve(aNames, aParents);
    g_status = table.plan.status;
    g_held = table.plan.held;
    g_detail = table.plan.detail;
    const bool ready = aRig != 0 && g_status == bsh::RigStatus::Ready;
    table.rig = ready ? aRig : 0;
    g_table.Publish(table);
    g_usable.store(ready && !g_failed.load(std::memory_order_acquire), std::memory_order_release);
    return g_status;
}

void OnDisarmed()
{
    g_usable.store(false, std::memory_order_release);
    g_active.store(false, std::memory_order_release);
    g_table.Publish(Table{});
    g_status = bsh::RigStatus::Off;
    g_held = 0;
    g_detail = -1;
}

int Describe(char* aOut, size_t aSize)
{
    const char* at = g_detail < 0                                    ? "-"
                     : g_detail < bsh::kSegments                     ? bsh::kCore[g_detail].name
                     : g_detail < bsh::kSegments + bsh::kHelpers     ? bsh::HelperName(g_detail - bsh::kSegments)
                                                                     : "?";
    return std::snprintf(aOut, aSize, "status=%s bones=%d helpers=%d held=%d at=%s%s", bsh::kRigStatusNames[static_cast<uint32_t>(g_status)],
                         g_status == bsh::RigStatus::Ready ? int(bsh::kSegments) : 0, g_status == bsh::RigStatus::Ready ? bsh::kHelpers : 0,
                         g_held, at, Failed() ? " (off after an exception)" : "");
}

bool Failed()
{
    return g_failed.load(std::memory_order_acquire);
}

__declspec(noinline) bool Draw(uint8_t* aDesc, void* aRig, int64_t aNow, float& aRoot)
{
    bool written = false, faulted = false;
    faultreport::Enter(faultreport::Layer::BodyShape);
    __try
    {
        DrawUnguarded(aDesc, aRig, aNow, aRoot, written);
    }
    __except (faultreport::Filter(GetExceptionInformation(), faultreport::Stage::FK, faultreport::g_bodyShapeSlot))
    {
        // Nothing but the flag: with a release store as the first statement here the compiler put the start of the handler at a wrong
        // address and none of it ran (tests/EarlyPoseFrameTest.cpp faults this stage).
        faulted = true;
    }
    if (faulted)
    {
        // Only this stage ends; the next step of the game thread takes the body length back as well.
        g_failed.store(true, std::memory_order_release);
        g_usable.store(false, std::memory_order_release);
        g_active.store(false, std::memory_order_release);
        faultreport::Finish(); // outside the handler block: a stack overflow gets its guard page back
        return false;
    }
    return written;
}
} // namespace utpp::bodyshaperuntime

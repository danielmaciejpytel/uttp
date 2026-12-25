// UTPP record of the first exception that switched the pose stages off (the fault latch of State.hpp), printed once from the game thread.
// The exception filter only reads the exception record and writes atomics and thread locals: no calls into Windows, no formatting, no
// locks, so it also works on an exhausted stack. After the handler block the faulting thread restores its guard page when the
// exception was a stack overflow and then publishes the record; the game thread resolves the module and writes one log line.
#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#include <malloc.h>

#include <atomic>
#include <cstdint>
#include <cstdio>

#include "mm/CoreWriteRecord.hpp"

namespace utpp::faultreport
{
enum class Stage : uint32_t { FK, Mapping };

// The part of the pose pipeline a thread entered last. Marked with a plain thread-local store; read only by the exception filter.
enum class Layer : uint32_t
{
    Entry,
    Identify,
    BodyTrace,
    ZeroWindow,
    NeckGuard,
    SlideMirror,
    RigLength,
    VaultTorso,
    VaultShoulder,
    VehicleTransition,
    FkGate,
    BodyHeight,
    EarlyEvaluate,
    PoseGate,
    ReloadPrepare,
    MeleeGuard,
    Blend,
    MeleePose,
    AimOffset,
    MeleeBase,
    MeleeAim,
    HeadLook,
    GunBash,
    ReloadContacts,
    ReloadTrace,
    ShadowCopy,
    TestRotation,
    BodyShape,
    BodyLengths,
    SoleTurn,
    Count
};
inline constexpr const char* kLayerNames[] = {
    "entry", "identify", "body trace", "zero-weight window", "neck guard", "slide mirror", "rig length", "vault torso",
    "vault shoulder", "vehicle transition", "pose gate (FK)", "body height", "early evaluate", "pose gate", "reload prepare",
    "melee guard", "blend", "melee pose", "aim offset", "melee base", "melee aim", "head look", "gun bash", "reload contacts",
    "reload trace", "shadow copy", "test rotation", "body shape",
    "body lengths", "sole turn"};
static_assert(sizeof(kLayerNames) / sizeof(kLayerNames[0]) == static_cast<size_t>(Layer::Count));

struct Snapshot
{
    uint32_t code = 0;
    uint64_t address = 0;      // faulting instruction
    uint32_t accessKind = 0;   // access violation / in-page error: 0 read, 1 write, 8 execute
    uint64_t accessTarget = 0; // access violation / in-page error: data address
    bool hasAccess = false;
    Stage stage = Stage::FK;
    Layer layer = Layer::Entry;
    uint32_t writers = 0;      // mm::corewrite record of the thread at the fault
    bool stackRestored = false; // stack overflow only: the guard page was restored
    uint32_t further = 0;      // exceptions recorded after the first one, up to the print
};

enum : uint32_t { kEmpty, kClaimed, kReady, kPrinted };

struct Slot
{
    std::atomic<uint32_t> state{kEmpty};
    std::atomic<uint32_t> further{0};
    Snapshot data; // written by the claiming thread before kReady, read by the printer after it
};

inline Slot g_slot;
// The late stages of the body fail on their own: everything else goes on.
inline Slot g_bodyShapeSlot, g_bodyLengthsSlot, g_soleTurnSlot;
inline thread_local Layer t_layer = Layer::Entry;
inline thread_local uint32_t t_code = 0;
inline thread_local Slot* t_claimed = nullptr;

inline void Enter(Layer aLayer) noexcept { t_layer = aLayer; }

// Exception filter: __except (faultreport::Filter(GetExceptionInformation(), stage)). Always handles the exception.
inline int Filter(const EXCEPTION_POINTERS* aInfo, Stage aStage, Slot& aSlot = g_slot) noexcept
{
    const EXCEPTION_RECORD& record = *aInfo->ExceptionRecord;
    t_code = static_cast<uint32_t>(record.ExceptionCode);
    t_claimed = nullptr;
    uint32_t expected = kEmpty;
    if (!aSlot.state.compare_exchange_strong(expected, kClaimed, std::memory_order_acq_rel))
    {
        aSlot.further.fetch_add(1, std::memory_order_relaxed);
        return EXCEPTION_EXECUTE_HANDLER;
    }
    Snapshot& d = aSlot.data;
    d.code = t_code;
    d.address = reinterpret_cast<uint64_t>(record.ExceptionAddress);
    d.hasAccess = (record.ExceptionCode == static_cast<DWORD>(EXCEPTION_ACCESS_VIOLATION) ||
                   record.ExceptionCode == static_cast<DWORD>(EXCEPTION_IN_PAGE_ERROR)) &&
                  record.NumberParameters >= 2;
    if (d.hasAccess)
    {
        d.accessKind = static_cast<uint32_t>(record.ExceptionInformation[0]);
        d.accessTarget = static_cast<uint64_t>(record.ExceptionInformation[1]);
    }
    d.stage = aStage;
    d.layer = t_layer;
    d.writers = mm::corewrite::Current();
    t_claimed = &aSlot;
    return EXCEPTION_EXECUTE_HANDLER;
}

// On the faulting thread, AFTER the __except block (the stack is unwound there; not allowed in a filter). Restores the guard page of a
// stack overflow, so that a later overflow of this thread is an exception again, and publishes the record if this thread owns it.
inline bool Finish() noexcept
{
    bool restored = false;
    if (t_code == static_cast<uint32_t>(EXCEPTION_STACK_OVERFLOW))
        restored = _resetstkoflw() != 0;
    if (Slot* slot = t_claimed)
    {
        slot->data.stackRestored = restored;
        slot->state.store(kReady, std::memory_order_release);
        t_claimed = nullptr;
    }
    t_code = 0;
    return restored;
}

// True exactly once per published record.
inline bool Take(Snapshot& aOut, Slot& aSlot = g_slot) noexcept
{
    uint32_t expected = kReady;
    if (aSlot.state.load(std::memory_order_acquire) != kReady ||
        !aSlot.state.compare_exchange_strong(expected, kPrinted, std::memory_order_acq_rel))
        return false;
    aOut = aSlot.data;
    aOut.further = aSlot.further.load(std::memory_order_relaxed);
    return true;
}

struct Module
{
    char name[128] = {}; // file name only, never a path
    uint64_t base = 0;   // 0 = the address is in no loaded module
};

// Print time only.
inline Module ResolveModule(uint64_t aAddress)
{
    Module out;
    HMODULE module = nullptr;
    if (!aAddress || !GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                                         reinterpret_cast<LPCWSTR>(aAddress), &module) || !module)
        return out;
    wchar_t path[1024];
    const DWORD n = GetModuleFileNameW(module, path, 1024);
    if (!n || n >= 1024)
        return out;
    const wchar_t* file = path;
    for (const wchar_t* p = path; *p; ++p)
        if (*p == L'\\' || *p == L'/')
            file = p + 1;
    if (!WideCharToMultiByte(CP_UTF8, 0, file, -1, out.name, static_cast<int>(sizeof(out.name)), nullptr, nullptr))
        return Module{};
    out.base = reinterpret_cast<uint64_t>(module);
    return out;
}

// aOff: what the exception switched off.
inline void Format(const Snapshot& aFault, const Module& aModule, char* aOut, size_t aSize, const char* aOff = "pose stages are")
{
    char where[192];
    if (aModule.base && aFault.address >= aModule.base)
        std::snprintf(where, sizeof(where), "%s+0x%llX", aModule.name,
                      static_cast<unsigned long long>(aFault.address - aModule.base));
    else
        std::snprintf(where, sizeof(where), "an address outside the loaded modules (0x%llX)",
                      static_cast<unsigned long long>(aFault.address));
    char access[64] = "";
    if (aFault.hasAccess)
        std::snprintf(access, sizeof(access), " (%s of 0x%llX)",
                      aFault.accessKind == 0 ? "read" : (aFault.accessKind == 1 ? "write" : "execute"),
                      static_cast<unsigned long long>(aFault.accessTarget));
    const char* overflow = "";
    if (aFault.code == static_cast<uint32_t>(EXCEPTION_STACK_OVERFLOW))
        overflow = aFault.stackRestored ? "; stack overflow, guard page restored"
                                        : "; stack overflow, guard page NOT restored (the next overflow of that thread ends the game)";
    char writers[96] = "";
    size_t used = 0;
    for (uint32_t w = 0; w < mm::corewrite::kWriterCount; ++w)
        if (aFault.writers & (1u << w))
        {
            const int n = std::snprintf(writers + used, sizeof(writers) - used, "%s%s", used ? "," : "", mm::corewrite::kWriterNames[w]);
            if (n > 0 && used + static_cast<size_t>(n) < sizeof(writers))
                used += static_cast<size_t>(n);
        }
    const size_t layer = static_cast<size_t>(aFault.layer);
    std::snprintf(aOut, aSize,
                  "UTPP fault: %s off for this session after exception 0x%08X%s at %s; stage=%s layer=%u (%s) "
                  "writers=%s further=%u%s",
                  aOff, aFault.code, access, where, aFault.stage == Stage::FK ? "FK" : "mapping", static_cast<unsigned>(layer),
                  layer < static_cast<size_t>(Layer::Count) ? kLayerNames[layer] : "?", used ? writers : "none", aFault.further,
                  overflow);
}

// Game thread: one relaxed-cost check while nothing is pending; passes the line to aSink once per published record.
template<typename Sink>
bool PrintPending(Sink&& aSink, Slot& aSlot = g_slot, const char* aOff = "pose stages are")
{
    Snapshot fault;
    if (!Take(fault, aSlot))
        return false;
    char line[640];
    Format(fault, ResolveModule(fault.address), line, sizeof(line), aOff);
    aSink(static_cast<const char*>(line));
    return true;
}
} // namespace utpp::faultreport

#pragma once
// RED4ext.SDK looks game addresses up by hash at first use and ends the game process when the running game does not list a
// hash. Before the plugin uses the SDK it therefore looks up, without that consequence, every hash that SDK code compiled into
// its DLLs can ask for. With one missing the plugin does not start at all (nothing registered, nothing hooked).
//
// The list belongs to the SDK revision the plugin is built with. tools/testing/check_sdk_hashes_in_dll.py compares it with
// the built DLLs (ctest utpp_sdk_hashes_listed): a hash found in a DLL that is not listed here fails that test.

#include <cstdint>

#include "GameBuild.hpp"

namespace utpp::sdkpreflight
{
struct Entry
{
    uint32_t hash;
    const char* name;
};

inline constexpr Entry kHashes[] = {
    {0xD6550B7Du, "CBaseFunction_ctor"},
    {0xE1321AEBu, "CBaseFunction_ExecuteNative"},
    {0xE1F920D6u, "CBaseFunction_ExecuteScripted"},
    {0x5A7D28A9u, "CBaseFunction_MemberHandlers"},
    {0xF4D5130Cu, "CBaseFunction_RegisteredHandlerCount"},
    {0x39532858u, "CBaseFunction_StaticHandlers"},
    {0x5A800F1Du, "CClass_CreateInstance"},
    {0x8F031512u, "CClass_GetProperty"},
    {0x97F209D6u, "CGameEngine"},
    {0xD8D00C4Eu, "CGlobalFunction_vtbl"},
    {0x00A00C9Bu, "CNamePool_AddCstr"},
    {0x68DF07DCu, "CNamePool_Get"},
    {0x4A610F64u, "CRTTISystem_Get"},
    {0x349A0EE1u, "CStack_vtbl"},
    {0xC81F0AABu, "CString_ctor_str"},
    {0x5405072Cu, "CString_dtor"},
    {0x7AA013D2u, "DynArray_Realloc"},
    {0xBA0C115Du, "Handle_ctor"},
    {0x50E00F6Du, "IOContext_Flags"},
    {0x3B921EDDu, "JobInternalHandle_PoolStorage"},
    {0x2F12131Au, "Memory_BigSizeAllocator_Free"},
    {0x3EEA17F9u, "Memory_PoolStorage_ReportOOM"},
    {0xA525152Fu, "Memory_SlabAllocator_Free"},
    {0x29601732u, "Memory_TLSFAllocator_Free"},
    {0x1B530DECu, "Memory_Vault"},
    {0x902A14E0u, "Memory_Vault_Alloc"},
    {0x516917DDu, "Memory_Vault_AllocAligned"},
    {0x770A17ACu, "Memory_Vault_Realloc"},
    {0x56961AA9u, "Memory_Vault_ReallocAligned"},
    {0x19EC1367u, "Memory_Vault_Unk1"},
    {0x783C1034u, "ResourceLoader"},
    {0x8CF73CC3u, "ResourceLoader_IssueLoadingRequest"},
    {0xE4551DBEu, "ResourceToken_DestructUnk38"},
};

// Values of the SDK's hash list that the plugin's own anchors use as well (src/input/NativeInputCore.hpp). The plugin looks
// them up itself, without the SDK, and a missing one only switches that part off, so they are not required at start. They
// are listed for the DLL check only: the SDK facilities behind these two names (class member functions created through the
// SDK) must stay unused, otherwise the entry belongs in kHashes.
inline constexpr Entry kOwnAnchors[] = {
    {0x602D29F3u, "CClassFunction_ctor"},
    {0xD9550C55u, "CClassStaticFunction_vtbl"},
};

// Name of the first listed hash that the lookup does not know, nullptr when every one is known.
template<typename Resolve>
const char* FirstMissing(Resolve&& aResolve)
{
    for (const Entry& e : kHashes)
        if (!aResolve(e.hash))
            return e.name;
    return nullptr;
}

#ifdef _WIN32
// The running game: nullptr when RED4ext's address table lists every hash; "address table" when RED4ext offers no lookup.
inline const char* FirstMissingInGame()
{
    if (!gamebuild::ResolverPresent())
        return "address table";
    return FirstMissing([](uint32_t aHash) { return gamebuild::ResolveHash(aHash); });
}
#endif

// ---- what the SDK relies on when it registers a native -------------------------------------------------------------------
// The SDK builds the function object of a native itself: it writes the game's vtable for global functions, takes the next
// index from the game's counter (the first index is 255) and stores the handler in the game's table of static handlers at
// that index. The game finds the handler again through virtual slot 3 of the object, which returns the index kept at +0xF0.
// A listed hash says the object exists; the two checks below say it still has that shape and that the table has room.
inline constexpr uint32_t kHashGlobalFunctionVtbl = 0xD8D00C4Eu;
inline constexpr uint32_t kHashStaticHandlers = 0x39532858u;
inline constexpr uint32_t kHashMemberHandlers = 0x5A7D28A9u;
inline constexpr uint32_t kHashHandlerCount = 0xF4D5130Cu;
inline constexpr uint8_t kGetRegIndex[] = {0x8B, 0x81, 0xF0, 0x00, 0x00, 0x00, 0xC3}; // mov eax,[rcx+0xF0]; ret
inline constexpr uint32_t kFirstStaticIndex = 255;
inline constexpr uint32_t kKnownCapacity = 0x8000; // entries of the static handler table in the builds the plugin was checked against
inline constexpr uint32_t kNativesMargin = 1024;   // more than the plugin registers

// nullptr when virtual slot 3 of the game's vtable for global functions is the index getter the SDK assumes.
inline const char* VtableProblem(const gamebuild::Env& aEnv)
{
    if (!aEnv.resolve)
        return "the address table is not available";
    const uintptr_t vtbl = aEnv.resolve(kHashGlobalFunctionVtbl);
    uintptr_t slot3 = 0;
    if (!vtbl || !gamebuild::Read(aEnv, vtbl + 3 * sizeof(uintptr_t), &slot3, sizeof(slot3)))
        return "the vtable of native functions cannot be read";
    if (!gamebuild::Match(aEnv, slot3, gamebuild::Exact(kGetRegIndex)))
        return "the vtable of native functions has another shape";
    return nullptr;
}

// Room in the game's table of static handlers for aAdd more natives. The table of member handlers follows the static one in
// the builds the plugin was checked against; where it does, the distance gives the capacity, otherwise the known one is used.
struct Room
{
    bool ok = false;
    uint32_t count = 0;    // handlers registered so far (the game's counter)
    uint32_t capacity = 0; // entries of the table
    const char* why = nullptr;
};

inline Room HandlerRoom(const gamebuild::Env& aEnv, uint32_t aAdd = kNativesMargin)
{
    Room r;
    if (!aEnv.resolve)
    {
        r.why = "the address table is not available";
        return r;
    }
    const uintptr_t statics = aEnv.resolve(kHashStaticHandlers);
    const uintptr_t members = aEnv.resolve(kHashMemberHandlers);
    const uintptr_t counter = aEnv.resolve(kHashHandlerCount);
    if (!gamebuild::InImage(aEnv, statics) || !gamebuild::InImage(aEnv, members) ||
        !gamebuild::Read(aEnv, counter, &r.count, sizeof(r.count)))
    {
        r.why = "the handler tables of native functions cannot be read";
        return r;
    }
    const uint64_t span = members > statics ? members - statics : 0;
    r.capacity = (span >= uint64_t(kKnownCapacity) * 8 && span <= 0x4000000u) ? static_cast<uint32_t>(span / 8) : kKnownCapacity;
    if (uint64_t(kFirstStaticIndex) + r.count + aAdd > r.capacity)
    {
        r.why = "the handler table of native functions has no room left";
        return r;
    }
    r.ok = true;
    return r;
}
} // namespace utpp::sdkpreflight

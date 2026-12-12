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
} // namespace utpp::sdkpreflight

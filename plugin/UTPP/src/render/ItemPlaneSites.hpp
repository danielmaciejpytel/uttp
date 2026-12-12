#pragma once
// The places of the game that the item render plane module (ItemPlane.cpp) hooks, per code layout (src/GameBuild.hpp).
// Data and checks only: no SDK header, no call into the game. tests/ItemPlaneSiteTest.cpp runs Check on copies of the executables.
//
// What the module needs from the game: every write of the rendering plane (int32 at component + 0x138) that comes from an
// animation parameter, and the outside writes.
//   layout 2.50  one plane setter function (component, plane), called from the broadcast map, the two entAnimParamsEvent handlers
//                and the event step. Hooked: the setter, the broadcast, and the two handlers. The handlers are optional, as before.
//   layout 2.51  the setter is gone, its body is inlined into those four functions. Hooked: the store instruction of the plane in
//                the skinned handler, the morph handler and the plane map (a hook in the middle of a function, see
//                ItemPlaneThunk.asm), and the entry of the event step. Everything is required.
//
// What the expected bytes pin on 2.51:
//   the head of each function     which function it is (the anchor names it, the bytes prove it)
//   the window of each function   the inlined setter: load of the old plane (+0x138), the sentinel 4 resolved through vtable
//                                 slot +0x278, the store, the compare, vtable slot +0x280 when the value changed
//   the store instruction         the instruction that is replaced by the hook. Its first byte is the only place the code
//                                 branches to inside the window, and it holds no RIP-relative operand.
// In the skinned handler and the morph handler the window bytes are the same; the function entry tells them apart.

#include <cstdint>
#include <cstdio>
#include <string>

#include "../GameBuild.hpp"

namespace utpp::itemplanesites
{
using gamebuild::Anchor;
using gamebuild::Bytes;
using gamebuild::Env;
using gamebuild::kLayouts;
using gamebuild::Layout;
using gamebuild::Selected;
using gamebuild::Site;

// ---- anchors (hash, rva 2.50, rva 2.51; rva 0 = not a separate function in that layout)
inline constexpr Anchor kFnBroadcast{0x7496153Fu, {0x53C978, 0x183D780}};      // animation parameter broadcast (hooked on 2.50)
inline constexpr Anchor kFnSetPlane{0x240F17D9u, {0x208E78, 0}};               // plane setter (hooked on 2.50, inlined on 2.51)
inline constexpr Anchor kFnSkinnedHandler{0x11DD1B09u, {0x20A240, 0x173B380}}; // skinned mesh entAnimParamsEvent handler
inline constexpr Anchor kFnMorphHandler{0x6F391F76u, {0x209000, 0x17DDB50}};   // morph target mesh entAnimParamsEvent handler
inline constexpr Anchor kFnPlaneMap{0xF303260Bu, {0xB67788, 0x1745D70}};       // float parameter -> plane map (used on 2.51 only)
inline constexpr Anchor kFnEventStep{0x004C1E59u, {0xD48250, 0x180A150}};      // applies a deferred plane to one component (2.51 only)

// ---- 2.51: windows (distance from the function entry) and the store inside each of them
inline constexpr Site kSiteSkinnedWindow{kFnSkinnedHandler, {0, 0x8C}};
inline constexpr Site kSiteMorphWindow{kFnMorphHandler, {0, 0x8C}};
inline constexpr Site kSiteMapWindow{kFnPlaneMap, {0, 0x171}};
inline constexpr Site kSiteEventStepWindow{kFnEventStep, {0, 0x18}};
inline constexpr uint32_t kStoreInWindow = 0x17; // the store instruction of the skinned, morph and map windows

// ---- layout 2.50 (exactly the bytes the module compared before)
// mov [rsp+18h],rbx; mov [rsp+20h],rsi; push rbp,rdi,r12,r14,r15; mov rbp,rsp; sub rsp,70h; cmp dword [rcx+284h],0
inline constexpr uint8_t kBroadcastHead250[] = {0x48, 0x89, 0x5C, 0x24, 0x18, 0x48, 0x89, 0x74, 0x24, 0x20, 0x55,
                                                0x57, 0x41, 0x54, 0x41, 0x56, 0x41, 0x57, 0x48, 0x8B, 0xEC, 0x48,
                                                0x83, 0xEC, 0x70, 0x83, 0xB9, 0x84, 0x02, 0x00, 0x00, 0x00};
// mov [rsp+8],rbx; mov [rsp+10h],rsi; push rdi; sub rsp,20h; mov esi,[rcx+138h]; mov edi,edx; mov rbx,rcx; cmp esi,4; je +1Fh
inline constexpr uint8_t kSetPlaneHead250[] = {0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x74, 0x24, 0x10, 0x57,
                                               0x48, 0x83, 0xEC, 0x20, 0x8B, 0xB1, 0x38, 0x01, 0x00, 0x00, 0x8B,
                                               0xFA, 0x48, 0x8B, 0xD9, 0x83, 0xFE, 0x04, 0x74, 0x1F};
// mov [rsp+10h],rbx; push rdi; sub rsp,20h; mov rdi,rdx; lea r8,[rsp+30h]; mov rdx,[rcx+238h | 2E8h]
inline constexpr uint8_t kSkinnedHandlerHead250[] = {0x48, 0x89, 0x5C, 0x24, 0x10, 0x57, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0xFA,
                                                     0x4C, 0x8D, 0x44, 0x24, 0x30, 0x48, 0x8B, 0x91, 0x38, 0x02, 0x00, 0x00};
inline constexpr uint8_t kMorphHandlerHead250[] = {0x48, 0x89, 0x5C, 0x24, 0x10, 0x57, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0xFA,
                                                   0x4C, 0x8D, 0x44, 0x24, 0x30, 0x48, 0x8B, 0x91, 0xE8, 0x02, 0x00, 0x00};

// ---- layout 2.51
// mov [rsp+18h],rbx; push rbp,rsi,rdi; sub rsp,20h; mov rax,[rcx+238h | 2E8h]; lea r8,[rsp+40h]; mov rbp,rdx; mov [rsp+48h],rax
inline constexpr uint8_t kSkinnedHandlerHead251[] = {0x48, 0x89, 0x5C, 0x24, 0x18, 0x55, 0x56, 0x57, 0x48, 0x83, 0xEC,
                                                     0x20, 0x48, 0x8B, 0x81, 0x38, 0x02, 0x00, 0x00, 0x4C, 0x8D, 0x44,
                                                     0x24, 0x40, 0x48, 0x8B, 0xEA, 0x48, 0x89, 0x44, 0x24, 0x48};
inline constexpr uint8_t kMorphHandlerHead251[] = {0x48, 0x89, 0x5C, 0x24, 0x18, 0x55, 0x56, 0x57, 0x48, 0x83, 0xEC,
                                                   0x20, 0x48, 0x8B, 0x81, 0xE8, 0x02, 0x00, 0x00, 0x4C, 0x8D, 0x44,
                                                   0x24, 0x40, 0x48, 0x8B, 0xEA, 0x48, 0x89, 0x44, 0x24, 0x48};
// push rbx,rbp,rdi; sub rsp,50h; mov rbx,[rdx]; mov rbp,rcx; mov eax,[rdx+0Ch]; lea rdi,[rax+rax*2]; shl rdi,4; add rdi,rbx;
// cmp rbx,rdi
inline constexpr uint8_t kPlaneMapHead251[] = {0x40, 0x53, 0x55, 0x57, 0x48, 0x83, 0xEC, 0x50, 0x48, 0x8B, 0x1A,
                                               0x48, 0x8B, 0xE9, 0x8B, 0x42, 0x0C, 0x48, 0x8D, 0x3C, 0x40, 0x48,
                                               0xC1, 0xE7, 0x04, 0x48, 0x03, 0xFB, 0x48, 0x3B, 0xDF};
// push rbx; sub rsp,20h; mov rax,[rdx+48h]; mov rbx,rcx; test rax,rax; je +6; cmp rax,[rcx+40h]; jne +5Ch;
// mov [rsp+30h],rsi; mov esi,[rcx+138h]
inline constexpr uint8_t kEventStepHead251[] = {0x40, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0x42, 0x48, 0x48, 0x8B,
                                                0xD9, 0x48, 0x85, 0xC0, 0x74, 0x06, 0x48, 0x3B, 0x41, 0x40, 0x75, 0x5C,
                                                0x48, 0x89, 0x74, 0x24, 0x30, 0x8B, 0xB1, 0x38, 0x01, 0x00, 0x00};

// skinned handler and morph handler, from the load of the old plane to the call of vtable slot +0x280:
//   mov eax,[rdi+138h]; cmp eax,4; jne store; mov rax,[rdi]; mov rcx,rdi; call [rax+278h];
//   store: mov [rdi+138h],esi; cmp eax,esi; je end; mov rax,[rdi]; mov rcx,rdi; call [rax+280h]
inline constexpr uint8_t kHandlerWindow251[] = {0x8B, 0x87, 0x38, 0x01, 0x00, 0x00, 0x83, 0xF8, 0x04, 0x75, 0x0C, 0x48,
                                                0x8B, 0x07, 0x48, 0x8B, 0xCF, 0xFF, 0x90, 0x78, 0x02, 0x00, 0x00, 0x89,
                                                0xB7, 0x38, 0x01, 0x00, 0x00, 0x3B, 0xC6, 0x74, 0x0C, 0x48, 0x8B, 0x07,
                                                0x48, 0x8B, 0xCF, 0xFF, 0x90, 0x80, 0x02, 0x00, 0x00};
// plane map: the same with rsi (component) and r14d (plane)
inline constexpr uint8_t kPlaneMapWindow251[] = {0x8B, 0x86, 0x38, 0x01, 0x00, 0x00, 0x83, 0xF8, 0x04, 0x75, 0x0C, 0x48,
                                                 0x8B, 0x06, 0x48, 0x8B, 0xCE, 0xFF, 0x90, 0x78, 0x02, 0x00, 0x00, 0x44,
                                                 0x89, 0xB6, 0x38, 0x01, 0x00, 0x00, 0x41, 0x3B, 0xC6, 0x74, 0x0C, 0x48,
                                                 0x8B, 0x06, 0x48, 0x8B, 0xCE, 0xFF, 0x90, 0x80, 0x02, 0x00, 0x00};
// event step, from the save of rsi to the return: both sentinel branches, the store of edi, the compare, the tail jump to slot +0x280
inline constexpr uint8_t kEventStepWindow251[] = {
    0x48, 0x89, 0x74, 0x24, 0x30, 0x8B, 0xB1, 0x38, 0x01, 0x00, 0x00, 0x48, 0x89, 0x7C, 0x24, 0x38, 0x8B, 0x7A, 0x40, 0x83,
    0xFE, 0x04, 0x75, 0x0B, 0x48, 0x8B, 0x01, 0xFF, 0x90, 0x78, 0x02, 0x00, 0x00, 0x8B, 0xF0, 0x89, 0xBB, 0x38, 0x01, 0x00,
    0x00, 0x83, 0xFF, 0x04, 0x75, 0x0E, 0x48, 0x8B, 0x03, 0x48, 0x8B, 0xCB, 0xFF, 0x90, 0x78, 0x02, 0x00, 0x00, 0x8B, 0xF8,
    0x3B, 0xF7, 0x48, 0x8B, 0x7C, 0x24, 0x38, 0x48, 0x8B, 0x74, 0x24, 0x30, 0x74, 0x12, 0x48, 0x8B, 0x03, 0x48, 0x8B, 0xCB,
    0x48, 0x83, 0xC4, 0x20, 0x5B, 0x48, 0xFF, 0xA0, 0x80, 0x02, 0x00, 0x00, 0x48, 0x83, 0xC4, 0x20, 0x5B, 0xC3};

// the instruction that the hook replaces
inline constexpr uint8_t kStoreRdiEsi251[] = {0x89, 0xB7, 0x38, 0x01, 0x00, 0x00};       // mov [rdi+138h],esi
inline constexpr uint8_t kStoreRsiR14d251[] = {0x44, 0x89, 0xB6, 0x38, 0x01, 0x00, 0x00}; // mov [rsi+138h],r14d

inline constexpr Bytes kBroadcastHead = gamebuild::Exact(kBroadcastHead250);   // 2.50
inline constexpr Bytes kSetPlaneHead = gamebuild::Exact(kSetPlaneHead250);     // 2.50
inline constexpr Bytes kSkinnedHandlerHead[kLayouts] = {gamebuild::Exact(kSkinnedHandlerHead250),
                                                        gamebuild::Exact(kSkinnedHandlerHead251)};
inline constexpr Bytes kMorphHandlerHead[kLayouts] = {gamebuild::Exact(kMorphHandlerHead250),
                                                      gamebuild::Exact(kMorphHandlerHead251)};
inline constexpr Bytes kPlaneMapHead = gamebuild::Exact(kPlaneMapHead251);     // 2.51
inline constexpr Bytes kEventStepHead = gamebuild::Exact(kEventStepHead251);   // 2.51
inline constexpr Bytes kHandlerWindow = gamebuild::Exact(kHandlerWindow251);   // 2.51
inline constexpr Bytes kPlaneMapWindow = gamebuild::Exact(kPlaneMapWindow251); // 2.51
inline constexpr Bytes kEventStepWindow = gamebuild::Exact(kEventStepWindow251); // 2.51
inline constexpr Bytes kStoreRdiEsi = gamebuild::Exact(kStoreRdiEsi251);       // 2.51
inline constexpr Bytes kStoreRsiR14d = gamebuild::Exact(kStoreRsiR14d251);     // 2.51

struct Addresses
{
    // 2.50: detour targets. broadcast and setPlane are required; a handler that does not match is left unhooked (0) and
    // handlerWhy says why (the module keeps working with the broadcast-depth gate for it).
    uintptr_t broadcast = 0;
    uintptr_t setPlane = 0;
    uintptr_t skinnedHandler = 0;
    uintptr_t morphHandler = 0;
    std::string handlerWhy;
    // 2.51: the event step (entry hook) and the three stores that get a hook in the middle of the function. All required.
    uintptr_t eventStep = 0;
    uintptr_t skinnedStore = 0;
    uintptr_t morphStore = 0;
    uintptr_t mapStore = 0;
};

namespace detail
{
inline std::string Mismatch(const Env& aEnv, const char* aWhat, uintptr_t aAddr, const std::string& aFound)
{
    char buf[40];
    std::snprintf(buf, sizeof(buf), " @0x%X mismatch [", gamebuild::Rva(aEnv, aAddr));
    return std::string(aWhat) + buf + aFound + "]";
}

inline std::string Unlisted(const char* aWhat)
{
    return std::string(aWhat) + ": not in the game's address table";
}

// The function the anchor names, with its head bytes; 0 and aWhy set when it cannot be established.
inline uintptr_t Function(const Env& aEnv, Selected aSel, const Anchor& aAnchor, const Bytes& aHead, const char* aWhat,
                          std::string& aWhy)
{
    const uintptr_t addr = gamebuild::AnchorAddr(aEnv, aSel, aAnchor);
    if (!addr)
    {
        aWhy = Unlisted(aWhat);
        return 0;
    }
    std::string found;
    if (!gamebuild::Match(aEnv, addr, aHead, &found))
    {
        aWhy = Mismatch(aEnv, (std::string(aWhat) + " prologue").c_str(), addr, found);
        return 0;
    }
    return addr;
}

// A window of an inlined setter and, inside it, the store instruction to be hooked. Returns the store address, 0 when it fails.
inline uintptr_t Store(const Env& aEnv, Selected aSel, const Site& aWindowSite, const Bytes& aWindow, const Bytes& aStore,
                       const char* aWhat, std::string& aWhy)
{
    const uintptr_t window = gamebuild::SiteAddr(aEnv, aSel, aWindowSite);
    if (!window)
    {
        aWhy = Unlisted(aWhat);
        return 0;
    }
    std::string found;
    if (!gamebuild::Match(aEnv, window, aWindow, &found))
    {
        aWhy = Mismatch(aEnv, (std::string(aWhat) + " plane write").c_str(), window, found);
        return 0;
    }
    const uintptr_t store = window + kStoreInWindow;
    if (!gamebuild::Match(aEnv, store, aStore, &found))
    {
        aWhy = Mismatch(aEnv, (std::string(aWhat) + " plane store").c_str(), store, found);
        return 0;
    }
    return store;
}
} // namespace detail

// Layout 2.50: the prologues of the broadcast and of the setter (required), of the two handlers (each optional).
inline bool Check250(const Env& aEnv, Selected aSel, Addresses& aOut, std::string& aWhy)
{
    const size_t i = gamebuild::Index(Layout::L250);
    aOut.broadcast = detail::Function(aEnv, aSel, kFnBroadcast, kBroadcastHead, "broadcast", aWhy);
    if (!aOut.broadcast)
        return false;
    aOut.setPlane = detail::Function(aEnv, aSel, kFnSetPlane, kSetPlaneHead, "plane setter", aWhy);
    if (!aOut.setPlane)
        return false;
    std::string why;
    aOut.skinnedHandler = detail::Function(aEnv, aSel, kFnSkinnedHandler, kSkinnedHandlerHead[i], "skinned handler", why);
    if (!aOut.skinnedHandler)
        aOut.handlerWhy = why;
    why.clear();
    aOut.morphHandler = detail::Function(aEnv, aSel, kFnMorphHandler, kMorphHandlerHead[i], "morph handler", why);
    if (!aOut.morphHandler)
        aOut.handlerWhy += (aOut.handlerWhy.empty() ? "" : "; ") + why;
    return true;
}

// Layout 2.51: four functions and three stores; any difference refuses the whole module.
inline bool Check251(const Env& aEnv, Selected aSel, Addresses& aOut, std::string& aWhy)
{
    const size_t i = gamebuild::Index(Layout::L251);
    if (!detail::Function(aEnv, aSel, kFnSkinnedHandler, kSkinnedHandlerHead[i], "skinned handler", aWhy) ||
        !detail::Function(aEnv, aSel, kFnMorphHandler, kMorphHandlerHead[i], "morph handler", aWhy) ||
        !detail::Function(aEnv, aSel, kFnPlaneMap, kPlaneMapHead, "plane map", aWhy))
        return false;
    aOut.eventStep = detail::Function(aEnv, aSel, kFnEventStep, kEventStepHead, "event step", aWhy);
    if (!aOut.eventStep)
        return false;
    std::string found;
    const uintptr_t stepWindow = gamebuild::SiteAddr(aEnv, aSel, kSiteEventStepWindow);
    if (!stepWindow || !gamebuild::Match(aEnv, stepWindow, kEventStepWindow, &found))
    {
        aWhy = stepWindow ? detail::Mismatch(aEnv, "event step plane write", stepWindow, found) : detail::Unlisted("event step");
        return false;
    }
    aOut.skinnedStore = detail::Store(aEnv, aSel, kSiteSkinnedWindow, kHandlerWindow, kStoreRdiEsi, "skinned handler", aWhy);
    if (!aOut.skinnedStore)
        return false;
    aOut.morphStore = detail::Store(aEnv, aSel, kSiteMorphWindow, kHandlerWindow, kStoreRdiEsi, "morph handler", aWhy);
    if (!aOut.morphStore)
        return false;
    aOut.mapStore = detail::Store(aEnv, aSel, kSiteMapWindow, kPlaneMapWindow, kStoreRsiR14d, "plane map", aWhy);
    return aOut.mapStore != 0;
}

// True when the places of the selected layout hold the expected code (2.50: the broadcast and the setter; 2.51: all of them).
// aWhy receives the first difference. aOut is empty when the result is false.
inline bool Check(const Env& aEnv, Selected aSel, Addresses& aOut, std::string& aWhy)
{
    aOut = {};
    if (!aSel)
    {
        aWhy = "no code layout selected";
        return false;
    }
    const bool ok = aSel.layout == Layout::L250 ? Check250(aEnv, aSel, aOut, aWhy) : Check251(aEnv, aSel, aOut, aWhy);
    if (!ok)
        aOut = {};
    return ok;
}
} // namespace utpp::itemplanesites

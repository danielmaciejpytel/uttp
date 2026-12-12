// UTPP vehicle exit guard of the player's TPP representation: the code places of the game per code layout (GameBuild.hpp), the
// check of them and the pure gating logic (no SDK, no game calls, no Windows API beyond GameBuild.hpp; offline tests in
// tests/TppRepGuardTest.cpp run the same Check on copies of the executables). Evidence and the hook: TppRepGuard.cpp.
#pragma once

#include <cstdint>
#include <cstdio>
#include <string>

#include "../GameBuild.hpp"

namespace utpp::tpprepguard
{
using gamebuild::Anchor;
using gamebuild::Bytes;
using gamebuild::Env;
using gamebuild::Layout;
using gamebuild::kLayouts;
using gamebuild::Selected;
using gamebuild::Site;

// ---- what the places are ------------------------------------------------------------------------------------------------
// The sync (this = vehicle camera component): byte +0x130 = wanted, +0x131 = applied, [this+0x60] = the entity that receives the
// event. If wanted != applied and the "defer" check does not defer, it sends Activate (wanted != 0) or Deactivate (wanted == 0:
// a call of the Deactivate factory, the event is queued on the entity) and then stores applied = wanted.
//   2.50: the defer check is a function of the game (called with rcx = this), the wanted == 0 branch jumps to a block outside
//         the function's main part, the sync stores applied = wanted in its own tail.
//   2.51: the defer check is inline code (kPhotoModeSystemOff / kPhotoModeSlotOff below), the wanted == 0 branch is a block of
//         the same function, applied = wanted is stored in a tail shared with the Activate path, followed by the epilogue.
inline constexpr uint32_t kSyncWantedOff = 0x130;
inline constexpr uint32_t kSyncAppliedOff = 0x131;
// The defer check: p = [this+0x150]; no p -> not deferred; else deferred = virtual slot at p's vtable + 0x1D8 (p). Both offsets
// are pinned by kDeferInline251 (bytes 3..6 and 17..20); the mod evaluates the check itself on 2.51 only.
inline constexpr uint32_t kPhotoModeSystemOff = 0x150;
inline constexpr uint32_t kPhotoModeSlotOff = 0x1D8;

// ---- anchors (hash = id in the game's address table, rva per layout; 0 = no separate object in that layout) ----------------
inline constexpr Anchor kFnSync{0xA6FE160Cu, {0xC32D84, 0x26A51C0}};          // hooked
inline constexpr Anchor kFnDefer{0xDCC5123Bu, {0x193A240, 0}};                // 2.50 only: the game's defer check
inline constexpr Anchor kFnDeactFactory{0x3B7F2B6Cu, {0x2BACF50, 0x26972E0}}; // new DeactivateTPPRepresentationEvent
// 2.50: the wanted == 0 block (a part of the sync's function that the address table does not list). It is reached through the
// branch of the sync; on a reference build the branch must lead to this known address.
inline constexpr Anchor kBlock250{0, {0x2542308, 0}};
// 2.51: callees of the wanted == 0 block (queue the event on the entity, release handles). The block is skipped by the guard;
// the calls are checked so that a different block cannot pass.
inline constexpr Anchor kFnBlockLock{0xF1C20CB2u, {0, 0x379B980}};
inline constexpr Anchor kFnBlockPush{0xCC4624D3u, {0, 0x541FF0}};
inline constexpr Anchor kFnBlockRelease{0x493B21EEu, {0, 0x288DE0}};

// ---- sites: distance from the sync (0 = the place does not exist in that layout) ---------------------------------------------
inline constexpr Site kSiteDefer{kFnSync, {0x33, 0x28}};       // 2.50: call of the defer check; 2.51: the inline check
inline constexpr Site kSiteDeactBranch{kFnSync, {0x40, 0x45}};  // cmp wanted,0 ... je -> the wanted == 0 block
inline constexpr Site kSiteBlockA{kFnSync, {0, 0x131}};         // 2.51: the wanted == 0 block, first part
inline constexpr Site kSiteBlockB{kFnSync, {0, 0x18B}};         // 2.51: ... second part
inline constexpr Site kSiteTail{kFnSync, {0, 0x1B4}};           // 2.51: applied = wanted
inline constexpr Site kSiteEpilogue{kFnSync, {0, 0x1D9}};       // 2.51: restore registers, return
// instruction offsets inside the pinned bytes
inline constexpr uint32_t kSyncJcc251 = 34;                     // je epilogue (wanted == applied), in kSyncHead251
inline constexpr uint32_t kDeferJcc251 = 23;                    // jne epilogue (deferred), in kDeferInline251
inline constexpr uint32_t kDeactJcc[kLayouts] = {10, 35};       // je -> block, in kDeactBranch
inline constexpr uint32_t kFactoryCall[kLayouts] = {0, 4};      // call of the factory, from the start of the block
inline constexpr uint32_t kBlockLockCall251 = 0x55;             // in block A
inline constexpr uint32_t kBlockPushCall251 = 0x0B;             // in block B
inline constexpr uint32_t kBlockReleaseCallA251 = 0x1B;         // in block B
inline constexpr uint32_t kBlockReleaseCallB251 = 0x24;         // in block B

// ---- expected bytes, layout 2.50 -----------------------------------------------------------------------------------------
// mov [rsp+8],rbx; mov [rsp+10h],rdi; push rbp; mov rbp,rsp; sub rsp,40h; mov al,[rcx+131h]; mov rbx,rcx; cmp [rcx+130h],al;
// jne +10h (rel8 pinned: it leads to the defer call site, 0x33 from the start)
inline constexpr uint8_t kSyncHead250[] = {0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x7C, 0x24, 0x10, 0x55, 0x48,
                                           0x8B, 0xEC, 0x48, 0x83, 0xEC, 0x40, 0x8A, 0x81, 0x31, 0x01, 0x00, 0x00,
                                           0x48, 0x8B, 0xD9, 0x38, 0x81, 0x30, 0x01, 0x00, 0x00, 0x75, 0x10};
// call rel32 -> kFnDefer
inline constexpr uint8_t kDeferCall250[] = {0xE8, 0x00, 0x00, 0x00, 0x00};
inline constexpr uint8_t kDeferCall250Mask[] = {0xFF, 0x00, 0x00, 0x00, 0x00};
// push rbx; sub rsp,20h; mov rcx,[rcx+150h]
inline constexpr uint8_t kDeferHead250[] = {0x40, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x8B, 0x89, 0x50, 0x01, 0x00, 0x00};
// mov rdi,[rbx+60h]; cmp [rbx+130h],al (al = 0); je rel32 -> the wanted == 0 block
inline constexpr uint8_t kDeactBranch250[] = {0x48, 0x8B, 0x7B, 0x60, 0x38, 0x83, 0x30, 0x01, 0x00, 0x00, 0x0F, 0x84,
                                              0x00, 0x00, 0x00, 0x00};
inline constexpr uint8_t kDeactBranch250Mask[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
                                                  0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
// call rel32 -> kFnDeactFactory (the event is queued on [this+0x60] right after)
inline constexpr uint8_t kBlockCall250[] = {0xE8, 0x00, 0x00, 0x00, 0x00};
inline constexpr uint8_t kBlockCall250Mask[] = {0xFF, 0x00, 0x00, 0x00, 0x00};

// ---- expected bytes, layout 2.51 -----------------------------------------------------------------------------------------
// mov [rsp+20h],rsi; push rbp; lea rbp,[rsp-57h]; sub rsp,0C0h; movzx eax,[rcx+131h]; mov rsi,rcx; cmp [rcx+130h],al;
// je rel32 -> epilogue
inline constexpr uint8_t kSyncHead251[] = {
    0x48, 0x89, 0x74, 0x24, 0x20, 0x55, 0x48, 0x8D, 0x6C, 0x24, 0xA9, 0x48, 0x81, 0xEC, 0xC0, 0x00,
    0x00, 0x00, 0x0F, 0xB6, 0x81, 0x31, 0x01, 0x00, 0x00, 0x48, 0x8B, 0xF1, 0x38, 0x81, 0x30, 0x01,
    0x00, 0x00, 0x0F, 0x84, 0xB1, 0x01, 0x00, 0x00};
inline constexpr uint8_t kSyncHead251Mask[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
// mov rcx,[rcx+150h]; test rcx,rcx; je +11h; mov rax,[rcx]; call [rax+1D8h]; test al,al; jne rel32 -> epilogue;
// cmp byte [rsi+130h],0
inline constexpr uint8_t kDeferInline251[] = {
    0x48, 0x8B, 0x89, 0x50, 0x01, 0x00, 0x00, 0x48, 0x85, 0xC9, 0x74, 0x11, 0x48, 0x8B, 0x01, 0xFF,
    0x90, 0xD8, 0x01, 0x00, 0x00, 0x84, 0xC0, 0x0F, 0x85, 0x94, 0x01, 0x00, 0x00, 0x80, 0xBE, 0x30,
    0x01, 0x00, 0x00, 0x00};
inline constexpr uint8_t kDeferInline251Mask[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF};
// cmp byte [rsi+130h],0; frame saves of rbx, rdi, r14; mov rdi,[rsi+60h]; je rel32 -> the wanted == 0 block
inline constexpr uint8_t kDeactBranch251[] = {
    0x80, 0xBE, 0x30, 0x01, 0x00, 0x00, 0x00, 0x48, 0x89, 0x9C, 0x24, 0xD0, 0x00, 0x00, 0x00, 0x48,
    0x89, 0xBC, 0x24, 0xD8, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x7E, 0x60, 0x4C, 0x89, 0xB4, 0x24, 0xE0,
    0x00, 0x00, 0x00, 0x0F, 0x84, 0xC3, 0x00, 0x00, 0x00};
inline constexpr uint8_t kDeactBranch251Mask[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
// The wanted == 0 block, everything the game runs for a deactivation from the branch to the return: build the event (call of
// the factory), queue it on the entity (call lock, call push, xchg), release the handles (two calls), applied = wanted, restore
// registers, return. Pinned completely: the guard replaces all of it by "applied = wanted".
inline constexpr uint8_t kBlockA251[] = {
    0x48, 0x8D, 0x4D, 0xF7, 0xE8, 0xE6, 0x1F, 0xFF, 0xFF, 0x48, 0x8D, 0x4D, 0xC7, 0x0F, 0x57, 0xC0,
    0xF3, 0x0F, 0x7F, 0x45, 0xC7, 0x48, 0x3B, 0xC1, 0x74, 0x57, 0x48, 0x8B, 0x48, 0x08, 0x45, 0x33,
    0xF6, 0x48, 0x89, 0x4D, 0xCF, 0x48, 0x8B, 0x08, 0x4C, 0x89, 0x70, 0x08, 0x48, 0x89, 0x4D, 0xC7,
    0x4C, 0x89, 0x30, 0x48, 0x85, 0xC9, 0x74, 0x39, 0x48, 0x8B, 0x7F, 0x50, 0x48, 0x85, 0xFF, 0x74,
    0x30, 0x0F, 0xB6, 0x87, 0x56, 0x01, 0x00, 0x00, 0x2C, 0x06, 0x3C, 0x01, 0x76, 0x23, 0x48, 0x8D,
    0x8F, 0x33, 0x01, 0x00, 0x00, 0xE8, 0x35, 0x66, 0x0F, 0x01};
inline constexpr uint8_t kBlockA251Mask[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
inline constexpr uint8_t kBlockB251[] = {
    0x48, 0x8D, 0x55, 0xC7, 0x48, 0x8D, 0x8F, 0xD8, 0x00, 0x00, 0x00, 0xE8, 0x95, 0xCC, 0xE9, 0xFD,
    0x44, 0x86, 0xB7, 0x33, 0x01, 0x00, 0x00, 0x48, 0x8D, 0x4D, 0xC7, 0xE8, 0x75, 0x3A, 0xBE, 0xFD,
    0x48, 0x8D, 0x4D, 0xF7, 0xE8, 0x6C, 0x3A, 0xBE, 0xFD};
inline constexpr uint8_t kBlockB251Mask[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
// movzx eax,[rsi+130h]; restore r14, rdi, rbx; mov [rsi+131h],al
inline constexpr uint8_t kTail251[] = {
    0x0F, 0xB6, 0x86, 0x30, 0x01, 0x00, 0x00, 0x4C, 0x8B, 0xB4, 0x24, 0xE0, 0x00, 0x00, 0x00, 0x48,
    0x8B, 0xBC, 0x24, 0xD8, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x9C, 0x24, 0xD0, 0x00, 0x00, 0x00, 0x88,
    0x86, 0x31, 0x01, 0x00, 0x00};
// mov rsi,[rsp+0E8h]; add rsp,0C0h; pop rbp; ret
inline constexpr uint8_t kEpilogue251[] = {0x48, 0x8B, 0xB4, 0x24, 0xE8, 0x00, 0x00, 0x00, 0x48,
                                           0x81, 0xC4, 0xC0, 0x00, 0x00, 0x00, 0x5D, 0xC3};

inline constexpr Bytes kSyncHead[kLayouts] = {gamebuild::Exact(kSyncHead250), gamebuild::Masked(kSyncHead251, kSyncHead251Mask)};
inline constexpr Bytes kDeferSite[kLayouts] = {gamebuild::Masked(kDeferCall250, kDeferCall250Mask),
                                               gamebuild::Masked(kDeferInline251, kDeferInline251Mask)};
inline constexpr Bytes kDeferHead = gamebuild::Exact(kDeferHead250); // 2.50: the game's defer check
inline constexpr Bytes kDeactBranch[kLayouts] = {gamebuild::Masked(kDeactBranch250, kDeactBranch250Mask),
                                                 gamebuild::Masked(kDeactBranch251, kDeactBranch251Mask)};
inline constexpr Bytes kBlock[kLayouts] = {gamebuild::Masked(kBlockCall250, kBlockCall250Mask), gamebuild::Masked(kBlockA251, kBlockA251Mask)};
inline constexpr Bytes kBlockB = gamebuild::Masked(kBlockB251, kBlockB251Mask); // 2.51
inline constexpr Bytes kTail = gamebuild::Exact(kTail251);                     // 2.51
inline constexpr Bytes kEpilogue = gamebuild::Exact(kEpilogue251);             // 2.51

// ---- offline test only: the event that the factory builds names the class that TPPRepresentationComponent handles ----------
// factory -> event constructor (2.50: a call; 2.51: inlined) -> vtable -> slot 0 = GetType -> class slot; the registration of
// the class names it gameDeactivateTPPRepresentationEvent and stores it in that slot.
inline constexpr Anchor kFnDeactVtable{0x902710EAu, {0x3649C50, 0x4780E10}};
inline constexpr Anchor kFnDeactGetType{0xE7141E31u, {0x1952B80, 0x1F79350}};
inline constexpr Anchor kSlotDeactClass{0x5E191C70u, {0x3BC64D8, 0x4FCC5E8}};
inline constexpr Anchor kFnDeactRegistration{0x82B916E4u, {0x1710084, 0x1F79360}}; // 2.50: a jmp to the registration
inline constexpr Anchor kFnDeactCtor250{0x84B12051u, {0x2178B70, 0}};
inline constexpr uint32_t kFactoryCtorCall250 = 0x4D;   // from the factory: call kFnDeactCtor250
inline constexpr uint32_t kCtorVtableLea250 = 0x11;     // from the constructor: lea rcx,[vtable]
inline constexpr uint32_t kFactoryVtableLea251 = 0x4C;  // from the factory: lea rax,[vtable]
inline constexpr uint32_t kRegistrationNameLea[kLayouts] = {0x57, 0x86};  // from kFnDeactRegistration: lea reg,[name]
inline constexpr uint8_t kRegistrationNameModrm[kLayouts] = {0x15, 0x0D}; // rdx / rcx
inline constexpr uint32_t kRegistrationSlotStore[kLayouts] = {0xA8, 0xFB}; // from kFnDeactRegistration: mov [slot],reg
inline constexpr uint8_t kRegistrationSlotModrm[kLayouts] = {0x3D, 0x35};  // rdi / rsi

// ---- the check -----------------------------------------------------------------------------------------------------------
struct Addresses
{
    uintptr_t sync = 0;       // hook target
    uintptr_t defer = 0;      // 2.50: the game's defer check (called by the detour); 0 on 2.51 (the mod evaluates it)
    uintptr_t factory = 0;    // the Deactivate factory (checked, never called)
    uintptr_t block = 0;      // start of the wanted == 0 block (checked, never changed)
    uintptr_t epilogue = 0;   // 2.51: the sync's return sequence (0 on 2.50)
};

namespace detail
{
inline bool Fail(std::string& aWhy, const std::string& aText)
{
    aWhy = aText;
    return false;
}

inline std::string Found(const std::string& aWhat, const std::string& aBytes)
{
    return aWhat + ": found [" + aBytes + "]";
}

inline std::string Target(const Env& aEnv, const std::string& aWhat, uintptr_t aTarget)
{
    char buf[32];
    std::snprintf(buf, sizeof(buf), "0x%X", gamebuild::Rva(aEnv, aTarget));
    return aWhat + " leads to " + buf + ", not to the expected place";
}

inline bool Check250(const Env& aEnv, Selected aSel, Addresses& aOut, std::string& aWhy)
{
    std::string found;
    const uintptr_t defer = gamebuild::AnchorAddr(aEnv, aSel, kFnDefer);
    if (!defer)
        return Fail(aWhy, "defer check: not in the game's address table");
    const uintptr_t deferCall = gamebuild::SiteAddr(aEnv, aSel, kSiteDefer);
    if (!deferCall || !gamebuild::Match(aEnv, deferCall, kDeferSite[0], &found))
        return Fail(aWhy, Found("defer call", found));
    if (gamebuild::CallTarget(aEnv, deferCall) != defer)
        return Fail(aWhy, Target(aEnv, "defer call", gamebuild::CallTarget(aEnv, deferCall)));
    if (!gamebuild::Match(aEnv, defer, kDeferHead, &found))
        return Fail(aWhy, Found("defer check prologue", found));
    const uintptr_t branch = gamebuild::SiteAddr(aEnv, aSel, kSiteDeactBranch);
    if (!branch || !gamebuild::Match(aEnv, branch, kDeactBranch[0], &found))
        return Fail(aWhy, Found("deactivation branch", found));
    const uintptr_t block = gamebuild::JccTarget(aEnv, branch + kDeactJcc[0]);
    if (!block)
        return Fail(aWhy, "deactivation branch does not jump to a place of the image");
    // the block is not listed in the address table: a reference build must lead to the known address, any other build is
    // accepted by the bytes found there
    if (aSel.exact && block != gamebuild::AnchorAddr(aEnv, aSel, kBlock250))
        return Fail(aWhy, Target(aEnv, "deactivation branch", block));
    if (!gamebuild::Match(aEnv, block, kBlock[0], &found))
        return Fail(aWhy, Found("deactivation block", found));
    if (gamebuild::CallTarget(aEnv, block + kFactoryCall[0]) != aOut.factory)
        return Fail(aWhy, Target(aEnv, "deactivation block call", gamebuild::CallTarget(aEnv, block + kFactoryCall[0])));
    aOut.defer = defer;
    aOut.block = block;
    return true;
}

inline bool Check251(const Env& aEnv, Selected aSel, Addresses& aOut, std::string& aWhy)
{
    std::string found;
    const uintptr_t epilogue = gamebuild::SiteAddr(aEnv, aSel, kSiteEpilogue);
    if (!epilogue || !gamebuild::Match(aEnv, epilogue, kEpilogue, &found))
        return Fail(aWhy, Found("epilogue", found));
    if (gamebuild::JccTarget(aEnv, aOut.sync + kSyncJcc251) != epilogue)
        return Fail(aWhy, Target(aEnv, "sync: the jump taken when wanted equals applied", gamebuild::JccTarget(aEnv, aOut.sync + kSyncJcc251)));
    const uintptr_t defer = gamebuild::SiteAddr(aEnv, aSel, kSiteDefer);
    if (!defer || !gamebuild::Match(aEnv, defer, kDeferSite[1], &found))
        return Fail(aWhy, Found("inline defer check", found));
    if (gamebuild::JccTarget(aEnv, defer + kDeferJcc251) != epilogue)
        return Fail(aWhy, Target(aEnv, "inline defer check: the jump taken when deferred", gamebuild::JccTarget(aEnv, defer + kDeferJcc251)));
    const uintptr_t branch = gamebuild::SiteAddr(aEnv, aSel, kSiteDeactBranch);
    if (!branch || !gamebuild::Match(aEnv, branch, kDeactBranch[1], &found))
        return Fail(aWhy, Found("deactivation branch", found));
    const uintptr_t block = gamebuild::SiteAddr(aEnv, aSel, kSiteBlockA);
    if (!block || gamebuild::JccTarget(aEnv, branch + kDeactJcc[1]) != block)
        return Fail(aWhy, Target(aEnv, "deactivation branch", gamebuild::JccTarget(aEnv, branch + kDeactJcc[1])));
    if (!gamebuild::Match(aEnv, block, kBlock[1], &found))
        return Fail(aWhy, Found("deactivation block", found));
    const uintptr_t blockB = gamebuild::SiteAddr(aEnv, aSel, kSiteBlockB);
    if (!blockB || !gamebuild::Match(aEnv, blockB, kBlockB, &found))
        return Fail(aWhy, Found("deactivation block, second part", found));
    const uintptr_t tail = gamebuild::SiteAddr(aEnv, aSel, kSiteTail);
    if (!tail || !gamebuild::Match(aEnv, tail, kTail, &found))
        return Fail(aWhy, Found("applied = wanted tail", found));
    // every call of the block goes where it must
    if (gamebuild::CallTarget(aEnv, block + kFactoryCall[1]) != aOut.factory)
        return Fail(aWhy, Target(aEnv, "deactivation block call", gamebuild::CallTarget(aEnv, block + kFactoryCall[1])));
    struct Call
    {
        uintptr_t at;
        const Anchor& callee;
        const char* what;
    };
    const Call calls[] = {{block + kBlockLockCall251, kFnBlockLock, "deactivation block lock call"},
                          {blockB + kBlockPushCall251, kFnBlockPush, "deactivation block queue call"},
                          {blockB + kBlockReleaseCallA251, kFnBlockRelease, "deactivation block release call"},
                          {blockB + kBlockReleaseCallB251, kFnBlockRelease, "deactivation block second release call"}};
    for (const Call& c : calls)
    {
        const uintptr_t expected = gamebuild::AnchorAddr(aEnv, aSel, c.callee);
        if (!expected)
            return Fail(aWhy, std::string(c.what) + ": callee not in the game's address table");
        if (gamebuild::CallTarget(aEnv, c.at) != expected)
            return Fail(aWhy, Target(aEnv, c.what, gamebuild::CallTarget(aEnv, c.at)));
    }
    aOut.block = block;
    aOut.epilogue = epilogue;
    return true;
}
} // namespace detail

// True when the places of the selected layout lie where the layout says and hold the expected code. aWhy receives the first
// difference. aOut is filled only on success.
inline bool Check(const Env& aEnv, Selected aSel, Addresses& aOut, std::string& aWhy)
{
    aOut = {};
    if (!aSel)
    {
        aWhy = "no code layout selected";
        return false;
    }
    const size_t i = gamebuild::Index(aSel.layout);
    std::string found;
    Addresses a;
    a.sync = gamebuild::AnchorAddr(aEnv, aSel, kFnSync);
    if (!a.sync)
        return detail::Fail(aWhy, "vehicle camera sync: not in the game's address table");
    if (!gamebuild::Match(aEnv, a.sync, kSyncHead[i], &found))
        return detail::Fail(aWhy, detail::Found("sync prologue", found));
    a.factory = gamebuild::AnchorAddr(aEnv, aSel, kFnDeactFactory);
    if (!a.factory)
        return detail::Fail(aWhy, "Deactivate factory: not in the game's address table");
    const bool ok = aSel.layout == Layout::L250 ? detail::Check250(aEnv, aSel, a, aWhy) : detail::Check251(aEnv, aSel, a, aWhy);
    if (!ok)
        return false;
    aOut = a;
    return true;
}

// The defer check as the 2.51 sync runs it inline (the sync tests the result with `test al,al`): p = [this+0x150]; no p -> not
// deferred; else the virtual at p's vtable + 0x1D8 is called with rcx = p. The caller runs it under a guard against faults.
inline bool DeferInline(const void* aThis)
{
    const void* const object = *reinterpret_cast<const void* const*>(static_cast<const uint8_t*>(aThis) + kPhotoModeSystemOff);
    if (!object)
        return false;
    using Slot_t = uint8_t(__fastcall*)(const void*);
    const void* const* const table = *reinterpret_cast<const void* const* const*>(object);
    return reinterpret_cast<Slot_t>(table[kPhotoModeSlotOff / sizeof(void*)])(object) != 0;
}

// ---- gating (pure) -------------------------------------------------------------------------------------------------------
// One exit window: opened by Set(true), closed by Set(false). It is active for at most kMaxWindowMs after it opened;
// calling Set(true) again while it is open does not extend it, and after that cap only Set(false) re-arms it, so a caller
// that stops (or keeps saying "on") cannot leave the guard on.
inline constexpr uint64_t kMaxWindowMs = 3000;

struct Gate
{
    bool open = false;
    uint64_t openedAtMs = 0;
};

// Returns true when this call opened a new window.
inline bool GateSet(Gate& aGate, bool aOn, uint64_t aNowMs)
{
    if (!aOn)
    {
        aGate.open = false;
        return false;
    }
    // an expired window that was never closed (CET reload, script error) must not block the next exit
    if (aGate.open && aNowMs >= aGate.openedAtMs && aNowMs - aGate.openedAtMs < kMaxWindowMs)
        return false;
    aGate.open = true;
    aGate.openedAtMs = aNowMs;
    return true;
}

inline bool GateActive(bool aOpen, uint64_t aOpenedAtMs, uint64_t aNowMs)
{
    return aOpen && aNowMs >= aOpenedAtMs && aNowMs - aOpenedAtMs < kMaxWindowMs;
}

inline bool GateActive(const Gate& aGate, uint64_t aNowMs)
{
    return GateActive(aGate.open, aGate.openedAtMs, aNowMs);
}

enum class Decision : uint8_t
{
    Pass,          // run the game's sync unchanged
    SkipDeactivate // do what the sync does minus the event: applied = wanted (0), no DeactivateTPPRepresentationEvent
};

// aWanted / aApplied: the component bytes (+0x130 / +0x131). aDefer: the vanilla "not now" check (only consulted by the
// caller when this returns SkipDeactivate for aDefer = false; with aDefer = true the game itself changes nothing).
inline Decision Decide(bool aGateActive, uint8_t aWanted, uint8_t aApplied, bool aDefer)
{
    if (!aGateActive || aWanted == aApplied || aWanted != 0 || aDefer)
        return Decision::Pass;
    return Decision::SkipDeactivate;
}
} // namespace utpp::tpprepguard

#pragma once
// The ragdoll pose slot probe's place in the game, per code layout (GameBuild.hpp): the per-index body of the animation job
// that updates ragdolls. Data and checks only (no SDK, no game calls); tests/RagdollSiteTest.cpp runs them on copies of the
// executables.
//
// What the expected bytes pin (the plugin's detour relies on it):
//   body(ctx, index)   rcx = job context (its first qword is the animation system), edx = job index. The detour forwards the
//                      two further argument registers unchanged; the body ignores them.
// The prologue of each layout is a run of whole instructions that contains no relative field, so it is compared exactly. In
// layout 2.51 the first 14 bytes are five whole instructions (3 + 4 + 1 + 2 + 4) that the hooking interface relocates; the body
// must be entered by a jump from the trampoline because its first instruction copies the stack pointer.
//
// The structure offsets the detour and the probe read (component table, pose slot table, slot stride, overlay gate byte,
// owner entity and its id) are the same in both layouts.

#include <cstdint>
#include <string>

#include "../GameBuild.hpp"

namespace utpp::ragdollsites
{
using gamebuild::Anchor;
using gamebuild::Bytes;
using gamebuild::Env;
using gamebuild::kLayouts;
using gamebuild::Layout;
using gamebuild::Selected;

inline constexpr Anchor kFnUpdateRagdolls{0x30C9166Fu, {0x286EDC, 0x189C120}}; // hooked job body

// ---- layout 2.50
// mov rax,rsp; mov [rax+18h],r8; push rbp,rbx,rsi,rdi,r12,r13,r14,r15; lea rbp,[rax-5Fh]
inline constexpr uint8_t kPrologue250[] = {0x48, 0x8B, 0xC4, 0x4C, 0x89, 0x40, 0x18, 0x55, 0x53, 0x56, 0x57, 0x41,
                                           0x54, 0x41, 0x55, 0x41, 0x56, 0x41, 0x57, 0x48, 0x8D, 0x68, 0xA1};

// ---- layout 2.51
// mov rax,rsp; mov [rax+18h],r8; push rbp; push r15; lea rbp,[rax-38h]; sub rsp,128h
inline constexpr uint8_t kPrologue251[] = {0x48, 0x8B, 0xC4, 0x4C, 0x89, 0x40, 0x18, 0x55, 0x41, 0x57, 0x48,
                                           0x8D, 0x68, 0xC8, 0x48, 0x81, 0xEC, 0x28, 0x01, 0x00, 0x00};

inline constexpr Bytes kPrologue[kLayouts] = {gamebuild::Exact(kPrologue250), gamebuild::Exact(kPrologue251)};

struct Addresses
{
    uintptr_t updateRagdolls = 0; // hook target
};

// True when the job body is where the layout says and starts with the expected code. aWhy receives the first difference.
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
    const uintptr_t body = gamebuild::AnchorAddr(aEnv, aSel, kFnUpdateRagdolls);
    if (!body)
    {
        aWhy = "update-ragdolls job body: not in the game's address table";
        return false;
    }
    if (!gamebuild::Match(aEnv, body, kPrologue[i], &found))
    {
        aWhy = "update-ragdolls job body prologue: found [" + found + "]";
        return false;
    }
    aOut.updateRagdolls = body;
    return true;
}

// Number of bone names of a rig whose name array is a DynArray (entries, capacity at +8, size at +0xC). Layout 2.50: the value
// at +8, as before. Layout 2.51: the size at +0xC when it is non-zero and not above the capacity, otherwise the value at +8.
inline uint32_t RigNameCount(Layout aLayout, uint32_t aAt8, uint32_t aAtC)
{
    if (aLayout == Layout::L251 && aAtC > 0 && aAtC <= aAt8)
        return aAtC;
    return aAt8;
}
} // namespace utpp::ragdollsites

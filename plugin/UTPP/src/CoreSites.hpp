#pragma once
// The pose pipeline places of the game, per code layout (GameBuild.hpp): the skeleton pass FK, the pose mapping function and
// the call of FK inside the pose chain. Data and checks only; tests/CoreSitesTest.cpp runs them on copies of the executables.
//
// What the expected bytes pin (the plugin's detours rely on it):
//   FK(PoseDesc* D, Rig* R)            rcx = descriptor (bone count read at +0x0C), rdx = rig (parent indexes read at +0x10)
//   mapping(graph, context, source, lod)  rcx, rdx, r8, r9d; the output descriptor is read from context+0x38, the mapping
//                                      table from context+0x30 (2.51 prologue also reads source+0x30 and table+0x50)
//   the pose chain calls FK with a `call rel32`; the target of that call must be the FK that is hooked.

#include "GameBuild.hpp"

namespace utpp::coresites
{
using gamebuild::Anchor;
using gamebuild::Bytes;
using gamebuild::Env;
using gamebuild::kLayouts;
using gamebuild::Selected;
using gamebuild::Site;

inline constexpr Anchor kFnFK{0x500D0E99u, {0x582B3C, 0x38B5130}};        // skeleton pass (hooked)
inline constexpr Anchor kFnMapping{0x7BAD21EAu, {0x1B3C08, 0x38AC3B0}};   // pose mapping (hooked)
inline constexpr Anchor kFnPoseChain{0x8631195Cu, {0x1B3E00, 0x38A6360}}; // calls FK for every animated descriptor
inline constexpr Site kSiteFkCall{kFnPoseChain, {0x478, 0xDE4}};          // the bytes checked around that call
inline constexpr uint32_t kFkCallInsn[kLayouts] = {0, 6};                 // offset of the call instruction inside those bytes

// ---- layout 2.50
// push rbx; sub rsp,40h; mov r10,[rdx+10h]; mov r9,rcx; mov r8d,[rcx+0Ch]; xor edx,edx; movaps [rsp+30h],xmm6
inline constexpr uint8_t kFkHead250[] = {0x40, 0x53, 0x48, 0x83, 0xEC, 0x40, 0x4C, 0x8B, 0x52, 0x10, 0x4C, 0x8B,
                                         0xC9, 0x44, 0x8B, 0x41, 0x0C, 0x33, 0xD2, 0x0F, 0x29, 0x74, 0x24, 0x30};
// mov [rsp+8],rbx; mov [rsp+18h],r8; push rbp,rsi,rdi,r12..r15; sub rsp,60h; mov rax,[rdx+38h]; mov rsi,rdx
inline constexpr uint8_t kMappingHead250[] = {0x48, 0x89, 0x5C, 0x24, 0x08, 0x4C, 0x89, 0x44, 0x24, 0x18, 0x55,
                                              0x56, 0x57, 0x41, 0x54, 0x41, 0x55, 0x41, 0x56, 0x41, 0x57, 0x48,
                                              0x83, 0xEC, 0x60, 0x48, 0x8B, 0x42, 0x38, 0x48, 0x8B, 0xF2};
// call FK
inline constexpr uint8_t kFkCall250[] = {0xE8, 0x00, 0x00, 0x00, 0x00};
inline constexpr uint8_t kFkCallMask250[] = {0xFF, 0x00, 0x00, 0x00, 0x00};

// ---- layout 2.51
// sub rsp,38h; mov r10,[rdx+10h]; xor r8d,r8d; mov [rsp+30h],rdi; mov r11,rcx; mov edi,[rcx+0Ch]; test edi,edi; je +174h
inline constexpr uint8_t kFkHead251[] = {0x48, 0x83, 0xEC, 0x38, 0x4C, 0x8B, 0x52, 0x10, 0x45, 0x33, 0xC0, 0x48, 0x89, 0x7C, 0x24,
                                         0x30, 0x4C, 0x8B, 0xD9, 0x8B, 0x79, 0x0C, 0x85, 0xFF, 0x0F, 0x84, 0x74, 0x01, 0x00, 0x00};
// mov rax,rsp; mov [rax+18h],r8; push r15; sub rsp,0B0h; mov r10,[rdx+30h]; mov r11,[r8+30h]; mov [rax+8],rbx;
// mov [rax-10h],rbp; mov rbp,rcx; mov r8,[r10+50h]; mov [rax-20h],rdi; mov [rax-30h],r13; mov [rax-38h],r14; mov r14,rdx;
// mov rax,[rdx+38h]
inline constexpr uint8_t kMappingHead251[] = {
    0x48, 0x8B, 0xC4, 0x4C, 0x89, 0x40, 0x18, 0x41, 0x57, 0x48, 0x81, 0xEC, 0xB0, 0x00, 0x00, 0x00, 0x4C, 0x8B, 0x52, 0x30,
    0x4D, 0x8B, 0x58, 0x30, 0x48, 0x89, 0x58, 0x08, 0x48, 0x89, 0x68, 0xF0, 0x48, 0x8B, 0xE9, 0x4D, 0x8B, 0x42, 0x50, 0x48,
    0x89, 0x78, 0xE0, 0x4C, 0x89, 0x68, 0xD0, 0x4C, 0x89, 0x70, 0xC8, 0x4C, 0x8B, 0xF2, 0x48, 0x8B, 0x42, 0x38};
// mov rdx,r15 (rig); mov rcx,r13 (descriptor); call FK
inline constexpr uint8_t kFkCall251[] = {0x49, 0x8B, 0xD7, 0x49, 0x8B, 0xCD, 0xE8, 0x00, 0x00, 0x00, 0x00};
inline constexpr uint8_t kFkCallMask251[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Bytes kFkHead[kLayouts] = {gamebuild::Exact(kFkHead250), gamebuild::Exact(kFkHead251)};
inline constexpr Bytes kMappingHead[kLayouts] = {gamebuild::Exact(kMappingHead250), gamebuild::Exact(kMappingHead251)};
inline constexpr Bytes kFkCall[kLayouts] = {gamebuild::Masked(kFkCall250, kFkCallMask250),
                                            gamebuild::Masked(kFkCall251, kFkCallMask251)};

struct Addresses
{
    uintptr_t fk = 0;      // hook target
    uintptr_t mapping = 0; // hook target
    uintptr_t fkCall = 0;  // the call instruction in the pose chain (checked, never changed)
};

// True when the three places are where the layout says and hold the expected code. aWhy receives the first difference.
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
    const uintptr_t fk = gamebuild::AnchorAddr(aEnv, aSel, kFnFK);
    if (!fk)
    {
        aWhy = "skeleton pass: not in the game's address table";
        return false;
    }
    if (!gamebuild::Match(aEnv, fk, kFkHead[i], &found))
    {
        aWhy = "skeleton pass head: found [" + found + "]";
        return false;
    }
    const uintptr_t mapping = gamebuild::AnchorAddr(aEnv, aSel, kFnMapping);
    if (!mapping)
    {
        aWhy = "pose mapping: not in the game's address table";
        return false;
    }
    if (!gamebuild::Match(aEnv, mapping, kMappingHead[i], &found))
    {
        aWhy = "pose mapping head: found [" + found + "]";
        return false;
    }
    const uintptr_t site = gamebuild::SiteAddr(aEnv, aSel, kSiteFkCall);
    if (!site)
    {
        aWhy = "pose chain: not in the game's address table";
        return false;
    }
    if (!gamebuild::Match(aEnv, site, kFkCall[i], &found))
    {
        aWhy = "skeleton pass call: found [" + found + "]";
        return false;
    }
    const uintptr_t call = site + kFkCallInsn[i];
    if (gamebuild::CallTarget(aEnv, call) != fk)
    {
        aWhy = "skeleton pass call does not target the skeleton pass";
        return false;
    }
    aOut.fk = fk;
    aOut.mapping = mapping;
    aOut.fkCall = call;
    return true;
}
} // namespace utpp::coresites

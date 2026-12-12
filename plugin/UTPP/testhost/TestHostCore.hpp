#pragma once
// UTPPTestHost core: the background pad input site of the game executable, per code layout (src/GameBuild.hpp), and pure
// helpers. Shared by the test-only host plugin (TestHost.cpp) and its offline site test (tests/TestHostSiteTest.cpp). Data and
// checks only: nothing here calls the game, and no RED4ext header is included.
//
// The engine's per-frame input update hands the pad events queued by the pad device thread to the game only while the game
// window is the foreground window. The code in question, in both layouts:
//
//   cmp  byte ptr [this+0x17A8], 0          ; start-up option: no pad events at all
//   jne  skip                               ; the option branch
//   call [GetForegroundWindow]              ; import table slot of USER32!GetForegroundWindow
//   cmp  rax, [this+0x1D0]                  ; the game window
//   jne  skip                               ; <- gate: skip the pad events when the game window is not in front
//   ... move the queued pad events (pad manager [this+0x1E8]) into the frame's input ...
//   skip: lea rdx,[this+0x1780] ; mov rcx,<frame input> ; call <append to the frame list>
//
// Layout 2.50: the check sits in a function of its own; both branches are `jne rel8` and skip exactly to the end of the
// checked block; the block ends with the call that moves the queued events.
// Layout 2.51: that function is inlined into the input update; both branches are `jne rel32` that land on the common tail
// (the `skip:` code, checked as well); the moving of the queued events is inlined too, so the block ends with the call that
// takes the pad manager's lock.
//
// While switched on, the two gate bytes are replaced by an instruction that never skips: a 2-byte nop in the first layout,
// a short jump over the unused rest of the displacement in the second. The queued pad events then reach the game whatever
// window is in front. With the game really in front the jump is never taken, so the patched and unpatched code behave the
// same. The focus loss handler (WM_ACTIVATE inactive / WM_KILLFOCUS -> one input reset on the next frame) is left alone.

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#include "../src/GameBuild.hpp"

namespace utpp::testhost
{
using gamebuild::Anchor;
using gamebuild::Bytes;
using gamebuild::Env;
using gamebuild::kLayouts;
using gamebuild::Layout;
using gamebuild::Selected;
using gamebuild::Site;

// ---- where the checked block lies, per layout
// 2.50: the function that holds the gate; the block starts 0xA bytes into it.
// 2.51: the per-frame input update, which contains that function inlined; the block starts 0x10D bytes into it. Its 2.50
// counterpart (the only caller of the function above) is listed for completeness; it is not used by the 2.50 check.
inline constexpr Site kSiteBlock[kLayouts] = {
    {{0xF497238Eu, {0x20849A0, 0}}, {0xA, 0}},
    {{0x0DA1211Fu, {0x5D5414, 0xA7F9F0}}, {0, 0x10D}},
};
// Targets of calls inside the checked code, resolved from the call instructions. The functions of the 2.51 layout exist in the
// 2.50 build too (same hash), but only the layout named in the comment is checked through them.
inline constexpr Anchor kFnPadEventMove{0x2BA621A6u, {0x5D4D44, 0}};          // 2.50: moves the queued events (last call of the block)
inline constexpr Anchor kFnPadLock{0xF1C20CB2u, {0x22CA300, 0x379B980}};      // 2.51: takes the pad manager's lock (last call of the block)
inline constexpr Anchor kFnFrameList{0x4ED8179Eu, {0x5D4C38, 0xA805B0}};      // 2.51: appends a list to the frame's list (call of the tail)

// Every anchor that Check resolves under a layout (the offline test fills the address table with them).
template <typename F>
void ForEachAnchor(Layout aLayout, F&& aFn)
{
    aFn(kSiteBlock[gamebuild::Index(aLayout)].anchor);
    if (aLayout == Layout::L250)
        aFn(kFnPadEventMove);
    else
    {
        aFn(kFnPadLock);
        aFn(kFnFrameList);
    }
}

// ---- the checked block (bytes the build's link changes are masked: the rel32 of a call / jcc and the RIP-relative operand;
// each is resolved and compared with what it must point at)
// 2.50, 0x2D bytes
// cmp byte [rcx+17A8h],0; mov rdi,rdx; mov rbx,rcx; jne +1Eh; call [rip+slot]; cmp rax,[rbx+1D0h]; jne +0Fh (gate);
// mov rcx,[rbx+1E8h]; mov rdx,rdi; call pad event move
inline constexpr uint8_t kBlock250[] = {
    0x80, 0xB9, 0xA8, 0x17, 0x00, 0x00, 0x00,       // cmp byte ptr [rcx+0x17A8], 0
    0x48, 0x8B, 0xFA,                               // mov rdi, rdx
    0x48, 0x8B, 0xD9,                               // mov rbx, rcx
    0x75, 0x1E,                                     // jne +0x1E   (option branch: to the end of the block)
    0xFF, 0x15, 0x00, 0x00, 0x00, 0x00,             // call [rip+disp32] (GetForegroundWindow)
    0x48, 0x3B, 0x83, 0xD0, 0x01, 0x00, 0x00,       // cmp rax, [rbx+0x1D0]
    0x75, 0x0F,                                     // jne +0x0F   (gate: to the end of the block)
    0x48, 0x8B, 0x8B, 0xE8, 0x01, 0x00, 0x00,       // mov rcx, [rbx+0x1E8]
    0x48, 0x8B, 0xD7,                               // mov rdx, rdi
    0xE8, 0x00, 0x00, 0x00, 0x00,                   // call pad event move
};
inline constexpr uint8_t kBlockMask250[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0x00, 0x00, 0x00, 0x00,
};

// 2.51, 0x3E bytes
// xor r14d,r14d; cmp [rcx+17A8h],r14b; jne tail; call [rip+slot]; cmp rax,[rsi+1D0h]; jne tail (gate);
// mov [rsp+0C8h],r13; mov r13,[rsi+1E8h]; lea rcx,[r13+99h]; call lock
inline constexpr uint8_t kBlock251[] = {
    0x45, 0x33, 0xF6,                               // xor r14d, r14d
    0x44, 0x38, 0xB1, 0xA8, 0x17, 0x00, 0x00,       // cmp byte ptr [rcx+0x17A8], r14b
    0x0F, 0x85, 0x00, 0x00, 0x00, 0x00,             // jne tail    (option branch)
    0xFF, 0x15, 0x00, 0x00, 0x00, 0x00,             // call [rip+disp32] (GetForegroundWindow)
    0x48, 0x3B, 0x86, 0xD0, 0x01, 0x00, 0x00,       // cmp rax, [rsi+0x1D0]
    0x0F, 0x85, 0x00, 0x00, 0x00, 0x00,             // jne tail    (gate)
    0x4C, 0x89, 0xAC, 0x24, 0xC8, 0x00, 0x00, 0x00, // mov [rsp+0xC8], r13
    0x4C, 0x8B, 0xAE, 0xE8, 0x01, 0x00, 0x00,       // mov r13, [rsi+0x1E8]
    0x49, 0x8D, 0x8D, 0x99, 0x00, 0x00, 0x00,       // lea rcx, [r13+0x99]
    0xE8, 0x00, 0x00, 0x00, 0x00,                   // call lock
};
inline constexpr uint8_t kBlockMask251[] = {
    0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00,
    0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0x00, 0x00, 0x00, 0x00,
};

// 2.51: the common tail both branches jump to: lea rdx,[rsi+1780h]; mov rcx,r15; call append; mov [rsi+178Ch],r14d
inline constexpr uint8_t kTail251[] = {
    0x48, 0x8D, 0x96, 0x80, 0x17, 0x00, 0x00, // lea rdx, [rsi+0x1780]
    0x49, 0x8B, 0xCF,                         // mov rcx, r15
    0xE8, 0x00, 0x00, 0x00, 0x00,             // call append to the frame list
    0x44, 0x89, 0xB6, 0x8C, 0x17, 0x00, 0x00, // mov [rsi+0x178C], r14d
};
inline constexpr uint8_t kTailMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
};

inline constexpr Bytes kBlock[kLayouts] = {gamebuild::Masked(kBlock250, kBlockMask250),
                                           gamebuild::Masked(kBlock251, kBlockMask251)};
inline constexpr Bytes kTail251Bytes = gamebuild::Masked(kTail251, kTailMask251);

// ---- offsets inside the block, per layout
inline constexpr uint32_t kGateOffset[kLayouts] = {0x1C, 0x1D};            // the gate jne (the bytes that are rewritten)
inline constexpr uint32_t kForegroundCallOffset[kLayouts] = {0x0F, 0x10};  // the call [rip+disp32] (6 bytes)
inline constexpr uint32_t kLastCallOffset[kLayouts] = {0x28, 0x39};        // the call that ends the block
inline constexpr uint8_t kGateOriginal[kLayouts][2] = {{0x75, 0x0F}, {0x0F, 0x85}};
inline constexpr uint8_t kGatePatched[kLayouts][2] = {{0x66, 0x90}, {0xEB, 0x04}};   // 2-byte nop / jmp +4 (to the next instruction)
// 2.51 only
inline constexpr uint32_t kOptionBranchOffset251 = 0x0A;   // jne rel32 of the start-up option
inline constexpr uint32_t kGateDisplacementOffset251 = 0x1F; // rel32 of the gate jne (stays in place while patched)
inline constexpr uint32_t kTailOffset251 = 0xE3;           // the common tail, from the start of the block
inline constexpr uint32_t kTailCallOffset251 = 0x0A;      // the call inside the tail

static_assert(sizeof(kBlock250) == 0x2D && sizeof(kBlockMask250) == sizeof(kBlock250), "layout 2.50 block");
static_assert(sizeof(kBlock251) == 0x3E && sizeof(kBlockMask251) == sizeof(kBlock251), "layout 2.51 block");
static_assert(sizeof(kTail251) == 22 && sizeof(kTailMask251) == sizeof(kTail251), "layout 2.51 tail");

enum class GateState
{
    Original, // the game's own bytes (switch off)
    Patched,  // the never-skipping instruction (switch on)
    Unknown,  // anything else: never written
};

// Where the checked code lies in the running (or loaded) image.
struct Addresses
{
    uintptr_t block = 0;          // first byte of the checked block
    uintptr_t gate = 0;           // the two bytes that are rewritten (2-byte aligned)
    uintptr_t foregroundCall = 0; // the call [GetForegroundWindow]; its return address is foregroundCall + 6
    GateState state = GateState::Unknown;
};

// The block at aBlock compared with the table, the two gate bytes allowed to be either the original or the patch. aFound
// receives the bytes read when neither fits.
inline GateState ClassifyGate(const Env& aEnv, Selected aSel, uintptr_t aBlock, std::string* aFound = nullptr)
{
    if (!aSel)
        return GateState::Unknown;
    const size_t i = gamebuild::Index(aSel.layout);
    if (gamebuild::Match(aEnv, aBlock, kBlock[i], aFound))
        return GateState::Original;
    uint8_t patched[128];
    const Bytes& table = kBlock[i];
    if (table.size > sizeof(patched))
        return GateState::Unknown;
    std::memcpy(patched, table.data, table.size);
    std::memcpy(patched + kGateOffset[i], kGatePatched[i], 2);
    return gamebuild::Match(aEnv, aBlock, Bytes{patched, table.mask, table.size}) ? GateState::Patched : GateState::Unknown;
}

// ---- helpers on a PE image laid out at its RVAs
// Case-insensitive ASCII compare (import DLL names).
inline bool SameAsciiNoCase(const char* aA, const char* aB)
{
    for (; *aA && *aB; ++aA, ++aB)
    {
        char a = *aA, b = *aB;
        if (a >= 'A' && a <= 'Z')
            a = static_cast<char>(a - 'A' + 'a');
        if (b >= 'A' && b <= 'Z')
            b = static_cast<char>(b - 'A' + 'a');
        if (a != b)
            return false;
    }
    return *aA == *aB;
}

// IAT slot RVA of aDll!aName in a PE image laid out at its RVAs (a loaded module or a section-mapped file copy);
// 0 = not imported by name. aSize bounds every read.
inline uint32_t FindImportSlot(const uint8_t* aImage, uint64_t aSize, const char* aDll, const char* aName)
{
    auto rd32 = [&](uint64_t o) -> uint32_t {
        uint32_t v = 0;
        if (o + 4 <= aSize)
            std::memcpy(&v, aImage + o, 4);
        return v;
    };
    auto rd64 = [&](uint64_t o) -> uint64_t {
        uint64_t v = 0;
        if (o + 8 <= aSize)
            std::memcpy(&v, aImage + o, 8);
        return v;
    };
    auto str = [&](uint64_t o) -> const char* {
        if (o >= aSize)
            return nullptr;
        for (uint64_t i = o; i < aSize && i < o + 256; ++i)
            if (aImage[i] == 0)
                return reinterpret_cast<const char*>(aImage + o);
        return nullptr;
    };
    if (aSize < 0x400 || aImage[0] != 'M' || aImage[1] != 'Z')
        return 0;
    const uint32_t pe = rd32(0x3C);
    if (rd32(pe) != 0x00004550)
        return 0;
    const uint64_t opt = pe + 24;
    const uint32_t impRva = rd32(opt + 112 + 8);   // data directory 1 (imports), PE32+
    if (!impRva)
        return 0;
    for (uint64_t d = impRva; d + 20 <= aSize; d += 20)
    {
        const uint32_t ilt = rd32(d), nameRva = rd32(d + 12), iat = rd32(d + 16);
        if (!nameRva && !iat)
            break;
        const char* dll = str(nameRva);
        if (!dll || !SameAsciiNoCase(dll, aDll))
            continue;
        const uint32_t names = ilt ? ilt : iat;
        for (uint32_t k = 0; k < 4096; ++k)
        {
            const uint64_t t = rd64(names + 8ull * k);
            if (!t)
                break;
            if (t & (1ull << 63))
                continue;   // by ordinal
            const char* n = str((t & 0x7FFFFFFFull) + 2);
            if (n && std::strcmp(n, aName) == 0)
                return static_cast<uint32_t>(iat + 8ull * k);
        }
    }
    return 0;
}

// True when the gate code is where the layout says, holds the expected bytes (original or patched gate) and every call and
// branch of it leads where it must. aWhy receives the first difference.
inline bool Check(const Env& aEnv, Selected aSel, Addresses& aOut, std::string& aWhy)
{
    aOut = {};
    if (!aSel)
    {
        aWhy = "no code layout selected";
        return false;
    }
    const size_t i = gamebuild::Index(aSel.layout);
    char buf[200];
    const uintptr_t block = gamebuild::SiteAddr(aEnv, aSel, kSiteBlock[i]);
    if (!block)
    {
        aWhy = "pad gate: its function is not in the game's address table";
        return false;
    }
    std::string found;
    const GateState state = ClassifyGate(aEnv, aSel, block, &found);
    if (state == GateState::Unknown)
    {
        std::snprintf(buf, sizeof(buf), "gate bytes at RVA 0x%X (code layout %s) differ: ", gamebuild::Rva(aEnv, block),
                      gamebuild::Name(aSel.layout));
        aWhy = buf + found;
        return false;
    }
    // the gate is rewritten with one interlocked 16-bit write
    const uintptr_t gate = block + kGateOffset[i];
    if ((gate & 1) != 0)
    {
        aWhy = "the gate bytes are not 2-byte aligned";
        return false;
    }
    // the call goes through the import table slot of GetForegroundWindow found by name
    const uintptr_t call = block + kForegroundCallOffset[i];
    const uintptr_t callSlot = gamebuild::RelTarget(aEnv, call + 2);
    const uint32_t importSlot = FindImportSlot(aEnv.base, aEnv.size, "USER32.dll", "GetForegroundWindow");
    if (!callSlot || !importSlot || callSlot != reinterpret_cast<uintptr_t>(aEnv.base) + importSlot)
    {
        std::snprintf(buf, sizeof(buf), "foreground call slot RVA 0x%X / import slot RVA 0x%X (code layout %s)",
                      gamebuild::Rva(aEnv, callSlot), importSlot, gamebuild::Name(aSel.layout));
        aWhy = buf;
        return false;
    }
    if (aSel.layout == Layout::L250)
    {
        // the block ends with the call that moves the queued events; both short branches land right behind it (compared bytes)
        const uintptr_t move = gamebuild::AnchorAddr(aEnv, aSel, kFnPadEventMove);
        if (!move)
        {
            aWhy = "pad event function: not in the game's address table";
            return false;
        }
        if (gamebuild::CallTarget(aEnv, block + kLastCallOffset[i]) != move)
        {
            aWhy = "the last call of the gate block does not target the pad event function";
            return false;
        }
    }
    else
    {
        // both branches land on the common tail; the tail appends to the frame list; the block ends with the lock call
        const uintptr_t tail = block + kTailOffset251;
        if (gamebuild::JccTarget(aEnv, block + kOptionBranchOffset251) != tail ||
            gamebuild::RelTarget(aEnv, block + kGateDisplacementOffset251) != tail)
        {
            aWhy = "the option branch or the gate branch does not land on the common tail";
            return false;
        }
        if (!gamebuild::Match(aEnv, tail, kTail251Bytes, &found))
        {
            aWhy = "common tail: found [" + found + "]";
            return false;
        }
        const uintptr_t append = gamebuild::AnchorAddr(aEnv, aSel, kFnFrameList);
        const uintptr_t lock = gamebuild::AnchorAddr(aEnv, aSel, kFnPadLock);
        if (!append || !lock)
        {
            aWhy = "frame list or pad lock function: not in the game's address table";
            return false;
        }
        if (gamebuild::CallTarget(aEnv, tail + kTailCallOffset251) != append)
        {
            aWhy = "the call of the common tail does not target the frame list function";
            return false;
        }
        if (gamebuild::CallTarget(aEnv, block + kLastCallOffset[i]) != lock)
        {
            aWhy = "the last call of the gate block does not target the pad lock function";
            return false;
        }
    }
    aOut.block = block;
    aOut.gate = gate;
    aOut.foregroundCall = call;
    aOut.state = state;
    return true;
}

// Pad input outside the usual dead zones (XInput gamepad fields).
inline bool PadActive(uint16_t aButtons, uint8_t aLeftTrigger, uint8_t aRightTrigger, int16_t aLX, int16_t aLY, int16_t aRX,
                      int16_t aRY)
{
    auto outside = [](int16_t v, int dz) { return v > dz || v < -dz; };
    return aButtons != 0 || aLeftTrigger > 30 || aRightTrigger > 30 || outside(aLX, 7849) || outside(aLY, 7849) ||
           outside(aRX, 8689) || outside(aRY, 8689);
}
} // namespace utpp::testhost

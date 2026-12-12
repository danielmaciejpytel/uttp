#pragma once
// Which build of the game is running, and where the places the mod depends on lie in it.
//
// The mod reads and hooks the game executable at a number of places. Those places move with every build of the game, and the
// code around them changes when the game is compiled differently. Two things identify a place:
//   * its anchor: a function or data object of the game with an entry in the address table that ships with the game
//     (cyberpunk2077_addresses.json, read by RED4ext). The entry has a hash that is the same in every build.
//   * the code layout: how the executable was compiled. The mod knows the layouts of the builds it was checked against
//     (Layout). A build that was only linked again (addresses moved, code the same) has the layout of the build it came from.
// Every module keeps, per layout, the anchors, the distance of each site from its anchor and the bytes expected there. On a
// reference build the addresses are the known ones. On any other build the address table gives the anchors, the layouts are
// tried newest first, and a layout is accepted only when the expected bytes are found (bytes that a new link changes are
// masked and checked by what they point at). Nothing is hooked or patched unless every check of the module passed.
//
// No game calls here: only reads of the loaded image. Tests run the same code on a copy of the executable file laid out
// like a loaded image (tests/GameImage.hpp).

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#endif

namespace utpp::gamebuild
{
// ---- layouts and reference builds ---------------------------------------------------------------------------------------
enum class Layout : uint8_t
{
    None = 0,
    L250 = 1, // as game 2.50 (file version 3.0.88.46235)
    L251 = 2, // as game 2.51 (file version 3.0.88.65183)
};
inline constexpr size_t kLayouts = 2;

constexpr size_t Index(Layout aLayout)
{
    return static_cast<size_t>(aLayout) - 1;
}
constexpr Layout LayoutAt(size_t aIndex)
{
    return static_cast<Layout>(aIndex + 1);
}
constexpr const char* Name(Layout aLayout)
{
    return aLayout == Layout::L250 ? "2.50" : (aLayout == Layout::L251 ? "2.51" : "none");
}

struct FileVersion
{
    uint16_t major = 0, minor = 0, build = 0, revision = 0;
    constexpr bool operator==(const FileVersion& aO) const
    {
        return major == aO.major && minor == aO.minor && build == aO.build && revision == aO.revision;
    }
    constexpr bool Empty() const
    {
        return major == 0 && minor == 0 && build == 0 && revision == 0;
    }
};

// The builds the layouts were read from.
inline constexpr FileVersion kReference[kLayouts] = {{3, 0, 88, 46235}, {3, 0, 88, 65183}};

constexpr Layout ReferenceLayout(const FileVersion& aVersion)
{
    for (size_t i = 0; i < kLayouts; ++i)
        if (kReference[i] == aVersion)
            return LayoutAt(i);
    return Layout::None;
}

inline std::string Text(const FileVersion& aVersion)
{
    char buf[48];
    std::snprintf(buf, sizeof(buf), "%u.%u.%u.%u", aVersion.major, aVersion.minor, aVersion.build, aVersion.revision);
    return buf;
}

// ---- anchors, sites, expected bytes --------------------------------------------------------------------------------------
// A function or data object of the game. hash: its id in the game's address table (0 = not listed). rva: where it lies in the
// reference build of each layout (0 = it does not exist as a separate object in that layout).
struct Anchor
{
    uint32_t hash = 0;
    uint32_t rva[kLayouts] = {0, 0};
};

// One place in the game's code or data: an anchor and the distance from it in each layout.
struct Site
{
    Anchor anchor;
    uint32_t offset[kLayouts] = {0, 0};
};

// Bytes expected at a place. mask: 0xFF = compared, 0x00 = any value (only for bytes that a new link changes: the rel32 of a
// call or jump, a RIP-relative displacement); nullptr = every byte is compared.
struct Bytes
{
    const uint8_t* data = nullptr;
    const uint8_t* mask = nullptr;
    uint16_t size = 0;
};

template <size_t N>
constexpr Bytes Exact(const uint8_t (&aData)[N])
{
    return Bytes{aData, nullptr, static_cast<uint16_t>(N)};
}
template <size_t N>
constexpr Bytes Masked(const uint8_t (&aData)[N], const uint8_t (&aMask)[N])
{
    return Bytes{aData, aMask, static_cast<uint16_t>(N)};
}

// ---- the executable being looked at --------------------------------------------------------------------------------------
using HashResolver = uintptr_t (*)(uint32_t aHash); // address in the image, 0 = unknown hash

struct Env
{
    const uint8_t* base = nullptr; // start of the loaded image
    uint32_t size = 0;             // SizeOfImage
    FileVersion version;           // file version of the executable
    HashResolver resolve = nullptr; // the game's address table; may be absent (then only reference builds are accepted)
};

// What the start-up selection found: the layout, and whether the running build is the reference build of that layout.
struct Selected
{
    Layout layout = Layout::None;
    bool exact = false;
    explicit operator bool() const
    {
        return layout != Layout::None;
    }
};

inline bool InImage(const Env& aEnv, uintptr_t aAddr, size_t aLen = 1)
{
    const auto base = reinterpret_cast<uintptr_t>(aEnv.base);
    return aEnv.base && aLen <= aEnv.size && aAddr >= base && aAddr - base <= aEnv.size - aLen;
}

// Copies bytes of the image. False outside the image or on an access fault.
inline bool Read(const Env& aEnv, uintptr_t aAddr, void* aOut, size_t aLen)
{
    if (!InImage(aEnv, aAddr, aLen))
        return false;
#ifdef _MSC_VER
    __try
    {
        std::memcpy(aOut, reinterpret_cast<const void*>(aAddr), aLen);
        return true;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return false;
    }
#else
    std::memcpy(aOut, reinterpret_cast<const void*>(aAddr), aLen);
    return true;
#endif
}

inline std::string Hex(const uint8_t* aData, size_t aLen)
{
    static const char* kDigits = "0123456789abcdef";
    std::string s;
    s.reserve(aLen * 3);
    for (size_t i = 0; i < aLen; ++i)
    {
        if (i)
            s.push_back(' ');
        s.push_back(kDigits[aData[i] >> 4]);
        s.push_back(kDigits[aData[i] & 0xF]);
    }
    return s;
}

// True when the image holds the expected bytes at the address (masked bytes are not compared). aFound receives the bytes read
// (hex) when they differ, or "unreadable".
inline bool Match(const Env& aEnv, uintptr_t aAddr, const Bytes& aBytes, std::string* aFound = nullptr)
{
    uint8_t actual[128];
    if (!aBytes.data || aBytes.size == 0 || aBytes.size > sizeof(actual) || !Read(aEnv, aAddr, actual, aBytes.size))
    {
        if (aFound)
            *aFound = "unreadable";
        return false;
    }
    for (uint16_t i = 0; i < aBytes.size; ++i)
    {
        const uint8_t m = aBytes.mask ? aBytes.mask[i] : 0xFF;
        if ((actual[i] & m) != (aBytes.data[i] & m))
        {
            if (aFound)
                *aFound = Hex(actual, aBytes.size);
            return false;
        }
    }
    return true;
}

// Address that a 4-byte relative field points at: the field starts at aField, the instruction ends aTail bytes after the field
// (0 for call / jmp / jcc rel32 and for a RIP-relative operand without an immediate; 1, 2 or 4 when an immediate follows).
// 0 when the field cannot be read or the result is outside the image.
inline uintptr_t RelTarget(const Env& aEnv, uintptr_t aField, uint32_t aTail = 0)
{
    int32_t rel = 0;
    if (!Read(aEnv, aField, &rel, sizeof(rel)))
        return 0;
    const uintptr_t target = aField + 4 + aTail + static_cast<intptr_t>(rel);
    return InImage(aEnv, target) ? target : 0;
}

// Target of `call rel32` (e8) at the address, 0 when the instruction there is something else.
inline uintptr_t CallTarget(const Env& aEnv, uintptr_t aInsn)
{
    uint8_t op = 0;
    if (!Read(aEnv, aInsn, &op, 1) || op != 0xE8)
        return 0;
    return RelTarget(aEnv, aInsn + 1);
}

// Target of `jmp rel32` (e9) at the address, 0 when the instruction there is something else.
inline uintptr_t JumpTarget(const Env& aEnv, uintptr_t aInsn)
{
    uint8_t op = 0;
    if (!Read(aEnv, aInsn, &op, 1) || op != 0xE9)
        return 0;
    return RelTarget(aEnv, aInsn + 1);
}

// Target of a conditional near jump `0f 8x rel32` at the address, 0 when the instruction there is something else.
inline uintptr_t JccTarget(const Env& aEnv, uintptr_t aInsn)
{
    uint8_t op[2] = {};
    if (!Read(aEnv, aInsn, op, 2) || op[0] != 0x0F || (op[1] & 0xF0) != 0x80)
        return 0;
    return RelTarget(aEnv, aInsn + 2);
}

// ---- addresses -----------------------------------------------------------------------------------------------------------
// Address of an anchor under the selection, 0 when it cannot be established.
//   reference build: image base + the known RVA. The address table is not needed; when it is present and disagrees, aNote
//                    says so (the known RVA is used: it is what the expected bytes were read from).
//   other builds:    the address table decides; an anchor without a hash, or one the table does not list, is not found.
inline uintptr_t AnchorAddr(const Env& aEnv, Selected aSel, const Anchor& aAnchor, std::string* aNote = nullptr)
{
    if (!aSel || !aEnv.base)
        return 0;
    const uint32_t rva = aAnchor.rva[Index(aSel.layout)];
    if (rva == 0)
        return 0; // not a separate object in this layout
    if (aSel.exact)
    {
        const uintptr_t known = reinterpret_cast<uintptr_t>(aEnv.base) + rva;
        if (aNote && aAnchor.hash && aEnv.resolve)
        {
            const uintptr_t table = aEnv.resolve(aAnchor.hash);
            if (table != known)
            {
                char buf[96];
                std::snprintf(buf, sizeof(buf), "address table gives 0x%llX for hash 0x%08X, known 0x%X",
                              static_cast<unsigned long long>(table ? table - reinterpret_cast<uintptr_t>(aEnv.base) : 0),
                              aAnchor.hash, rva);
                *aNote = buf;
            }
        }
        return InImage(aEnv, known) ? known : 0;
    }
    if (!aAnchor.hash || !aEnv.resolve)
        return 0;
    const uintptr_t found = aEnv.resolve(aAnchor.hash);
    return InImage(aEnv, found) ? found : 0;
}

inline uintptr_t SiteAddr(const Env& aEnv, Selected aSel, const Site& aSite)
{
    const uintptr_t anchor = AnchorAddr(aEnv, aSel, aSite.anchor);
    if (!anchor)
        return 0;
    const uintptr_t addr = anchor + aSite.offset[Index(aSel.layout)];
    return InImage(aEnv, addr) ? addr : 0;
}

// RVA of an address of the image (for log lines).
inline uint32_t Rva(const Env& aEnv, uintptr_t aAddr)
{
    return InImage(aEnv, aAddr) ? static_cast<uint32_t>(aAddr - reinterpret_cast<uintptr_t>(aEnv.base)) : 0;
}

// ---- selection -----------------------------------------------------------------------------------------------------------
// Chooses the layout for the executable. aProbe(Selected) -> bool checks the core sites of the mod under a candidate.
// A reference build is checked against its own layout only. Any other build is tried against every layout, newest first,
// and needs the address table. aWhy receives the reason when nothing fits.
template <typename Probe>
Selected Select(const Env& aEnv, Probe&& aProbe, std::string& aWhy)
{
    if (!aEnv.base || aEnv.version.Empty())
    {
        aWhy = "the game executable or its version could not be read";
        return {};
    }
    const Layout reference = ReferenceLayout(aEnv.version);
    if (reference != Layout::None)
    {
        const Selected sel{reference, true};
        if (aProbe(sel))
            return sel;
        aWhy = "game " + Text(aEnv.version) + " is a known build but its code does not match";
        return {};
    }
    if (!aEnv.resolve)
    {
        aWhy = "game " + Text(aEnv.version) + " is not a known build and the address table is not available";
        return {};
    }
    for (size_t i = kLayouts; i-- > 0;)
    {
        const Selected sel{LayoutAt(i), false};
        if (aProbe(sel))
            return sel;
    }
    aWhy = "game " + Text(aEnv.version) + " is not supported: its code matches none of the known builds";
    return {};
}

// ---- the running game ----------------------------------------------------------------------------------------------------
#ifdef _WIN32
// RED4ext's address table without the SDK's terminate-on-miss behaviour (0 = unknown hash, or RED4ext is not loaded).
inline uintptr_t ResolveHash(uint32_t aHash)
{
    using Resolve_t = uintptr_t (*)(uint32_t);
    static const Resolve_t s_fn = []() -> Resolve_t {
        const HMODULE red4ext = GetModuleHandleW(L"RED4ext.dll");
        return red4ext ? reinterpret_cast<Resolve_t>(GetProcAddress(red4ext, "RED4ext_ResolveAddress")) : nullptr;
    }();
    return s_fn ? s_fn(aHash) : 0;
}

inline bool ResolverPresent()
{
    const HMODULE red4ext = GetModuleHandleW(L"RED4ext.dll");
    return red4ext && GetProcAddress(red4ext, "RED4ext_ResolveAddress") != nullptr;
}

// File version of the running executable from its version resource ({} when it cannot be read).
FileVersion ReadRunningVersion();

// The running game: image of the process executable, its file version, RED4ext's address table (when present). Read once.
const Env& Running();

// The selection made at start-up (None until SetActive; the plugin is inert then).
Selected Active();
void SetActive(Selected aSelected);
#endif
} // namespace utpp::gamebuild

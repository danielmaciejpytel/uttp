#pragma once
// Test support: a copy of the game executable laid out in memory like the loaded image, its file version, and an address
// table for it, so that the site checks of the plugin run offline exactly as they run in the game (src/GameBuild.hpp).
//
//   gameimage::Image img;
//   if (!gameimage::Load(path, img)) ...            // PE file -> SizeOfImage bytes, sections at their virtual addresses
//   gameimage::Table().clear();
//   gameimage::Add(img, kSomeAnchor, layout);       // hash -> base + rva of that layout (what the game's table would say)
//   gamebuild::Env env = gameimage::MakeEnv(img);   // version from the file, resolver = the table above
//   gamebuild::Env other = gameimage::MakeEnv(img, {3, 0, 88, 1});   // the same code under a version the mod does not know
//
// Windows only (the version resource is read with the Windows API).

#include "../src/GameBuild.hpp"

#include <fstream>
#include <iterator>
#include <map>
#include <string>
#include <vector>

#pragma comment(lib, "version.lib")

namespace utpp::gameimage
{
struct Image
{
    std::vector<uint8_t> mem; // SizeOfImage bytes
    uint32_t textVa = 0, textSize = 0;
    gamebuild::FileVersion version;
    const uint8_t* Base() const
    {
        return mem.data();
    }
};

inline gamebuild::FileVersion FileVersionOf(const char* aPath)
{
    gamebuild::FileVersion v;
    DWORD dummy = 0;
    const DWORD size = GetFileVersionInfoSizeA(aPath, &dummy);
    if (size == 0)
        return v;
    std::vector<uint8_t> data(size);
    if (!GetFileVersionInfoA(aPath, 0, size, data.data()))
        return v;
    VS_FIXEDFILEINFO* ffi = nullptr;
    UINT len = 0;
    if (!VerQueryValueA(data.data(), "\\", reinterpret_cast<void**>(&ffi), &len) || !ffi || len < sizeof(VS_FIXEDFILEINFO))
        return v;
    v.major = HIWORD(ffi->dwFileVersionMS);
    v.minor = LOWORD(ffi->dwFileVersionMS);
    v.build = HIWORD(ffi->dwFileVersionLS);
    v.revision = LOWORD(ffi->dwFileVersionLS);
    return v;
}

inline bool Load(const char* aPath, Image& aImage)
{
    std::ifstream in(aPath, std::ios::binary);
    if (!in)
        return false;
    std::vector<uint8_t> f((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (f.size() < 0x400 || f[0] != 'M' || f[1] != 'Z')
        return false;
    auto rd32 = [&](size_t o) { uint32_t v = 0; if (o + 4 <= f.size()) std::memcpy(&v, f.data() + o, 4); return v; };
    auto rd16 = [&](size_t o) { uint16_t v = 0; if (o + 2 <= f.size()) std::memcpy(&v, f.data() + o, 2); return v; };
    const uint32_t pe = rd32(0x3C);
    if (rd32(pe) != 0x00004550)
        return false;
    const uint16_t ns = rd16(pe + 6);
    const uint16_t optSize = rd16(pe + 20);
    const uint32_t sizeOfImage = rd32(pe + 24 + 56);
    const uint32_t sizeOfHeaders = rd32(pe + 24 + 60);
    aImage.mem.assign(sizeOfImage, 0);
    if (sizeOfHeaders <= f.size() && sizeOfHeaders <= sizeOfImage)
        std::memcpy(aImage.mem.data(), f.data(), sizeOfHeaders); // the headers, so that code reading them works
    aImage.textVa = aImage.textSize = 0;
    for (uint16_t i = 0; i < ns; ++i)
    {
        const size_t o = pe + 24 + optSize + 40u * i;
        char name[9] = {};
        std::memcpy(name, f.data() + o, 8);
        const uint32_t vsize = rd32(o + 8), va = rd32(o + 12), rawSize = rd32(o + 16), raw = rd32(o + 20);
        size_t n = rawSize < vsize ? rawSize : vsize;
        if (raw >= f.size())
            continue;
        if (raw + n > f.size())
            n = f.size() - raw;
        if (static_cast<size_t>(va) + n <= aImage.mem.size())
            std::memcpy(aImage.mem.data() + va, f.data() + raw, n);
        if (std::strcmp(name, ".text") == 0)
        {
            aImage.textVa = va;
            aImage.textSize = vsize;
        }
    }
    aImage.version = FileVersionOf(aPath);
    return aImage.textSize != 0;
}

// The address table of the test: hash -> address inside the loaded copy.
inline std::map<uint32_t, uintptr_t>& Table()
{
    static std::map<uint32_t, uintptr_t> s_table;
    return s_table;
}

inline uintptr_t TableResolve(uint32_t aHash)
{
    const auto it = Table().find(aHash);
    return it == Table().end() ? 0 : it->second;
}

// Puts the anchor into the table as the game's own table would list it for the build of that layout.
inline void Add(const Image& aImage, const gamebuild::Anchor& aAnchor, gamebuild::Layout aLayout)
{
    const uint32_t rva = aAnchor.rva[gamebuild::Index(aLayout)];
    if (aAnchor.hash && rva)
        Table()[aAnchor.hash] = reinterpret_cast<uintptr_t>(aImage.Base()) + rva;
}

inline gamebuild::Env MakeEnv(const Image& aImage, bool aWithTable = true)
{
    gamebuild::Env env;
    env.base = aImage.Base();
    env.size = static_cast<uint32_t>(aImage.mem.size());
    env.version = aImage.version;
    env.resolve = aWithTable ? &TableResolve : nullptr;
    return env;
}

inline gamebuild::Env MakeEnv(const Image& aImage, gamebuild::FileVersion aVersion, bool aWithTable = true)
{
    gamebuild::Env env = MakeEnv(aImage, aWithTable);
    env.version = aVersion;
    return env;
}

// Number of places in the code section where the bytes match (masked bytes are not compared).
inline int CountInText(const Image& aImage, const gamebuild::Bytes& aBytes)
{
    if (!aBytes.data || aBytes.size == 0 || aImage.textSize < aBytes.size)
        return 0;
    int n = 0;
    const uint8_t* text = aImage.mem.data() + aImage.textVa;
    const uint8_t first = aBytes.data[0];
    const bool firstFixed = !aBytes.mask || aBytes.mask[0] == 0xFF;
    for (uint32_t i = 0; i + aBytes.size <= aImage.textSize; ++i)
    {
        if (firstFixed && text[i] != first)
            continue;
        bool ok = true;
        for (uint16_t k = 0; k < aBytes.size && ok; ++k)
        {
            const uint8_t m = aBytes.mask ? aBytes.mask[k] : 0xFF;
            ok = (text[i + k] & m) == (aBytes.data[k] & m);
        }
        if (ok)
            ++n;
    }
    return n;
}
} // namespace utpp::gameimage

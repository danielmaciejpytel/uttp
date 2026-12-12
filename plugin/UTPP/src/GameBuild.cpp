// The running game for GameBuild.hpp: image, file version, address table.
#include "GameBuild.hpp"

#include <atomic>
#include <mutex>
#include <vector>

namespace utpp::gamebuild
{
namespace
{
std::atomic<uint16_t> g_active{0}; // low byte: layout, bit 8: exact

uint32_t ImageSize(const uint8_t* aBase)
{
    __try
    {
        const auto* dos = reinterpret_cast<const IMAGE_DOS_HEADER*>(aBase);
        if (dos->e_magic != IMAGE_DOS_SIGNATURE)
            return 0;
        const auto* nt = reinterpret_cast<const IMAGE_NT_HEADERS64*>(aBase + dos->e_lfanew);
        if (nt->Signature != IMAGE_NT_SIGNATURE)
            return 0;
        return nt->OptionalHeader.SizeOfImage;
    }
    __except (EXCEPTION_EXECUTE_HANDLER)
    {
        return 0;
    }
}
} // namespace

FileVersion ReadRunningVersion()
{
    wchar_t path[MAX_PATH * 2] = {};
    const DWORD len = GetModuleFileNameW(nullptr, path, static_cast<DWORD>(std::size(path)));
    if (len == 0 || len >= std::size(path))
        return {};
    DWORD dummy = 0;
    const DWORD size = GetFileVersionInfoSizeW(path, &dummy);
    if (size == 0)
        return {};
    std::vector<uint8_t> data(size);
    if (!GetFileVersionInfoW(path, 0, size, data.data()))
        return {};
    VS_FIXEDFILEINFO* ffi = nullptr;
    UINT ffiLen = 0;
    if (!VerQueryValueW(data.data(), L"\\", reinterpret_cast<void**>(&ffi), &ffiLen) || !ffi || ffiLen < sizeof(VS_FIXEDFILEINFO))
        return {};
    FileVersion v;
    v.major = HIWORD(ffi->dwFileVersionMS);
    v.minor = LOWORD(ffi->dwFileVersionMS);
    v.build = HIWORD(ffi->dwFileVersionLS);
    v.revision = LOWORD(ffi->dwFileVersionLS);
    return v;
}

const Env& Running()
{
    static Env s_env;
    static std::once_flag s_once;
    std::call_once(s_once, [] {
        s_env.base = reinterpret_cast<const uint8_t*>(GetModuleHandleW(nullptr));
        s_env.size = s_env.base ? ImageSize(s_env.base) : 0;
        s_env.version = ReadRunningVersion();
        s_env.resolve = ResolverPresent() ? &ResolveHash : nullptr;
    });
    return s_env;
}

Selected Active()
{
    const uint16_t v = g_active.load(std::memory_order_acquire);
    Selected s;
    s.layout = static_cast<Layout>(v & 0xFF);
    s.exact = (v & 0x100) != 0;
    return s;
}

void SetActive(Selected aSelected)
{
    g_active.store(static_cast<uint16_t>(static_cast<uint16_t>(aSelected.layout) | (aSelected.exact ? 0x100 : 0)),
                   std::memory_order_release);
}
} // namespace utpp::gamebuild

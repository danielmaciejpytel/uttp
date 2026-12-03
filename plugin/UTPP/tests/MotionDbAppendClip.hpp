#pragma once
// Tests only: appends entry-less clips (no DENT entry, db mask 0) to a .utppmm v2 byte image. Each new clip copies the first frames of
// an existing clip (every per-frame section: FFLG, CURV, RTZ_, POSE, ROOT, CONT, SCAL) under a new name, looping or not; the sections
// are laid out again in their order (16-byte aligned) and both CRCs are fixed. Existing clips, frames, rows and features keep their
// bytes and indices (the new frames and clips follow the old ones).

#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>
#include <vector>

#include "../src/mm/MotionDatabase.hpp"

namespace utpp::test
{
struct AppendSpec
{
    uint32_t source = 0;       // clip whose frames are copied
    std::string name;          // new clip name
    uint32_t frames = 0;       // 0 = all frames of the source
    bool loop = false;         // kClipLoop + loopPeriod = frames - 1
};

inline bool AppendClips(std::vector<uint8_t>& aBytes, const std::vector<AppendSpec>& aSpecs, std::string& aErr)
{
    using namespace utpp::mm::motion;
    struct Sec
    {
        uint32_t id = 0, count = 0, elem = 0, reserved = 0;
        uint64_t offset = 0, size = 0;
    };
    static_assert(sizeof(Sec) == 32);
    if (aBytes.size() < kHeaderSize)
        return aErr = "too small", false;
    MotionHeader h;
    std::memcpy(&h, aBytes.data(), sizeof h);
    std::vector<Sec> secs(h.numSections);
    std::vector<std::vector<uint8_t>> data(h.numSections);
    auto idOf = [](const char* s) { uint32_t v; std::memcpy(&v, s, 4); return v; };
    int iStrs = -1, iClip = -1, iClp2 = -1;
    for (uint32_t i = 0; i < h.numSections; ++i)
    {
        std::memcpy(&secs[i], aBytes.data() + kHeaderSize + 32ull * i, 32);
        data[i].assign(aBytes.begin() + static_cast<ptrdiff_t>(secs[i].offset),
                       aBytes.begin() + static_cast<ptrdiff_t>(secs[i].offset + secs[i].size));
        if (secs[i].id == idOf("STRS")) iStrs = static_cast<int>(i);
        if (secs[i].id == idOf("CLIP")) iClip = static_cast<int>(i);
        if (secs[i].id == idOf("CLP2")) iClp2 = static_cast<int>(i);
    }
    if (iStrs < 0 || iClip < 0 || iClp2 < 0)
        return aErr = "missing STRS / CLIP / CLP2", false;
    const char* perFrame[] = {"FFLG", "CURV", "RTZ_", "POSE", "ROOT", "CONT", "SCAL"};
    for (const AppendSpec& sp : aSpecs)
    {
        if (sp.source >= h.numClips)
            return aErr = "bad source clip", false;
        MotionClipRecord src;
        std::memcpy(&src, data[iClip].data() + 32ull * sp.source, 32);
        Clip2Record src2;
        std::memcpy(&src2, data[iClp2].data() + 32ull * sp.source, 32);
        const uint32_t n = sp.frames && sp.frames < src.numFrames ? sp.frames : src.numFrames;
        auto& strs = data[iStrs];
        const uint32_t nameOff = static_cast<uint32_t>(strs.size());
        strs.insert(strs.end(), sp.name.begin(), sp.name.end());
        strs.push_back('\0');
        while (strs.size() % 4)
            strs.push_back('\0');
        MotionClipRecord c = src;
        c.nameOff = nameOff;
        c.firstFrame = h.numFrames;
        c.numFrames = n;
        c.flags = sp.loop ? (src.flags | kClipLoop) : (src.flags & ~kClipLoop);
        c.loopPeriod = sp.loop ? n - 1 : 0;
        c.numSelectable = 0;
        c.dbMask = 0;
        Clip2Record c2 = src2;
        c2.firstEvent = 0;
        c2.numEvents = 0;
        c2.lengthS = static_cast<float>(n - 1) / h.fps;
        const auto* pc = reinterpret_cast<const uint8_t*>(&c);
        const auto* pc2 = reinterpret_cast<const uint8_t*>(&c2);
        data[iClip].insert(data[iClip].end(), pc, pc + 32);
        data[iClp2].insert(data[iClp2].end(), pc2, pc2 + 32);
        for (uint32_t i = 0; i < h.numSections; ++i)
            for (const char* pf : perFrame)
                if (secs[i].id == idOf(pf))
                {
                    const size_t e = secs[i].elem;
                    const size_t from = static_cast<size_t>(src.firstFrame) * e;
                    std::vector<uint8_t> copy(data[i].begin() + static_cast<ptrdiff_t>(from),
                                              data[i].begin() + static_cast<ptrdiff_t>(from + n * e));
                    data[i].insert(data[i].end(), copy.begin(), copy.end());
                }
        h.numFrames += n;
        h.numClips += 1;
    }
    // counts and layout
    uint64_t cursor = kHeaderSize + 32ull * h.numSections;
    for (uint32_t i = 0; i < h.numSections; ++i)
    {
        Sec& s = secs[i];
        s.size = data[i].size();
        if (s.elem)
            s.count = static_cast<uint32_t>(s.size / s.elem);
        cursor = (cursor + 15) & ~15ull;
        s.offset = cursor;
        cursor += s.size;
    }
    std::vector<uint8_t> out(static_cast<size_t>(cursor), 0);
    for (uint32_t i = 0; i < h.numSections; ++i)
    {
        std::memcpy(out.data() + kHeaderSize + 32ull * i, &secs[i], 32);
        if (!data[i].empty())
            std::memcpy(out.data() + secs[i].offset, data[i].data(), data[i].size());
    }
    h.fileSize = out.size();
    h.payloadCrc32 = Crc32(out.data() + kHeaderSize, out.size() - kHeaderSize);
    h.headerCrc32 = 0;
    h.headerCrc32 = Crc32(reinterpret_cast<const uint8_t*>(&h), kHeaderSize);
    std::memcpy(out.data(), &h, sizeof h);
    aBytes.swap(out);
    return true;
}
} // namespace utpp::test

// Offline test of src/input/NativeInputCore.hpp: the places of the native locomotion input reader, the anim variable setter, the
// obstacle record mirror and the native handler table per code layout, checked on copies of the game executables, the steps the
// module does itself where the game inlined a function, the arming TTL and the unit clamp.
//
// Arguments: path of the 2.50 executable copy, path of the 2.51 copy (a path that does not exist is skipped). For each layout the
// checks also run on an image that is assembled from the piece tables (so a machine without the copies still proves that the
// checks refuse every change).
//   reference build: every part passes, every address is base + the known RVA;
//   the same code under an unknown version number: found through the address table, same addresses; refused without the table,
//     with an anchor missing, or with an anchor that points elsewhere;
//   a changed byte at every place that is compared, and a retargeted relative field: the part refuses, the other parts do not.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "../src/input/ApproachCore.hpp"
#include "../src/input/LocomotionCore.hpp"
#include "../src/input/NativeInputCore.hpp"
#include "GameImage.hpp"
#include "TestCheck.hpp"

namespace nin = utpp::freemove::nativein;
namespace gb = utpp::gamebuild;
namespace gameimage = utpp::gameimage;
using namespace utpp::freemove::nativein;

using testcheck::failonly::Check;
using testcheck::failonly::g_pass;
using testcheck::failonly::g_fail;

using gb::Layout;
using gb::Selected;

namespace
{
// The first 0x130 bytes of the 2.50 dispatcher (the synthetic 2.50 image has no other source for the scan).
const uint8_t kCode[] = {
    0x48, 0x8b, 0xc4, 0x48, 0x89, 0x58, 0x08, 0x48, 0x89, 0x68, 0x10, 0x48, 0x89, 0x70, 0x18, 0x48, 0x89, 0x78,
    0x20, 0x41, 0x56, 0x48, 0x83, 0xec, 0x30, 0x8b, 0x81, 0xa8, 0x00, 0x00, 0x00, 0x49, 0x8b, 0xe8, 0x4c, 0x8b,
    0xf2, 0xa8, 0x02, 0x74, 0x6a, 0x48, 0x8b, 0x01, 0xff, 0x50, 0x18, 0x8b, 0xc8, 0x48, 0x8d, 0x05, 0xb8, 0x73,
    0xd8, 0xff, 0x48, 0x8b, 0x9c, 0xc8, 0x30, 0xbd, 0xb3, 0x03, 0x48, 0x85, 0xdb, 0x0f, 0x84, 0xdc, 0x00, 0x00,
    0x00, 0x49, 0x8b, 0x06, 0x49, 0x8b, 0xce, 0xff, 0x50, 0x10, 0x49, 0x8b, 0x16, 0x49, 0x8b, 0xce, 0x48, 0x8b,
    0xf8, 0xff, 0x52, 0x08, 0x49, 0x8b, 0x4e, 0x18, 0x4c, 0x8b, 0xc0, 0x48, 0x85, 0xc9, 0x0f, 0x84, 0x85, 0x00,
    0x00, 0x00, 0x4c, 0x8b, 0xcf, 0x48, 0x8b, 0xd5, 0xff, 0xd3, 0xb0, 0x01, 0x48, 0x8b, 0x5c, 0x24, 0x40, 0x48,
    0x8b, 0x6c, 0x24, 0x48, 0x48, 0x8b, 0x74, 0x24, 0x50, 0x48, 0x8b, 0x7c, 0x24, 0x58, 0x48, 0x83, 0xc4, 0x30,
    0x41, 0x5e, 0xc3, 0x48, 0x8b, 0x7a, 0x18, 0x48, 0x85, 0xff, 0x0f, 0x84, 0x29, 0xb2, 0x1c, 0x02, 0x48, 0x8b,
    0x01, 0xeb, 0x10, 0x49, 0x8b, 0x7e, 0x20, 0x48, 0x8b, 0x01, 0x48, 0x85, 0xff, 0x0f, 0x84, 0x61, 0xb3, 0x1c,
    0x02, 0xff, 0x50, 0x18, 0x8b, 0xc8, 0x48, 0x8d, 0x05, 0x2f, 0x73, 0xd8, 0xff, 0x48, 0x8b, 0xb4, 0xc8, 0x30,
    0xbd, 0xb7, 0x03, 0x48, 0x85, 0xf6, 0x74, 0x57, 0x49, 0x8b, 0x06, 0x49, 0x8b, 0xce, 0xff, 0x50, 0x10, 0x49,
    0x8b, 0x16, 0x49, 0x8b, 0xce, 0x48, 0x8b, 0xd8, 0xff, 0x52, 0x08, 0x4c, 0x8b, 0xcb, 0x48, 0x8b, 0xd5, 0x4c,
    0x8b, 0xc0, 0x48, 0x8b, 0xcf, 0xff, 0xd6, 0xeb, 0x83, 0x49, 0x8b, 0x4e, 0x28, 0x48, 0x85, 0xc9, 0x74, 0x22,
    0x48, 0x8b, 0x05, 0xd5, 0x2f, 0x8c, 0x03, 0x48, 0x3b, 0xc1, 0x75, 0x09, 0x49, 0x8b, 0x4e, 0x20, 0xe9, 0x5d,
    0xff, 0xff, 0xff, 0x48, 0x8b, 0x51, 0x10, 0x48, 0x85, 0xd2, 0x0f, 0x85, 0x6a, 0xb0, 0x1c, 0x02, 0x33, 0xc9,
    0xe9, 0x49, 0xff, 0xff, 0xff, 0x32, 0xc0, 0xe9, 0x4c, 0xff, 0xff, 0xff, 0x48, 0x8b, 0x44, 0x24};
struct Res
{
    bool ok = false;
    nin::Addresses a;
    std::string why;
};

Res Run(const gb::Env& aEnv, Selected aSel)
{
    Res r;
    r.ok = nin::Check(aEnv, aSel, r.a, r.why);
    return r;
}

void FillTable(const gameimage::Image& aImage, Layout aLayout)
{
    gameimage::Table().clear();
    for (const gb::Anchor* a : nin::kAnchors)
        gameimage::Add(aImage, *a, aLayout);
}

uintptr_t Known(const gameimage::Image& aImage, const gb::Anchor& aAnchor, size_t aLayout)
{
    return aAnchor.rva[aLayout] ? reinterpret_cast<uintptr_t>(aImage.Base()) + aAnchor.rva[aLayout] : 0;
}

bool AddressesAreKnown(const gameimage::Image& aImage, size_t i, const nin::Addresses& a)
{
    const uintptr_t callerAt = Known(aImage, nin::kFnReaderCaller, i) + nin::kPcReaderCaller.site.offset[i] + 3;
    return a.table == Known(aImage, nin::kDataMemberHandlers, i) && a.counter == Known(aImage, nin::kDataHandlerCount, i) &&
           a.dispatcher == Known(aImage, nin::kFnDispatcher, i) && a.reader == Known(aImage, nin::kFnReader, i) &&
           a.readerCall == callerAt && a.handler == Known(aImage, nin::kFnActionValue, i) &&
           a.keyX == Known(aImage, nin::kDataAnimKeyX, i) && a.keyY == Known(aImage, nin::kDataAnimKeyY, i) &&
           a.animSet == Known(aImage, nin::kFnAnimSet, i) &&
           a.animVtable == (i == 1 ? Known(aImage, nin::kDataAnimEntryVtable, i) : 0) &&
           a.recordLookup == Known(aImage, nin::kFnRecordLookup, i) && a.mirrorLeaf == Known(aImage, nin::kFnRecordMirror, i) &&
           a.animSetInline == (i == 1) && a.mirrorInline == (i == 1);
}

struct Range
{
    const nin::Piece* piece;
    uint32_t lo, hi;
};

std::vector<Range> RangesOf(size_t i)
{
    std::vector<Range> out;
    for (const nin::Piece* p : nin::kPieces)
    {
        if (!p->bytes[i].size)
            continue;
        const uint32_t lo = p->site.anchor.rva[i] + p->site.offset[i];
        out.push_back({p, lo, lo + p->bytes[i].size});
    }
    return out;
}

// A changed byte inside a piece (a compared byte, or one byte of a relative field: the target moves) is refused by the part of
// that piece, and by the parts of the other pieces that share the byte, and by nothing else.
void MutationSweep(gameimage::Image& aImage, Layout aLayout, const std::string& aTag)
{
    const size_t i = gb::Index(aLayout);
    FillTable(aImage, aLayout);
    const gb::Env env = gameimage::MakeEnv(aImage);
    const Selected sel{aLayout, true};
    const std::vector<Range> ranges = RangesOf(i);
    int mutations = 0, wrong = 0;
    for (const Range& r : ranges)
    {
        for (uint32_t addr = r.lo; addr < r.hi; ++addr)
        {
            bool hit[4] = {false, false, false, false};
            for (const Range& q : ranges)
                if (addr >= q.lo && addr < q.hi)
                    hit[static_cast<size_t>(q.piece->group)] = true;
            aImage.mem[addr] ^= 0x01;
            const Res res = Run(env, sel);
            aImage.mem[addr] ^= 0x01;
            ++mutations;
            const bool expect = res.a.tableOk == !hit[static_cast<size_t>(nin::Group::Table)] &&
                                res.a.readerOk == !hit[static_cast<size_t>(nin::Group::Reader)] &&
                                res.a.animOk == !(hit[static_cast<size_t>(nin::Group::Anim)] || hit[static_cast<size_t>(nin::Group::Reader)]) &&
                                res.a.mirrorOk == !hit[static_cast<size_t>(nin::Group::Mirror)] && !res.ok && !res.why.empty();
            if (!expect && ++wrong <= 5)
                std::printf("  sweep: %s +%u (rva 0x%X): table=%d reader=%d anim=%d mirror=%d ok=%d why=[%s]\n", r.piece->name,
                            addr - r.lo, addr, res.a.tableOk, res.a.readerOk, res.a.animOk, res.a.mirrorOk, res.ok, res.why.c_str());
        }
    }
    Check(wrong == 0, aTag + "every changed byte of every piece is refused by its part only (" + std::to_string(mutations) +
                          " changes, " + std::to_string(wrong) + " wrong)");
    Check(mutations > 300, aTag + "the sweep covered the pieces");
    std::printf("INFO %s%d changed bytes tried\n", aTag.c_str(), mutations);
    Check(Run(env, sel).ok, aTag + "the restored image passes again");
}

// The member table read of the dispatcher: every byte of the sequence matters to the scan.
void DispatcherSweep(gameimage::Image& aImage, Layout aLayout, const std::string& aTag)
{
    const size_t i = gb::Index(aLayout);
    FillTable(aImage, aLayout);
    const gb::Env env = gameimage::MakeEnv(aImage);
    const Selected sel{aLayout, true};
    const uint32_t dispatcher = nin::kFnDispatcher.rva[i];
    const uint32_t table = nin::kDataMemberHandlers.rva[i];
    int found = -1;
    for (uint32_t k = 0; k + 20 <= nin::kDispatcherScanBytes && found < 0; ++k)
    {
        const uint8_t* c = aImage.mem.data() + dispatcher + k;
        uint32_t disp = 0;
        std::memcpy(&disp, c + 16, 4);
        if (c[0] == 0xFF && c[1] == 0x50 && c[2] == 0x18 && c[3] == 0x8B && c[4] == 0xC8 && c[5] == 0x48 && c[6] == 0x8D &&
            c[7] == 0x05 && c[12] == 0x48 && c[13] == 0x8B && (c[14] & 0xC7) == 0x84 && c[15] == 0xC8 && disp == table)
            found = static_cast<int>(k);
    }
    Check(found >= 0, aTag + "the dispatcher reads the member handler table");
    if (found < 0)
        return;
    int refused = 0;
    for (int k = 0; k < 20; ++k)
    {
        aImage.mem[dispatcher + found + k] ^= 0x01;
        const Res res = Run(env, sel);
        aImage.mem[dispatcher + found + k] ^= 0x01;
        refused += !res.a.tableOk && res.a.readerOk && !res.ok;
    }
    Check(refused == 20, aTag + "every byte of the dispatcher's member table read matters (" + std::to_string(refused) + " / 20)");
    Check(Run(env, sel).ok, aTag + "dispatcher image restored");
}

void TestLayoutImage(gameimage::Image& aImage, Layout aLayout, const std::string& aName, bool aReal)
{
    const std::string tag = std::string("[") + gb::Name(aLayout) + (aReal ? " exe" : " synthetic") + "] ";
    (void)aName;
    const size_t i = gb::Index(aLayout);
    Check(aImage.version == gb::kReference[i], tag + "the image is the reference build of the layout (file version)");

    // reference build, with the address table of that build
    FillTable(aImage, aLayout);
    gb::Env env = gameimage::MakeEnv(aImage);
    Res r = Run(env, Selected{aLayout, true});
    Check(r.ok && r.why.empty() && r.a.tableOk && r.a.readerOk && r.a.animOk && r.a.mirrorOk,
          tag + "reference build: every part passes (" + r.why + ")");
    Check(AddressesAreKnown(aImage, i, r.a), tag + "reference build: every address is the known RVA");
    Check(r.a.scan.tableReads == 1 && r.a.scan.reads == 2, tag + "the dispatcher scan finds both tables once");

    // reference build without the address table (not needed for a known build)
    {
        const gb::Env noTable = gameimage::MakeEnv(aImage, false);
        const Res n = Run(noTable, Selected{aLayout, true});
        Check(n.ok && AddressesAreKnown(aImage, i, n.a), tag + "reference build without the address table passes");
    }

    // the same code under an unknown version number: found through the address table
    const gb::FileVersion other{3, 0, 99, 7};
    const gb::Env unknown = gameimage::MakeEnv(aImage, other);
    r = Run(unknown, Selected{aLayout, false});
    Check(r.ok && AddressesAreKnown(aImage, i, r.a), tag + "unknown version: same places through the address table (" + r.why + ")");

    // unknown version without the table: refused, every part
    {
        const gb::Env bare = gameimage::MakeEnv(aImage, other, false);
        const Res n = Run(bare, Selected{aLayout, false});
        Check(!n.ok && !n.a.tableOk && !n.a.readerOk && !n.a.animOk && !n.a.mirrorOk,
              tag + "unknown version without the address table is refused");
        Check(!n.why.empty() && !n.a.tableWhy.empty() && !n.a.readerWhy.empty() && !n.a.mirrorWhy.empty(),
              tag + "every refused part says why");
    }

    // no selection at all
    Check(!Run(unknown, Selected{}).ok, tag + "no layout selected is refused");

    // unknown version: one anchor missing from the table, or pointing one byte off: refused
    int missingRefused = 0, offRefused = 0, anchors = 0;
    std::string unrefused;
    for (const gb::Anchor* a : nin::kAnchors)
    {
        // 2.50 does not use these (the 2.51 pieces point at them)
        const bool unusedIn250 = a == &nin::kDataAnimEntryVtable || a == &nin::kDataStaticHandlers || a == &nin::kDataFloatOne ||
                                 a == &nin::kDataMemberFunctionVtable || a == &nin::kFnMemberFunctionCtor;
        if (!a->rva[i] || (i == 0 && unusedIn250))
            continue;
        ++anchors;
        FillTable(aImage, aLayout);
        gameimage::Table().erase(a->hash);
        const bool missing = !Run(unknown, Selected{aLayout, false}).ok;
        missingRefused += missing;
        FillTable(aImage, aLayout);
        gameimage::Table()[a->hash] += 1;
        // 2.50 as before: the dispatcher is proven by the scan of its first bytes (it does not depend on where the window starts) and
        // nothing compares code at the registration counter (the 2.51 constructor piece does)
        const bool offExempt = i == 0 && (a == &nin::kFnDispatcher || a == &nin::kDataHandlerCount);
        const bool off = offExempt || !Run(unknown, Selected{aLayout, false}).ok;
        offRefused += off;
        if (!missing || !off)
            unrefused += std::string(" ") + std::to_string(a->hash) + (missing ? "" : "(missing)") + (off ? "" : "(off)");
    }
    FillTable(aImage, aLayout);
    Check(anchors >= 12 && missingRefused == anchors, tag + "an anchor missing from the table is refused (" +
                                                           std::to_string(missingRefused) + " / " + std::to_string(anchors) + ")");
    Check(offRefused == anchors, tag + "an anchor one byte off is refused (" + std::to_string(offRefused) + " / " +
                                     std::to_string(anchors) + ")" + unrefused);

    // the version number of the other build on this code: the layout of that build is checked and refused
    const Layout otherLayout = aLayout == Layout::L250 ? Layout::L251 : Layout::L250;
    FillTable(aImage, aLayout);
    r = Run(gameimage::MakeEnv(aImage), Selected{otherLayout, true});
    Check(!r.ok && !r.a.readerOk, tag + "the other layout's expectations on this code are refused");

    MutationSweep(aImage, aLayout, tag);
    DispatcherSweep(aImage, aLayout, tag);

    if (aReal)
    {
        // The pieces are found through their anchors and compared with their relative fields resolved; being unique in the code
        // section is more. Every piece of 24 bytes or more is unique in both layouts.
        int nonUnique = 0;
        std::string names;
        for (const nin::Piece* p : nin::kPieces)
        {
            if (!p->bytes[i].size)
                continue;
            const int n = gameimage::CountInText(aImage, p->bytes[i]);
            Check(n >= 1, tag + "piece present in the code section: " + p->name);
            if (n > 1 && p->bytes[i].size >= 24)
            {
                ++nonUnique;
                names += std::string(" ") + p->name + "=" + std::to_string(n);
            }
        }
        Check(nonUnique == 0, tag + "every piece of 24 bytes or more is unique in the code section" + names);
        if (!names.empty())
            std::printf("INFO %sseveral places in the code section:%s\n", tag.c_str(), names.c_str());
    }
}

// The image assembled from the piece tables: pieces at their places, relative fields resolved to their targets.
gameimage::Image MakeSynthetic(Layout aLayout)
{
    const size_t i = gb::Index(aLayout);
    gameimage::Image img;
    uint32_t top = 0;
    for (const gb::Anchor* a : nin::kAnchors)
        top = std::max(top, a->rva[i]);
    for (const Range& r : RangesOf(i))
        top = std::max(top, r.hi);
    img.mem.assign(static_cast<size_t>(top) + 0x10000, 0xCC);
    img.version = gb::kReference[i];
    if (aLayout == Layout::L250)
        std::memcpy(img.mem.data() + nin::kFnDispatcher.rva[i], kCode, sizeof(kCode));
    for (const Range& r : RangesOf(i))
    {
        const gb::Bytes& b = r.piece->bytes[i];
        for (uint16_t k = 0; k < b.size; ++k)
            if (!b.mask || b.mask[k])
                img.mem[r.lo + k] = b.data[k];
    }
    for (const Range& r : RangesOf(i))
    {
        for (uint8_t k = 0; k < r.piece->relCount[i]; ++k)
        {
            const nin::Rel& rel = r.piece->rels[i][k];
            const uint32_t field = r.lo + rel.off;
            const uint32_t target = rel.target.anchor.rva[i] + rel.target.offset[i];
            uint32_t value = 0;
            if (rel.kind == nin::RelKind::ImageRva)
                value = target;
            else if (rel.kind == nin::RelKind::ImageBase)
                value = static_cast<uint32_t>(0 - (field + 4));
            else
                value = static_cast<uint32_t>(static_cast<int64_t>(target) - static_cast<int64_t>(field + 4));
            std::memcpy(img.mem.data() + field, &value, 4);
        }
    }
    return img;
}

void TestImageFile(const char* aPath, Layout aLayout)
{
    gameimage::Image img;
    if (!gameimage::Load(aPath, img))
    {
        Check(false, std::string("[") + gb::Name(aLayout) + "] the executable copy loads");
        return;
    }
    TestLayoutImage(img, aLayout, aPath, true);
}

void TestTables()
{
    // the tables are consistent
    for (size_t i = 0; i < gb::kLayouts; ++i)
    {
        for (const nin::Piece* p : nin::kPieces)
        {
            const gb::Bytes& b = p->bytes[i];
            if (!b.size)
                continue;
            Check(p->site.anchor.rva[i] != 0, std::string("the anchor of ") + p->name + " exists in layout " + std::to_string(i));
            // the masked bytes are exactly the relative fields
            std::vector<bool> fields(b.size, false);
            for (uint8_t k = 0; k < p->relCount[i]; ++k)
                for (uint16_t j = 0; j < 4; ++j)
                    fields[p->rels[i][k].off + j] = true;
            bool same = true;
            for (uint16_t k = 0; k < b.size; ++k)
                same = same && (fields[k] == (b.mask && b.mask[k] == 0));
            Check(same, std::string("the masked bytes of ") + p->name + " are its relative fields (layout " + std::to_string(i) + ")");
        }
    }
    // the registration counter lies behind the member table in 2.50 only
    Check(nin::kDataHandlerCount.rva[0] == nin::kDataMemberHandlers.rva[0] + 0x40000 &&
              nin::kDataHandlerCount.rva[1] != nin::kDataMemberHandlers.rva[1] + 0x40000,
          "the registration counter is behind the member table in 2.50 and elsewhere in 2.51");
    // a layout without a reference anchor RVA is not used by a piece
    Check(nin::kFnInputLookup.rva[1] == 0 && nin::kFnAnimSet.rva[1] == 0 && nin::kFnRecordMirror.rva[1] == 0,
          "the functions that 2.51 inlined have no 2.51 address");
}

void TestVerdicts()
{
    gameimage::Image img = MakeSynthetic(Layout::L251);
    FillTable(img, Layout::L251);
    const gb::Env env = gameimage::MakeEnv(img);
    Res r = Run(env, Selected{Layout::L251, true});
    Check(r.ok, "verdicts: synthetic 2.51 image passes");
    nin::Verdict v = nin::VerifyReader(r.a, r.a.handler, nin::kHashMoveX, nin::kHashMoveY);
    Check(v.ok && v.animOk, "reader verdict: proven with the handler the slot proof found");
    v = nin::VerifyReader(r.a, r.a.handler + 0x10, nin::kHashMoveX, nin::kHashMoveY);
    Check(!v.ok && !v.animOk, "reader verdict: another handler address fails closed");
    v = nin::VerifyReader(r.a, 0, nin::kHashMoveX, nin::kHashMoveY);
    Check(!v.ok, "reader verdict: no handler fails closed");
    v = nin::VerifyReader(r.a, r.a.handler, nin::kHashMoveX ^ 1, nin::kHashMoveY);
    Check(!v.ok, "reader verdict: wrong MoveX hash fails closed");
    v = nin::VerifyReader(r.a, r.a.handler, nin::kHashMoveX, nin::kHashMoveY + 1);
    Check(!v.ok, "reader verdict: wrong MoveY hash fails closed");
    nin::Addresses broken = r.a;
    broken.readerOk = false;
    broken.readerWhy = "reader prologue: found [00]";
    v = nin::VerifyReader(broken, r.a.handler, nin::kHashMoveX, nin::kHashMoveY);
    Check(!v.ok && !v.animOk && v.why == broken.readerWhy, "reader verdict: a failed code check fails closed and says why");
    broken = r.a;
    broken.animOk = false;
    broken.animWhy = "anim variable X block: found [00]";
    v = nin::VerifyReader(broken, r.a.handler, nin::kHashMoveX, nin::kHashMoveY);
    Check(v.ok && !v.animOk && v.why == broken.animWhy, "reader verdict: without the anim proof the reader hook stays, the anim rewrite is off");
    Check(nin::VerifyRecordMirror(r.a).ok, "mirror verdict: proven");
    broken = r.a;
    broken.mirrorOk = false;
    broken.mirrorWhy = "record lookup prologue: found [00]";
    Check(!nin::VerifyRecordMirror(broken).ok && nin::VerifyRecordMirror(broken).why == broken.mirrorWhy,
          "mirror verdict: a failed code check leaves the mirror off");
    Check(!nin::VerifyRecordMirror(nin::Addresses{}).ok && !nin::VerifyReader(nin::Addresses{}, 0, nin::kHashMoveX, nin::kHashMoveY).ok,
          "verdicts: an unchecked module is not proven");
}

// ---- the steps on the reader's data (2.51: the setter and the mirror leaf are inlined in the reader) ----
float g_stored = 0.0f;
int g_setCalls = 0;
void FakeSet(void* aEntry, float aValue)
{
    ++g_setCalls;
    g_stored = aValue;
    std::memcpy(static_cast<uint8_t*>(aEntry) + 0x10, &aValue, sizeof(aValue));
}

void TestUpdateAnimEntry()
{
    void* vtable[8] = {};
    vtable[nin::kAnimEntrySetSlot] = reinterpret_cast<void*>(&FakeSet);
    void* otherVtable[8] = {};
    otherVtable[nin::kAnimEntrySetSlot] = reinterpret_cast<void*>(&FakeSet);
    std::vector<uint8_t> mem(nin::kOffAnimCount + 16, 0); // 0x80 entries of 0x18 bytes, then the count
    uint8_t* container = mem.data();
    auto setCount = [&](uint32_t n) { std::memcpy(container + nin::kOffAnimCount, &n, 4); };
    auto setEntry = [&](uint32_t idx, void* vt, uint64_t key, float value)
    {
        uint8_t* e = container + static_cast<size_t>(idx) * nin::kAnimEntrySize;
        std::memcpy(e, &vt, sizeof(vt));
        std::memcpy(e + nin::kOffAnimEntryKey, &key, sizeof(key));
        std::memcpy(e + 0x10, &value, sizeof(value));
    };
    auto valueOf = [&](uint32_t idx)
    {
        float f = 0.0f;
        std::memcpy(&f, container + static_cast<size_t>(idx) * nin::kAnimEntrySize + 0x10, sizeof(f));
        return f;
    };
    const uintptr_t vt = reinterpret_cast<uintptr_t>(vtable);
    setCount(3);
    setEntry(0, vtable, 0x1111, 1.0f);
    setEntry(1, vtable, 0x2222, 2.0f);
    setEntry(2, vtable, 0x1111, 3.0f); // a second entry with the first key: only the first is updated
    g_setCalls = 0;
    Check(nin::UpdateAnimEntry(container, 0x2222, 0.5f, vt) && valueOf(1) == 0.5f && valueOf(0) == 1.0f && g_setCalls == 1,
          "anim entry: the entry with the key is updated through vtable slot 3");
    Check(nin::UpdateAnimEntry(container, 0x1111, 0.25f, vt) && valueOf(0) == 0.25f && valueOf(2) == 3.0f,
          "anim entry: the first entry with the key wins");
    g_setCalls = 0;
    Check(!nin::UpdateAnimEntry(container, 0x3333, 9.0f, vt) && g_setCalls == 0, "anim entry: a missing entry is not appended");
    setEntry(1, otherVtable, 0x2222, 2.0f);
    Check(!nin::UpdateAnimEntry(container, 0x2222, 9.0f, vt) && g_setCalls == 0 && valueOf(1) == 2.0f,
          "anim entry: an entry of another type is left alone");
    setCount(0);
    Check(!nin::UpdateAnimEntry(container, 0x1111, 9.0f, vt), "anim entry: an empty container");
    setCount(nin::kAnimMaxEntries + 1);
    Check(!nin::UpdateAnimEntry(container, 0x1111, 9.0f, vt) && g_setCalls == 0, "anim entry: an implausible count is refused");
    setCount(nin::kAnimMaxEntries);
    setEntry(nin::kAnimMaxEntries - 1, vtable, 0x4444, 0.0f);
    Check(nin::UpdateAnimEntry(container, 0x4444, 7.0f, vt) && valueOf(nin::kAnimMaxEntries - 1) == 7.0f,
          "anim entry: the last of the 0x80 entries is reached");
}

struct FakeReader
{
    alignas(16) uint8_t self[0x100] = {};
    alignas(16) uint8_t head[0x60] = {};
    alignas(16) uint8_t owner[0x10] = {};
    alignas(16) uint8_t record[0xC0] = {};
    int32_t strong = 1;
    void* subVtable[4] = {};
    void* ownerVtable[0x40] = {};
    int systemTag = 0;
};
FakeReader* g_fake = nullptr;
void* g_lookupSystem = nullptr;
void* g_lookupHandle = nullptr;
int g_lookupCalls = 0;
uint8_t* FakeHead(void* aSub)
{
    return aSub == g_fake->self + nin::kOffSub ? g_fake->head : nullptr;
}
void* FakeSystem(void* aOwner)
{
    return aOwner == g_fake->owner ? &g_fake->systemTag : nullptr;
}
void* FakeLookup(void* aSystem, void* aHandle)
{
    ++g_lookupCalls;
    g_lookupSystem = aSystem;
    g_lookupHandle = aHandle;
    return aHandle ? g_fake->record : nullptr;
}

void TestFindRecord()
{
    FakeReader f;
    g_fake = &f;
    void* sub = f.self + nin::kOffSub;
    void* subVtable = f.subVtable;
    std::memcpy(sub, &subVtable, sizeof(subVtable));
    f.subVtable[0] = reinterpret_cast<void*>(&FakeHead);
    f.ownerVtable[nin::kVtableOffRecordSystem / sizeof(void*)] = reinterpret_cast<void*>(&FakeSystem);
    void* ownerVtable = f.ownerVtable;
    std::memcpy(f.owner, &ownerVtable, sizeof(ownerVtable));
    void* handle = reinterpret_cast<void*>(0x1234);
    void* owner = f.owner;
    int32_t* strong = &f.strong;
    auto wire = [&]()
    {
        std::memcpy(f.head + nin::kOffHeadSystemOwner, &owner, sizeof(owner));
        std::memcpy(f.head + nin::kOffHeadObj, &handle, sizeof(handle));
        std::memcpy(f.head + nin::kOffHeadRef, &strong, sizeof(strong));
    };
    wire();
    bool bail = true;
    g_lookupCalls = 0;
    uint8_t* rec = nin::FindRecord(f.self, &FakeLookup, bail);
    Check(rec == f.record && !bail && g_lookupSystem == &f.systemTag && g_lookupHandle == handle && g_lookupCalls == 1,
          "record: the chain head -> owner vtable +0x1E0 -> lookup(system, handle) finds the record");
    f.strong = 0;
    g_lookupCalls = 0;
    Check(nin::FindRecord(f.self, &FakeLookup, bail) == nullptr && bail && g_lookupCalls == 0,
          "record: a zero strong count is the reader's early-out (nothing is looked up)");
    f.strong = 1;
    strong = nullptr;
    wire();
    Check(nin::FindRecord(f.self, &FakeLookup, bail) == nullptr && bail, "record: no ref block is the reader's early-out");
    strong = &f.strong;
    handle = nullptr;
    wire();
    Check(nin::FindRecord(f.self, &FakeLookup, bail) == nullptr && bail, "record: no object is the reader's early-out");
    handle = reinterpret_cast<void*>(0x1234);
    owner = nullptr;
    wire();
    Check(nin::FindRecord(f.self, &FakeLookup, bail) == nullptr && !bail, "record: no owner object: no record, not an early-out");
    owner = f.owner;
    wire();
    Check(nin::FindRecord(f.self, nullptr, bail) == nullptr && !bail, "record: no lookup function: no record");
    handle = reinterpret_cast<void*>(0x1234);
    wire();
    uint8_t* fresh = nin::FindRecord(f.self, +[](void*, void*) -> void* { return nullptr; }, bail);
    Check(fresh == nullptr && !bail, "record: the lookup finds nothing: no record");
}

void TestRecordVector()
{
    float x = 0.0f, y = 0.0f;
    const float dz = 0.15f;
    Check(RecordVector(0.0f, -1.0f, dz, x, y) && x == 0.0f && y == 1.0f, "(0,-1) -> (0,1)");
    Check(RecordVector(0.0f, 1.0f, dz, x, y) && x == 0.0f && y == 1.0f, "(0,1) -> (0,1)");
    Check(RecordVector(0.7f, -0.7f, dz, x, y) && x == 0.0f && std::fabs(y - std::sqrt(0.98f)) < 1e-6f, "(0.7,-0.7) -> (0,~0.99)");
    Check(RecordVector(1.0f, 0.0f, dz, x, y) && x == 0.0f && y == 1.0f, "(1,0) -> (0,1)");
    Check(RecordVector(-0.5f, 0.0f, dz, x, y) && x == 0.0f && y == 0.5f, "(-0.5,0) -> (0,0.5): magnitude kept");
    Check(RecordVector(3.0f, -4.0f, dz, x, y) && x == 0.0f && y == 1.0f, "|v| > 1 clamps to (0,1)");
    Check(!RecordVector(0.05f, -0.1f, dz, x, y) && x == 0.05f && y == -0.1f, "below the deadzone passes through");
    Check(!RecordVector(0.0f, 0.0f, dz, x, y) && x == 0.0f && y == 0.0f, "zero passes through");
    Check(RecordVector(0.0f, -0.15f, dz, x, y) && x == 0.0f && y == 0.15f, "exactly the deadzone rewrites");
    Check(!RecordVector(0.0f, std::nextafter(-0.15f, 0.0f), dz, x, y), "just below the deadzone passes through");
    x = y = 9.0f;
    Check(!RecordVector(NAN, 0.5f, dz, x, y) && x == 0.0f && y == 0.0f, "NaN -> (0,0) and false");
    x = y = 9.0f;
    Check(!RecordVector(0.5f, -INFINITY, dz, x, y) && x == 0.0f && y == 0.0f, "inf -> (0,0) and false");
    Check(RecordVector(0.0f, -0.0f, 0.0f, x, y) && x == 0.0f && y == 0.0f, "deadzone 0: zero vector rewrites to (0,0)");
}

// The scan record and the scripts can never disagree: for finite unit-disc sticks and an active Core, RecordVector rewrites
// exactly when FilterAxis does, and to the same values (MoveX -> 0, MoveY -> |stick|).
void TestRecordAgreesWithFilterAxis()
{
    namespace fm = utpp::freemove;
    const float zones[] = {0.0f, 0.15f, 0.3f, 0.9f};
    uint32_t seed = 12345u;
    auto rnd = [&]()
    {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<float>(seed >> 8) / static_cast<float>(1u << 24) * 2.0f - 1.0f;
    };
    int compared = 0, rewrites = 0, passes = 0;
    bool agree = true, inactivePasses = true;
    for (float dz : zones)
    {
        fm::Core c;
        fm::Params prm;
        prm.deadzone = dz;
        Check(c.SetParams(prm) && c.Deadzone() == dz, "Deadzone() reads the configured deadzone");
        c.SetInstalled(true);
        c.SetEnabled(true);
        double now = 1.0;
        for (int i = 0; i < 4000; ++i)
        {
            now += 1.0 / 60.0;
            float sx = rnd(), sy = rnd();
            if (i % 7 == 0)
            {
                // exact deadzone boundary along a diagonal and an axis
                sx = 0.0f;
                sy = -dz;
            }
            if (i % 11 == 0)
            {
                sx *= 0.2f;
                sy *= 0.2f;
            }
            if (!(fm::StickMagnitude(sx, sy) <= 1.0f))
                continue;
            const bool active = (i % 5) != 0;
            c.Heartbeat(now, active, 5.0f, 0);
            if (!active)
                c.SetHold(true);
            // prime both axes, then read the pair the scripts would see
            c.FilterAxis(fm::Axis::Y, sy, now);
            c.FilterAxis(fm::Axis::X, sx, now);
            const float fx = c.FilterAxis(fm::Axis::X, sx, now);
            const float fy = c.FilterAxis(fm::Axis::Y, sy, now);
            const bool coreActive = c.Active(now);
            float rx = sx, ry = sy;
            const bool rw = coreActive && RecordVector(sx, sy, c.Deadzone(), rx, ry);
            if (!coreActive)
                inactivePasses = inactivePasses && fx == sx && fy == sy && !rw;
            if (rw)
                ++rewrites;
            else
                ++passes;
            agree = agree && fx == rx && fy == ry;
            c.SetHold(false);
            ++compared;
        }
    }
    Check(compared > 10000 && rewrites > 1000 && passes > 1000,
          "agreement sweep ran (" + std::to_string(compared) + ", rewrites " + std::to_string(rewrites) + ")");
    Check(agree, "RecordVector agrees bit for bit with FilterAxis (X, Y) on an active / inactive Core");
    Check(inactivePasses, "inactive Core: scripts see the raw stick and the record is not rewritten");
}

void TestArming()
{
    Arming a;
    Check(!a.Armed(0.0) && !a.Armed(5.0), "fresh Arming is disarmed");
    Check(a.Arm(10.0, 0.2), "Arm accepted");
    Check(a.Armed(10.0) && a.Armed(10.19) && !a.Armed(10.2) && !a.Armed(11.0), "armed exactly for the TTL");
    Check(a.Arm(10.0, 99.0), "long TTL accepted");
    Check(a.Armed(10.49) && !a.Armed(10.51), "TTL clamped to kMaxArmTtlSec");
    a.Disarm();
    Check(!a.Armed(10.0), "Disarm drops the arm");
    a.Arm(10.0, 0.2);
    Check(!a.Arm(10.0, 0.0) && !a.Armed(10.05), "TTL 0 rejects and disarms");
    a.Arm(10.0, 0.2);
    Check(!a.Arm(10.0, -1.0) && !a.Armed(10.05), "negative TTL rejects and disarms");
    a.Arm(10.0, 0.2);
    Check(!a.Arm(NAN, 0.2) && !a.Armed(10.05), "non-finite time rejects and disarms");
    Check(!a.Arm(1.0, INFINITY) && !a.Armed(1.1), "non-finite TTL rejects");
    Check(a.Arm(0.0, 0.3) && a.Armed(0.1), "arming at time 0 works");

    Check(ShouldApply(true, true, false), "apply when armed + live + no fault");
    Check(!ShouldApply(false, true, false), "no apply when not armed");
    Check(!ShouldApply(true, false, false), "no apply without a live override");
    Check(!ShouldApply(true, true, true), "no apply after a fault");
}

void TestGuardAndLatch()
{
    // reader early-out: ref block present + strong count non-zero + object present
    Check(ReaderWouldRun(true, 1, true), "reader runs with a live ref and object");
    Check(!ReaderWouldRun(false, 1, true), "reader bails without a ref block");
    Check(!ReaderWouldRun(true, 0, true), "reader bails on a zero strong count");
    Check(!ReaderWouldRun(true, 1, false), "reader bails without an object");

    int a = 0, b = 0, c = 0;
    InstanceLatch l;
    Check(l.Latched() == nullptr && l.Distinct() == 0, "fresh latch is empty");
    l.Track(&a);
    l.Track(&a);
    l.Track(&b);
    Check(l.Distinct() == 2, "distinct instances are counted once");
    Check(l.Admit(&a) && l.Latched() == &a && l.Latches() == 1, "first applying call latches its instance");
    Check(l.Admit(&a), "the latched instance keeps being admitted");
    Check(!l.Admit(&b) && !l.Admit(&c) && l.Refused() == 2, "other instances are refused and counted");
    Check(l.Latched() == &a, "a refused call does not move the latch");
    l.Release();
    Check(l.Latched() == nullptr, "Release ends the arm session");
    Check(l.Admit(&b) && l.Latched() == &b && l.Latches() == 2, "the next arm session latches afresh");
    Check(!l.Admit(&a), "previous instance is refused in the new session");
    static int pool[40];
    for (int i = 0; i < 40; ++i)
        l.Track(&pool[i]);
    Check(l.Distinct() == InstanceLatch::kMaxTracked, "distinct tracking is capped");
}

// Commands of the approach controller as the native reader hook sees them: the unit clamp must not change any of them (walk and turn
// sticks are far below 1), the arm TTL of one step covers the next script tick, and the detour applies them while armed.
void TestApproachCommands()
{
    namespace ap = utpp::approach;
    ap::Scene sc;
    sc.box = ap::BoxPoly(0.0f, 0.0f, 0.95f, 2.4f, 0.35f);
    const ap::V2 spot{-2.11f, -0.91f};
    const ap::Params prm;
    Check(prm.ttlS > 0.0f && prm.ttlS <= static_cast<float>(kMaxArmTtlSec), "approach step TTL fits the arm TTL cap");
    ap::Approach a;
    Check(a.Begin(sc, prm, {-1.75f, -0.54f}, -5.0f, spot, -80.8f) == ap::BeginResult::Started, "ride 5 like begin");
    Arming arm;
    bool same = true, applies = true, small = true;
    ap::V2 pos{-1.75f, -0.54f};
    float yaw = -5.0f;
    double now = 1.0;
    int steps = 0;
    for (int i = 0; i < 900; ++i)
    {
        now += 1.0 / 60.0;
        ap::Command cmd;
        if (a.Step(pos, yaw, 0.0f, 1.0f / 60.0f, true, 0.0f, 0.0f, cmd) != ap::Result::Running)
            break;
        ++steps;
        float x = cmd.stickX, y = cmd.stickY;
        ClampUnit(x, y);
        same = same && x == cmd.stickX && y == cmd.stickY;
        small = small && std::sqrt(x * x + y * y) < 0.7f;
        arm.Arm(now, prm.ttlS);
        applies = applies && ShouldApply(arm.Armed(now + 1.0 / 60.0), true, false);
        // simple plant: walk along the stick, turn after it
        const float mag = std::sqrt(x * x + y * y);
        const float want = ap::Deg(std::atan2(-x, y));
        pos = pos + ap::Fwd(want) * (2.3f * mag / 60.0f);
        yaw = ap::WrapDeg(yaw + std::clamp(ap::WrapDeg(want - yaw), -4.5f, 4.5f));
    }
    Check(steps > 10, "ride 5 like: the controller ran");
    Check(same, "unit clamp leaves every approach command unchanged (bit identical)");
    Check(small, "approach commands stay below the Walk/Run split (0.7)");
    Check(applies, "every command is applied by the detour while armed");
}

void TestClamp()
{
    float x = 0.6f, y = 0.8f;
    Check(ClampUnit(x, y) && std::fabs(x - 0.6f) < 1e-6f && std::fabs(y - 0.8f) < 1e-6f, "unit vector unchanged");
    x = 0.3f;
    y = 0.4f;
    Check(ClampUnit(x, y) && x == 0.3f && y == 0.4f, "short vector never scaled up");
    x = 3.0f;
    y = 4.0f;
    Check(ClampUnit(x, y) && std::fabs(x - 0.6f) < 1e-5f && std::fabs(y - 0.8f) < 1e-5f, "long vector scaled to unit length");
    x = -2.0f;
    y = 0.0f;
    Check(ClampUnit(x, y) && x == -1.0f && y == 0.0f, "axis vector clamped");
    x = NAN;
    y = 0.5f;
    Check(!ClampUnit(x, y) && x == 0.0f && y == 0.0f, "NaN -> (0,0) and false");
    x = 0.5f;
    y = INFINITY;
    Check(!ClampUnit(x, y) && x == 0.0f && y == 0.0f, "inf -> (0,0) and false");
}

} // namespace

int main(int argc, char** argv)
{
    TestTables();
    TestVerdicts();
    TestUpdateAnimEntry();
    TestFindRecord();
    TestArming();
    TestGuardAndLatch();
    TestClamp();
    TestApproachCommands();
    TestRecordVector();
    TestRecordAgreesWithFilterAxis();
    const Layout layouts[] = {Layout::L250, Layout::L251};
    int ran = 0;
    for (const Layout l : layouts)
    {
        gameimage::Image synthetic = MakeSynthetic(l);
        TestLayoutImage(synthetic, l, "synthetic", false);
    }
    for (int k = 0; k < 2; ++k)
    {
        if (argc > k + 1 && argv[k + 1][0] && std::filesystem::exists(argv[k + 1]))
        {
            TestImageFile(argv[k + 1], layouts[k]);
            ++ran;
        }
        else
            std::printf("SKIP: no copy of the %s executable\n", gb::Name(layouts[k]));
    }
    std::printf("native input test: %d passed, %d failed, %d executable(s) checked\n", g_pass, g_fail, ran);
    return g_fail == 0 ? 0 : 1;
}

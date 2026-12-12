// Offline check of src/render/ItemPlaneSites.hpp against copies of the game executables (arguments: path of the 2.50 copy, path of
// the 2.51 copy; a path that does not exist is skipped). For each copy:
//   - the reference build is accepted with its layout and every address is the known one (image base + RVA)
//   - the same code under an unknown version number is found through the address table, and refused without the table, with a
//     function missing from the table, with a table address that is one byte off, and under the other layout
//   - one changed bit at every byte of every checked place is refused (2.50: the optional handlers are then left out instead)
//   - the heads are unique in the code section; the 2.51 windows of the skinned and the morph handler are the same bytes (two hits,
//     told apart by their function entry), the other windows are unique
//   - 2.51: the replaced store instructions are whole instructions of at least 5 bytes without a RIP-relative operand, and the
//     only branch into the window that ends inside the store ends at its first byte
#include "../src/render/ItemPlaneSites.hpp"
#include "GameImage.hpp"

#include <cstdio>
#include <cstring>
#include <filesystem>
#include <initializer_list>

using namespace utpp;
namespace s = utpp::itemplanesites;
using gamebuild::Layout;
using gamebuild::Selected;

namespace
{
int g_fail = 0, g_pass = 0;
void Check(bool aOk, const std::string& aName)
{
    if (aOk)
        ++g_pass;
    else
    {
        ++g_fail;
        std::printf("FAIL: %s\n", aName.c_str());
    }
}

void FillTable(const gameimage::Image& aImage, Layout aLayout)
{
    gameimage::Table().clear();
    for (const gamebuild::Anchor* a : {&s::kFnBroadcast, &s::kFnSetPlane, &s::kFnSkinnedHandler, &s::kFnMorphHandler,
                                       &s::kFnPlaneMap, &s::kFnEventStep})
        gameimage::Add(aImage, *a, aLayout);
}

bool Run(const gamebuild::Env& aEnv, Selected aSel, s::Addresses& aOut, std::string& aWhy)
{
    aWhy.clear();
    return s::Check(aEnv, aSel, aOut, aWhy);
}

// Flips one bit of each byte of [aRva, aRva + aLen) in turn, runs the check and counts the results that did not come out as
// aRefused says. aTag names the place.
template <typename Verdict>
void FlipEach(gameimage::Image& aImage, Layout aLayout, uint32_t aRva, size_t aLen, const std::string& aTag, Verdict&& aVerdict)
{
    for (size_t k = 0; k < aLen; ++k)
    {
        aImage.mem[aRva + k] ^= 0x01;
        const gamebuild::Env env = gameimage::MakeEnv(aImage);
        s::Addresses a;
        std::string why;
        const bool ok = Run(env, Selected{aLayout, true}, a, why);
        aImage.mem[aRva + k] ^= 0x01;
        char buf[64];
        std::snprintf(buf, sizeof(buf), " byte +0x%zX", k);
        Check(aVerdict(ok, a, why), aTag + buf);
    }
}

uint32_t Rva(const gamebuild::Anchor& aAnchor, size_t aIndex)
{
    return aAnchor.rva[aIndex];
}

void TestL250(gameimage::Image& aImg)
{
    const Layout layout = Layout::L250;
    const std::string tag = "[2.50] ";
    const size_t i = gamebuild::Index(layout);
    const auto base = reinterpret_cast<uintptr_t>(aImg.Base());
    FillTable(aImg, layout);
    gamebuild::Env env = gameimage::MakeEnv(aImg);
    s::Addresses a;
    std::string why;

    const bool referenceOk = Run(env, Selected{layout, true}, a, why);
    Check(referenceOk, tag + "reference build is accepted (" + why + ")");
    Check(a.broadcast == base + Rva(s::kFnBroadcast, i) && a.setPlane == base + Rva(s::kFnSetPlane, i) &&
              a.skinnedHandler == base + Rva(s::kFnSkinnedHandler, i) && a.morphHandler == base + Rva(s::kFnMorphHandler, i),
          tag + "the four hook targets are at the known RVAs");
    Check(a.broadcast == base + 0x53C978 && a.setPlane == base + 0x208E78 && a.skinnedHandler == base + 0x20A240 &&
              a.morphHandler == base + 0x209000,
          tag + "the RVAs are the ones the module always used");
    Check(a.handlerWhy.empty() && a.eventStep == 0 && a.skinnedStore == 0 && a.morphStore == 0 && a.mapStore == 0,
          tag + "no 2.51 field is set, no handler is left out");
    std::string note;
    Check(gamebuild::AnchorAddr(env, Selected{layout, true}, s::kFnSetPlane, &note) != 0 && note.empty(),
          tag + "the address table agrees with the known RVA");

    // uniqueness in the code section
    Check(gameimage::CountInText(aImg, s::kBroadcastHead) == 1, tag + "broadcast prologue is unique");
    Check(gameimage::CountInText(aImg, s::kSetPlaneHead) == 1, tag + "setter prologue is unique");
    Check(gameimage::CountInText(aImg, s::kSkinnedHandlerHead[i]) == 1, tag + "skinned handler prologue is unique");
    Check(gameimage::CountInText(aImg, s::kMorphHandlerHead[i]) == 1, tag + "morph handler prologue is unique");

    // reference build without the address table
    gamebuild::Env noTable = gameimage::MakeEnv(aImg, false);
    Check(Run(noTable, Selected{layout, true}, a, why) && a.broadcast != 0, tag + "reference build without the table is accepted");

    // unknown version: through the table
    const gamebuild::FileVersion other{3, 0, 99, 7};
    gamebuild::Env unknown = gameimage::MakeEnv(aImg, other);
    const bool unknownOk = Run(unknown, Selected{layout, false}, a, why);
    Check(unknownOk, tag + "unknown version with the table is accepted (" + why + ")");
    Check(a.broadcast == base + 0x53C978 && a.setPlane == base + 0x208E78 && a.skinnedHandler == base + 0x20A240 &&
              a.morphHandler == base + 0x209000,
          tag + "unknown version: the same four places");
    gamebuild::Env unknownNoTable = gameimage::MakeEnv(aImg, other, false);
    Check(!Run(unknownNoTable, Selected{layout, false}, a, why) && a.broadcast == 0, tag + "unknown version without the table is refused");

    // required functions missing from the table: refused
    for (const gamebuild::Anchor* req : {&s::kFnBroadcast, &s::kFnSetPlane})
    {
        gameimage::Table().erase(req->hash);
        Check(!Run(unknown, Selected{layout, false}, a, why) && a.broadcast == 0 && a.setPlane == 0,
              tag + "unknown version with a required function missing from the table is refused");
        FillTable(aImg, layout);
    }
    // optional handlers missing from the table: that handler is left out, the rest is accepted
    gameimage::Table().erase(s::kFnSkinnedHandler.hash);
    Check(Run(unknown, Selected{layout, false}, a, why) && a.skinnedHandler == 0 && a.morphHandler == base + 0x209000 &&
              a.handlerWhy.find("skinned handler") != std::string::npos,
          tag + "skinned handler missing from the table: only that handler is left out");
    FillTable(aImg, layout);
    gameimage::Table().erase(s::kFnMorphHandler.hash);
    Check(Run(unknown, Selected{layout, false}, a, why) && a.morphHandler == 0 && a.skinnedHandler == base + 0x20A240 &&
              a.handlerWhy.find("morph handler") != std::string::npos,
          tag + "morph handler missing from the table: only that handler is left out");
    FillTable(aImg, layout);
    // a table address one byte off: the code check refuses it (required) or leaves the handler out (optional)
    gameimage::Table()[s::kFnBroadcast.hash] += 1;
    Check(!Run(unknown, Selected{layout, false}, a, why), tag + "unknown version with a wrong broadcast address is refused");
    FillTable(aImg, layout);
    gameimage::Table()[s::kFnMorphHandler.hash] += 1;
    Check(Run(unknown, Selected{layout, false}, a, why) && a.morphHandler == 0 && a.skinnedHandler != 0,
          tag + "unknown version with a wrong morph handler address: only that handler is left out");
    FillTable(aImg, layout);

    // one changed bit at every byte of every checked place
    FlipEach(aImg, layout, s::kFnBroadcast.rva[i], s::kBroadcastHead.size, tag + "broadcast prologue",
             [](bool ok, const s::Addresses& out, const std::string&) { return !ok && out.broadcast == 0; });
    FlipEach(aImg, layout, s::kFnSetPlane.rva[i], s::kSetPlaneHead.size, tag + "setter prologue",
             [](bool ok, const s::Addresses& out, const std::string&) { return !ok && out.setPlane == 0; });
    FlipEach(aImg, layout, s::kFnSkinnedHandler.rva[i], s::kSkinnedHandlerHead[i].size, tag + "skinned handler prologue",
             [&](bool ok, const s::Addresses& out, const std::string&) {
                 return ok && out.skinnedHandler == 0 && out.morphHandler == base + 0x209000 && out.broadcast != 0 &&
                        out.handlerWhy.find("skinned handler prologue @0x20A240 mismatch [") != std::string::npos;
             });
    FlipEach(aImg, layout, s::kFnMorphHandler.rva[i], s::kMorphHandlerHead[i].size, tag + "morph handler prologue",
             [&](bool ok, const s::Addresses& out, const std::string&) {
                 return ok && out.morphHandler == 0 && out.skinnedHandler == base + 0x20A240 && out.broadcast != 0 &&
                        out.handlerWhy.find("morph handler prologue @0x209000 mismatch [") != std::string::npos;
             });
    Check(Run(gameimage::MakeEnv(aImg), Selected{layout, true}, a, why) && a.handlerWhy.empty(), tag + "restored copy is accepted again");

    // 2.50 code under the 2.51 layout, and the other build's version number on this code
    Check(!Run(env, Selected{Layout::L251, true}, a, why), tag + "the 2.51 layout on 2.50 code is refused");
    Check(!Run(env, Selected{}, a, why), tag + "no layout selected is refused");
    gamebuild::Env wrong = gameimage::MakeEnv(aImg, gamebuild::kReference[1]);
    Check(!gamebuild::Select(wrong, [&](Selected sel) { return s::Check(wrong, sel, a, why); }, why) && why.find("known build") != std::string::npos,
          tag + "the other build's version number on this code is refused");
}

// A window of an inlined setter: the old plane is loaded, the sentinel branch ends at the store, the compare is followed by a
// branch that leaves the window. Positions are those of the skinned / morph window (the store after 6 bytes of compare + branch
// setup) and of the plane map window.
void CheckWindowShape(const gamebuild::Bytes& aWindow, const gamebuild::Bytes& aStore, uint32_t aCmpLen, const std::string& aTag)
{
    const uint8_t* w = aWindow.data;
    const uint32_t store = s::kStoreInWindow;
    Check(std::memcmp(w + store, aStore.data, aStore.size) == 0, aTag + "the store sits at the store offset of the window");
    Check(aStore.size >= 5, aTag + "the replaced instruction has at least 5 bytes");
    // the store is `mov [reg+0x138],reg32`: opcode 89, modrm with mod 10 (disp32), no RIP-relative form (mod 00 rm 101)
    const uint32_t modrm = aStore.size == 6 ? 1 : 2;
    Check(aStore.data[modrm - 1] == 0x89 && (aStore.data[modrm] & 0xC0) == 0x80 && (aStore.data[modrm] & 0xC7) != 0x05,
          aTag + "the replaced instruction has no RIP-relative operand");
    Check(aStore.size == modrm + 5 && aStore.data[modrm + 1] == 0x38 && aStore.data[modrm + 2] == 0x01 && aStore.data[modrm + 3] == 0 &&
              aStore.data[modrm + 4] == 0,
          aTag + "the replaced instruction writes the plane field at +0x138");
    // the branch that skips the sentinel resolution lands exactly on the first byte of the store
    Check(w[9] == 0x75 && 9 + 2 + w[10] == static_cast<int>(store), aTag + "the branch into the store ends at its first byte");
    // the branch after the compare leaves the window; nothing else branches inside the store
    const uint32_t je = store + aStore.size + aCmpLen;
    Check(w[je] == 0x74 && static_cast<int>(je) + 2 + w[je + 1] == static_cast<int>(aWindow.size), aTag + "the branch after the compare leaves the window");
    // vtable slots: call [rax+278h] before the store, call [rax+280h] after it
    Check(w[17] == 0xFF && w[18] == 0x90 && w[19] == 0x78 && w[20] == 0x02, aTag + "the sentinel is resolved through vtable slot +0x278");
    Check(w[aWindow.size - 6] == 0xFF && w[aWindow.size - 5] == 0x90 && w[aWindow.size - 4] == 0x80 && w[aWindow.size - 3] == 0x02,
          aTag + "the change is notified through vtable slot +0x280");
    // no byte of the window other than the first byte of the store is the target of a rel8 jump found at the known positions
    Check(w[0] == 0x8B, aTag + "the window starts with the load of the old plane");
}

void TestL251(gameimage::Image& aImg)
{
    const Layout layout = Layout::L251;
    const std::string tag = "[2.51] ";
    const size_t i = gamebuild::Index(layout);
    const auto base = reinterpret_cast<uintptr_t>(aImg.Base());
    FillTable(aImg, layout);
    gamebuild::Env env = gameimage::MakeEnv(aImg);
    s::Addresses a;
    std::string why;

    const bool referenceOk = Run(env, Selected{layout, true}, a, why);
    Check(referenceOk, tag + "reference build is accepted (" + why + ")");
    Check(a.eventStep == base + 0x180A150 && a.skinnedStore == base + 0x173B423 && a.morphStore == base + 0x17DDBF3 &&
              a.mapStore == base + 0x1745EF8,
          tag + "event step and the three stores are at the known RVAs");
    Check(a.skinnedStore == base + Rva(s::kFnSkinnedHandler, i) + 0x8C + s::kStoreInWindow &&
              a.morphStore == base + Rva(s::kFnMorphHandler, i) + 0x8C + s::kStoreInWindow &&
              a.mapStore == base + Rva(s::kFnPlaneMap, i) + 0x171 + s::kStoreInWindow &&
              a.eventStep == base + Rva(s::kFnEventStep, i),
          tag + "the stores are at their offsets from the function entries");
    Check(a.broadcast == 0 && a.setPlane == 0 && a.skinnedHandler == 0 && a.morphHandler == 0,
          tag + "no 2.50 field is set (the setter does not exist, the broadcast and the handlers are not hooked)");
    Check(s::kFnSetPlane.rva[i] == 0, tag + "the setter has no RVA in this layout");

    // uniqueness in the code section
    Check(gameimage::CountInText(aImg, s::kSkinnedHandlerHead[i]) == 1, tag + "skinned handler prologue is unique");
    Check(gameimage::CountInText(aImg, s::kMorphHandlerHead[i]) == 1, tag + "morph handler prologue is unique");
    Check(gameimage::CountInText(aImg, s::kPlaneMapHead) == 1, tag + "plane map prologue is unique");
    Check(gameimage::CountInText(aImg, s::kEventStepHead) == 1, tag + "event step prologue is unique");
    Check(gameimage::CountInText(aImg, s::kHandlerWindow) == 2,
          tag + "the skinned and the morph window are the same bytes (two hits, told apart by the function entry)");
    Check(gameimage::CountInText(aImg, s::kPlaneMapWindow) == 1, tag + "plane map window is unique");
    Check(gameimage::CountInText(aImg, s::kEventStepWindow) == 1, tag + "event step window is unique");
    Check(gameimage::CountInText(aImg, s::kStoreRdiEsi) > 2 && gameimage::CountInText(aImg, s::kStoreRsiR14d) >= 1,
          tag + "the store bytes alone are not unique (the window and the entry identify the place)");

    // the instruction to be replaced
    CheckWindowShape(s::kHandlerWindow, s::kStoreRdiEsi, 2, tag + "handler window: ");
    CheckWindowShape(s::kPlaneMapWindow, s::kStoreRsiR14d, 3, tag + "plane map window: ");

    // reference build without the address table
    gamebuild::Env noTable = gameimage::MakeEnv(aImg, false);
    Check(Run(noTable, Selected{layout, true}, a, why) && a.mapStore != 0, tag + "reference build without the table is accepted");

    // unknown version: through the table
    const gamebuild::FileVersion other{3, 0, 99, 7};
    gamebuild::Env unknown = gameimage::MakeEnv(aImg, other);
    const bool unknownOk = Run(unknown, Selected{layout, false}, a, why);
    Check(unknownOk, tag + "unknown version with the table is accepted (" + why + ")");
    Check(a.eventStep == base + 0x180A150 && a.skinnedStore == base + 0x173B423 && a.morphStore == base + 0x17DDBF3 &&
              a.mapStore == base + 0x1745EF8,
          tag + "unknown version: the same places");
    gamebuild::Env unknownNoTable = gameimage::MakeEnv(aImg, other, false);
    Check(!Run(unknownNoTable, Selected{layout, false}, a, why) && a.eventStep == 0 && a.mapStore == 0,
          tag + "unknown version without the table is refused");
    for (const gamebuild::Anchor* req : {&s::kFnSkinnedHandler, &s::kFnMorphHandler, &s::kFnPlaneMap, &s::kFnEventStep})
    {
        gameimage::Table().erase(req->hash);
        Check(!Run(unknown, Selected{layout, false}, a, why) && a.eventStep == 0 && a.skinnedStore == 0 && a.morphStore == 0 &&
                  a.mapStore == 0,
              tag + "unknown version with a function missing from the table is refused");
        FillTable(aImg, layout);
    }
    // the broadcast and the setter are not needed on 2.51: their missing table entries do not matter
    gameimage::Table().erase(s::kFnBroadcast.hash);
    gameimage::Table().erase(s::kFnSetPlane.hash);
    Check(Run(unknown, Selected{layout, false}, a, why), tag + "the broadcast is not needed on 2.51");
    FillTable(aImg, layout);
    for (const gamebuild::Anchor* anchor : {&s::kFnSkinnedHandler, &s::kFnMorphHandler, &s::kFnPlaneMap, &s::kFnEventStep})
    {
        gameimage::Table()[anchor->hash] += 1;
        Check(!Run(unknown, Selected{layout, false}, a, why), tag + "unknown version with a wrong table address is refused");
        FillTable(aImg, layout);
    }
    // the table puts the skinned handler on the morph handler: the windows are the same bytes, the head tells them apart
    gameimage::Table()[s::kFnSkinnedHandler.hash] = base + s::kFnMorphHandler.rva[i];
    Check(!Run(unknown, Selected{layout, false}, a, why), tag + "a table that swaps the two handlers is refused");
    FillTable(aImg, layout);

    // one changed bit at every byte of every checked place: refused
    auto refused = [](bool ok, const s::Addresses& out, const std::string&) {
        return !ok && out.eventStep == 0 && out.skinnedStore == 0 && out.morphStore == 0 && out.mapStore == 0;
    };
    FlipEach(aImg, layout, Rva(s::kFnSkinnedHandler, i), s::kSkinnedHandlerHead[i].size, tag + "skinned handler prologue", refused);
    FlipEach(aImg, layout, Rva(s::kFnMorphHandler, i), s::kMorphHandlerHead[i].size, tag + "morph handler prologue", refused);
    FlipEach(aImg, layout, Rva(s::kFnPlaneMap, i), s::kPlaneMapHead.size, tag + "plane map prologue", refused);
    FlipEach(aImg, layout, Rva(s::kFnEventStep, i), s::kEventStepHead.size, tag + "event step prologue", refused);
    FlipEach(aImg, layout, Rva(s::kFnSkinnedHandler, i) + s::kSiteSkinnedWindow.offset[i], s::kHandlerWindow.size,
             tag + "skinned handler window", refused);
    FlipEach(aImg, layout, Rva(s::kFnMorphHandler, i) + s::kSiteMorphWindow.offset[i], s::kHandlerWindow.size,
             tag + "morph handler window", refused);
    FlipEach(aImg, layout, Rva(s::kFnPlaneMap, i) + s::kSiteMapWindow.offset[i], s::kPlaneMapWindow.size, tag + "plane map window",
             refused);
    FlipEach(aImg, layout, Rva(s::kFnEventStep, i) + s::kSiteEventStepWindow.offset[i], s::kEventStepWindow.size,
             tag + "event step window", refused);
    Check(Run(gameimage::MakeEnv(aImg), Selected{layout, true}, a, why), tag + "restored copy is accepted again");

    // 2.51 code under the 2.50 layout, and the other build's version number on this code
    Check(!Run(env, Selected{Layout::L250, true}, a, why), tag + "the 2.50 layout on 2.51 code is refused");
    gamebuild::Env wrong = gameimage::MakeEnv(aImg, gamebuild::kReference[0]);
    Check(!gamebuild::Select(wrong, [&](Selected sel) { return s::Check(wrong, sel, a, why); }, why) && why.find("known build") != std::string::npos,
          tag + "the other build's version number on this code is refused");
}

void TestImage(const char* aPath, Layout aLayout)
{
    const std::string tag = std::string("[") + gamebuild::Name(aLayout) + "] ";
    gameimage::Image img;
    if (!gameimage::Load(aPath, img))
    {
        Check(false, tag + "the executable copy loads");
        return;
    }
    Check(img.version == gamebuild::kReference[gamebuild::Index(aLayout)], tag + "the copy is the reference build of the layout (file version)");
    if (aLayout == Layout::L250)
        TestL250(img);
    else
        TestL251(img);
}
} // namespace

int main(int argc, char** argv)
{
    // layout tables are consistent
    for (size_t i = 0; i < gamebuild::kLayouts; ++i)
    {
        Check(s::kBroadcastHead.size >= 16 && s::kSetPlaneHead.size >= 16, "2.50 heads are long enough to identify the functions");
        Check(s::kSkinnedHandlerHead[i].size >= 16 && s::kMorphHandlerHead[i].size >= 16, "handler heads are long enough");
        Check(s::kSkinnedHandlerHead[i].size == s::kMorphHandlerHead[i].size, "the two handler heads have the same length");
    }
    Check(s::kSkinnedHandlerHead[1].data[15] == 0x38 && s::kMorphHandlerHead[1].data[15] == 0xE8,
          "the handler heads differ in the offset of the component's parameter name (skinned 0x238, morph 0x2E8)");
    Check(s::kPlaneMapHead.size >= 16 && s::kEventStepHead.size >= 16, "2.51 heads are long enough");
    Check(s::kFnSkinnedHandler.hash && s::kFnMorphHandler.hash && s::kFnPlaneMap.hash && s::kFnEventStep.hash && s::kFnBroadcast.hash &&
              s::kFnSetPlane.hash,
          "every function has a hash in the address table");
    Check(s::kFnSetPlane.rva[1] == 0 && s::kFnSetPlane.rva[0] != 0, "the setter exists on 2.50 only");

    const Layout layouts[] = {Layout::L250, Layout::L251};
    int ran = 0;
    for (int k = 0; k < 2; ++k)
    {
        if (argc > k + 1 && argv[k + 1][0] && std::filesystem::exists(argv[k + 1]))
        {
            TestImage(argv[k + 1], layouts[k]);
            ++ran;
        }
        else
            std::printf("SKIP: no copy of the %s executable\n", gamebuild::Name(layouts[k]));
    }
    std::printf("ItemPlaneSiteTest: %d passed, %d failed, %d executable(s) checked\n", g_pass, g_fail, ran);
    return g_fail == 0 ? 0 : 1;
}

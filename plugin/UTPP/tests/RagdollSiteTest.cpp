// Offline check of src/ragdoll/RagdollSites.hpp against copies of the game executables (arguments: path of the 2.50 copy, path of
// the 2.51 copy; a path that does not exist is skipped). For each copy: the reference build is recognised and the job body of the
// ragdoll update holds the expected prologue at the known address; the same code under an unknown version number is found through
// the address table; without the table, with a changed byte, with a table entry that points elsewhere, or under the code layout
// of the other build nothing is accepted. The rig name count rule is checked on plain numbers.
#include "../src/ragdoll/RagdollSites.hpp"
#include "GameImage.hpp"

#include <cstdio>
#include <filesystem>

using namespace utpp;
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
    gameimage::Add(aImage, ragdollsites::kFnUpdateRagdolls, aLayout);
}

Selected SelectSite(const gamebuild::Env& aEnv, ragdollsites::Addresses& aOut, std::string& aWhy)
{
    std::string last;
    aOut = {}; // the probe is not called at all when the build cannot be probed
    const Selected sel = gamebuild::Select(aEnv, [&](Selected s) { return ragdollsites::Check(aEnv, s, aOut, last); }, aWhy);
    if (!sel && !last.empty())
        aWhy += " (" + last + ")";
    return sel;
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
    const size_t i = gamebuild::Index(aLayout);
    const auto base = reinterpret_cast<uintptr_t>(img.Base());
    const uintptr_t rva = ragdollsites::kFnUpdateRagdolls.rva[i];
    Check(img.version == gamebuild::kReference[i], tag + "the copy is the reference build of the layout (file version)");

    // reference build, with the address table of that build
    FillTable(img, aLayout);
    gamebuild::Env env = gameimage::MakeEnv(img);
    ragdollsites::Addresses a;
    std::string why;
    Selected sel = SelectSite(env, a, why);
    Check(sel.layout == aLayout && sel.exact, tag + "reference build: its layout is selected (" + why + ")");
    Check(a.updateRagdolls == base + rva, tag + "hook target at the known RVA");
    // The 2.51 prologue is unique in the code section. The 2.50 prologue also occurs in another function, so the 2.50 place is
    // identified by its anchor, never by a scan; here it is only required to be present.
    const int hits = gameimage::CountInText(img, ragdollsites::kPrologue[i]);
    if (aLayout == Layout::L251)
        Check(hits == 1, tag + "the prologue is unique in the code section");
    else
        Check(hits >= 1, tag + "the prologue is present in the code section");
    std::printf("%sprologue occurs %d time(s) in the code section\n", tag.c_str(), hits);
    std::string note;
    Check(gamebuild::AnchorAddr(env, sel, ragdollsites::kFnUpdateRagdolls, &note) != 0 && note.empty(),
          tag + "the address table agrees with the known RVA");

    // reference build without the address table (the table is not needed for a known build)
    gamebuild::Env noTable = gameimage::MakeEnv(img, false);
    sel = SelectSite(noTable, a, why);
    Check(sel.layout == aLayout && sel.exact && a.updateRagdolls == base + rva, tag + "reference build without the address table is accepted");

    // the same code under a version number the plugin does not know: found through the address table
    const gamebuild::FileVersion other{3, 0, 99, 7};
    gamebuild::Env unknown = gameimage::MakeEnv(img, other);
    sel = SelectSite(unknown, a, why);
    Check(sel.layout == aLayout && !sel.exact, tag + "unknown version with the same code: layout found, not exact (" + why + ")");
    Check(a.updateRagdolls == base + rva, tag + "unknown version: the same place through the address table");

    // unknown version without the table: refused
    gamebuild::Env unknownNoTable = gameimage::MakeEnv(img, other, false);
    sel = SelectSite(unknownNoTable, a, why);
    Check(!sel && a.updateRagdolls == 0, tag + "unknown version without the address table is refused");

    // unknown version, the table lacks the anchor: refused
    gameimage::Table().erase(ragdollsites::kFnUpdateRagdolls.hash);
    sel = SelectSite(unknown, a, why);
    Check(!sel && a.updateRagdolls == 0, tag + "unknown version with the anchor missing from the table is refused");
    FillTable(img, aLayout);

    // unknown version, the table points one byte off or at the other build's function address: the code check refuses it
    gameimage::Table()[ragdollsites::kFnUpdateRagdolls.hash] += 1;
    sel = SelectSite(unknown, a, why);
    Check(!sel && a.updateRagdolls == 0, tag + "unknown version with a table address one byte off is refused by the code check");
    FillTable(img, aLayout);
    gameimage::Table()[ragdollsites::kFnUpdateRagdolls.hash] = base + ragdollsites::kFnUpdateRagdolls.rva[1 - i];
    sel = SelectSite(unknown, a, why);
    Check(!sel && a.updateRagdolls == 0, tag + "unknown version with the table pointing at the other build's address is refused");
    FillTable(img, aLayout);

    // every prologue byte, changed one at a time: refused (reference build and unknown version)
    const auto size = ragdollsites::kPrologue[i].size;
    bool allRefused = true;
    for (uint16_t k = 0; k < size; ++k)
    {
        img.mem[rva + k] ^= 0x01;
        env = gameimage::MakeEnv(img);
        gamebuild::Env env2 = gameimage::MakeEnv(img, other);
        const bool refusedKnown = !SelectSite(env, a, why) && a.updateRagdolls == 0;
        const bool refusedUnknown = !SelectSite(env2, a, why) && a.updateRagdolls == 0;
        img.mem[rva + k] ^= 0x01;
        if (!refusedKnown || !refusedUnknown)
        {
            allRefused = false;
            std::printf("  prologue byte %u changed but accepted (known=%d unknown=%d)\n", static_cast<unsigned>(k),
                        refusedKnown ? 0 : 1, refusedUnknown ? 0 : 1);
        }
    }
    Check(allRefused, tag + "a changed byte anywhere in the prologue is refused");
    env = gameimage::MakeEnv(img);
    sel = SelectSite(env, a, why);
    Check(sel.layout == aLayout && a.updateRagdolls == base + rva, tag + "restored copy is accepted again");

    // the version number of the other reference build on this code: refused (a known build has to match its own layout)
    const Layout otherLayout = aLayout == Layout::L250 ? Layout::L251 : Layout::L250;
    gamebuild::Env wrong = gameimage::MakeEnv(img, gamebuild::kReference[gamebuild::Index(otherLayout)]);
    sel = SelectSite(wrong, a, why);
    Check(!sel && why.find("known build") != std::string::npos, tag + "the other build's version number on this code is refused");

    // the other layout's tables applied to this build, directly (reference selection and address-table selection)
    Check(!ragdollsites::Check(env, Selected{otherLayout, true}, a, why) && a.updateRagdolls == 0,
          tag + "the other layout's check refuses this build (reference selection)");
    FillTable(img, otherLayout); // the table as the other layout would list it: its RVA in this image
    Check(!ragdollsites::Check(unknown, Selected{otherLayout, false}, a, why) && a.updateRagdolls == 0,
          tag + "the other layout's check refuses this build (address table selection)");
    // the other layout's anchor RVA on this image's table with this layout's selection must not pass either
    Check(!ragdollsites::Check(unknown, Selected{aLayout, false}, a, why) && a.updateRagdolls == 0,
          tag + "this layout's check refuses the other layout's table address");
    FillTable(img, aLayout);
    Check(ragdollsites::Check(unknown, Selected{aLayout, false}, a, why) && a.updateRagdolls == base + rva,
          tag + "this layout's check with its own table address passes");

    // no selection: refused
    Check(!ragdollsites::Check(env, Selected{}, a, why) && a.updateRagdolls == 0, tag + "no selection is refused");
}

void TestRigNameCount()
{
    using ragdollsites::RigNameCount;
    // 2.50: the value at +8, whatever the size says
    Check(RigNameCount(Layout::L250, 619, 619) == 619, "2.50: capacity == size -> capacity");
    Check(RigNameCount(Layout::L250, 700, 619) == 700, "2.50: size below capacity is ignored");
    Check(RigNameCount(Layout::L250, 619, 0) == 619, "2.50: size 0 is ignored");
    Check(RigNameCount(Layout::L250, 619, 900) == 619, "2.50: size above capacity is ignored");
    // 2.51: size at +0xC when 0 < size <= capacity, otherwise the value at +8
    Check(RigNameCount(Layout::L251, 619, 619) == 619, "2.51: capacity == size -> size");
    Check(RigNameCount(Layout::L251, 700, 619) == 619, "2.51: size below capacity wins");
    Check(RigNameCount(Layout::L251, 700, 1) == 1, "2.51: size 1 is a valid size");
    Check(RigNameCount(Layout::L251, 619, 0) == 619, "2.51: size 0 falls back to the value at +8");
    Check(RigNameCount(Layout::L251, 619, 900) == 619, "2.51: size above capacity falls back to the value at +8");
    Check(RigNameCount(Layout::L251, 0, 0) == 0, "2.51: both 0 -> 0");
    Check(RigNameCount(Layout::L251, 0, 5) == 0, "2.51: capacity 0 and size above it falls back to the value at +8");
    // no layout selected behaves like the unchanged reading
    Check(RigNameCount(Layout::None, 700, 619) == 700, "no layout: the value at +8");
}
} // namespace

int main(int argc, char** argv)
{
    // layout tables are consistent
    for (size_t i = 0; i < gamebuild::kLayouts; ++i)
    {
        Check(ragdollsites::kPrologue[i].size >= 16, "the prologue is long enough to identify the function");
        Check(ragdollsites::kPrologue[i].mask == nullptr, "the prologue is compared exactly (no relative field in it)");
        Check(ragdollsites::kPrologue[i].size >= 14, "the prologue covers at least the 14 bytes the hook relocates");
        Check(ragdollsites::kFnUpdateRagdolls.rva[i] != 0, "the anchor exists in every layout");
    }
    Check(ragdollsites::kFnUpdateRagdolls.hash != 0, "the anchor has an address-table hash");
    // The test table is filled from the anchor itself, so the constants are pinned here against the values read from the game's
    // address table (hash of the job body, its RVA in each build).
    Check(ragdollsites::kFnUpdateRagdolls.hash == 0x30C9166Fu, "the anchor hash is the game's address-table hash of the job body");
    Check(ragdollsites::kFnUpdateRagdolls.rva[0] == 0x286EDC, "the 2.50 RVA of the job body");
    Check(ragdollsites::kFnUpdateRagdolls.rva[1] == 0x189C120, "the 2.51 RVA of the job body");
    TestRigNameCount();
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
    std::printf("RagdollSiteTest: %d passed, %d failed, %d executable(s) checked\n", g_pass, g_fail, ran);
    return g_fail == 0 ? 0 : 1;
}

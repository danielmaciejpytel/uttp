// Offline check of src/CoreSites.hpp against copies of the game executables (arguments: path of the 2.50 copy, path of the
// 2.51 copy; a path that does not exist is skipped). For each copy: the reference build is recognised and its three places
// hold the expected code at the known addresses; the same code under an unknown version number is found through the address
// table; without the table, with a changed byte, or under the version number of the other build nothing is accepted.
#include "../src/CoreSites.hpp"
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
    gameimage::Add(aImage, coresites::kFnFK, aLayout);
    gameimage::Add(aImage, coresites::kFnMapping, aLayout);
    gameimage::Add(aImage, coresites::kFnPoseChain, aLayout);
}

Selected SelectCore(const gamebuild::Env& aEnv, coresites::Addresses& aOut, std::string& aWhy)
{
    std::string last;
    aOut = {}; // the probe is not called at all when the build cannot be probed
    const Selected sel = gamebuild::Select(aEnv, [&](Selected s) { return coresites::Check(aEnv, s, aOut, last); }, aWhy);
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
    Check(img.version == gamebuild::kReference[i], tag + "the copy is the reference build of the layout (file version)");

    // reference build, with the address table of that build
    FillTable(img, aLayout);
    gamebuild::Env env = gameimage::MakeEnv(img);
    coresites::Addresses a;
    std::string why;
    Selected sel = SelectCore(env, a, why);
    Check(sel.layout == aLayout && sel.exact, tag + "reference build: its layout is selected (" + why + ")");
    Check(a.fk == base + coresites::kFnFK.rva[i] && a.mapping == base + coresites::kFnMapping.rva[i], tag + "hook targets at the known RVAs");
    Check(a.fkCall == base + coresites::kSiteFkCall.anchor.rva[i] + coresites::kSiteFkCall.offset[i] + coresites::kFkCallInsn[i],
          tag + "call instruction at the known RVA");
    Check(gameimage::CountInText(img, coresites::kFkHead[i]) == 1, tag + "skeleton pass head is unique in the code section");
    Check(gameimage::CountInText(img, coresites::kMappingHead[i]) == 1, tag + "pose mapping head is unique in the code section");
    std::string note;
    Check(gamebuild::AnchorAddr(env, sel, coresites::kFnFK, &note) != 0 && note.empty(), tag + "the address table agrees with the known RVA");

    // reference build without the address table (the table is not needed for a known build)
    gamebuild::Env noTable = gameimage::MakeEnv(img, false);
    sel = SelectCore(noTable, a, why);
    Check(sel.layout == aLayout && sel.exact && a.fk != 0, tag + "reference build without the address table is accepted");

    // the same code under a version number the plugin does not know: found through the address table
    const gamebuild::FileVersion other{3, 0, 99, 7};
    gamebuild::Env unknown = gameimage::MakeEnv(img, other);
    sel = SelectCore(unknown, a, why);
    Check(sel.layout == aLayout && !sel.exact, tag + "unknown version with the same code: layout found, not exact (" + why + ")");
    Check(a.fk == base + coresites::kFnFK.rva[i] && a.fkCall != 0, tag + "unknown version: the same places through the address table");

    // unknown version without the table: refused
    gamebuild::Env unknownNoTable = gameimage::MakeEnv(img, other, false);
    sel = SelectCore(unknownNoTable, a, why);
    Check(!sel && a.fk == 0, tag + "unknown version without the address table is refused");

    // unknown version, the table lacks one anchor: refused
    gameimage::Table().erase(coresites::kFnMapping.hash);
    sel = SelectCore(unknown, a, why);
    Check(!sel, tag + "unknown version with an anchor missing from the table is refused");
    FillTable(img, aLayout);

    // unknown version, the table points one byte off: the code check refuses it
    gameimage::Table()[coresites::kFnFK.hash] += 1;
    sel = SelectCore(unknown, a, why);
    Check(!sel, tag + "unknown version with a wrong table address is refused by the code check");
    FillTable(img, aLayout);

    // one changed byte at each place: refused (reference build)
    struct Spot
    {
        uint32_t rva;
        const char* name;
    };
    const Spot spots[] = {
        {coresites::kFnFK.rva[i] + 5, "skeleton pass head"},
        {coresites::kFnMapping.rva[i] + 9, "pose mapping head"},
        {coresites::kSiteFkCall.anchor.rva[i] + coresites::kSiteFkCall.offset[i] + coresites::kFkCallInsn[i], "call opcode"},
        {coresites::kSiteFkCall.anchor.rva[i] + coresites::kSiteFkCall.offset[i] + coresites::kFkCallInsn[i] + 1, "call target"},
    };
    for (const Spot& s : spots)
    {
        img.mem[s.rva] ^= 0x01;
        env = gameimage::MakeEnv(img);
        sel = SelectCore(env, a, why);
        Check(!sel && a.fk == 0, tag + "a changed byte in the " + s.name + " is refused");
        img.mem[s.rva] ^= 0x01;
    }
    env = gameimage::MakeEnv(img);
    sel = SelectCore(env, a, why);
    Check(sel.layout == aLayout, tag + "restored copy is accepted again");

    // the version number of the other reference build on this code: refused (a known build has to match its own layout)
    const Layout otherLayout = aLayout == Layout::L250 ? Layout::L251 : Layout::L250;
    gamebuild::Env wrong = gameimage::MakeEnv(img, gamebuild::kReference[gamebuild::Index(otherLayout)]);
    sel = SelectCore(wrong, a, why);
    Check(!sel && why.find("known build") != std::string::npos, tag + "the other build's version number on this code is refused");
}
} // namespace

int main(int argc, char** argv)
{
    // layout tables are consistent
    for (size_t i = 0; i < gamebuild::kLayouts; ++i)
    {
        Check(coresites::kFkHead[i].size >= 16 && coresites::kMappingHead[i].size >= 16, "heads are long enough to identify the functions");
        Check(coresites::kFkCall[i].data[coresites::kFkCallInsn[i]] == 0xE8, "the call pattern holds a call opcode at the instruction offset");
        Check(coresites::kFkCall[i].size == coresites::kFkCallInsn[i] + 5, "the call pattern ends with the call");
    }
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
    std::printf("CoreSitesTest: %d passed, %d failed, %d executable(s) checked\n", g_pass, g_fail, ran);
    return g_fail == 0 ? 0 : 1;
}

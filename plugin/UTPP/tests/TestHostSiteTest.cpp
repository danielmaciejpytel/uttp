// Offline test for the background pad input site of the test-only host plugin (testhost/TestHostCore.hpp) against COPIES of the
// game executables (never the installed game file). No game, no RED4ext.
// Usage: utpp_testhost_site_test <Cyberpunk2077.exe copy of the 2.50 build> <copy of the 2.51 build>
//        (a missing copy is skipped)
// For each copy:
//   positive: the reference build is recognised and the gate block, the gate, the call through the GetForegroundWindow import
//             slot, the branch targets and the called functions are where the layout says; the block (and the common tail of
//             the 2.51 layout) occurs exactly once in .text; every hooked import resolves; the same code under an unknown file
//             version is found through the address table; the patched gate is recognised;
//   negative: no table, a missing or shifted anchor, a changed byte at every place of the block (original and patched gate),
//             a different gate instruction, an unknown import, the other build's file version -> refused.

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "../testhost/TestHostCore.hpp"
#include "GameImage.hpp"
#include "TestCheck.hpp"

namespace th = utpp::testhost;
using namespace utpp;
using gamebuild::Layout;
using gamebuild::Selected;

namespace
{
using testcheck::failonly::Check;
using testcheck::failonly::g_pass;
using testcheck::failonly::g_fail;

struct Import
{
    const char* dll;
    const char* name;
};

// every import the plugin hooks, in the order of the slot tables below
const Import kImports[] = {
    {"XINPUT9_1_0.dll", "XInputGetState"}, {"USER32.dll", "ClipCursor"},          {"USER32.dll", "SetCursorPos"},
    {"USER32.dll", "SetCursor"},           {"USER32.dll", "SetForegroundWindow"}, {"USER32.dll", "SetFocus"},
    {"USER32.dll", "SetActiveWindow"},     {"USER32.dll", "GetCursorPos"},        {"USER32.dll", "GetForegroundWindow"},
};

// what the reference build holds (read from the executable copies; the test is the independent statement of these values)
struct Known
{
    Layout layout;
    uint32_t block, gate, foregroundCall;
    uint32_t tail, tailCallTarget, lastCallTarget; // 2.51 only: the common tail and the targets of the two calls (2.50: lastCall only)
    uint32_t slots[9];
    std::vector<uint32_t> maskedBlock, maskedTail;
};

std::vector<uint32_t> Range(uint32_t aFrom, uint32_t aCount)
{
    std::vector<uint32_t> v;
    for (uint32_t i = 0; i < aCount; ++i)
        v.push_back(aFrom + i);
    return v;
}

std::vector<uint32_t> Join(std::vector<uint32_t> a, const std::vector<uint32_t>& b)
{
    a.insert(a.end(), b.begin(), b.end());
    return a;
}

Known Known250()
{
    Known k{};
    k.layout = Layout::L250;
    k.block = 0x20849AA;
    k.gate = 0x20849C6;
    k.foregroundCall = 0x20849B9;
    k.lastCallTarget = 0x5D4D44;
    const uint32_t slots[9] = {0x2FF3F80, 0x2FF3C50, 0x2FF3BD0, 0x2FF3C40, 0x2FF3BE8, 0x2FF3BF0, 0x2FF3CF8, 0x2FF3C38, 0x2FF3C60};
    std::copy(std::begin(slots), std::end(slots), k.slots);
    k.maskedBlock = Join(Range(0x11, 4), Range(0x29, 4)); // call [rip+disp32], call rel32
    return k;
}

Known Known251()
{
    Known k{};
    k.layout = Layout::L251;
    k.block = 0xA7FAFD;
    k.gate = 0xA7FB1A;
    k.foregroundCall = 0xA7FB0D;
    k.tail = 0xA7FBE0;
    k.tailCallTarget = 0xA805B0;
    k.lastCallTarget = 0x379B980;
    const uint32_t slots[9] = {0x425FF78, 0x425FC88, 0x425FCF0, 0x425FCA0, 0x425FD80, 0x425FD90, 0x425FC20, 0x425FCE0, 0x425FC78};
    std::copy(std::begin(slots), std::end(slots), k.slots);
    // option jne rel32, call [rip+disp32], gate jne rel32, call rel32
    k.maskedBlock = Join(Join(Range(12, 4), Range(18, 4)), Join(Range(31, 4), Range(58, 4)));
    k.maskedTail = Range(11, 4); // call rel32
    return k;
}

// The ids of the game's address table of the functions the module resolves, with their RVAs in both builds (0 = no separate
// entry in that build). Written independently of the module's tables, as read from the game's address tables of both builds.
struct KnownAnchor
{
    uint32_t hash;
    uint32_t rva[2];
};
const KnownAnchor kKnownAnchors[] = {
    {0xF497238Eu, {0x20849A0, 0}},        // 2.50: the function that holds the gate (inlined in 2.51)
    {0x0DA1211Fu, {0x5D5414, 0xA7F9F0}},  // the function that holds the gate, in 2.51 the per-frame input update
    {0x2BA621A6u, {0x5D4D44, 0}},          // moves the queued pad events
    {0xF1C20CB2u, {0x22CA300, 0x379B980}}, // takes the pad manager's lock
    {0x4ED8179Eu, {0x5D4C38, 0xA805B0}},   // appends a list to the frame's list
};

std::vector<uint32_t> MaskedIndexes(const gamebuild::Bytes& aBytes)
{
    std::vector<uint32_t> v;
    for (uint32_t i = 0; i < aBytes.size; ++i)
        if (aBytes.mask && aBytes.mask[i] == 0)
            v.push_back(i);
    return v;
}

// the address table of the test: every anchor the module resolves under the layout
void FillTable(const gameimage::Image& aImage, Layout aLayout)
{
    gameimage::Table().clear();
    th::ForEachAnchor(aLayout, [&](const gamebuild::Anchor& aAnchor) { gameimage::Add(aImage, aAnchor, aLayout); });
}

std::vector<gamebuild::Anchor> Anchors(Layout aLayout)
{
    std::vector<gamebuild::Anchor> v;
    th::ForEachAnchor(aLayout, [&](const gamebuild::Anchor& aAnchor) { v.push_back(aAnchor); });
    return v;
}

// the start-up selection of the module, as TestHost.cpp runs it
Selected SelectGate(const gamebuild::Env& aEnv, th::Addresses& aOut, std::string& aWhy)
{
    std::string last;
    aOut = {};
    const Selected sel = gamebuild::Select(aEnv, [&](Selected s) { return th::Check(aEnv, s, aOut, last); }, aWhy);
    if (!sel && !last.empty())
        aWhy += " (" + last + ")";
    return sel;
}

void TestImage(const char* aPath, const Known& aKnown)
{
    const Layout layout = aKnown.layout;
    const std::string tag = std::string("[") + gamebuild::Name(layout) + "] ";
    gameimage::Image img;
    if (!gameimage::Load(aPath, img))
    {
        Check(false, tag + "the executable copy loads");
        return;
    }
    const size_t i = gamebuild::Index(layout);
    const auto base = reinterpret_cast<uintptr_t>(img.Base());
    Check(img.version == gamebuild::kReference[i], tag + "the copy is the reference build of the layout (file version)");

    // ---- the tables themselves
    Check(MaskedIndexes(th::kBlock[i]) == aKnown.maskedBlock, tag + "the masked bytes of the block are exactly the rel32 / RIP fields");
    if (layout == Layout::L251)
        Check(MaskedIndexes(th::kTail251Bytes) == aKnown.maskedTail, tag + "the masked bytes of the tail are exactly its call rel32");
    Check(th::kBlock[i].data[th::kGateOffset[i]] == th::kGateOriginal[i][0] &&
              th::kBlock[i].data[th::kGateOffset[i] + 1] == th::kGateOriginal[i][1] &&
              th::kBlock[i].mask[th::kGateOffset[i]] == 0xFF && th::kBlock[i].mask[th::kGateOffset[i] + 1] == 0xFF,
          tag + "the table holds the original gate bytes, compared");
    Check(th::kBlock[i].data[th::kForegroundCallOffset[i]] == 0xFF && th::kBlock[i].data[th::kForegroundCallOffset[i] + 1] == 0x15,
          tag + "the foreground call is a call [rip+disp32]");
    Check(th::kBlock[i].data[th::kLastCallOffset[i]] == 0xE8 && th::kLastCallOffset[i] + 5 == th::kBlock[i].size,
          tag + "the block ends with a call rel32");
    Check((aKnown.block + th::kGateOffset[i]) % 2 == 0, tag + "gate RVA is 2-byte aligned (single interlocked 16-bit write)");

    // ---- the anchors of the module carry the ids and addresses of the game's address tables (not derived from the module)
    for (const gamebuild::Anchor& anchor : Anchors(layout))
    {
        const KnownAnchor* known = nullptr;
        for (const KnownAnchor& k : kKnownAnchors)
            if (k.hash == anchor.hash)
                known = &k;
        char what[96];
        std::snprintf(what, sizeof(what), "anchor id 0x%08X is a known function", anchor.hash);
        Check(known != nullptr, tag + what);
        if (known)
        {
            std::snprintf(what, sizeof(what), "anchor id 0x%08X has the addresses of both builds", anchor.hash);
            Check(anchor.rva[0] == known->rva[0] && anchor.rva[1] == known->rva[1], tag + what);
        }
    }

    // ---- reference build, with the address table of that build
    FillTable(img, layout);
    gamebuild::Env env = gameimage::MakeEnv(img);
    th::Addresses a;
    std::string why;
    bool ok = th::Check(env, Selected{layout, true}, a, why);
    Check(ok && a.block == base + aKnown.block && a.gate == base + aKnown.gate && a.foregroundCall == base + aKnown.foregroundCall &&
              a.state == th::GateState::Original,
          tag + "reference build: block, gate and foreground call at the known RVAs, gate original (" + why + ")");
    Selected sel = SelectGate(env, a, why);
    Check(sel.layout == layout && sel.exact && a.block == base + aKnown.block,
          tag + "reference build: the layout is selected, exact (" + why + ")");
    for (const gamebuild::Anchor& anchor : Anchors(layout))
    {
        std::string note;
        Check(gamebuild::AnchorAddr(env, sel, anchor, &note) != 0 && note.empty(),
              tag + "the address table agrees with the known RVA of anchor " + std::to_string(anchor.hash));
    }
    Check(gameimage::CountInText(img, th::kBlock[i]) == 1, tag + "the gate block occurs exactly once in the code section");
    if (layout == Layout::L251)
        Check(gameimage::CountInText(img, th::kTail251Bytes) == 1, tag + "the common tail occurs exactly once in the code section");

    // ---- the branches and calls of the block, read from the image independently of the module's check
    const uint8_t* block = img.Base() + aKnown.block;
    if (layout == Layout::L250)
    {
        // both short branches skip exactly to the end of the block (the block holds no other instruction after the call)
        Check(0x0D + 2 + block[0x0E] == th::kBlock[i].size, tag + "option jne skips the pad event call");
        Check(th::kGateOffset[i] + 2 + block[th::kGateOffset[i] + 1] == th::kBlock[i].size, tag + "gate jne skips the pad event call");
        Check(gamebuild::CallTarget(env, base + aKnown.block + th::kLastCallOffset[i]) == base + aKnown.lastCallTarget,
              tag + "the last call targets the pad event function");
    }
    else
    {
        Check(gamebuild::JccTarget(env, base + aKnown.block + th::kOptionBranchOffset251) == base + aKnown.tail,
              tag + "option jne lands on the common tail");
        Check(gamebuild::RelTarget(env, base + aKnown.gate + 2) == base + aKnown.tail, tag + "gate jne lands on the common tail");
        Check(base + aKnown.block + th::kTailOffset251 == base + aKnown.tail, tag + "the tail offset is the distance to the tail");
        Check(gamebuild::CallTarget(env, base + aKnown.tail + th::kTailCallOffset251) == base + aKnown.tailCallTarget,
              tag + "the tail calls the frame list function");
        Check(gamebuild::CallTarget(env, base + aKnown.block + th::kLastCallOffset[i]) == base + aKnown.lastCallTarget,
              tag + "the last call takes the pad lock");
    }
    (void)block;

    // ---- imports: every hooked import resolves to its slot; the gate's call goes through the GetForegroundWindow slot
    for (size_t k = 0; k < std::size(kImports); ++k)
    {
        char name[96];
        std::snprintf(name, sizeof(name), "import slot %s!%s", kImports[k].dll, kImports[k].name);
        Check(th::FindImportSlot(img.Base(), img.mem.size(), kImports[k].dll, kImports[k].name) == aKnown.slots[k], tag + name);
    }
    Check(gamebuild::RelTarget(env, base + aKnown.foregroundCall + 2) == base + aKnown.slots[8],
          tag + "the gate's call goes through the GetForegroundWindow slot");
    Check(th::FindImportSlot(img.Base(), img.mem.size(), "user32.DLL", "GetForegroundWindow") == aKnown.slots[8],
          tag + "import lookup ignores the DLL name case");
    Check(th::FindImportSlot(img.Base(), img.mem.size(), "USER32.dll", "GetAsyncKeyState") == 0, tag + "no GetAsyncKeyState import");
    Check(th::FindImportSlot(img.Base(), img.mem.size(), "USER32.dll", "NoSuchFunction") == 0, tag + "unknown import -> 0");
    Check(th::FindImportSlot(img.Base(), img.mem.size(), "NOSUCH.dll", "ClipCursor") == 0, tag + "unknown DLL -> 0");

    // ---- reference build without the address table (not needed for a known build)
    gamebuild::Env noTable = gameimage::MakeEnv(img, false);
    sel = SelectGate(noTable, a, why);
    Check(sel.layout == layout && sel.exact && a.gate != 0, tag + "reference build without the address table is accepted");

    // ---- the same code under a file version the plugin does not know: found through the address table
    const gamebuild::FileVersion other{3, 0, 99, 7};
    gamebuild::Env unknown = gameimage::MakeEnv(img, other);
    sel = SelectGate(unknown, a, why);
    Check(sel.layout == layout && !sel.exact, tag + "unknown version with the same code: layout found, not exact (" + why + ")");
    Check(a.block == base + aKnown.block && a.gate == base + aKnown.gate && a.foregroundCall == base + aKnown.foregroundCall,
          tag + "unknown version: the same places through the address table");

    gamebuild::Env unknownNoTable = gameimage::MakeEnv(img, other, false);
    sel = SelectGate(unknownNoTable, a, why);
    Check(!sel && a.block == 0, tag + "unknown version without the address table is refused");

    for (const gamebuild::Anchor& anchor : Anchors(layout))
    {
        const std::string what = " (anchor " + std::to_string(anchor.hash) + ")";
        gameimage::Table().erase(anchor.hash);
        sel = SelectGate(unknown, a, why);
        Check(!sel && a.block == 0, tag + "unknown version with an anchor missing from the table is refused" + what);
        FillTable(img, layout);
        gameimage::Table()[anchor.hash] += 1;
        sel = SelectGate(unknown, a, why);
        Check(!sel && a.block == 0, tag + "unknown version with a wrong table address is refused by the code check" + what);
        FillTable(img, layout);
    }
    sel = SelectGate(unknown, a, why);
    Check(sel.layout == layout, tag + "unknown version accepted again with the full table");

    // ---- one changed byte at every place of the block, with the original and with the patched gate: refused
    const uint32_t blockSize = th::kBlock[i].size;
    for (int patched = 0; patched < 2; ++patched)
    {
        if (patched)
            std::memcpy(img.mem.data() + aKnown.gate, th::kGatePatched[i], 2);
        const th::GateState wanted = patched ? th::GateState::Patched : th::GateState::Original;
        env = gameimage::MakeEnv(img);
        ok = th::Check(env, Selected{layout, true}, a, why);
        Check(ok && a.state == wanted, tag + (patched ? "patched gate is recognised" : "original gate is recognised"));
        Check(th::ClassifyGate(env, Selected{layout, true}, base + aKnown.block) == wanted,
              tag + (patched ? "ClassifyGate: patched" : "ClassifyGate: original"));
        uint32_t accepted = 0;
        for (uint32_t off = 0; off < blockSize; ++off)
        {
            img.mem[aKnown.block + off] ^= 0x01;
            env = gameimage::MakeEnv(img);
            if (th::Check(env, Selected{layout, true}, a, why) || a.block != 0)
                ++accepted;
            img.mem[aKnown.block + off] ^= 0x01;
        }
        Check(accepted == 0, tag + (patched ? "a changed byte anywhere in the block with the patched gate is refused (" : "a changed byte anywhere in the block is refused (") +
                                 std::to_string(accepted) + " accepted)");
    }
    std::memcpy(img.mem.data() + aKnown.gate, th::kGateOriginal[i], 2);
    env = gameimage::MakeEnv(img);
    Check(th::Check(env, Selected{layout, true}, a, why) && a.state == th::GateState::Original, tag + "restore gives the original bytes");
    if (layout == Layout::L251)
    {
        uint32_t accepted = 0;
        for (uint32_t off = 0; off < th::kTail251Bytes.size; ++off)
        {
            img.mem[aKnown.tail + off] ^= 0x01;
            env = gameimage::MakeEnv(img);
            if (th::Check(env, Selected{layout, true}, a, why) || a.block != 0)
                ++accepted;
            img.mem[aKnown.tail + off] ^= 0x01;
        }
        Check(accepted == 0, tag + "a changed byte anywhere in the common tail is refused (" + std::to_string(accepted) + " accepted)");
    }

    // ---- a different gate instruction
    const uint8_t je[2] = {static_cast<uint8_t>(th::kGateOriginal[i][0] == 0x75 ? 0x74 : 0x0F),
                           static_cast<uint8_t>(th::kGateOriginal[i][0] == 0x75 ? th::kGateOriginal[i][1] : 0x84)};
    std::memcpy(img.mem.data() + aKnown.gate, je, 2);
    env = gameimage::MakeEnv(img);
    Check(!th::Check(env, Selected{layout, true}, a, why) && th::ClassifyGate(env, Selected{layout, true}, base + aKnown.block) == th::GateState::Unknown,
          tag + "different gate instruction -> unknown");
    std::memcpy(img.mem.data() + aKnown.gate, th::kGateOriginal[i], 2);

    // ---- the call must use the import slot that the import table names: no GetForegroundWindow import -> refused
    const char kName[] = "GetForegroundWindow";
    std::vector<size_t> nameAt;
    for (auto it = img.mem.begin(); (it = std::search(it, img.mem.end(), std::begin(kName), std::end(kName))) != img.mem.end(); ++it)
        nameAt.push_back(static_cast<size_t>(it - img.mem.begin()));
    Check(!nameAt.empty(), tag + "the import name of GetForegroundWindow is in the image");
    for (size_t at : nameAt)
        img.mem[at] = 'X';
    env = gameimage::MakeEnv(img);
    Check(th::FindImportSlot(img.Base(), img.mem.size(), "USER32.dll", "GetForegroundWindow") == 0 &&
              !th::Check(env, Selected{layout, true}, a, why),
          tag + "no GetForegroundWindow import -> refused");
    for (size_t at : nameAt)
        img.mem[at] = 'G';
    env = gameimage::MakeEnv(img);
    Check(th::Check(env, Selected{layout, true}, a, why), tag + "import name restored: accepted again");

    // ---- the version number of the other reference build on this code: refused (a known build has to match its own layout)
    const Layout otherLayout = layout == Layout::L250 ? Layout::L251 : Layout::L250;
    gamebuild::Env wrong = gameimage::MakeEnv(img, gamebuild::kReference[gamebuild::Index(otherLayout)]);
    sel = SelectGate(wrong, a, why);
    Check(!sel && why.find("known build") != std::string::npos, tag + "the other build's version number on this code is refused");
    Check(!th::Check(env, Selected{otherLayout, true}, a, why), tag + "the other layout's table does not match this code");
}
} // namespace

int main(int argc, char** argv)
{
    // layout tables are consistent
    for (size_t i = 0; i < gamebuild::kLayouts; ++i)
    {
        Check(th::kBlock[i].size == (i == 0 ? 0x2D : 0x3E), "block length per layout");
        Check(th::kGateOffset[i] + 2 <= th::kBlock[i].size && th::kForegroundCallOffset[i] + 6 <= th::kGateOffset[i],
              "the gate lies behind the foreground call inside the block");
        Check(th::kGateOriginal[i][0] != th::kGatePatched[i][0] || th::kGateOriginal[i][1] != th::kGatePatched[i][1],
              "the patch differs from the original gate bytes");
    }
    Check(th::kGatePatched[0][0] == 0x66 && th::kGatePatched[0][1] == 0x90, "2.50 patch is a 2-byte nop");
    Check(th::kGatePatched[1][0] == 0xEB && th::kGatePatched[1][1] == 0x04 &&
              th::kBlock[1].data[th::kGateOffset[1] + 2 + 4] == 0x4C,
          "2.51 patch is a short jump over the rest of the displacement to the next instruction");

    const Known known[2] = {Known250(), Known251()};
    int ran = 0;
    for (int k = 0; k < 2; ++k)
    {
        if (argc > k + 1 && argv[k + 1][0] && std::filesystem::exists(argv[k + 1]))
        {
            TestImage(argv[k + 1], known[k]);
            ++ran;
        }
        else
            std::printf("SKIP: no copy of the %s executable\n", gamebuild::Name(known[k].layout));
    }

    // pad dead zones
    Check(!th::PadActive(0, 0, 0, 0, 0, 0, 0), "neutral pad");
    Check(!th::PadActive(0, 30, 30, 7849, -7849, 8689, -8689), "inside dead zones");
    Check(th::PadActive(0, 0, 0, 0, 32767, 0, 0), "left stick up");
    Check(th::PadActive(0x1000, 0, 0, 0, 0, 0, 0), "button A");
    Check(th::PadActive(0, 0, 255, 0, 0, 0, 0), "right trigger");

    std::printf("utpp_testhost_site_test: %d passed, %d failed, %d executable(s) checked\n", g_pass, g_fail, ran);
    return g_fail ? 1 : 0;
}

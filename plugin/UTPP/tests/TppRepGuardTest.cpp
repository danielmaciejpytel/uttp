// Offline test of the vehicle exit guard of the TPP representation (src/world/TppRepGuardCore.hpp): the gating logic, the inline
// defer check and, given copies of the game executables (arguments: path of the 2.50 copy, path of the 2.51 copy; a path that
// does not exist is skipped), the code places of each layout: the reference build is recognised and every place holds the
// expected code at the known address; the same code under an unknown version number is found through the address table;
// without the table, with a missing anchor, with a changed byte anywhere in the checked code, or under the other layout nothing
// is accepted. The identity chain of the deactivation event is checked for both layouts.
#include "../src/world/TppRepGuardCore.hpp"
#include "GameImage.hpp"
#include "TestCheck.hpp"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

using namespace utpp::tpprepguard;
using utpp::gamebuild::Layout;
using utpp::gamebuild::Selected;
namespace gamebuild = utpp::gamebuild;
namespace gameimage = utpp::gameimage;

namespace
{
using testcheck::failonly::Check;
using testcheck::failonly::g_fail;
using testcheck::failonly::g_pass;

void GateTests()
{
    Gate g;
    Check(!GateActive(g, 1000), "closed gate is inactive");
    Check(GateSet(g, true, 1000) && GateActive(g, 1000), "on opens, active at once");
    Check(GateActive(g, 1000 + kMaxWindowMs - 1), "active just before the cap");
    Check(!GateSet(g, true, 2500) && g.openedAtMs == 1000, "repeat on while open does not reopen / extend");
    Check(!GateActive(g, 1000 + kMaxWindowMs), "inactive at the cap (3 s after the opening, refreshes ignored)");
    Check(GateSet(g, true, 5000) && GateActive(g, 5000) && g.openedAtMs == 5000,
          "on after the cap without an off (lost off after a reload): a new window opens");
    Check(!GateSet(g, false, 5100) && !g.open && !GateActive(g, 5100), "off closes");
    Check(GateSet(g, true, 6000) && GateActive(g, 6500), "next window after an off: active again");
    GateSet(g, false, 6600);
    Check(!GateActive(g, 6700), "off inside the window -> inactive at once");
    Check(!GateActive(true, 9000, 8999), "clock before the opening -> inactive");
}

void DecideTests()
{
    // the deactivation the game would send now (wanted 0, applied 1, no defer) is skipped only with the gate active
    Check(Decide(true, 0, 1, false) == Decision::SkipDeactivate, "gate active, wanted 0 != applied 1 -> skip");
    Check(Decide(false, 0, 1, false) == Decision::Pass, "gate inactive -> pass");
    Check(Decide(true, 1, 0, false) == Decision::Pass, "activation always passes");
    Check(Decide(true, 0, 0, false) == Decision::Pass, "nothing to do (wanted == applied) -> pass");
    Check(Decide(true, 1, 1, false) == Decision::Pass, "already active -> pass");
    Check(Decide(true, 0, 1, true) == Decision::Pass, "the game defers -> pass (the game changes nothing either)");
    Check(Decide(true, 0, 2, false) == Decision::SkipDeactivate, "applied any non-zero, wanted 0 -> skip");
}

// After a skip the detour writes applied = wanted: the next sync in the same window and after it has nothing to send.
void SequenceTest()
{
    Gate g;
    uint8_t wanted = 1, applied = 1;
    int sent = 0;
    auto sync = [&](uint64_t aNow) {
        const Decision d = Decide(GateActive(g, aNow), wanted, applied, false);
        if (d == Decision::SkipDeactivate)
        {
            applied = wanted;
            return;
        }
        if (wanted != applied)
        {
            if (wanted == 0)
                ++sent;
            applied = wanted;
        }
    };
    GateSet(g, true, 0);       // exit start
    for (uint64_t t = 0; t < 470; t += 16)
        sync(t);
    wanted = 0;                // the camera reaches FPP at 0.47 s
    for (uint64_t t = 470; t < 2000; t += 16)
        sync(t);
    GateSet(g, false, 2000);   // window end
    for (uint64_t t = 2000; t < 4000; t += 16)
        sync(t);
    Check(sent == 0 && applied == 0, "exit: no deactivation sent in or after the window, the camera state is released");
    wanted = 1;                // next mount with the TPP camera
    sync(5000);
    Check(applied == 1, "next mount activates as usual");
    wanted = 0;                // TPP -> FPP during a ride, no window
    sync(6000);
    Check(sent == 1, "ride perspective switch outside the window -> deactivation sent");
}

// ---- the inline defer check ----
namespace fake
{
int g_calls = 0;
const void* g_arg = nullptr;
uint8_t g_result = 0;
uint8_t __fastcall Slot(const void* aThis)
{
    ++g_calls;
    g_arg = aThis;
    return g_result;
}
} // namespace fake

void DeferInlineTests()
{
    // a component whose +0x150 holds an object whose vtable has the check in slot 0x1D8 / 8
    const void* vtable[64] = {};
    vtable[kPhotoModeSlotOff / sizeof(void*)] = reinterpret_cast<const void*>(&fake::Slot);
    struct Object
    {
        const void* const* vtable;
    } object{vtable};
    uint8_t component[0x200] = {};
    const Object* const objectPtr = &object;
    Check(!DeferInline(component), "no object at +0x150 -> not deferred, nothing called");
    Check(fake::g_calls == 0, "no object: the virtual is not called");
    std::memcpy(component + kPhotoModeSystemOff, &objectPtr, sizeof(objectPtr));
    fake::g_result = 1;
    Check(DeferInline(component) && fake::g_calls == 1 && fake::g_arg == &object, "virtual returns 1 -> deferred, called with the object");
    fake::g_result = 0;
    Check(!DeferInline(component) && fake::g_calls == 2, "virtual returns 0 -> not deferred");
    fake::g_result = 0x80; // only al counts, any non-zero value defers (test al,al)
    Check(DeferInline(component), "any non-zero result defers");
    // the displacements of the helper are the ones the checked bytes hold
    auto rd32 = [](const uint8_t* aP) { uint32_t v = 0; std::memcpy(&v, aP, 4); return v; };
    Check(rd32(kDeferInline251 + 3) == kPhotoModeSystemOff, "kDeferInline251 loads [this+0x150]");
    Check(rd32(kDeferInline251 + 17) == kPhotoModeSlotOff, "kDeferInline251 calls [vtable+0x1D8]");
    Check(rd32(kDeferHead250 + 9) == kPhotoModeSystemOff, "the 2.50 defer check loads [this+0x150]");
    Check(rd32(kSyncHead250 + 29) == kSyncWantedOff && rd32(kSyncHead251 + 30) == kSyncWantedOff, "both sync heads compare the wanted byte at +0x130");
    Check(rd32(kSyncHead250 + 20) == kSyncAppliedOff && rd32(kSyncHead251 + 21) == kSyncAppliedOff, "both sync heads read the applied byte at +0x131");
}

// ---- code places ----
struct Place
{
    const char* name;
    uintptr_t addr;
    gamebuild::Bytes bytes;
    bool mustBeUnique;
};

void FillTable(const gameimage::Image& aImage, Layout aLayout)
{
    gameimage::Table().clear();
    for (const gamebuild::Anchor* a : {&kFnSync, &kFnDefer, &kFnDeactFactory, &kFnBlockLock, &kFnBlockPush, &kFnBlockRelease})
        gameimage::Add(aImage, *a, aLayout);
}

bool Run(const gamebuild::Env& aEnv, Selected aSel, Addresses& aOut, std::string& aWhy)
{
    return utpp::tpprepguard::Check(aEnv, aSel, aOut, aWhy);
}

Selected SelectGuard(const gamebuild::Env& aEnv, Addresses& aOut, std::string& aWhy)
{
    std::string last;
    aOut = {};
    const Selected sel = gamebuild::Select(aEnv, [&](Selected s) { return Run(aEnv, s, aOut, last); }, aWhy);
    if (!sel && !last.empty())
        aWhy += " (" + last + ")";
    return sel;
}

std::vector<Place> PlacesOf(const gameimage::Image& aImage, Layout aLayout)
{
    const size_t i = gamebuild::Index(aLayout);
    const auto base = reinterpret_cast<uintptr_t>(aImage.Base());
    const uintptr_t sync = base + kFnSync.rva[i];
    std::vector<Place> p;
    p.push_back({"sync head", sync, kSyncHead[i], true});
    p.push_back({"defer check", sync + kSiteDefer.offset[i], kDeferSite[i], false});
    p.push_back({"deactivation branch", sync + kSiteDeactBranch.offset[i], kDeactBranch[i], true});
    if (aLayout == Layout::L250)
    {
        p.push_back({"defer check head", base + kFnDefer.rva[i], kDeferHead, true});
        p.push_back({"deactivation block", base + kBlock250.rva[i], kBlock[i], false});
    }
    else
    {
        p.push_back({"deactivation block A", sync + kSiteBlockA.offset[i], kBlock[i], true});
        p.push_back({"deactivation block B", sync + kSiteBlockB.offset[i], kBlockB, true});
        p.push_back({"applied = wanted tail", sync + kSiteTail.offset[i], kTail, true});
        p.push_back({"epilogue", sync + kSiteEpilogue.offset[i], kEpilogue, false});
    }
    return p;
}

// first byte of every relative field that the check resolves
std::vector<uintptr_t> ResolvedFields(const gameimage::Image& aImage, Layout aLayout)
{
    const size_t i = gamebuild::Index(aLayout);
    const auto base = reinterpret_cast<uintptr_t>(aImage.Base());
    const uintptr_t sync = base + kFnSync.rva[i];
    if (aLayout == Layout::L250)
        return {sync + kSiteDefer.offset[i] + 1, sync + kSiteDeactBranch.offset[i] + kDeactJcc[i] + 2,
                base + kBlock250.rva[i] + kFactoryCall[i] + 1};
    const uintptr_t blockA = sync + kSiteBlockA.offset[i], blockB = sync + kSiteBlockB.offset[i];
    return {sync + kSyncJcc251 + 2,
            sync + kSiteDefer.offset[i] + kDeferJcc251 + 2,
            sync + kSiteDeactBranch.offset[i] + kDeactJcc[i] + 2,
            blockA + kFactoryCall[i] + 1,
            blockA + kBlockLockCall251 + 1,
            blockB + kBlockPushCall251 + 1,
            blockB + kBlockReleaseCallA251 + 1,
            blockB + kBlockReleaseCallB251 + 1};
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
    const bool is250 = aLayout == Layout::L250;
    const auto base = reinterpret_cast<uintptr_t>(img.Base());
    Check(img.version == gamebuild::kReference[i], tag + "the copy is the reference build of the layout (file version)");

    // reference build, with the address table of that build
    FillTable(img, aLayout);
    gamebuild::Env env = gameimage::MakeEnv(img);
    Addresses a;
    std::string why;
    Selected sel = SelectGuard(env, a, why);
    Check(sel.layout == aLayout && sel.exact, tag + "reference build: its layout is selected (" + why + ")");
    const uintptr_t sync = base + kFnSync.rva[i];
    Check(a.sync == sync && a.factory == base + kFnDeactFactory.rva[i], tag + "hook target and factory at the known RVAs");
    Check(a.defer == (is250 ? base + kFnDefer.rva[i] : 0), tag + (is250 ? "2.50: the game's defer check is found" : "2.51: no defer function (evaluated by the mod)"));
    Check(a.block == (is250 ? base + kBlock250.rva[i] : sync + kSiteBlockA.offset[i]), tag + "deactivation block at the known place");
    Check(a.epilogue == (is250 ? 0 : sync + kSiteEpilogue.offset[i]), tag + "epilogue only on 2.51");

    // every place is unique where it must be (the old check pinned the sync head as unique; the others are verified unique)
    const std::vector<Place> places = PlacesOf(img, aLayout);
    for (const Place& p : places)
        if (p.mustBeUnique)
            Check(gameimage::CountInText(img, p.bytes) == 1, tag + p.name + " is unique in the code section");

    // every masked byte belongs to a relative field that the check resolves
    const std::vector<uintptr_t> fields = ResolvedFields(img, aLayout);
    for (const Place& p : places)
        for (uint16_t k = 0; k < p.bytes.size; ++k)
            if (p.bytes.mask && p.bytes.mask[k] == 0)
            {
                bool covered = false;
                for (uintptr_t f : fields)
                    covered = covered || (p.addr + k >= f && p.addr + k < f + 4);
                Check(covered, tag + p.name + ": masked byte " + std::to_string(k) + " is part of a resolved field");
            }
    for (uintptr_t f : fields) // and every resolved field is masked in a place (so that a new link does not break the check)
    {
        bool masked = false;
        for (const Place& p : places)
            for (uint16_t k = 0; k < p.bytes.size; ++k)
                masked = masked || (p.addr + k == f && p.bytes.mask && p.bytes.mask[k] == 0);
        Check(masked, tag + "resolved field at base+0x" + std::to_string(f - base) + " is masked");
    }

    // reference build without the address table (the table is not needed for a known build)
    gamebuild::Env noTable = gameimage::MakeEnv(img, false);
    sel = SelectGuard(noTable, a, why);
    Check(sel.layout == aLayout && sel.exact && a.sync == sync, tag + "reference build without the address table is accepted");

    // the same code under a version number the plugin does not know: found through the address table
    const gamebuild::FileVersion other{3, 0, 99, 7};
    gamebuild::Env unknown = gameimage::MakeEnv(img, other);
    sel = SelectGuard(unknown, a, why);
    Check(sel.layout == aLayout && !sel.exact, tag + "unknown version with the same code: layout found, not exact (" + why + ")");
    Check(a.sync == sync && a.factory == base + kFnDeactFactory.rva[i] && a.block != 0 &&
              a.defer == (is250 ? base + kFnDefer.rva[i] : 0) && a.epilogue == (is250 ? 0 : sync + kSiteEpilogue.offset[i]),
          tag + "unknown version: the same places through the address table");
    if (is250)
        Check(a.block == base + kBlock250.rva[i], tag + "unknown version: the unlisted block is reached through the branch");

    // unknown version without the table: refused
    gamebuild::Env unknownNoTable = gameimage::MakeEnv(img, other, false);
    sel = SelectGuard(unknownNoTable, a, why);
    Check(!sel && a.sync == 0, tag + "unknown version without the address table is refused");

    // unknown version, the table lacks one anchor: refused (every anchor of the layout in turn)
    for (const gamebuild::Anchor* an : {&kFnSync, &kFnDefer, &kFnDeactFactory, &kFnBlockLock, &kFnBlockPush, &kFnBlockRelease})
    {
        if (!an->rva[i])
            continue;
        FillTable(img, aLayout);
        gameimage::Table().erase(an->hash);
        sel = SelectGuard(unknown, a, why);
        char buf[32];
        std::snprintf(buf, sizeof(buf), "0x%08X", an->hash);
        Check(!sel && a.sync == 0, tag + "unknown version with anchor " + buf + " missing from the table is refused");
    }
    FillTable(img, aLayout);

    // unknown version, the table points one byte off: refused by the code check
    for (const gamebuild::Anchor* an : {&kFnSync, &kFnDefer, &kFnDeactFactory, &kFnBlockLock, &kFnBlockPush, &kFnBlockRelease})
    {
        if (!an->rva[i])
            continue;
        FillTable(img, aLayout);
        gameimage::Table()[an->hash] += 1;
        sel = SelectGuard(unknown, a, why);
        char buf[32];
        std::snprintf(buf, sizeof(buf), "0x%08X", an->hash);
        Check(!sel, tag + "unknown version with a wrong table address for " + buf + " is refused");
    }
    FillTable(img, aLayout);

    // one changed byte at every compared place, and in every resolved relative field: refused (reference build and unknown build)
    int flips = 0;
    auto flipRefused = [&](uintptr_t aAddr, const std::string& aName) {
        const size_t idx = aAddr - base;
        img.mem[idx] ^= 0x01;
        gamebuild::Env refEnv = gameimage::MakeEnv(img);
        gamebuild::Env unkEnv = gameimage::MakeEnv(img, other);
        Addresses r;
        std::string w;
        const bool refRefused = !Run(refEnv, Selected{aLayout, true}, r, w) && r.sync == 0;
        const bool unkRefused = !Run(unkEnv, Selected{aLayout, false}, r, w) && r.sync == 0;
        img.mem[idx] ^= 0x01;
        Check(refRefused, tag + "a changed byte in " + aName + " is refused (reference build)");
        Check(unkRefused, tag + "a changed byte in " + aName + " is refused (unknown build)");
        ++flips;
    };
    for (const Place& p : places)
        for (uint16_t k = 0; k < p.bytes.size; ++k)
        {
            const bool compared = !p.bytes.mask || p.bytes.mask[k] == 0xFF;
            if (!compared)
                continue;
            // the 2.50 branch pin stops at the opcode; its rel32 is masked, so everything compared is a plain byte
            flipRefused(p.addr + k, std::string(p.name) + " byte " + std::to_string(k));
        }
    for (uintptr_t f : fields)
        for (uint32_t k = 0; k < 4; ++k)
            flipRefused(f + k, "the relative field at base+0x" + std::to_string(f - base) + " byte " + std::to_string(k));
    int expectedFlips = static_cast<int>(fields.size()) * 4;
    for (const Place& p : places)
        for (uint16_t k = 0; k < p.bytes.size; ++k)
            expectedFlips += (!p.bytes.mask || p.bytes.mask[k] == 0xFF) ? 1 : 0;
    Check(flips == expectedFlips && flips > 50, tag + "the flip loop covered every compared byte and every field (" + std::to_string(flips) + " flips)");
    env = gameimage::MakeEnv(img);
    sel = SelectGuard(env, a, why);
    Check(sel.layout == aLayout && a.sync == sync, tag + "restored copy is accepted again");

    // the other layout's selection on this code: refused
    const Layout otherLayout = is250 ? Layout::L251 : Layout::L250;
    Check(!Run(env, Selected{otherLayout, true}, a, why) && a.sync == 0, tag + "the other layout, exact, on this code is refused");
    FillTable(img, otherLayout);
    Check(!Run(unknown, Selected{otherLayout, false}, a, why) && a.sync == 0, tag + "the other layout, unknown build, on this code is refused");
    FillTable(img, aLayout);
    // the version number of the other reference build on this code: refused (a known build has to match its own layout)
    gamebuild::Env wrong = gameimage::MakeEnv(img, gamebuild::kReference[gamebuild::Index(otherLayout)]);
    sel = SelectGuard(wrong, a, why);
    Check(!sel && why.find("known build") != std::string::npos, tag + "the other build's version number on this code is refused");
    Check(!Run(env, Selected{}, a, why) && why.find("no code layout") != std::string::npos, tag + "no layout selected -> refused");

    // ---- identity of the event the factory builds ----
    const uint8_t* m = img.mem.data();
    auto relTarget = [&](uintptr_t aField) { return gamebuild::RelTarget(env, aField, 0); };
    const uintptr_t factory = base + kFnDeactFactory.rva[i];
    const uintptr_t vtable = base + kFnDeactVtable.rva[i];
    const uintptr_t getType = base + kFnDeactGetType.rva[i];
    const uintptr_t slot = base + kSlotDeactClass.rva[i];
    const uintptr_t registration = base + kFnDeactRegistration.rva[i];
    if (is250)
    {
        const uintptr_t ctor = base + kFnDeactCtor250.rva[i];
        Check(gamebuild::CallTarget(env, factory + kFactoryCtorCall250) == ctor, tag + "the factory calls the event constructor");
        uint32_t size = 0;
        std::memcpy(&size, m + factory - base + 0x11, 4);
        Check(m[factory - base + 0x10] == 0xBA && size == 0x88, tag + "the factory allocates the 0x88-byte event");
        const uintptr_t lea = ctor + kCtorVtableLea250;
        Check(m[lea - base] == 0x48 && m[lea - base + 1] == 0x8D && m[lea - base + 2] == 0x0D && relTarget(lea + 3) == vtable,
              tag + "the constructor stores the event vtable");
    }
    else
    {
        const uintptr_t lea = factory + kFactoryVtableLea251;
        Check(m[lea - base] == 0x48 && m[lea - base + 1] == 0x8D && m[lea - base + 2] == 0x05 && relTarget(lea + 3) == vtable,
              tag + "the factory (constructor inlined) stores the event vtable");
        uint32_t size = 0;
        std::memcpy(&size, m + factory - base + 0x0E, 4);
        Check(m[factory - base + 0x0D] == 0xB9 && size == 0x88, tag + "the factory allocates the 0x88-byte event");
    }
    uint64_t vt0 = 0;
    std::memcpy(&vt0, m + (vtable - base), 8);
    Check(vt0 == 0x140000000ull + kFnDeactGetType.rva[i], tag + "event vtable slot 0 is GetType");
    Check(m[getType - base] == 0x48 && m[getType - base + 1] == 0x8B && m[getType - base + 2] == 0x05 && relTarget(getType + 3) == slot &&
              m[getType - base + 7] == 0xC3,
          tag + "GetType returns the class slot");
    const uintptr_t nameLea = registration + kRegistrationNameLea[i];
    const uintptr_t nameAddr = m[nameLea - base] == 0x48 && m[nameLea - base + 1] == 0x8D && m[nameLea - base + 2] == kRegistrationNameModrm[i]
                                   ? relTarget(nameLea + 3)
                                   : 0;
    Check(nameAddr != 0 && std::strcmp(reinterpret_cast<const char*>(nameAddr), "gameDeactivateTPPRepresentationEvent") == 0,
          tag + "the registration names gameDeactivateTPPRepresentationEvent");
    const uintptr_t store = registration + kRegistrationSlotStore[i];
    Check(m[store - base] == 0x48 && m[store - base + 1] == 0x89 && m[store - base + 2] == kRegistrationSlotModrm[i] && relTarget(store + 3) == slot,
          tag + "the registration stores the class into the class slot");
}
} // namespace

int main(int argc, char** argv)
{
    GateTests();
    DecideTests();
    SequenceTest();
    DeferInlineTests();
    // layout tables are consistent
    for (size_t i = 0; i < gamebuild::kLayouts; ++i)
    {
        Check(kSyncHead[i].size >= 30, "the sync head is long enough to identify the function");
        Check(kDeactBranch[i].data[kDeactJcc[i]] == 0x0F && kDeactBranch[i].data[kDeactJcc[i] + 1] == 0x84, "the branch pattern holds a je at the jump offset");
        Check(kBlock[i].data[kFactoryCall[i]] == 0xE8, "the block pattern holds a call opcode at the factory call offset");
    }
    Check(kSyncHead251[kSyncJcc251] == 0x0F && kSyncHead251[kSyncJcc251 + 1] == 0x84, "the 2.51 sync head holds the je at the jump offset");
    Check(kDeferInline251[kDeferJcc251] == 0x0F && kDeferInline251[kDeferJcc251 + 1] == 0x85, "the 2.51 inline defer check holds the jne at the jump offset");
    Check(kBlockA251[kBlockLockCall251] == 0xE8 && kBlockB251[kBlockPushCall251] == 0xE8 && kBlockB251[kBlockReleaseCallA251] == 0xE8 &&
              kBlockB251[kBlockReleaseCallB251] == 0xE8,
          "the 2.51 block patterns hold call opcodes at the helper call offsets");
    Check(kSiteBlockA.offset[1] + kBlock[1].size == kSiteBlockB.offset[1] && kSiteBlockB.offset[1] + kBlockB.size == kSiteTail.offset[1] &&
              kSiteTail.offset[1] + kTail.size == kSiteEpilogue.offset[1],
          "the 2.51 block, tail and epilogue patterns are contiguous");
    const gamebuild::Layout layouts[] = {Layout::L250, Layout::L251};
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
    std::printf("tpprepguard test: %d passed, %d failed, %d executable(s) checked\n", g_pass, g_fail, ran);
    return g_fail == 0 ? 0 : 1;
}

// Offline tests of src/GameBuild.hpp on a made-up image: version tables, masked byte checks, relative targets, anchor and site
// addresses on a reference build and on an unknown build, and the layout selection.
#include "../src/GameBuild.hpp"

#include <cstdio>
#include <map>
#include <vector>

using namespace utpp::gamebuild;

namespace
{
int g_fail = 0, g_pass = 0;
void Check(bool aOk, const char* aName)
{
    if (aOk)
        ++g_pass;
    else
    {
        ++g_fail;
        std::printf("FAIL: %s\n", aName);
    }
}

std::map<uint32_t, uintptr_t> g_table;
uintptr_t Resolve(uint32_t aHash)
{
    const auto it = g_table.find(aHash);
    return it == g_table.end() ? 0 : it->second;
}

void Put32(std::vector<uint8_t>& aMem, size_t aAt, int32_t aV)
{
    std::memcpy(aMem.data() + aAt, &aV, 4);
}
} // namespace

int main()
{
    // ---- versions and layouts
    Check(ReferenceLayout({3, 0, 88, 46235}) == Layout::L250, "3.0.88.46235 is the reference build of layout 2.50");
    Check(ReferenceLayout({3, 0, 88, 65183}) == Layout::L251, "3.0.88.65183 is the reference build of layout 2.51");
    Check(ReferenceLayout({3, 0, 88, 65184}) == Layout::None, "another revision is no reference build");
    Check(ReferenceLayout({}) == Layout::None, "an empty version is no reference build");
    Check(Index(Layout::L250) == 0 && Index(Layout::L251) == 1 && LayoutAt(1) == Layout::L251, "layout indexes");
    Check(Text(FileVersion{3, 0, 88, 65183}) == "3.0.88.65183", "version text");

    // ---- image, reads, byte checks
    std::vector<uint8_t> mem(0x1000, 0xCC);
    Env env;
    env.base = mem.data();
    env.size = static_cast<uint32_t>(mem.size());
    env.version = {3, 0, 88, 65183};
    env.resolve = &Resolve;
    const auto base = reinterpret_cast<uintptr_t>(mem.data());

    Check(InImage(env, base) && InImage(env, base + 0xFFF) && !InImage(env, base + 0x1000), "InImage: first and last byte in, one past out");
    Check(InImage(env, base + 0xFFC, 4) && !InImage(env, base + 0xFFD, 4), "InImage: length reaches the end exactly");
    Check(!InImage(env, base - 1) && !InImage(env, 0), "InImage: below the image is out");
    Check(!InImage(env, base, 0x1001), "InImage: longer than the image is out");
    uint8_t buf[4] = {};
    Check(Read(env, base + 0x10, buf, 4) && buf[0] == 0xCC, "Read inside");
    Check(!Read(env, base + 0xFFE, buf, 4), "Read across the end fails");

    const uint8_t code[] = {0x48, 0x8B, 0x87, 0x60, 0x03, 0x00, 0x00, 0xE8, 0x10, 0x00, 0x00, 0x00};
    std::memcpy(mem.data() + 0x100, code, sizeof(code));
    static constexpr uint8_t kWant[] = {0x48, 0x8B, 0x87, 0x60, 0x03, 0x00, 0x00, 0xE8, 0x10, 0x00, 0x00, 0x00};
    static constexpr uint8_t kWantOther[] = {0x48, 0x8B, 0x87, 0x60, 0x03, 0x00, 0x00, 0xE8, 0x77, 0x66, 0x55, 0x44};
    static constexpr uint8_t kMask[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};
    std::string found;
    Check(Match(env, base + 0x100, Exact(kWant)), "exact bytes match");
    Check(!Match(env, base + 0x100, Exact(kWantOther), &found) && found.rfind("48 8b 87 60 03", 0) == 0,
          "exact compare: a different rel32 is a mismatch and the bytes found are reported");
    Check(Match(env, base + 0x100, Masked(kWantOther, kMask)), "masked compare: the rel32 is not compared");
    static constexpr uint8_t kWantField[] = {0x48, 0x8B, 0x87, 0x61, 0x03, 0x00, 0x00, 0xE8, 0x77, 0x66, 0x55, 0x44};
    Check(!Match(env, base + 0x100, Masked(kWantField, kMask)), "masked compare: a different field offset is a mismatch");
    Check(!Match(env, base + 0xFFA, Exact(kWant), &found) && found == "unreadable", "bytes across the image end are unreadable");
    Check(!Match(env, base + 0x100, Bytes{}), "no expected bytes: no match");

    // ---- relative targets
    Check(CallTarget(env, base + 0x107) == base + 0x107 + 5 + 0x10, "call rel32 target");
    Check(CallTarget(env, base + 0x100) == 0, "not a call: no target");
    mem[0x200] = 0xE9;
    Put32(mem, 0x201, -0x100);
    Check(JumpTarget(env, base + 0x200) == base + 0x205 - 0x100, "jmp rel32 target (backwards)");
    mem[0x210] = 0x0F;
    mem[0x211] = 0x84;
    Put32(mem, 0x212, 0x40);
    Check(JccTarget(env, base + 0x210) == base + 0x216 + 0x40, "jcc rel32 target");
    Check(JccTarget(env, base + 0x200) == 0, "not a jcc: no target");
    mem[0x220] = 0xE8;
    Put32(mem, 0x221, 0x7FFFFF00);
    Check(CallTarget(env, base + 0x220) == 0, "a call that leaves the image has no target");
    // mov rcx, [rip + disp32] then an imm8 after the displacement (tail 1)
    Put32(mem, 0x232, 0x100);
    Check(RelTarget(env, base + 0x232) == base + 0x236 + 0x100, "RIP-relative operand, no immediate");
    Check(RelTarget(env, base + 0x232, 1) == base + 0x237 + 0x100, "RIP-relative operand followed by an imm8");

    // ---- anchors and sites
    const Anchor fn{0x11111111u, {0x300, 0x400}};
    const Anchor noHash{0, {0x300, 0x400}};
    const Anchor only250{0x22222222u, {0x500, 0}};
    const Site site{fn, {0x10, 0x24}};
    const Selected exact251{Layout::L251, true};
    const Selected exact250{Layout::L250, true};
    const Selected probe251{Layout::L251, false};
    const Selected probe250{Layout::L250, false};

    g_table.clear();
    Check(AnchorAddr(env, exact251, fn) == base + 0x400, "reference build: the known RVA of the layout");
    Check(AnchorAddr(env, exact250, fn) == base + 0x300, "reference build of the other layout: its RVA");
    Check(AnchorAddr(env, exact251, noHash) == base + 0x400, "reference build: an anchor without a hash is still known");
    Check(AnchorAddr(env, exact251, only250) == 0, "an anchor that does not exist in the layout has no address");
    Check(SiteAddr(env, exact251, site) == base + 0x424 && SiteAddr(env, exact250, site) == base + 0x310, "site = anchor + offset of the layout");
    Check(AnchorAddr(env, Selected{}, fn) == 0, "no selection: no address");

    Check(AnchorAddr(env, probe251, fn) == 0, "unknown build: an anchor the table does not list is not found");
    g_table[0x11111111u] = base + 0x680;
    Check(AnchorAddr(env, probe251, fn) == base + 0x680 && AnchorAddr(env, probe250, fn) == base + 0x680,
          "unknown build: the address table decides");
    Check(SiteAddr(env, probe251, site) == base + 0x680 + 0x24 && SiteAddr(env, probe250, site) == base + 0x680 + 0x10,
          "unknown build: site = table address + offset of the layout tried");
    Check(AnchorAddr(env, probe251, noHash) == 0, "unknown build: an anchor without a hash is not found");
    g_table[0x22222222u] = base + 0x700;
    Check(AnchorAddr(env, probe251, only250) == 0, "unknown build: an anchor absent in the layout stays absent");
    g_table[0x11111111u] = base + 0x5000;
    Check(AnchorAddr(env, probe251, fn) == 0, "unknown build: a table address outside the image is refused");
    std::string note;
    g_table[0x11111111u] = base + 0x408;
    Check(AnchorAddr(env, exact251, fn, &note) == base + 0x400 && !note.empty(),
          "reference build: the known RVA wins over a different table entry and the difference is noted");
    note.clear();
    g_table[0x11111111u] = base + 0x400;
    Check(AnchorAddr(env, exact251, fn, &note) == base + 0x400 && note.empty(), "reference build: agreeing table, no note");
    Env noTable = env;
    noTable.resolve = nullptr;
    Check(AnchorAddr(noTable, exact251, fn) == base + 0x400 && AnchorAddr(noTable, probe251, fn) == 0,
          "without a table: reference builds only");
    Check(Rva(env, base + 0x424) == 0x424 && Rva(env, base + 0x2000) == 0, "Rva of an address");

    // ---- selection
    std::string why;
    std::vector<Selected> tried;
    auto accept251 = [&](Selected s) { tried.push_back(s); return s.layout == Layout::L251; };
    auto accept250 = [&](Selected s) { tried.push_back(s); return s.layout == Layout::L250; };
    auto acceptNone = [&](Selected s) { tried.push_back(s); return false; };

    tried.clear();
    Selected s = Select(env, accept251, why);
    Check(s.layout == Layout::L251 && s.exact && tried.size() == 1 && tried[0].exact, "reference 2.51 build: its layout, exact, one probe");
    tried.clear();
    s = Select(env, accept250, why);
    Check(!s && tried.size() == 1 && why.find("known build") != std::string::npos,
          "reference build whose code does not match: nothing selected, no other layout tried");
    Env e250 = env;
    e250.version = {3, 0, 88, 46235};
    tried.clear();
    s = Select(e250, accept250, why);
    Check(s.layout == Layout::L250 && s.exact && tried.size() == 1, "reference 2.50 build: its layout");

    Env unknown = env;
    unknown.version = {3, 0, 89, 1234};
    tried.clear();
    s = Select(unknown, accept251, why);
    Check(s.layout == Layout::L251 && !s.exact && tried.size() == 1 && tried[0].layout == Layout::L251,
          "unknown build: the newest layout is tried first and accepted");
    tried.clear();
    s = Select(unknown, accept250, why);
    Check(s.layout == Layout::L250 && !s.exact && tried.size() == 2 && tried[0].layout == Layout::L251 && tried[1].layout == Layout::L250,
          "unknown build: falls back to the older layout");
    tried.clear();
    s = Select(unknown, acceptNone, why);
    Check(!s && tried.size() == 2 && why.find("3.0.89.1234") != std::string::npos && why.find("not supported") != std::string::npos,
          "unknown build matching no layout: nothing selected, the reason names the version");
    Env unknownNoTable = unknown;
    unknownNoTable.resolve = nullptr;
    tried.clear();
    s = Select(unknownNoTable, accept251, why);
    Check(!s && tried.empty() && why.find("address table") != std::string::npos, "unknown build without the address table: not probed");
    Env noVersion = env;
    noVersion.version = {};
    tried.clear();
    s = Select(noVersion, accept251, why);
    Check(!s && tried.empty(), "no version: nothing selected");
    Env noImage = env;
    noImage.base = nullptr;
    s = Select(noImage, accept251, why);
    Check(!s, "no image: nothing selected");

    std::printf("GameBuildTest: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}

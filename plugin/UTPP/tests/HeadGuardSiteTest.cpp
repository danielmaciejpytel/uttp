// Offline test for the built-in HeadGuard site (render/HeadGuardCore.hpp, hg::Check) against COPIES of the game executables
// (never the installed game file). Arguments: path of the 2.50 copy, path of the 2.51 copy; a path that does not exist is
// skipped. No game, no RED4ext, no Windows API except the version resource read by tests/GameImage.hpp.
// For each copy:
//   reference build: hg::Check passes under Selected{layout, exact}; every address equals image base + the known RVA; the
//     instruction handed to the patch code is the one the layout's form needs (2.50: the first comiss, 2.51: the movss load
//     of the 0.2025 constant, never the register compare); the near constant has exactly one RIP reference (WriteConst);
//   the same code under an unknown file version: accepted under Selected{layout, not exact} with the same addresses;
//     without the address table / with the flag setter missing or wrong (2.51: the table is needed) refused;
//   the signatures of the other layout are not accepted on this code, and are not found in it;
//   every byte of the compare, of the loads and of the three constants: one flipped bit is refused;
//   negative cases: changed or already patched constant, duplicated compare block, truncated .text, other RIP references
//     to the constant, section flags, unreadable constants; image byte-exact after every case.
// Also: the AlwaysSame evaluate code of the interaction predicates (read through the vtable of each copy) and the near-flag
// semantics of both code forms.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "../src/render/HeadGuardCore.hpp"
#include "../src/world/InteractRangeCore.hpp"
#include "GameImage.hpp"
#include "TestCheck.hpp"

using namespace utpp;
using gamebuild::Layout;
using gamebuild::Selected;

namespace
{
using testcheck::failonly::Check;
using testcheck::failonly::g_fail;
using testcheck::failonly::g_pass;

// What the two reference builds hold (RVAs), re-derived from the executables.
struct Known
{
    Layout layout;
    uint32_t compare;    // first compare of the pair
    uint32_t insn;       // instruction handed to the patch code
    uint8_t insnLen, dispPos;
    uint32_t constant, inner, scale; // 0.2025, 0.04, 1/131072
    uint32_t scaleLoad;  // the movss of the scale
    uint32_t innerLoad;  // form B: the movss of 0.04 (0 in form A)
    uint32_t innerLen;   // its length
    uint32_t setterCall; // form B: the call after the pair (0 in form A)
    uint32_t vtAlwaysSame; // data: vtable of the AlwaysSame predicate (test only)
};

constexpr Known kKnown[] = {
    {Layout::L250, 0x51C25A, 0x51C25A, 7, 3, 0x37B9AB4, 0x37B99A0, 0x37B97DC, 0x51C1C0, 0, 0, 0, 0x33FD110},
    {Layout::L251, 0x23EA0CF, 0x23E9FBB, 8, 4, 0x49FF1E4, 0x49FF0B0, 0x49FEECC, 0x23E9FAE, 0x23E9FC9, 9, 0x23EA0E0, 0x47231D0},
};

struct Spot
{
    uint32_t rva;
    uint32_t len;
    const char* name;
};

// The first byte of the section header of a section (in the copy's headers), 0 when not found.
uint32_t SectionHeader(const gameimage::Image& aImg, const char* aName)
{
    uint32_t pe = 0;
    std::memcpy(&pe, aImg.mem.data() + 0x3C, 4);
    uint16_t n = 0, opt = 0;
    std::memcpy(&n, aImg.mem.data() + pe + 6, 2);
    std::memcpy(&opt, aImg.mem.data() + pe + 20, 2);
    for (uint16_t i = 0; i < n; ++i)
    {
        const uint32_t o = pe + 24 + opt + 40u * i;
        if (std::strncmp(reinterpret_cast<const char*>(aImg.mem.data() + o), aName, 8) == 0)
            return o;
    }
    return 0;
}

// Header of the section that holds an RVA.
uint32_t SectionHeaderOf(const gameimage::Image& aImg, uint32_t aRva)
{
    uint32_t pe = 0;
    std::memcpy(&pe, aImg.mem.data() + 0x3C, 4);
    uint16_t n = 0, opt = 0;
    std::memcpy(&n, aImg.mem.data() + pe + 6, 2);
    std::memcpy(&opt, aImg.mem.data() + pe + 20, 2);
    for (uint16_t i = 0; i < n; ++i)
    {
        const uint32_t o = pe + 24 + opt + 40u * i;
        uint32_t vs = 0, va = 0;
        std::memcpy(&vs, aImg.mem.data() + o + 8, 4);
        std::memcpy(&va, aImg.mem.data() + o + 12, 4);
        if (aRva >= va && aRva < va + vs)
            return o;
    }
    return 0;
}

bool Run(const gameimage::Image& aImg, Selected aSel, hg::Addresses& aOut, std::string& aWhy, bool aTable = true,
         const gamebuild::FileVersion* aVersion = nullptr)
{
    gamebuild::Env env = aVersion ? gameimage::MakeEnv(aImg, *aVersion, aTable) : gameimage::MakeEnv(aImg, aTable);
    return hg::Check(env, aSel, aOut, aWhy);
}

void FillTable(const gameimage::Image& aImg, Layout aLayout)
{
    gameimage::Table().clear();
    gameimage::Add(aImg, hg::kFnFlagSetter, aLayout);
}

// Near-flag semantics of the two code forms: (dl, r8b) for a squared distance and the near threshold.
struct Flags
{
    int dl, r8b;
    bool operator==(const Flags& o) const { return dl == o.dl && r8b == o.r8b; }
};
// Form A: comiss d2,[thr] ; jb near ; (far) r8b = 0, dl = 1.  near: comiss d2,[0.04] ; ja -> dl = 1 ; r8b = 1 (preset).
// An unordered compare sets CF, so NaN takes the jb branch and fails the ja.
Flags FormA(float aD2, float aThr)
{
    const bool jb = std::isnan(aD2) || aD2 < aThr;
    if (!jb)
        return {1, 0};
    const bool ja = !std::isnan(aD2) && aD2 > 0.04f;
    return {ja ? 1 : 0, 1};
}
// Form B: comiss d2,rN ; setb r8b ; comiss d2,rM ; seta dl.
Flags FormB(float aD2, float aThr)
{
    const bool below = std::isnan(aD2) || aD2 < aThr;
    const bool above = !std::isnan(aD2) && aD2 > 0.04f;
    return {above ? 1 : 0, below ? 1 : 0};
}

void TestFlagSemantics()
{
    const float d2[] = {0.0f, 0.01f, 0.04f, 0.0401f, 0.1f, 0.2024f, 0.2025f, 0.3f, 4.0f, std::nanf("")};
    bool same = true;
    for (float d : d2)
        same = same && FormA(d, hg::kNearSqExpected) == FormB(d, hg::kNearSqExpected);
    Check(same, "flags: unpatched, both forms give the same (dl, r8b) for every distance, NaN included");
    bool nearFlagOff = true, farSame = true, dlDiffers = false;
    for (float d : d2)
    {
        if (std::isnan(d))
            continue;
        nearFlagOff = nearFlagOff && FormA(d, hg::kDefaultTppValue).r8b == 0 && FormB(d, hg::kDefaultTppValue).r8b == 0;
        farSame = farSame && (d <= 0.04f || FormA(d, hg::kDefaultTppValue) == FormB(d, hg::kDefaultTppValue));
        dlDiffers = dlDiffers || FormA(d, hg::kDefaultTppValue).dl != FormB(d, hg::kDefaultTppValue).dl;
    }
    Check(nearFlagOff, "flags: threshold 0 -> the near flag (r8b) is 0 for every distance in both forms");
    Check(farSame, "flags: threshold 0 -> same result for d2 above 0.04 in both forms");
    Check(dlDiffers && FormB(0.01f, 0.0f).dl == 0 && FormA(0.01f, 0.0f).dl == 1,
          "flags: threshold 0 -> form B gives dl = 0 for d2 <= 0.04 (the accepted side effect), form A dl = 1");
}

void TestAlwaysSameEval(const gameimage::Image& aImg, const Known& aK, const std::string& aTag)
{
    // vtable slot 28 -> function -> the nine bytes the interaction module requires.
    uint32_t pe = 0;
    std::memcpy(&pe, aImg.mem.data() + 0x3C, 4);
    uint64_t preferred = 0;
    std::memcpy(&preferred, aImg.mem.data() + pe + 24 + 24, 8);
    uint64_t fn = 0;
    const uint32_t slot = aK.vtAlwaysSame + 8u * interact::kEvalSlot;
    std::memcpy(&fn, aImg.mem.data() + slot, 8);
    const uint64_t rva = fn - preferred;
    const bool inRange = fn >= preferred && rva + sizeof(interact::kAlwaysSameEvalCode) <= aImg.mem.size();
    Check(inRange && interact::IsAlwaysSameEval(aImg.mem.data() + rva, sizeof(interact::kAlwaysSameEvalCode)),
          aTag + "AlwaysSame evaluate code (vtable slot 28) is 'mov eax,[rcx+30h]; mov [rdx],eax; mov rax,rdx; ret'");
}

void TestImage(const char* aPath, const Known& aK)
{
    const Layout layout = aK.layout;
    const std::string tag = std::string("[") + gamebuild::Name(layout) + "] ";
    const bool formB = hg::SigsOf(layout).form == hg::Form::Register;
    gameimage::Image img;
    if (!gameimage::Load(aPath, img))
    {
        Check(false, tag + "the executable copy loads");
        return;
    }
    const size_t li = gamebuild::Index(layout);
    const auto base = reinterpret_cast<uintptr_t>(img.Base());
    const uint32_t textVa = img.textVa;
    Check(img.version == gamebuild::kReference[li], tag + "the copy is the reference build of the layout (file version)");
    const std::vector<uint8_t> pristine = img.mem;
    FillTable(img, layout);

    // ---- 1. reference build
    hg::Addresses ad;
    std::string why;
    const Selected exact{layout, true};
    const bool found = Run(img, exact, ad, why);
    Check(found, tag + "reference build: the near-camera site validates (" + why + ")");
    if (!found)
        return;
    std::printf("%s site: signature '%s' compare RVA 0x%X, patched instruction RVA 0x%X (len %zu, disp at +%zu), threshold "
                "RVA 0x%X = %.9g, inner RVA 0x%X, scale RVA 0x%X, refs %zu\n",
                tag.c_str(), ad.sigName, static_cast<unsigned>(ad.compare - base), static_cast<unsigned>(ad.insn - base),
                ad.insnInfo.len, ad.insnInfo.dispPos, static_cast<unsigned>(ad.constAddr - base),
                static_cast<double>(ad.constValue), static_cast<unsigned>(ad.innerAddr - base),
                static_cast<unsigned>(ad.scaleAddr - base), ad.constRefs);
    Check(ad.compare == base + aK.compare, tag + "first compare at the known RVA");
    Check(ad.insn == base + aK.insn, tag + "patched instruction at the known RVA");
    Check(ad.constAddr == base + aK.constant && ad.innerAddr == base + aK.inner && ad.scaleAddr == base + aK.scale,
          tag + "threshold, inner and scale constants at the known RVAs");
    Check(ad.setterCall == (aK.setterCall ? base + aK.setterCall : 0), tag + "flag setter call (form B only) at the known RVA");
    Check(ad.insnInfo.len == aK.insnLen && ad.insnInfo.dispPos == aK.dispPos && ad.insnInfo.opcode == (formB ? 0x10 : 0x2F) &&
              !ad.insnInfo.vex,
          tag + (formB ? "handed instruction is the movss load of the constant (not the register compare)"
                       : "handed instruction is the comiss with the memory operand"));
    Check(hg::FloatMatches(ad.constValue, hg::kNearSqExpected) && ad.constRefs == 1,
          tag + "threshold is 0.2025 with exactly one RIP reference (WriteConst)");
    Check(ad.sig == 0, tag + "the tightest signature wins");
    // the handed instruction really reads the constant: its disp32 resolves to it
    {
        int32_t disp = 0;
        std::memcpy(&disp, img.mem.data() + aK.insn + aK.dispPos, 4);
        Check(base + aK.insn + ad.insnInfo.len + static_cast<intptr_t>(disp) == ad.constAddr,
              tag + "disp32 of the handed instruction points at the threshold");
        // RedirectDisp stays impossible (the disp32 straddles every exchangeable block): WriteConst is the mechanism
        Check(!hg::DispCasPossible(aK.insn + aK.dispPos), tag + "disp32 of the handed instruction straddles a 16-byte block");
        if (formB)
            Check(!hg::DispCasPossible(aK.innerLoad + 5), tag + "disp32 of the 0.04 load straddles a 16-byte block");
    }

    // ---- 2. reference build without the address table: the table is not needed for a known build
    {
        hg::Addresses a2;
        Check(Run(img, exact, a2, why, false) && a2.insn == ad.insn, tag + "reference build without the address table is accepted");
    }

    // ---- 3. unknown file version, table filled from the module's anchors
    const gamebuild::FileVersion other{3, 0, 99, 7};
    const Selected loose{layout, false};
    {
        hg::Addresses a2;
        const bool ok = Run(img, loose, a2, why, true, &other);
        Check(ok && a2.compare == ad.compare && a2.insn == ad.insn && a2.constAddr == ad.constAddr &&
                  a2.innerAddr == ad.innerAddr && a2.scaleAddr == ad.scaleAddr && a2.setterCall == ad.setterCall,
              tag + "unknown version, table present: the same addresses, not exact (" + why + ")");
        // the flag setter goes through the table: without it (form B) nothing is accepted
        hg::Addresses a3;
        const bool noTable = Run(img, loose, a3, why, false, &other);
        Check(noTable == !formB && (formB ? a3.insn == 0 : a3.insn == ad.insn),
              tag + (formB ? "unknown version without the address table is refused (flag setter unknown)"
                           : "unknown version without the address table: found by its bytes alone (no anchor is used)"));
        // at start-up an unknown build is selected only with a table: through the selection nothing is accepted
        std::string selWhy;
        gamebuild::Env env = gameimage::MakeEnv(img, other, false);
        const Selected sel = gamebuild::Select(env, [&](Selected s) { hg::Addresses x; std::string w; return hg::Check(env, s, x, w); }, selWhy);
        Check(!sel, tag + "selection: unknown build without the address table is refused");
        // the table lacks the flag setter / points one byte off
        if (formB)
        {
            gameimage::Table().erase(hg::kFnFlagSetter.hash);
            hg::Addresses a4;
            Check(!Run(img, loose, a4, why, true, &other) && a4.insn == 0, tag + "unknown version with the flag setter missing from the table is refused");
            FillTable(img, layout);
            gameimage::Table()[hg::kFnFlagSetter.hash] += 1;
            Check(!Run(img, loose, a4, why, true, &other) && a4.insn == 0, tag + "unknown version with a wrong flag setter address is refused");
            FillTable(img, layout);
        }
    }

    // ---- 4. the other layout's code form is not accepted on this code
    {
        const Layout otherLayout = layout == Layout::L250 ? Layout::L251 : Layout::L250;
        hg::Addresses x;
        Check(!Run(img, Selected{otherLayout, true}, x, why) && x.insn == 0, tag + "the other layout's signatures are refused (reference)");
        Check(!Run(img, Selected{otherLayout, false}, x, why, true, &other) && x.insn == 0,
              tag + "the other layout's signatures are refused (unknown version)");
        Check(!Run(img, Selected{}, x, why) && why == "no code layout selected", tag + "no layout selected -> refused");
        const hg::SigSet mine = hg::SigsOf(layout), theirs = hg::SigsOf(otherLayout);
        for (size_t i = 0; i < mine.count; ++i)
        {
            size_t hits[2] = {};
            const size_t n = hg::ScanRaw(img.mem.data() + textVa, img.textSize, mine.sigs[i].bytes, mine.sigs[i].n, hits, 2);
            Check(n == 1 && textVa + hits[0] + mine.sigs[i].insnOffset == aK.compare,
                  tag + "signature '" + mine.sigs[i].name + "' is unique in .text and sits at the compare");
        }
        for (size_t i = 0; i < theirs.count; ++i)
        {
            size_t hits[2] = {};
            Check(hg::ScanRaw(img.mem.data() + textVa, img.textSize, theirs.sigs[i].bytes, theirs.sigs[i].n, hits, 2) == 0,
                  tag + "signature '" + theirs.sigs[i].name + "' of the other layout has no hit in this code");
        }
    }

    // ---- 5. one flipped bit at every checked byte: refused
    {
        std::vector<Spot> spots;
        spots.push_back({aK.compare, formB ? 14u : 8u, "first compare"});
        spots.push_back({aK.compare + (formB ? 0u : 16u), formB ? 0u : 8u, "second compare"});
        if (formB)
            spots.push_back({aK.compare + 14, 8, "mov rcx,rsi / call of the flag setter"});
        if (formB)
            spots.push_back({aK.insn, aK.insnLen, "near threshold load"});
        if (formB)
            spots.push_back({aK.innerLoad, aK.innerLen, "inner threshold load"});
        if (formB) // form A accepts any movss of the scale in its window (the preceding function holds one as well)
            spots.push_back({aK.scaleLoad, 8, "scale load"});
        spots.push_back({aK.constant, 4, "near threshold constant"});
        spots.push_back({aK.inner, 4, "inner constant"});
        spots.push_back({aK.scale, 4, "scale constant"});
        int flips = 0;
        std::vector<std::string> accepted;
        for (const Spot& s : spots)
            for (uint32_t k = 0; k < s.len; ++k)
            {
                img.mem[s.rva + k] ^= 0x80;
                hg::Addresses x;
                const bool ok = Run(img, exact, x, why);
                ++flips;
                if (ok)
                    accepted.push_back(std::string(s.name) + " +" + std::to_string(k));
                img.mem[s.rva + k] ^= 0x80;
            }
        for (const std::string& a : accepted)
            Check(false, tag + "a flipped bit in the " + a + " is refused");
        Check(accepted.empty(), tag + "a flipped bit at each of " + std::to_string(flips) + " checked bytes is refused");
        Check(img.mem == pristine, tag + "image byte-exact after the byte flips");
    }

    // ---- 5b. targeted changes of the wildcarded fields (registers, branch / set kinds) and of the load count
    {
        struct Mut
        {
            const char* name;
            uint32_t rva;
            uint8_t value;
            const char* reason; // part of the refusal text ("" = not checked)
        };
        std::vector<Mut> muts;
        if (formB)
        {
            muts = {
                {"first compare against the scale register (modrm D7 -> D6)", aK.compare + 2, 0xD6, "0.2025"},
                {"second compare with another value register (modrm D0 -> D8)", aK.compare + 10, 0xD8, "another value register"},
                {"second compare against xmm9 (modrm D0 -> D1)", aK.compare + 10, 0xD1, "inner threshold"},
                {"near threshold loaded into xmm6 (modrm 3D -> 35)", aK.insn + 3, 0x35, "near threshold"},
                {"setb -> setae", aK.compare + 5, 0x93, "no signature matched"},
                {"seta -> setbe", aK.compare + 12, 0x96, "no signature matched"},
                {"setb r8b -> setb r9b (modrm C0 -> C1)", aK.compare + 6, 0xC1, "not comiss"},
                {"seta dl -> seta bl (modrm C2 -> C3)", aK.compare + 13, 0xC3, "not comiss"},
            };
        }
        else
        {
            muts = {
                {"jb -> jae after the first compare", aK.compare + 7, 0x73, ""},
                {"first comiss -> ucomiss", aK.compare + 1, 0x2E, ""},
                {"second compare register differs", aK.compare + 18, 0x1D, ""},
                {"ja -> jbe after the second compare", aK.compare + 23, 0x76, ""},
                {"first comiss modrm not RIP-relative", aK.compare + 2, 0x55, ""},
            };
        }
        for (const Mut& m : muts)
        {
            const uint8_t old = img.mem[m.rva];
            img.mem[m.rva] = m.value;
            hg::Addresses x;
            const bool ok = Run(img, exact, x, why);
            Check(!ok && x.insn == 0 && (m.reason[0] == 0 || why.find(m.reason) != std::string::npos),
                  tag + "mutation refused (" + m.name + "): " + why);
            img.mem[m.rva] = old;
            Check(img.mem == pristine, tag + "byte-exact after the mutation (" + m.name + ")");
        }
        if (formB)
        {
            // the constants loaded a second time inside the window, into the same registers
            struct Dup
            {
                const char* name;
                std::vector<uint8_t> op; // opcode bytes before the disp32
                uint32_t target;
                const char* reason;
            };
            const Dup dups[] = {
                {"a second load of 0.2025 into the near register", {0xF3, 0x0F, 0x10, 0x3D}, aK.constant, "more than once"},
                {"a second load of 0.04 into the inner register", {0xF3, 0x44, 0x0F, 0x10, 0x05}, aK.inner, "more than once"},
            };
            const uint32_t dst = aK.compare - 0x1F0; // inside the load window, before the loads
            for (const Dup& d : dups)
            {
                std::vector<uint8_t> saved(img.mem.begin() + dst, img.mem.begin() + dst + 9);
                uint8_t* p = img.mem.data() + dst;
                std::memcpy(p, d.op.data(), d.op.size());
                const int32_t disp = static_cast<int32_t>(static_cast<int64_t>(d.target) - static_cast<int64_t>(dst + d.op.size() + 4));
                std::memcpy(p + d.op.size(), &disp, 4);
                hg::Addresses x;
                const bool ok = Run(img, exact, x, why);
                Check(!ok && why.find(d.reason) != std::string::npos, tag + "refused: " + d.name + ": " + why);
                std::memcpy(p, saved.data(), 9);
                Check(img.mem == pristine, tag + "byte-exact after: " + d.name);
            }
            // a load of the constant outside the window (before dst) does not count
            const uint32_t outside = aK.compare - 0x230;
            std::vector<uint8_t> saved(img.mem.begin() + outside, img.mem.begin() + outside + 8);
            uint8_t* p = img.mem.data() + outside;
            const uint8_t op[] = {0xF3, 0x0F, 0x10, 0x3D};
            std::memcpy(p, op, 4);
            const int32_t disp = static_cast<int32_t>(static_cast<int64_t>(aK.constant) - static_cast<int64_t>(outside + 8));
            std::memcpy(p + 4, &disp, 4);
            hg::Addresses x;
            Check(Run(img, exact, x, why) && x.insn == ad.insn, tag + "a load of the constant outside the window is ignored");
            std::memcpy(p, saved.data(), 8);
            Check(img.mem == pristine, tag + "byte-exact after the out-of-window load");
        }
    }

    // ---- 6. tightest signature broken: the next one still finds the same site
    {
        const uint32_t tail = aK.compare - 12; // first byte of the addss of the distance
        img.mem[tail] ^= 0x80;
        hg::Addresses x;
        const bool ok = Run(img, exact, x, why);
        Check(ok && x.sig == 1 && x.insn == ad.insn && x.constAddr == ad.constAddr,
              tag + "a changed byte only the tight signature covers: the compare-pair signature finds the same site");
        img.mem[tail] ^= 0x80;
    }

    // ---- 7. constants changed / already patched, scale missing
    {
        float* t = reinterpret_cast<float*>(img.mem.data() + aK.constant);
        float* in = reinterpret_cast<float*>(img.mem.data() + aK.inner);
        float* sc = reinterpret_cast<float*>(img.mem.data() + aK.scale);
        const float ot = *t, oi = *in, os = *sc;
        hg::Addresses x;
        *t = 0.25f;
        Check(!Run(img, exact, x, why), tag + "threshold constant 0.25 -> refused");
        *t = 0.0f;
        Check(!Run(img, exact, x, why) && why.find("0.2025") != std::string::npos, tag + "already patched threshold (0) -> refused: " + why);
        *t = ot;
        *in = 0.05f;
        Check(!Run(img, exact, x, why), tag + "inner constant 0.05 -> refused");
        *in = oi;
        *sc = 1.0f / 65536.0f;
        Check(!Run(img, exact, x, why), tag + "no 1/131072 scale before the compare -> refused: " + why);
        *sc = os;
        Check(img.mem == pristine, tag + "image byte-exact after the constant changes");
    }

    // ---- 8. WriteConst round trip on the copy
    {
        uint8_t* c = img.mem.data() + aK.constant;
        uint32_t orig;
        std::memcpy(&orig, c, 4);
        const uint32_t zero = 0;
        Check(hg::PatchConst4(c, orig, zero) == hg::PatchResult::Ok, tag + "writeconst: apply 0.0");
        Check(hg::PatchConst4(c, orig, zero) == hg::PatchResult::Mismatch, tag + "writeconst: second apply refused");
        hg::Addresses x;
        Check(!Run(img, exact, x, why), tag + "writeconst: patched constant -> the site is refused");
        Check(hg::PatchConst4(c, zero, orig) == hg::PatchResult::Ok, tag + "writeconst: restore");
        Check(img.mem == pristine, tag + "writeconst: image byte-exact after restore");
        Check(hg::PatchConst4(c + 1, orig, zero) == hg::PatchResult::Unaligned, tag + "writeconst: unaligned refused");
    }

    // ---- 9. duplicated compare block elsewhere in .text: neither signature is unique
    {
        const size_t len = formB ? 12 + 14 + 8 : 36 + 8;
        const uint32_t dst = textVa + 0x100000;
        std::vector<uint8_t> saved(img.mem.begin() + dst, img.mem.begin() + dst + len);
        std::memcpy(img.mem.data() + dst, img.mem.data() + aK.compare - 12, len);
        hg::Addresses x;
        Check(!Run(img, exact, x, why) && why == "signature not unique", tag + "duplicated compare block -> not unique -> refused");
        std::memcpy(img.mem.data() + dst, saved.data(), len);
        Check(img.mem == pristine, tag + "image byte-exact after the duplicate block");
    }

    // ---- 10. other RIP-relative accesses to the threshold are counted (WriteConst needs exactly one)
    {
        struct Extra
        {
            const char* name;
            uint8_t op[4];
            int64_t delta;
            size_t expect;
        };
        const Extra extras[] = {
            {"a second movss of the constant is counted", {0xF3, 0x0F, 0x10, 0x05}, 0, 2},
            {"a movups covering the constant (16 B from -8) is counted", {0x0F, 0x10, 0x05, 0x90}, -8, 2},
            {"a movss of the neighbour 4 B below is ignored", {0xF3, 0x0F, 0x10, 0x05}, -4, 1},
        };
        const uint32_t dst = textVa + 0x100000;
        for (const Extra& e : extras)
        {
            std::vector<uint8_t> saved(img.mem.begin() + dst, img.mem.begin() + dst + 8);
            uint8_t* p = img.mem.data() + dst;
            const size_t opLen = e.op[3] == 0x05 ? 4 : 3;
            std::memcpy(p, e.op, opLen);
            const int64_t end = static_cast<int64_t>(dst + opLen + 4);
            const int32_t disp = static_cast<int32_t>(static_cast<int64_t>(aK.constant) + e.delta - end);
            std::memcpy(p + opLen, &disp, 4);
            hg::Addresses x;
            const bool ok = Run(img, exact, x, why);
            Check(ok && x.constRefs == e.expect, tag + "refs: " + e.name + " (refs " + std::to_string(ok ? x.constRefs : 0) + ")");
            std::memcpy(p, saved.data(), 8);
        }
        Check(img.mem == pristine, tag + "image byte-exact after the reference tests");
    }

    // ---- 11. headers: truncated .text, section flags, unreadable constants
    {
        hg::Addresses x;
        const uint32_t th = SectionHeader(img, ".text");
        Check(th != 0, tag + ".text header found in the copy");
        if (th)
        {
            uint32_t vsize = 0;
            std::memcpy(&vsize, img.mem.data() + th + 8, 4);
            const uint32_t cut = aK.compare - textVa + (formB ? 10 : 20); // the pair / the second compare is cut off
            std::memcpy(img.mem.data() + th + 8, &cut, 4);
            Check(!Run(img, exact, x, why), tag + "truncated .text -> refused: " + why);
            std::memcpy(img.mem.data() + th + 8, &vsize, 4);

            uint32_t chars = 0;
            std::memcpy(&chars, img.mem.data() + th + 36, 4);
            const uint32_t noExec = chars & ~hg::kScnExecute;
            std::memcpy(img.mem.data() + th + 36, &noExec, 4);
            Check(!Run(img, exact, x, why) && why == "no .text", tag + ".text not executable -> refused");
            std::memcpy(img.mem.data() + th + 36, &chars, 4);
        }
        const uint32_t dh = SectionHeaderOf(img, aK.constant);
        Check(dh != 0, tag + "data section of the constants found");
        if (dh)
        {
            uint32_t chars = 0;
            std::memcpy(&chars, img.mem.data() + dh + 36, 4);
            const uint32_t exec = chars | hg::kScnExecute;
            std::memcpy(img.mem.data() + dh + 36, &exec, 4);
            Check(!Run(img, exact, x, why), tag + "constants in an executable section -> refused: " + why);
            const uint32_t noRead = chars & ~hg::kScnRead;
            std::memcpy(img.mem.data() + dh + 36, &noRead, 4);
            Check(!Run(img, exact, x, why), tag + "constants in a section that is not readable -> refused: " + why);
            std::memcpy(img.mem.data() + dh + 36, &chars, 4);
        }
        // constants outside the image
        gamebuild::Env env = gameimage::MakeEnv(img);
        env.size = std::min(aK.constant, std::min(aK.inner, aK.scale)) & ~0xFFFu;
        Check(!hg::Check(env, exact, x, why), tag + "constants beyond the end of the image -> refused: " + why);
        // an image without headers
        std::vector<uint8_t> junk(0x2000, 0x90);
        gamebuild::Env jenv;
        jenv.base = junk.data();
        jenv.size = static_cast<uint32_t>(junk.size());
        jenv.version = img.version;
        Check(!hg::Check(jenv, exact, x, why) && why == "no .text", tag + "memory without PE headers -> refused");
        gamebuild::Env nobase;
        Check(!hg::Check(nobase, exact, x, why), tag + "no image -> refused");
        Check(img.mem == pristine, tag + "image byte-exact after the header tests");
    }

    // ---- 12. the interaction predicates: AlwaysSame evaluate code of this build
    TestAlwaysSameEval(img, aK, tag);

    // ---- 13. a final run on the restored copy
    {
        hg::Addresses x;
        Check(Run(img, exact, x, why) && x.insn == ad.insn, tag + "restored copy: the same site is found again");
    }
}
} // namespace

int main(int argc, char** argv)
{
    // layout tables are consistent
    for (const Known& k : kKnown)
    {
        const hg::SigSet set = hg::SigsOf(k.layout);
        Check(set.count == 2 && set.sigs[0].insnOffset == 12 && set.sigs[1].insnOffset == 0, "tables: two signatures, insn offsets 12 / 0");
        for (size_t i = 0; i < set.count; ++i)
        {
            size_t fixed = 0;
            for (size_t b = 0; b < set.sigs[i].n; ++b)
                fixed += set.sigs[i].bytes[b] >= 0 ? 1 : 0;
            Check(fixed >= 6, "tables: a signature has enough fixed bytes");
        }
        Check(hg::kFnFlagSetter.rva[gamebuild::Index(k.layout)] != 0 && hg::kFnFlagSetter.hash != 0, "tables: flag setter anchor present");
    }
    // the anchor is pinned as literals (the address table of the tests is filled from the anchor itself)
    Check(hg::kFnFlagSetter.hash == 0x16501B67u && hg::kFnFlagSetter.rva[0] == 0x51C278 && hg::kFnFlagSetter.rva[1] == 0x1F850E0,
          "tables: flag setter anchor hash and both RVAs as recorded");
    Check(hg::SigsOf(Layout::None).count == 0, "tables: no signatures without a layout");
    TestFlagSemantics();

    int ran = 0;
    for (int k = 0; k < 2; ++k)
    {
        if (argc > k + 1 && argv[k + 1][0] && std::filesystem::exists(argv[k + 1]))
        {
            TestImage(argv[k + 1], kKnown[k]);
            ++ran;
        }
        else
            std::printf("SKIP: no copy of the %s executable\n", gamebuild::Name(kKnown[k].layout));
    }
    std::printf("RESULT %d passed, %d failed, %d executable(s) checked\n", g_pass, g_fail, ran);
    return g_fail == 0 ? 0 : 1;
}

// UTPP HeadGuard core: pure logic, no game call (offline-tested in tests/LootHeadTest.cpp and, against copies of the
// game executables, in tests/HeadGuardSiteTest.cpp).
// Mechanism: the engine hides / dissolves the head when the camera is close; UTPP lowers that near-camera threshold in
// TPP and restores it in FPP. Check() finds and validates the place of that threshold in the running image, per code
// layout (GameBuild.hpp); only the signatures and the validation form of the selected layout are accepted.
//
// Two fail-closed patch mechanisms for ONE scalar-float RIP-relative operand of the game's .text section:
//   * WriteConst (preferred): the constant the instruction reads is rewritten in place with one aligned 4-byte
//     compare-exchange - ONLY when a full .text scan finds exactly one RIP-relative instruction referencing it
//     (pooled constants shared with other code are never written). No code byte changes.
//   * RedirectDisp: the instruction's disp32 is redirected to a UTPP-owned float (within +-2 GB of the image) with one
//     interlocked 8- or 16-byte compare-exchange of the aligned block containing it (refused if no such block exists).
// Site acceptance: pattern (hex, "??" wildcards) matches EXACTLY ONCE in .text; the instruction decodes as a whitelisted
// scalar-float SSE/AVX m32 [rip+disp32] form; the constant equals the expected value.
//
// The built-in site: the camera system's per-listener update converts two FixedPoint world positions (x 1/131072) - the
// active camera and a tracked placed component - into metres, computes the squared distance d2 and classifies it
// against 0.2025 (= 0.45 m squared) and 0.04 (= 0.2 m squared); the two resulting flags are stored on the listener and
// applied to two component groups. A threshold of 0 makes every distance "far" (the state used when the camera is more
// than 0.45 m away), i.e. the near-camera hide / swap never triggers. The 0.2025 constant is referenced by one
// instruction only, so the built-in site uses WriteConst.
// Two code forms of the compare exist (one per layout):
//   form A (layout 2.50):  comiss xmm, [rip+d] (0.2025) ; jb ... ; comiss xmm, [rip+d] (0.04) ; ja ...   (16 bytes apart);
//          the instruction handed to the patch code is the first comiss.
//   form B (layout 2.51):  both constants are loaded into registers before the listener loop
//            movss xmmN, [rip+d] (0.2025)  and  movss xmmM, [rip+d] (0.04)
//          and the loop compares register to register:  comiss xmmD, xmmN ; setb r8b ; comiss xmmD, xmmM ; seta dl
//          (the two compares start 7 bytes apart; the pair with its set instructions is 14 bytes), followed by
//          mov rcx, rsi ; call <flag setter>.
//          The compare carries no memory operand, so the instruction handed to the patch code is the movss load of the
//          0.2025 constant. Writing the constant takes effect at the next call of the update (the load is hoisted).
// Near-flag side effect of form B: the flags are r8b = (d2 < threshold), dl = (d2 > 0.04). With the threshold written as
// 0, r8b is 0 for every distance (as in form A), but dl is 0 as well while d2 <= 0.04 (the camera within 0.2 m of the
// tracked component): form A with the same write left dl at 1. The combination dl = 0 / r8b = 0 never occurs unpatched.
// The second flag is not patched: neither patch mechanism can reach the 0.04 constant (several references, and the disp32
// of its load straddles every block that can be exchanged atomically). The effect is limited to a camera inside 0.2 m of
// the tracked component and is accepted.

#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include <intrin.h>

#include "../GameBuild.hpp"

namespace utpp::hg
{
struct Pattern
{
    std::vector<int16_t> bytes; // -1 = wildcard
};

inline int HexNibble(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

// "F3 0F 10 05 ?? ?? ?? ??" (single '?' also accepted). 4..64 tokens, at least 4 fixed bytes.
inline bool ParsePattern(const std::string& aText, Pattern& aOut)
{
    Pattern p;
    size_t i = 0;
    int fixed = 0;
    while (i < aText.size())
    {
        while (i < aText.size() && (aText[i] == ' ' || aText[i] == '\t'))
            ++i;
        if (i >= aText.size())
            break;
        size_t j = i;
        while (j < aText.size() && aText[j] != ' ' && aText[j] != '\t')
            ++j;
        const std::string tok = aText.substr(i, j - i);
        i = j;
        if (tok == "?" || tok == "??")
        {
            p.bytes.push_back(-1);
            continue;
        }
        if (tok.size() != 2)
            return false;
        const int hi = HexNibble(tok[0]), lo = HexNibble(tok[1]);
        if (hi < 0 || lo < 0)
            return false;
        p.bytes.push_back(static_cast<int16_t>(hi * 16 + lo));
        ++fixed;
    }
    if (p.bytes.size() < 4 || p.bytes.size() > 64 || fixed < 4)
        return false;
    aOut = p;
    return true;
}

// Match offsets written to aOut (at most aMaxOut); returns the number written. No allocation (usable inside __try).
inline size_t ScanRaw(const uint8_t* aData, size_t aSize, const int16_t* aPat, size_t aN, size_t* aOut, size_t aMaxOut)
{
    if (!aData || !aPat || aN == 0 || aSize < aN || aMaxOut == 0)
        return 0;
    size_t anchor = 0; // first fixed byte
    while (anchor < aN && aPat[anchor] < 0)
        ++anchor;
    if (anchor == aN)
        return 0;
    const uint8_t first = static_cast<uint8_t>(aPat[anchor]);
    size_t count = 0;
    for (size_t i = 0; i + aN <= aSize; ++i)
    {
        if (aData[i + anchor] != first)
            continue;
        bool ok = true;
        for (size_t k = 0; k < aN && ok; ++k)
            ok = aPat[k] < 0 || aData[i + k] == static_cast<uint8_t>(aPat[k]);
        if (ok)
        {
            aOut[count++] = i;
            if (count >= aMaxOut)
                break;
        }
    }
    return count;
}

// All match offsets (stops after aMaxHits).
inline std::vector<size_t> Scan(const uint8_t* aData, size_t aSize, const Pattern& aP, size_t aMaxHits)
{
    std::vector<size_t> hits(aMaxHits);
    hits.resize(ScanRaw(aData, aSize, aP.bytes.data(), aP.bytes.size(), hits.data(), aMaxHits));
    return hits;
}

struct RipInsn
{
    size_t len = 0;     // instruction length
    size_t dispPos = 0; // offset of disp32 from the instruction start
    int32_t disp = 0;
    uint8_t opcode = 0;
    uint8_t reg = 0; // ModRM.reg (+8 with REX.R / VEX.R)
    bool vex = false;
};

// Decodes the instruction at aCode (aAvail readable bytes). Only scalar-float m32 RIP-relative forms are accepted.
inline bool DecodeSseRip(const uint8_t* aCode, size_t aAvail, RipInsn& aOut)
{
    if (!aCode || aAvail < 7)
        return false;
    size_t p = 0;
    bool f3 = false;
    uint8_t opcode = 0;
    bool vex = false;
    bool rexR = false;
    if (aCode[0] == 0xC5)
    {
        // 2-byte VEX: C5 [R vvvv L pp] opcode modrm. pp: 00 none, 10 F3. L must be 0 (scalar).
        const uint8_t v = aCode[1];
        const uint8_t pp = v & 0x03;
        const bool l = (v & 0x04) != 0;
        if (l || (pp != 0x00 && pp != 0x02))
            return false;
        f3 = pp == 0x02;
        rexR = (v & 0x80) == 0; // VEX.R is stored inverted
        opcode = aCode[2];
        p = 3;
        vex = true;
    }
    else
    {
        if (aCode[p] == 0xF3)
        {
            f3 = true;
            ++p;
        }
        if (aCode[p] >= 0x40 && aCode[p] <= 0x4F)
        {
            if (aCode[p] & 0x08) // REX.W: not a scalar-float form we accept
                return false;
            rexR = (aCode[p] & 0x04) != 0;
            ++p;
        }
        if (aCode[p] != 0x0F)
            return false;
        opcode = aCode[p + 1];
        p += 2;
    }
    bool allowed = false;
    if (f3)
        allowed = opcode == 0x10 || opcode == 0x58 || opcode == 0x59 || opcode == 0x5C || opcode == 0x5D ||
                  opcode == 0x5E || opcode == 0x5F;
    else
        allowed = opcode == 0x2E || opcode == 0x2F;
    if (!allowed)
        return false;
    if (p + 5 > aAvail)
        return false;
    const uint8_t modrm = aCode[p];
    if ((modrm & 0xC7) != 0x05) // mod 00, rm 101 = [rip + disp32]
        return false;
    ++p;
    int32_t disp = 0;
    std::memcpy(&disp, aCode + p, 4);
    aOut.dispPos = p;
    aOut.len = p + 4;
    aOut.disp = disp;
    aOut.opcode = opcode;
    aOut.reg = static_cast<uint8_t>(((modrm >> 3) & 7) + (rexR ? 8 : 0));
    aOut.vex = vex;
    return true;
}

inline bool FloatMatches(float aActual, float aExpected)
{
    if (!std::isfinite(aActual) || !std::isfinite(aExpected))
        return false;
    uint32_t a, e;
    std::memcpy(&a, &aActual, 4);
    std::memcpy(&e, &aExpected, 4);
    if (a == e)
        return true;
    const float scale = std::fmax(std::fabs(aExpected), 1e-6f);
    return std::fabs(aActual - aExpected) <= 1e-6f * scale;
}

// rel32 for an instruction at aInsnAddr (length aLen) to reach aTarget; false when out of range.
inline bool Rel32(uint64_t aInsnAddr, size_t aLen, uint64_t aTarget, int32_t& aOut)
{
    const int64_t rel = static_cast<int64_t>(aTarget) - static_cast<int64_t>(aInsnAddr + aLen);
    if (rel < INT32_MIN || rel > INT32_MAX)
        return false;
    aOut = static_cast<int32_t>(rel);
    return true;
}

// Writes 4 bytes at aAddr only if they currently equal aExpectOld, with one interlocked compare-exchange of the aligned
// 8-byte (or, when the 4 bytes straddle, 16-byte) block that contains them. The memory must be writable.
enum class PatchResult
{
    Ok = 0,
    Mismatch = 1,  // current bytes != expected old
    Unaligned = 2, // no aligned 8/16-byte block contains the 4 bytes
    Raced = 3,     // compare-exchange lost repeatedly
};

inline PatchResult Patch4(uint8_t* aAddr, uint32_t aExpectOld, uint32_t aNew)
{
    const uintptr_t a = reinterpret_cast<uintptr_t>(aAddr);
    const uintptr_t q = a & ~static_cast<uintptr_t>(7);
    const unsigned off8 = static_cast<unsigned>(a - q);
    if (off8 <= 4)
    {
        auto* qp = reinterpret_cast<volatile long long*>(q);
        for (int attempt = 0; attempt < 8; ++attempt)
        {
            const long long cur = *qp;
            uint32_t now;
            std::memcpy(&now, reinterpret_cast<const uint8_t*>(&cur) + off8, 4);
            if (now != aExpectOld)
                return PatchResult::Mismatch;
            long long next = cur;
            std::memcpy(reinterpret_cast<uint8_t*>(&next) + off8, &aNew, 4);
            if (_InterlockedCompareExchange64(qp, next, cur) == cur)
                return PatchResult::Ok;
        }
        return PatchResult::Raced;
    }
    const uintptr_t o = a & ~static_cast<uintptr_t>(15);
    const unsigned off16 = static_cast<unsigned>(a - o);
    if (off16 > 12)
        return PatchResult::Unaligned;
    auto* op = reinterpret_cast<long long*>(o);
    for (int attempt = 0; attempt < 8; ++attempt)
    {
        alignas(16) long long cur[2];
        cur[0] = reinterpret_cast<volatile long long*>(op)[0];
        cur[1] = reinterpret_cast<volatile long long*>(op)[1];
        uint32_t now;
        std::memcpy(&now, reinterpret_cast<const uint8_t*>(cur) + off16, 4);
        if (now != aExpectOld)
            return PatchResult::Mismatch;
        alignas(16) long long next[2] = {cur[0], cur[1]};
        std::memcpy(reinterpret_cast<uint8_t*>(next) + off16, &aNew, 4);
        alignas(16) long long cmp[2] = {cur[0], cur[1]};
        if (_InterlockedCompareExchange128(op, next[1], next[0], cmp))
            return PatchResult::Ok;
    }
    return PatchResult::Raced;
}

// One interlocked 4-byte compare-exchange of an aligned 32-bit value (WriteConst). The memory must be writable.
inline PatchResult PatchConst4(uint8_t* aAddr, uint32_t aExpectOld, uint32_t aNew)
{
    if ((reinterpret_cast<uintptr_t>(aAddr) & 3) != 0)
        return PatchResult::Unaligned;
    long expect, next;
    std::memcpy(&expect, &aExpectOld, 4);
    std::memcpy(&next, &aNew, 4);
    const long prev = _InterlockedCompareExchange(reinterpret_cast<volatile long*>(aAddr), next, expect);
    return prev == expect ? PatchResult::Ok : PatchResult::Mismatch;
}

// True when the 4 disp bytes at aAddr lie inside an aligned 8- or 16-byte block (RedirectDisp is possible).
inline bool DispCasPossible(uintptr_t aAddr)
{
    return (aAddr & 7) <= 4 || (aAddr & 15) <= 12;
}

// True when a scalar-float m32 instruction (DecodeSseRip whitelist) has its ModRM at aText[aModrm]: such an access
// reads exactly 4 bytes, so a target 4+ bytes below the constant cannot overlap it.
inline bool ScalarM32At(const uint8_t* aText, size_t aSize, size_t aModrm)
{
    for (size_t off = 2; off <= 4; ++off)
    {
        if (aModrm < off)
            break;
        RipInsn ri;
        if (DecodeSseRip(aText + aModrm - off, aSize - (aModrm - off), ri) && ri.dispPos == off + 1)
            return true;
    }
    return false;
}

// Number of RIP-relative operands in aText that may touch the 4 bytes at aTargetRva (stops after aMax + 1).
// A candidate is any byte that looks like a ModRM with mod=00 rm=101 followed by disp32. Counted:
//   * exact references (instruction ends after the disp, or after a 1-byte immediate);
//   * accesses starting 1..3 bytes above / below the target (always overlapping);
//   * accesses starting 4..15 bytes below the target (a 16-byte vector load would cover it) unless the instruction
//     decodes as a scalar 4-byte access.
// Over-counting (random byte matches) is possible and only makes the caller refuse (fail-closed); a reference that
// is not RIP-relative (e.g. via a pointer table) is not counted.
inline size_t CountRipRefs(const uint8_t* aText, size_t aSize, uint64_t aTextRva, uint64_t aTargetRva, size_t aMax)
{
    if (!aText || aSize < 5)
        return 0;
    size_t count = 0;
    for (size_t i = 0; i + 5 <= aSize; ++i)
    {
        if ((aText[i] & 0xC7) != 0x05)
            continue;
        int32_t disp;
        std::memcpy(&disp, aText + i + 1, 4);
        // rel = aTargetRva - (target of an instruction without immediate)
        const int64_t rel = static_cast<int64_t>(aTargetRva) - static_cast<int64_t>(aTextRva + i + 5) - disp;
        bool hit = rel >= -3 && rel <= 3;
        if (!hit && rel >= 4 && rel <= 15)
            hit = !ScalarM32At(aText, aSize, i);
        if (hit)
        {
            if (++count > aMax)
                break;
        }
    }
    return count;
}

// ---------------------------------------------------------------------------------------------
// Built-in near-camera site (see the header comment). Allocation-free (usable inside __try).
constexpr float kNearSqExpected = 0.2025f;           // (0.45 m)^2: the threshold that is patched
constexpr float kInnerSqExpected = 0.04f;            // (0.2 m)^2: second compare, validated but never written
constexpr float kFixedPointScale = 1.0f / 131072.0f; // WorldPosition FixedPoint -> metres
constexpr float kDefaultTppValue = 0.0f;             // squared metres; 0 = never "near" while third person
constexpr size_t kScaleWindow = 0x100;               // form A: bytes before the compare searched for the scale load
constexpr size_t kSecondCompareDelta = 16;           // form A: second comiss starts 16 bytes after the first
constexpr size_t kLoadWindowB = 0x200;               // form B: bytes before the compare searched for the three loads
constexpr size_t kPairSizeB = 14;                    // form B: comiss / setb / comiss / seta

// Own signatures per layout, tightest first; wildcards cover registers, rel8 branches and disp32 so a rebuilt
// executable with shifted addresses still matches. insnOffset = first compare relative to the match.
// Layout 2.50 (form A).
inline constexpr int16_t kNearSig0L250[] = {0xF3, 0x0F, 0x58, -1,   0xF3, 0x0F, 0x59, -1,   0xF3, 0x0F, 0x58, -1,
                                            0x0F, 0x2F, -1,   -1,   -1,   -1,   -1,   0x72, -1,   -1,   -1,   -1,
                                            0xB2, 0x01, 0xEB, -1,   0x0F, 0x2F, -1,   -1,   -1,   -1,   -1,   0x77};
inline constexpr int16_t kNearSig1L250[] = {0x0F, 0x2F, -1, -1, -1, -1, -1, 0x72, -1, -1, -1, -1,
                                            -1,   -1,   -1, -1, 0x0F, 0x2F, -1, -1, -1, -1, -1, 0x77};
// Layout 2.51 (form B): addss / mulss / addss tail of the distance, then comiss r,r ; setb r8b ; comiss r,r(REX.B) ; seta r.
inline constexpr int16_t kNearSig0L251[] = {0xF3, 0x0F, 0x58, -1,   0xF3, 0x0F, 0x59, -1,   0xF3, 0x0F, 0x58, -1,   0x0F, 0x2F,
                                            -1,   0x41, 0x0F, 0x92, -1,   0x41, 0x0F, 0x2F, -1,   0x0F, 0x97, -1};
inline constexpr int16_t kNearSig1L251[] = {0x0F, 0x2F, -1, 0x41, 0x0F, 0x92, -1, 0x41, 0x0F, 0x2F, -1, 0x0F, 0x97, -1};

struct NearSig
{
    const int16_t* bytes;
    size_t n;
    size_t insnOffset;
    const char* name;
};

inline constexpr NearSig kNearSigsL250[] = {
    {kNearSig0L250, sizeof(kNearSig0L250) / sizeof(kNearSig0L250[0]), 12, "dist2+compare"},
    {kNearSig1L250, sizeof(kNearSig1L250) / sizeof(kNearSig1L250[0]), 0, "compare-pair"},
};
inline constexpr NearSig kNearSigsL251[] = {
    {kNearSig0L251, sizeof(kNearSig0L251) / sizeof(kNearSig0L251[0]), 12, "dist2+compare"},
    {kNearSig1L251, sizeof(kNearSig1L251) / sizeof(kNearSig1L251[0]), 0, "compare-pair"},
};

enum class Form : uint8_t
{
    Memory = 0,   // form A: comiss xmm, [rip+d]
    Register = 1, // form B: constants loaded into registers, comiss xmm, xmm
};

struct SigSet
{
    const NearSig* sigs = nullptr;
    size_t count = 0;
    Form form = Form::Memory;
};

inline SigSet SigsOf(gamebuild::Layout aLayout)
{
    if (aLayout == gamebuild::Layout::L250)
        return {kNearSigsL250, sizeof(kNearSigsL250) / sizeof(kNearSigsL250[0]), Form::Memory};
    if (aLayout == gamebuild::Layout::L251)
        return {kNearSigsL251, sizeof(kNearSigsL251) / sizeof(kNearSigsL251[0]), Form::Register};
    return {};
}

// Read-only view of the loaded (or file-mapped) image. readF32 must return false for RVAs outside a readable,
// non-executable section of the image.
struct ImageView
{
    const uint8_t* text = nullptr;
    size_t textSize = 0;
    uint64_t textRva = 0;
    void* ctx = nullptr;
    bool (*readF32)(void* aCtx, uint64_t aRva, float& aOut) = nullptr;
};

struct NearSite
{
    int sig = -1;          // index into the signatures of the layout
    size_t cmpOff = 0;     // first compare of the pair, offset into .text
    size_t insnOff = 0;    // instruction handed to the patch code, offset into .text: the first comiss (form A) or the
                           // movss load of the 0.2025 constant (form B)
    RipInsn insn;          // that instruction, decoded
    uint64_t constRva = 0; // 0.2025
    float constValue = 0.0f;
    uint64_t innerRva = 0; // 0.04
    size_t constRefs = 0;  // RIP-relative accesses that may touch constRva (CountRipRefs); WriteConst needs 1
    uint64_t scaleRva = 0; // 1/131072 load before the compare
};

inline bool ReadView(const ImageView& aV, uint64_t aRva, float& aOut)
{
    return aV.readF32 && aV.readF32(aV.ctx, aRva, aOut);
}

// Validates the instruction at aInsnOff as the near-camera compare. aWhy receives a static string on failure.
inline bool ValidateNearCompare(const ImageView& aV, size_t aInsnOff, NearSite& aOut, const char*& aWhy)
{
    if (aInsnOff + kSecondCompareDelta + 16 > aV.textSize)
    {
        aWhy = "compare too close to the end of .text";
        return false;
    }
    const uint8_t* c = aV.text + aInsnOff;
    RipInsn a, b;
    if (!DecodeSseRip(c, 16, a) || a.vex || a.opcode != 0x2F)
    {
        aWhy = "first instruction is not comiss xmm, [rip+disp32]";
        return false;
    }
    if (c[a.len] != 0x72)
    {
        aWhy = "first compare is not followed by jb";
        return false;
    }
    if (!DecodeSseRip(c + kSecondCompareDelta, 16, b) || b.vex || b.opcode != 0x2F || b.reg != a.reg ||
        c[kSecondCompareDelta + b.len] != 0x77)
    {
        aWhy = "second compare (comiss same register, ja) missing";
        return false;
    }
    const uint64_t insnRva = aV.textRva + aInsnOff;
    const uint64_t constRva = static_cast<uint64_t>(static_cast<int64_t>(insnRva + a.len) + a.disp);
    const uint64_t innerRva =
        static_cast<uint64_t>(static_cast<int64_t>(insnRva + kSecondCompareDelta + b.len) + b.disp);
    float v1 = 0.0f, v2 = 0.0f;
    if (!ReadView(aV, constRva, v1) || !ReadView(aV, innerRva, v2))
    {
        aWhy = "compare operands are not readable data constants of the image";
        return false;
    }
    if (!FloatMatches(v1, kNearSqExpected))
    {
        aWhy = "threshold constant is not 0.2025 (changed build, or already patched by another mod)";
        return false;
    }
    if (!FloatMatches(v2, kInnerSqExpected))
    {
        aWhy = "inner constant is not 0.04";
        return false;
    }
    // The compared value is a squared distance between FixedPoint world positions: a movss of 1/131072 precedes it.
    uint64_t scaleRva = 0;
    const size_t from = aInsnOff > kScaleWindow ? aInsnOff - kScaleWindow : 0;
    for (size_t k = from; k < aInsnOff && !scaleRva; ++k)
    {
        if (aV.text[k] != 0xF3 && aV.text[k] != 0xC5)
            continue;
        RipInsn m;
        if (!DecodeSseRip(aV.text + k, aInsnOff - k, m) || m.opcode != 0x10 || k + m.len > aInsnOff)
            continue;
        const uint64_t t = static_cast<uint64_t>(static_cast<int64_t>(aV.textRva + k + m.len) + m.disp);
        float sv = 0.0f;
        if (ReadView(aV, t, sv) && sv == kFixedPointScale)
            scaleRva = t;
    }
    if (!scaleRva)
    {
        aWhy = "no FixedPoint scale (1/131072) load before the compare";
        return false;
    }
    aOut.cmpOff = aInsnOff;
    aOut.insnOff = aInsnOff;
    aOut.insn = a;
    aOut.constRva = constRva;
    aOut.constValue = v1;
    aOut.innerRva = innerRva;
    aOut.scaleRva = scaleRva;
    aOut.constRefs = CountRipRefs(aV.text, aV.textSize, aV.textRva, constRva, 4);
    return true;
}

// Form B validation of the compare pair at aCmpOff (layout 2.51):
//   0F 2F modrm   comiss xmmD, xmmN        (modrm mod 3; N = rm, no REX)
//   41 0F 92 C0   setb r8b                 (the near flag)
//   41 0F 2F modrm comiss xmmD, xmmM       (REX.B: M = 8 + rm; the same D)
//   0F 97 C2      seta dl                  (the inner flag)
// and exactly one movss xmmN, [rip+d] = 0.2025 and one movss xmmM, [rip+d] = 0.04 in the kLoadWindowB bytes before the
// compare, plus a movss of 1/131072 there. aOut.insn describes the movss load of the 0.2025 constant, not the compare:
// that load is the RIP-relative instruction the patch code works on.
inline bool ValidateNearCompareB(const ImageView& aV, size_t aCmpOff, NearSite& aOut, const char*& aWhy)
{
    if (aCmpOff + kPairSizeB > aV.textSize)
    {
        aWhy = "compare too close to the end of .text";
        return false;
    }
    const uint8_t* c = aV.text + aCmpOff;
    const bool shape = c[0] == 0x0F && c[1] == 0x2F && (c[2] & 0xC0) == 0xC0 && c[3] == 0x41 && c[4] == 0x0F &&
                       c[5] == 0x92 && c[6] == 0xC0 && c[7] == 0x41 && c[8] == 0x0F && c[9] == 0x2F &&
                       (c[10] & 0xC0) == 0xC0 && c[11] == 0x0F && c[12] == 0x97 && c[13] == 0xC2;
    if (!shape)
    {
        aWhy = "not comiss xmm,xmm / setb r8b / comiss xmm,xmm8+ / seta dl";
        return false;
    }
    if (((c[2] >> 3) & 7) != ((c[10] >> 3) & 7))
    {
        aWhy = "second compare uses another value register";
        return false;
    }
    const uint8_t nearReg = c[2] & 7;        // threshold register of the first compare
    const uint8_t innerReg = 8 + (c[10] & 7); // threshold register of the second compare (REX.B)

    const size_t from = aCmpOff > kLoadWindowB ? aCmpOff - kLoadWindowB : 0;
    size_t nearHits = 0, innerHits = 0, nearRegHits = 0, innerRegHits = 0;
    size_t nearK = 0;
    RipInsn nearRi;
    uint64_t nearRva = 0, innerRva = 0, scaleRva = 0;
    float nearValue = 0.0f;
    for (size_t k = from; k < aCmpOff; ++k)
    {
        if (aV.text[k] != 0xF3)
            continue;
        RipInsn m;
        if (!DecodeSseRip(aV.text + k, aCmpOff - k, m) || m.vex || m.opcode != 0x10 || k + m.len > aCmpOff)
            continue;
        const uint64_t t = static_cast<uint64_t>(static_cast<int64_t>(aV.textRva + k + m.len) + m.disp);
        float v = 0.0f;
        if (!ReadView(aV, t, v))
            continue;
        if (m.reg == nearReg)
        {
            ++nearRegHits;
            if (FloatMatches(v, kNearSqExpected))
            {
                ++nearHits;
                nearK = k;
                nearRi = m;
                nearRva = t;
                nearValue = v;
            }
        }
        if (m.reg == innerReg)
        {
            ++innerRegHits;
            if (FloatMatches(v, kInnerSqExpected))
            {
                ++innerHits;
                innerRva = t;
            }
        }
        if (!scaleRva && v == kFixedPointScale)
            scaleRva = t;
    }
    if (nearHits != 1)
    {
        aWhy = nearHits > 1 ? "threshold 0.2025 loaded more than once before the compare"
                            : (nearRegHits ? "threshold constant is not 0.2025 (changed build, or already patched by another mod)"
                                           : "no load of the near threshold into the compared register");
        return false;
    }
    if (innerHits != 1)
    {
        aWhy = innerHits > 1 ? "inner constant 0.04 loaded more than once before the compare"
                             : (innerRegHits ? "inner constant is not 0.04" : "no load of the inner threshold into the compared register");
        return false;
    }
    if (!scaleRva)
    {
        aWhy = "no FixedPoint scale (1/131072) load before the compare";
        return false;
    }
    aOut.cmpOff = aCmpOff;
    aOut.insnOff = nearK;
    aOut.insn = nearRi;
    aOut.constRva = nearRva;
    aOut.constValue = nearValue;
    aOut.innerRva = innerRva;
    aOut.scaleRva = scaleRva;
    aOut.constRefs = CountRipRefs(aV.text, aV.textSize, aV.textRva, nearRva, 4);
    return true;
}

// Scans the signatures of the layout (tightest first). Success needs a unique match and a full validation (the form of
// the layout).
inline bool FindNearCameraSite(const ImageView& aV, gamebuild::Layout aLayout, NearSite& aOut, const char*& aWhy)
{
    aWhy = "no signature matched";
    if (!aV.text || aV.textSize == 0)
    {
        aWhy = "no .text";
        return false;
    }
    const SigSet set = SigsOf(aLayout);
    for (size_t i = 0; i < set.count; ++i)
    {
        const NearSig& sg = set.sigs[i];
        size_t hits[2] = {};
        const size_t n = ScanRaw(aV.text, aV.textSize, sg.bytes, sg.n, hits, 2);
        if (n == 0)
            continue;
        if (n > 1)
        {
            aWhy = "signature not unique";
            continue;
        }
        NearSite site;
        const char* why = nullptr;
        const bool ok = set.form == Form::Register ? ValidateNearCompareB(aV, hits[0] + sg.insnOffset, site, why)
                                                   : ValidateNearCompare(aV, hits[0] + sg.insnOffset, site, why);
        if (!ok)
        {
            aWhy = why;
            continue;
        }
        site.sig = static_cast<int>(i);
        aOut = site;
        return true;
    }
    return false;
}

// ---------------------------------------------------------------------------------------------
// The place in the running image, per code layout.

// Section headers of the image (read from the headers of the loaded image / of the test copy).
constexpr uint32_t kScnExecute = 0x20000000; // IMAGE_SCN_MEM_EXECUTE
constexpr uint32_t kScnRead = 0x40000000;    // IMAGE_SCN_MEM_READ

struct ImageSection
{
    char name[9] = {};
    uint32_t va = 0, vsize = 0, chars = 0;
};

struct SectionTable
{
    uintptr_t first = 0; // address of the first section header
    uint32_t count = 0;
};

inline bool OpenSections(const gamebuild::Env& aEnv, SectionTable& aOut)
{
    const auto base = reinterpret_cast<uintptr_t>(aEnv.base);
    uint32_t pe = 0;
    uint8_t hdr[24] = {};
    if (!gamebuild::Read(aEnv, base + 0x3C, &pe, sizeof(pe)) || !gamebuild::Read(aEnv, base + pe, hdr, sizeof(hdr)) ||
        std::memcmp(hdr, "PE\0\0", 4) != 0)
        return false;
    uint16_t n = 0, opt = 0;
    std::memcpy(&n, hdr + 6, 2);
    std::memcpy(&opt, hdr + 20, 2);
    if (n == 0 || n > 96)
        return false;
    aOut.first = base + pe + 24 + opt;
    aOut.count = n;
    return true;
}

inline bool ReadSection(const gamebuild::Env& aEnv, const SectionTable& aTable, uint32_t aIndex, ImageSection& aOut)
{
    uint8_t raw[40] = {};
    if (aIndex >= aTable.count || !gamebuild::Read(aEnv, aTable.first + 40u * aIndex, raw, sizeof(raw)))
        return false;
    std::memcpy(aOut.name, raw, 8);
    std::memcpy(&aOut.vsize, raw + 8, 4);
    std::memcpy(&aOut.va, raw + 12, 4);
    std::memcpy(&aOut.chars, raw + 36, 4);
    return true;
}

// ImageView callback: aligned float inside a readable, non-executable section of the image. aCtx = const Env*.
inline bool ReadEnvF32(void* aCtx, uint64_t aRva, float& aOut)
{
    const auto& env = *static_cast<const gamebuild::Env*>(aCtx);
    SectionTable table;
    if ((aRva & 3) != 0 || !OpenSections(env, table))
        return false;
    for (uint32_t i = 0; i < table.count; ++i)
    {
        ImageSection s;
        if (!ReadSection(env, table, i, s))
            return false;
        if (aRva >= s.va && aRva + 4 <= static_cast<uint64_t>(s.va) + s.vsize)
        {
            if ((s.chars & kScnExecute) || !(s.chars & kScnRead))
                return false;
            return gamebuild::Read(env, reinterpret_cast<uintptr_t>(env.base) + static_cast<uintptr_t>(aRva), &aOut,
                                   sizeof(aOut));
        }
    }
    return false;
}

// The code section of the image as an ImageView (readF32 reads the data sections of the same image).
inline bool MakeView(const gamebuild::Env& aEnv, ImageView& aOut)
{
    SectionTable table;
    if (!OpenSections(aEnv, table))
        return false;
    for (uint32_t i = 0; i < table.count; ++i)
    {
        ImageSection s;
        if (!ReadSection(aEnv, table, i, s))
            return false;
        if (std::memcmp(s.name, ".text", 6) != 0)
            continue;
        if (!(s.chars & kScnExecute) || s.vsize == 0 || !gamebuild::InImage(aEnv, reinterpret_cast<uintptr_t>(aEnv.base) + s.va, s.vsize))
            return false;
        aOut.text = aEnv.base + s.va;
        aOut.textSize = s.vsize;
        aOut.textRva = s.va;
        aOut.ctx = const_cast<gamebuild::Env*>(&aEnv);
        aOut.readF32 = &ReadEnvF32;
        return true;
    }
    return false;
}

// The flag setter: called with (rcx = listener, dl, r8b) right after the compare pair of form B.
inline constexpr gamebuild::Anchor kFnFlagSetter{0x16501B67u, {0x51C278, 0x1F850E0}};
// Form B: after the pair of compares:  mov rcx, rsi ; call <flag setter>.
inline constexpr uint8_t kSetterCallB[] = {0x48, 0x8B, 0xCE, 0xE8, 0x00, 0x00, 0x00, 0x00};
inline constexpr uint8_t kSetterCallBMask[] = {0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

struct Addresses
{
    uintptr_t compare = 0;   // first compare of the pair
    uintptr_t insn = 0;      // RIP-relative instruction that reads the near threshold (patched through it)
    RipInsn insnInfo;        // that instruction, decoded (length, disp32 position)
    uintptr_t constAddr = 0; // the near threshold, 0.2025
    uintptr_t innerAddr = 0; // the inner threshold, 0.04 (validated, never written)
    uintptr_t scaleAddr = 0; // 1/131072
    uintptr_t setterCall = 0; // form B: the call of the flag setter after the pair (checked, never changed)
    size_t constRefs = 0;    // RIP-relative accesses that may touch constAddr; WriteConst needs 1
    float constValue = 0.0f;
    int sig = -1;
    const char* sigName = "";
};

// True when the image holds the near-camera compare of the selected layout and every part of it validates. aWhy receives
// the first difference.
inline bool Check(const gamebuild::Env& aEnv, gamebuild::Selected aSel, Addresses& aOut, std::string& aWhy)
{
    aOut = {};
    if (!aSel)
    {
        aWhy = "no code layout selected";
        return false;
    }
    ImageView view;
    if (!MakeView(aEnv, view))
    {
        aWhy = "no .text";
        return false;
    }
    NearSite ns;
    const char* why = nullptr;
    if (!FindNearCameraSite(view, aSel.layout, ns, why))
    {
        aWhy = why ? why : "?";
        return false;
    }
    const uintptr_t base = reinterpret_cast<uintptr_t>(aEnv.base);
    const uintptr_t compare = base + view.textRva + ns.cmpOff;
    uintptr_t setterCall = 0;
    if (SigsOf(aSel.layout).form == Form::Register)
    {
        // The flags of the pair go to the flag setter: mov rcx,rsi ; call setter, right after the pair.
        std::string found;
        const uintptr_t trail = compare + kPairSizeB;
        if (!gamebuild::Match(aEnv, trail, gamebuild::Masked(kSetterCallB, kSetterCallBMask), &found))
        {
            aWhy = "code after the compare pair: found [" + found + "]";
            return false;
        }
        const uintptr_t setter = gamebuild::AnchorAddr(aEnv, aSel, kFnFlagSetter);
        if (!setter)
        {
            aWhy = "flag setter: not in the game's address table";
            return false;
        }
        setterCall = trail + 3;
        if (gamebuild::CallTarget(aEnv, setterCall) != setter)
        {
            aWhy = "the call after the compare pair does not target the flag setter";
            return false;
        }
    }
    aOut.compare = compare;
    aOut.insn = base + view.textRva + ns.insnOff;
    aOut.insnInfo = ns.insn;
    aOut.constAddr = base + static_cast<uintptr_t>(ns.constRva);
    aOut.innerAddr = base + static_cast<uintptr_t>(ns.innerRva);
    aOut.scaleAddr = base + static_cast<uintptr_t>(ns.scaleRva);
    aOut.setterCall = setterCall;
    aOut.constRefs = ns.constRefs;
    aOut.constValue = ns.constValue;
    aOut.sig = ns.sig;
    aOut.sigName = SigsOf(aSel.layout).sigs[ns.sig].name;
    return true;
}

// ---------------------------------------------------------------------------------------------
// Site description and activation decision.
struct Site
{
    std::string pattern;
    int32_t insnOffset = 0; // instruction start relative to the pattern match
    float expected = 0.0f;  // value of the original constant
    float value = 0.0f;     // value used while active (third person)
};

inline bool ValidSiteValue(float aV)
{
    return std::isfinite(aV) && std::fabs(aV) <= 1.0e6f;
}

enum Reason : uint32_t
{
    kNoSite = 1u << 0,       // no proven site (built-in signature FAILED / skipped, no runtime candidate)
    kDisabled = 1u << 1,     // user setting off (default)
    kKilled = 1u << 2,       // session kill switch
    // bit 3 unused
    kNotTpp = 1u << 4,       // heartbeat stale or first person (FPP needs the vanilla threshold)
    kKillFile = 1u << 5,     // utpp_headguard.disable
    kNotValidated = 1u << 6, // the game build was not validated
    kPatchFailed = 1u << 7,  // a write failed (latched for the session)
};

struct Inputs
{
    bool siteReady = false;
    bool enabled = false;
    bool killed = false;
    bool tpp = false;
    bool killFile = false;
    bool validated = false;
    bool patchFailed = false;
};

inline uint32_t Reasons(const Inputs& aIn)
{
    uint32_t r = 0;
    if (!aIn.siteReady)
        r |= kNoSite;
    if (!aIn.enabled)
        r |= kDisabled;
    if (aIn.killed)
        r |= kKilled;
    if (!aIn.tpp)
        r |= kNotTpp;
    if (aIn.killFile)
        r |= kKillFile;
    if (!aIn.validated)
        r |= kNotValidated;
    if (aIn.patchFailed)
        r |= kPatchFailed;
    return r;
}

inline bool WantPatched(const Inputs& aIn)
{
    return Reasons(aIn) == 0;
}
} // namespace utpp::hg

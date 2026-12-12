// Executes the hook thunks of src/render/ItemPlaneThunk.asm (built together with tests/ItemPlaneThunkDriver.asm, which supplies a
// fake decide function and fake trampolines). Each thunk is entered by a jump with known values in every register, the flags and
// XMM0-XMM15, for an RSP that is 0 and for one that is 8 modulo 16, with the direction flag set and clear, and with decide
// returning two different values. After the jump into the fake trampoline the test checks:
//   - the plane register holds exactly the value decide returned (the upper half is zero: a 32-bit write), nothing else changed
//   - the component register and every other general register, the arithmetic flags and the direction flag, XMM0-XMM15 are as
//     they were, although decide clobbers RAX RCX RDX R8-R11 XMM0-XMM5 and the flags
//   - RSP at the jump into the trampoline is the RSP at entry, and nothing above that RSP was written
//   - decide was called once, with the component and the plane of the registers, with RSP + 8 aligned to 16 and the direction
//     flag clear, and its 32 bytes of shadow space did not damage anything
//   - the jump goes through the trampoline variable of that thunk
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace
{
struct ThunkState
{
    uint64_t gpr[16]; // rax rcx rdx rbx rsp rbp rsi rdi r8..r15
    uint64_t flags;
    uint64_t pad;
    uint8_t xmm[16][16];
};
static_assert(sizeof(ThunkState) == 400, "the driver assumes this layout");

enum Reg
{
    kRax = 0, kRcx, kRdx, kRbx, kRsp, kRbp, kRsi, kRdi, kR8, kR9, kR10, kR11, kR12, kR13, kR14, kR15
};
const char* const kRegName[16] = {"rax", "rcx", "rdx", "rbx", "rsp", "rbp", "rsi", "rdi",
                                  "r8",  "r9",  "r10", "r11", "r12", "r13", "r14", "r15"};
} // namespace

extern "C"
{
void UtppItemPlaneThunkSkinned();
void UtppItemPlaneThunkMorph();
void UtppItemPlaneThunkMap();
extern void* g_utppItemPlaneTrampSkinned;
extern void* g_utppItemPlaneTrampMorph;
extern void* g_utppItemPlaneTrampMap;

void UtppThunkDriverRun(const ThunkState* aIn, void* aThunk);
void UtppDriverTramp1();
void UtppDriverTramp2();
void UtppDriverTramp3();
extern ThunkState g_driverCapture;
extern volatile int32_t g_driverWhich;
extern volatile uint64_t g_fakeComponent;
extern volatile int32_t g_fakePlane;
extern volatile uint64_t g_fakeEntryRsp;
extern volatile uint64_t g_fakeEntryFlags;
extern volatile int32_t g_fakeCalls;
extern volatile int32_t g_fakeReturn;
}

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

constexpr uint64_t kFlagMask = 0x0CD5; // CF PF AF ZF SF DF OF
constexpr uint64_t kDirection = 0x0400;

struct Thunk
{
    const char* name;
    void (*entry)();
    void** trampolineVar;
    void (*fakeTrampoline)();
    int32_t which;
    int componentReg;
    int planeReg;
};

alignas(64) uint8_t g_stack[8192];

// One run. aRspMod: 0 or 8 (RSP modulo 16 at entry). aFlags: the flags loaded before the jump. aPlane: the plane register's value.
void Run(const Thunk& aThunk, uint64_t aRspMod, uint64_t aFlags, int32_t aPlane, int32_t aDecided)
{
    char tag[160];
    std::snprintf(tag, sizeof(tag), "%s rsp%%16=%llu flags=0x%llX decided=0x%X", aThunk.name,
                  static_cast<unsigned long long>(aRspMod), static_cast<unsigned long long>(aFlags),
                  static_cast<unsigned>(aDecided));
    bool failed = false;
    auto fail = [&](const char* aWhat) {
        failed = true;
        char buf[240];
        std::snprintf(buf, sizeof(buf), "[%s] %s", tag, aWhat);
        Check(false, buf);
    };

    std::memset(g_stack, 0xA5, sizeof(g_stack));
    ThunkState in{};
    for (int i = 0; i < 16; ++i)
        in.gpr[i] = 0x0101010101010101ull * static_cast<uint64_t>(i + 1) ^ 0xF00DFACE12345678ull;
    in.gpr[aThunk.componentReg] = 0x00007FF712345680ull;
    in.gpr[aThunk.planeReg] = 0xDEADBEEF00000000ull | static_cast<uint32_t>(aPlane);
    const uint64_t rsp = reinterpret_cast<uint64_t>(g_stack + 4096) + aRspMod;
    in.gpr[kRsp] = rsp;
    in.flags = aFlags | 0x2;
    for (int r = 0; r < 16; ++r)
        for (int b = 0; b < 16; ++b)
            in.xmm[r][b] = static_cast<uint8_t>(0x10 * r + b + 1);

    *aThunk.trampolineVar = reinterpret_cast<void*>(aThunk.fakeTrampoline);
    g_driverWhich = 0;
    g_fakeCalls = 0;
    g_fakeReturn = aDecided;
    std::memset(&g_driverCapture, 0, sizeof(g_driverCapture));
    UtppThunkDriverRun(&in, reinterpret_cast<void*>(aThunk.entry));
    const ThunkState out = g_driverCapture;

    if (g_driverWhich != aThunk.which)
        fail("the jump did not go through the trampoline variable of this thunk");
    if (g_fakeCalls != 1)
        fail("decide was not called exactly once");
    if (g_fakeComponent != in.gpr[aThunk.componentReg])
        fail("decide got another component than the component register");
    if (g_fakePlane != aPlane)
        fail("decide got another plane than the low half of the plane register");
    if (((g_fakeEntryRsp + 8) & 15) != 0)
        fail("the stack was not aligned at the call of decide");
    if ((g_fakeEntryFlags & kDirection) != 0)
        fail("the direction flag was set at the call of decide");
    if (out.gpr[kRsp] != rsp)
        fail("RSP at the jump into the trampoline differs from RSP at entry");
    for (int i = 0; i < 16; ++i)
    {
        if (i == kRsp)
            continue;
        if (i == aThunk.planeReg)
        {
            if (out.gpr[i] != static_cast<uint64_t>(static_cast<uint32_t>(aDecided)))
            {
                char buf[96];
                std::snprintf(buf, sizeof(buf), "plane register %s = 0x%llX, expected the decided value", kRegName[i],
                              static_cast<unsigned long long>(out.gpr[i]));
                fail(buf);
            }
        }
        else if (out.gpr[i] != in.gpr[i])
        {
            char buf[96];
            std::snprintf(buf, sizeof(buf), "register %s changed (0x%llX -> 0x%llX)", kRegName[i],
                          static_cast<unsigned long long>(in.gpr[i]), static_cast<unsigned long long>(out.gpr[i]));
            fail(buf);
        }
    }
    if ((out.flags & kFlagMask) != (in.flags & kFlagMask))
    {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "flags changed (0x%llX -> 0x%llX)", static_cast<unsigned long long>(in.flags & kFlagMask),
                      static_cast<unsigned long long>(out.flags & kFlagMask));
        fail(buf);
    }
    for (int r = 0; r < 16; ++r)
        if (std::memcmp(out.xmm[r], in.xmm[r], 16) != 0)
        {
            char buf[48];
            std::snprintf(buf, sizeof(buf), "XMM%d changed", r);
            fail(buf);
        }
    // nothing at or above the entry RSP was written; the deepest write shows how much stack a thunk takes
    size_t lowest = sizeof(g_stack);
    for (size_t i = 0; i < sizeof(g_stack); ++i)
        if (g_stack[i] != 0xA5)
        {
            lowest = i;
            break;
        }
    const uint64_t entryIndex = rsp - reinterpret_cast<uint64_t>(g_stack);
    for (uint64_t i = entryIndex; i < sizeof(g_stack); ++i)
        if (g_stack[i] != 0xA5)
        {
            fail("a byte at or above the entry RSP was written");
            break;
        }
    // driver and fake decide write the stack too (driver: the flags push below RSP); the bound is generous
    if (lowest < sizeof(g_stack) && entryIndex - lowest > 512)
        fail("the thunk uses more than 512 bytes of stack");
    if (!failed)
        ++g_pass;
}
} // namespace

int main()
{
    const Thunk thunks[] = {
        {"skinned thunk (rdi, esi)", &UtppItemPlaneThunkSkinned, &g_utppItemPlaneTrampSkinned, &UtppDriverTramp1, 1, kRdi, kRsi},
        {"morph thunk (rdi, esi)", &UtppItemPlaneThunkMorph, &g_utppItemPlaneTrampMorph, &UtppDriverTramp2, 2, kRdi, kRsi},
        {"map thunk (rsi, r14d)", &UtppItemPlaneThunkMap, &g_utppItemPlaneTrampMap, &UtppDriverTramp3, 3, kRsi, kR14},
    };
    // the three trampoline variables are distinct objects, filled with the fake trampolines of the thunks (below)
    Check(&g_utppItemPlaneTrampSkinned != &g_utppItemPlaneTrampMorph && &g_utppItemPlaneTrampMorph != &g_utppItemPlaneTrampMap,
          "three separate trampoline variables");
    Check(g_utppItemPlaneTrampSkinned == nullptr && g_utppItemPlaneTrampMorph == nullptr && g_utppItemPlaneTrampMap == nullptr,
          "the trampoline variables start empty");
    const uint64_t rspMods[] = {0, 8};
    const uint64_t flagSets[] = {kFlagMask, 0};
    const int32_t planes[] = {2, 0, 1, 4};
    const int32_t decided[] = {0, static_cast<int32_t>(0xF1234567u), 1};
    int runs = 0;
    for (const Thunk& t : thunks)
        for (uint64_t mod : rspMods)
            for (uint64_t flags : flagSets)
                for (int32_t plane : planes)
                    for (int32_t d : decided)
                    {
                        Run(t, mod, flags, plane, d);
                        ++runs;
                    }
    std::printf("ItemPlaneThunkTest: %d passed, %d failed, %d thunk runs\n", g_pass, g_fail, runs);
    return g_fail == 0 ? 0 : 1;
}

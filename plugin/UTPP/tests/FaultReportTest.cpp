// First-fault record of the pose hooks (src/FaultReport.hpp):
//   A) the first exception is recorded, later ones are only counted; nothing is printed before it is published; printed exactly once;
//   B) the log line: code, access, module+offset or "outside the loaded modules", stage, layer, writers, stack overflow wording;
//   C) concurrent faults: one record, the others counted;
//   D) a real access violation through the production filter: address inside this executable, layer and writers of the thread;
//   E) a real stack overflow on a small-stack thread, twice: Finish() restores the guard page, so the second one is an exception
//      again (without it the process ends and the test fails).
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

#include "../src/FaultReport.hpp"

using namespace utpp::faultreport;
namespace cw = utpp::mm::corewrite;

namespace
{
int g_pass = 0, g_fail = 0;
void Check(bool aOk, const char* aWhat)
{
    (aOk ? g_pass : g_fail)++;
    std::printf("%s %s\n", aOk ? "PASS" : "FAIL", aWhat);
}
bool Has(const std::string& aText, const char* aNeedle) { return aText.find(aNeedle) != std::string::npos; }

int Synthetic(Slot& aSlot, uint32_t aCode, uint64_t aAddress, Stage aStage)
{
    EXCEPTION_RECORD record{};
    record.ExceptionCode = aCode;
    record.ExceptionAddress = reinterpret_cast<void*>(aAddress);
    record.NumberParameters = 2;
    record.ExceptionInformation[0] = 1;
    record.ExceptionInformation[1] = 0x40;
    EXCEPTION_POINTERS pointers{&record, nullptr};
    return Filter(&pointers, aStage, aSlot);
}

void RecordOnce()
{
    Slot slot;
    Snapshot out;
    int lines = 0;
    const auto sink = [&](const char*) { ++lines; };
    Check(!PrintPending(sink, slot), "A nothing pending on an empty record");
    cw::Begin();
    cw::Mark(cw::kDriver);
    cw::Mark(cw::kRigLength);
    Enter(Layer::HeadLook);
    Check(Synthetic(slot, 0xC0000005u, 0x1234, Stage::Mapping) == EXCEPTION_EXECUTE_HANDLER, "A the filter handles the exception");
    Check(!Take(out, slot), "A not printable before the handler published it");
    Finish();
    Enter(Layer::Blend);
    Check(Synthetic(slot, 0xC0000094u, 0x9999, Stage::FK) == EXCEPTION_EXECUTE_HANDLER, "A a later exception is handled too");
    Finish();
    Check(Take(out, slot), "A printable once published");
    Check(out.code == 0xC0000005u && out.address == 0x1234 && out.stage == Stage::Mapping && out.layer == Layer::HeadLook,
          "A the first exception is the recorded one");
    Check(out.hasAccess && out.accessKind == 1 && out.accessTarget == 0x40, "A access kind and target kept");
    Check(out.writers == (cw::Bit(cw::kDriver) | cw::Bit(cw::kRigLength)), "A core writers of the thread kept");
    Check(out.further == 1, "A the later exception is counted");
    Check(!Take(out, slot) && !PrintPending(sink, slot) && lines == 0, "A printed only once");
    Synthetic(slot, 0xC0000005u, 1, Stage::FK);
    Finish();
    Check(!Take(out, slot), "A no second record after the print");

    Slot second;
    Synthetic(second, 0xE06D7363u, 0, Stage::FK);
    Finish();
    Check(PrintPending(sink, second) && !PrintPending(sink, second) && lines == 1, "A the sink gets exactly one line");
}

void Lines()
{
    Snapshot f;
    f.code = 0xC0000005u;
    f.address = 0x140001234ull;
    f.hasAccess = true;
    f.accessTarget = 0x10;
    f.stage = Stage::FK;
    f.layer = Layer::AimOffset;
    f.writers = cw::Bit(cw::kDriver) | cw::Bit(cw::kNeckGuard) | cw::kPlayerCall;
    f.further = 2;
    Module m;
    std::snprintf(m.name, sizeof(m.name), "Game.exe");
    m.base = 0x140000000ull;
    char line[640];
    Format(f, m, line, sizeof(line));
    std::string s = line;
    Check(Has(s, "0xC0000005 (read of 0x10)") && Has(s, "at Game.exe+0x1234;"), "B code, access and module offset");
    Check(Has(s, "stage=FK") && Has(s, "(aim offset)") && Has(s, "writers=driver,neck ") && Has(s, "further=2"),
          "B stage, layer, writers and count");
    Check(!Has(s, "stack overflow"), "B no overflow wording for another exception");
    f.hasAccess = false;
    f.writers = 0;
    f.code = static_cast<uint32_t>(EXCEPTION_STACK_OVERFLOW);
    f.stage = Stage::Mapping;
    Format(f, Module{}, line, sizeof(line));
    s = line;
    Check(Has(s, "outside the loaded modules (0x140001234)") && Has(s, "stage=mapping") && Has(s, "writers=none"),
          "B no module, mapping stage, no writers");
    Check(Has(s, "guard page NOT restored"), "B a guard page that was not restored is said so");
    f.stackRestored = true;
    Format(f, m, line, sizeof(line));
    s = line;
    Check(Has(s, "guard page restored") && !Has(s, "NOT restored"), "B restored guard page");
}

void Concurrent()
{
    bool ok = true;
    for (int round = 0; round < 50 && ok; ++round)
    {
        Slot slot;
        std::atomic<bool> go{false};
        std::vector<std::thread> threads;
        for (uint32_t i = 0; i < 6; ++i)
            threads.emplace_back([&, i] {
                while (!go.load()) std::this_thread::yield();
                Synthetic(slot, 0xE0000000u + i, 0x1000 + i, Stage::FK);
                Finish();
            });
        go.store(true);
        for (auto& t : threads) t.join();
        Snapshot out;
        ok = Take(out, slot) && out.further == 5 && out.address == 0x1000 + (out.code - 0xE0000000u);
    }
    Check(ok, "C one consistent record from concurrent exceptions, the others counted");
}

volatile int* volatile g_null = nullptr;
__declspec(noinline) void Violate(Slot& aSlot)
{
    bool faulted = false;
    __try
    {
        Enter(Layer::ReloadContacts);
        *g_null = 1;
    }
    __except (Filter(GetExceptionInformation(), Stage::FK, aSlot))
    {
        faulted = true;
    }
    if (faulted)
        Finish();
}

void RealViolation()
{
    Slot slot;
    cw::Begin();
    cw::Mark(cw::kHost);
    Violate(slot);
    std::string text;
    Snapshot copy;
    const bool ready = slot.state.load() == kReady;
    if (ready) copy = slot.data;
    Check(ready && copy.code == 0xC0000005u && copy.hasAccess && copy.accessKind == 1 && copy.accessTarget == 0,
          "D a real write violation is recorded");
    const Module m = ResolveModule(copy.address);
    Check(m.base == reinterpret_cast<uint64_t>(GetModuleHandleW(nullptr)) && std::string(m.name).find("utpp_fault_report_test") == 0,
          "D the address resolves to this executable, file name only");
    Check(copy.address > m.base && copy.address - m.base < 0x1000000u, "D offset inside the image");
    Check(PrintPending([&](const char* aLine) { text = aLine; }, slot) && Has(text, "utpp_fault_report_test") &&
              Has(text, "(write of 0x0)") && Has(text, "(reload contacts)") && Has(text, "writers=host") && !Has(text, ":\\"),
          "D the printed line, without a path");
    std::printf("     %s\n", text.c_str());
}

#pragma optimize("", off)
#pragma warning(push)
#pragma warning(disable : 4717) // recursion on every path is the point
__declspec(noinline) int Recurse(int aDepth)
{
    volatile char buffer[1024];
    buffer[0] = static_cast<char>(aDepth);
    return Recurse(aDepth + 1) + buffer[0];
}
#pragma warning(pop)
#pragma optimize("", on)

struct OverflowResult
{
    Slot first, second;
    int handled = 0;
    bool restored[2] = {false, false};
};

__declspec(noinline) void Overflow(Slot& aSlot, int& aHandled, bool& aRestored)
{
    bool faulted = false;
    __try
    {
        Enter(Layer::Blend);
        Recurse(0);
    }
    __except (Filter(GetExceptionInformation(), Stage::Mapping, aSlot))
    {
        faulted = true;
    }
    if (faulted)
    {
        ++aHandled;
        aRestored = Finish();
    }
}

DWORD WINAPI OverflowThread(void* aArg)
{
    auto& r = *static_cast<OverflowResult*>(aArg);
    Overflow(r.first, r.handled, r.restored[0]);
    Overflow(r.second, r.handled, r.restored[1]);
    return 0;
}

void RealOverflow()
{
    static OverflowResult r;
    HANDLE thread = CreateThread(nullptr, 256 * 1024, &OverflowThread, &r, STACK_SIZE_PARAM_IS_A_RESERVATION, nullptr);
    Check(thread != nullptr, "E thread started");
    if (!thread) return;
    Check(WaitForSingleObject(thread, 30000) == WAIT_OBJECT_0, "E thread finished");
    CloseHandle(thread);
    Check(r.handled == 2 && r.restored[0] && r.restored[1], "E two overflows of one thread handled, guard page restored each time");
    Snapshot a, b;
    const bool taken = Take(a, r.first) && Take(b, r.second);
    Check(taken && a.code == static_cast<uint32_t>(EXCEPTION_STACK_OVERFLOW) && b.code == a.code && a.stackRestored &&
              b.stackRestored && a.layer == Layer::Blend && a.stage == Stage::Mapping,
          "E both recorded as stack overflows with the restore result");
}
} // namespace

int main()
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    RecordOnce();
    Lines();
    Concurrent();
    RealViolation();
    RealOverflow();
    std::printf("fault report: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

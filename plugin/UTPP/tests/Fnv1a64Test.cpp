// Offline self-test for the FNV-1a 64 hash (src/Fnv1a64.hpp, not shipped). Exit code 0 = all passed.
// The hash is shared by the plugin (CommonUtil.hpp) and the database header (BaseDatabase.hpp); these checks pin the
// standard FNV-1a 64 vectors, the continuable contract, and the edge byte values.
#include <cstdint>
#include <cstdio>
#include <string>

#include "../src/Fnv1a64.hpp"

using utpp::util::Fnv1a64;

static const uint64_t kOffsetBasis = 0xCBF29CE484222325ull;

static int g_fail = 0;

static void Expect(const char* aName, uint64_t aGot, uint64_t aWant)
{
    const bool ok = aGot == aWant;
    std::printf("[%s] %s: got 0x%016llX expected 0x%016llX\n", ok ? "PASS" : "FAIL", aName,
                static_cast<unsigned long long>(aGot), static_cast<unsigned long long>(aWant));
    if (!ok)
        ++g_fail;
}

static void ExpectTrue(const char* aName, bool v)
{
    std::printf("[%s] %s\n", v ? "PASS" : "FAIL", aName);
    if (!v)
        ++g_fail;
}

static uint64_t HashStr(const std::string& s, uint64_t aSeed = kOffsetBasis)
{
    return Fnv1a64(reinterpret_cast<const uint8_t*>(s.data()), s.size(), aSeed);
}

int main()
{
    // Standard FNV-1a 64 test vectors.
    Expect("empty input = offset basis", Fnv1a64(nullptr, 0), kOffsetBasis);
    Expect("\"a\"", HashStr("a"), 0xaf63dc4c8601ec8cull);
    Expect("\"foo\"", HashStr("foo"), 0xdcb27518fed9d577ull);
    Expect("\"foobar\"", HashStr("foobar"), 0x85944171f73967e8ull);
    Expect("\"ab\"", HashStr("ab"), 0x89c4407b545986aull);
    Expect("\"ba\" (order matters)", HashStr("ba"), 0x8a63307b54dd00cull);

    // Edge byte values (size-based, not C-string: an embedded NUL is hashed as data).
    Expect("single 0x00 byte", HashStr(std::string(1, '\0')), 0xaf63bd4c8601b7dfull);
    Expect("single 0xff byte", HashStr(std::string(1, '\xff')), 0xaf64724c8602eb6eull);

    // The explicit offset-basis argument equals the default.
    Expect("explicit basis = default", HashStr("a", kOffsetBasis), HashStr("a"));

    // Continuable: hashing in two parts equals hashing the whole (the contract CommonUtil / BaseDatabase rely on).
    const uint64_t half = Fnv1a64(reinterpret_cast<const uint8_t*>("foo"), 3);
    Expect("continuation foo+bar = foobar", Fnv1a64(reinterpret_cast<const uint8_t*>("bar"), 3, half), HashStr("foobar"));

    // Determinism and seed sensitivity.
    ExpectTrue("deterministic", HashStr("foobar") == HashStr("foobar"));
    ExpectTrue("different seed differs", HashStr("a", 0) != HashStr("a"));

    std::printf("%s: %d failure(s)\n", g_fail ? "FAILED" : "ALL PASSED", g_fail);
    return g_fail ? 1 : 0;
}
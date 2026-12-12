// Offline tests of src/SdkPreflight.hpp: the hash list lookup, the shape check of the game's vtable for native functions and
// the room check of the handler table; on a made-up image and, when given, on copies of the game executable.
//   utpp_sdk_preflight_test [<2.50 executable copy> [<2.51 executable copy>]]
#include "../src/SdkPreflight.hpp"
#include "GameImage.hpp"

#include <cstdio>
#include <cstring>
#include <map>
#include <vector>

using namespace utpp;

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

template<typename T>
void Put(std::vector<uint8_t>& aMem, size_t aAt, T aValue)
{
    std::memcpy(aMem.data() + aAt, &aValue, sizeof(aValue));
}

// Where the objects lie in the two builds the plugin was checked against (RVA).
struct Known
{
    const char* name;
    uint32_t vtbl, getter, statics, members, counter;
};
constexpr Known kKnown[2] = {
    {"2.50", 0x30C39A8, 0x278D80, 0x3B3BD30, 0x3B7BD30, 0x3BBBD30},
    {"2.51", 0x4416F90, 0x310700, 0x4F41E30, 0x4F81E30, 0x4F41BC4},
};
constexpr uint64_t kPreferredBase = 0x140000000ull;

void RunOnExecutable(const char* aPath, const Known& aKnown)
{
    gameimage::Image img;
    if (!gameimage::Load(aPath, img))
    {
        std::printf("SKIP: executable copy not readable: %s\n", aPath);
        return;
    }
    std::printf("executable %s (%s): %s\n", aKnown.name, gamebuild::Text(img.version).c_str(), aPath);
    const auto base = reinterpret_cast<uintptr_t>(img.Base());
    // The file holds the slot as an address at the preferred base; the loader would rewrite it. Do the same for this one slot.
    uint64_t slot3 = 0;
    std::memcpy(&slot3, img.mem.data() + aKnown.vtbl + 3 * 8, 8);
    Check(slot3 == kPreferredBase + aKnown.getter, "slot 3 of the function vtable points at the known getter");
    Put<uint64_t>(img.mem, aKnown.vtbl + 3 * 8, base + (slot3 - kPreferredBase));

    gameimage::Table().clear();
    gameimage::Table()[sdkpreflight::kHashGlobalFunctionVtbl] = base + aKnown.vtbl;
    gameimage::Table()[sdkpreflight::kHashStaticHandlers] = base + aKnown.statics;
    gameimage::Table()[sdkpreflight::kHashMemberHandlers] = base + aKnown.members;
    gameimage::Table()[sdkpreflight::kHashHandlerCount] = base + aKnown.counter;
    const gamebuild::Env env = gameimage::MakeEnv(img);

    Check(sdkpreflight::VtableProblem(env) == nullptr, "the vtable has the shape the SDK assumes");
    img.mem[aKnown.getter + 2] ^= 0x08; // +0xF0 -> +0xF8
    Check(sdkpreflight::VtableProblem(env) != nullptr, "another offset in the getter is refused");
    img.mem[aKnown.getter + 2] ^= 0x08;
    Check(sdkpreflight::VtableProblem(env) == nullptr, "restored");

    Put<uint32_t>(img.mem, aKnown.counter, 20000);
    sdkpreflight::Room room = sdkpreflight::HandlerRoom(env);
    Check(room.ok && room.capacity == 0x8000 && room.count == 20000, "table of 0x8000 entries from the distance of the two tables; 20000 in use fits");
    Put<uint32_t>(img.mem, aKnown.counter, 0x8000 - 255 - sdkpreflight::kNativesMargin);
    Check(sdkpreflight::HandlerRoom(env).ok, "exactly full after the margin still fits");
    Put<uint32_t>(img.mem, aKnown.counter, 0x8000 - 255 - sdkpreflight::kNativesMargin + 1);
    Check(!sdkpreflight::HandlerRoom(env).ok, "one more does not fit");
    Put<uint32_t>(img.mem, aKnown.counter, 0);
}
} // namespace

int main(int argc, char** argv)
{
    // ---- hash list
    {
        g_table.clear();
        Check(sdkpreflight::FirstMissing(&Resolve) != nullptr, "empty table: something is missing");
        for (const auto& e : sdkpreflight::kHashes)
            g_table[e.hash] = 1;
        Check(sdkpreflight::FirstMissing(&Resolve) == nullptr, "full table: nothing is missing");
        g_table.erase(sdkpreflight::kHashes[5].hash);
        const char* missing = sdkpreflight::FirstMissing(&Resolve);
        Check(missing && std::strcmp(missing, sdkpreflight::kHashes[5].name) == 0, "the missing one is named");
        bool listed[4] = {};
        for (const auto& e : sdkpreflight::kHashes)
        {
            listed[0] |= e.hash == sdkpreflight::kHashGlobalFunctionVtbl;
            listed[1] |= e.hash == sdkpreflight::kHashStaticHandlers;
            listed[2] |= e.hash == sdkpreflight::kHashMemberHandlers;
            listed[3] |= e.hash == sdkpreflight::kHashHandlerCount;
        }
        Check(listed[0] && listed[1] && listed[2] && listed[3], "the four objects of the shape checks are in the hash list");
    }

    // ---- made-up image
    {
        std::vector<uint8_t> mem(0x60000, 0);
        gamebuild::Env env;
        env.base = mem.data();
        env.size = static_cast<uint32_t>(mem.size());
        env.version = {3, 0, 99, 1};
        env.resolve = &Resolve;
        const auto base = reinterpret_cast<uintptr_t>(mem.data());
        const size_t vtbl = 0x100, getter = 0x200, statics = 0x1000, members = 0x1000 + 0x8000 * 8, counter = 0x800;
        std::memcpy(mem.data() + getter, sdkpreflight::kGetRegIndex, sizeof(sdkpreflight::kGetRegIndex));
        Put<uint64_t>(mem, vtbl + 3 * 8, base + getter);
        g_table.clear();
        Check(sdkpreflight::VtableProblem(env) != nullptr, "vtable not listed: refused");
        g_table[sdkpreflight::kHashGlobalFunctionVtbl] = base + vtbl;
        Check(sdkpreflight::VtableProblem(env) == nullptr, "getter at slot 3: accepted");
        Put<uint64_t>(mem, vtbl + 3 * 8, base + getter + 1);
        Check(sdkpreflight::VtableProblem(env) != nullptr, "slot 3 points elsewhere: refused");
        Put<uint64_t>(mem, vtbl + 3 * 8, 0x10);
        Check(sdkpreflight::VtableProblem(env) != nullptr, "slot 3 points outside the image: refused");
        Put<uint64_t>(mem, vtbl + 3 * 8, base + getter);
        gamebuild::Env noTable = env;
        noTable.resolve = nullptr;
        Check(sdkpreflight::VtableProblem(noTable) != nullptr && !sdkpreflight::HandlerRoom(noTable).ok, "no address table: refused");

        Check(!sdkpreflight::HandlerRoom(env).ok, "tables not listed: refused");
        g_table[sdkpreflight::kHashStaticHandlers] = base + statics;
        g_table[sdkpreflight::kHashMemberHandlers] = base + members;
        Check(!sdkpreflight::HandlerRoom(env).ok, "counter not listed: refused");
        g_table[sdkpreflight::kHashHandlerCount] = base + counter;
        Put<uint32_t>(mem, counter, 15000);
        sdkpreflight::Room room = sdkpreflight::HandlerRoom(env);
        Check(room.ok && room.count == 15000 && room.capacity == 0x8000, "15000 of 0x8000 in use: room");
        Put<uint32_t>(mem, counter, 0x8000);
        room = sdkpreflight::HandlerRoom(env);
        Check(!room.ok && room.why != nullptr, "full table: no room");
        Put<uint32_t>(mem, counter, 31000);
        Check(sdkpreflight::HandlerRoom(env, 100).ok && !sdkpreflight::HandlerRoom(env, 2000).ok, "the number to add decides");
        // a larger table (members farther away) gives more room; members in front of the statics falls back to the known size
        g_table[sdkpreflight::kHashMemberHandlers] = base + statics + 0x9000 * 8;
        room = sdkpreflight::HandlerRoom(env, 2000);
        Check(room.ok && room.capacity == 0x9000, "a longer table is measured");
        g_table[sdkpreflight::kHashMemberHandlers] = base + 0x900;
        room = sdkpreflight::HandlerRoom(env, 100);
        Check(room.ok && room.capacity == sdkpreflight::kKnownCapacity, "another arrangement: the known size is assumed");
        g_table[sdkpreflight::kHashMemberHandlers] = base + statics + 0x100;
        room = sdkpreflight::HandlerRoom(env, 100);
        Check(room.capacity == sdkpreflight::kKnownCapacity, "an implausibly short distance: the known size is assumed");
    }

    // ---- the real executables
    if (argc > 1 && argv[1][0])
        RunOnExecutable(argv[1], kKnown[0]);
    else
        std::printf("SKIP: no 2.50 executable copy given\n");
    if (argc > 2 && argv[2][0])
        RunOnExecutable(argv[2], kKnown[1]);
    else
        std::printf("SKIP: no 2.51 executable copy given\n");

    std::printf("sdk preflight: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}

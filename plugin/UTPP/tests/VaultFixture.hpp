// Shared by the two vault limiter tests (VaultShoulderTest, VaultTorsoTest): the check counters and the reader of the recorded vault
// fixture. Include after the limiter header under test.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "../src/mm/VaultTorso.hpp"

namespace
{
namespace vaultfix
{
using namespace utpp::mm;

int passed = 0, failed = 0;
void Check(const std::string& name, bool ok, const std::string& detail = "")
{
    std::printf("%s %s%s%s\n", ok ? "PASS" : "FAIL", name.c_str(), detail.empty() ? "" : " | ", detail.c_str());
    ok ? ++passed : ++failed;
}

constexpr uint32_t kBones = 29; // Root .. WeaponRight (fixture)
constexpr uint32_t kStride = integ::kGameBoneStride;
constexpr float kDeg = 57.2957795f;
constexpr int64_t kTps = 1000000; // synthetic QPC frequency

struct Frame
{
    float t = 0.0f;
    float rec[kBones][7] = {};
};
struct Vault
{
    std::string label;
    int weapon = 0, detail = 0, release = 0;
    float on = 0.0f, off = 0.0f;
    std::vector<Frame> frames;
};
struct Fixture
{
    std::vector<std::string> names;
    std::vector<int16_t> parents;
    std::vector<Vault> vaults;
};

bool Load(const char* aPath, Fixture& aOut)
{
    std::ifstream f(aPath);
    if (!f)
        return false;
    std::string line;
    Vault* cur = nullptr;
    while (std::getline(f, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream is(line);
        std::string tag;
        is >> tag;
        if (tag == "bone")
        {
            int i, p;
            std::string n;
            is >> i >> n >> p;
            aOut.names.push_back(n);
            aOut.parents.push_back(static_cast<int16_t>(p));
        }
        else if (tag == "vault")
        {
            aOut.vaults.emplace_back();
            cur = &aOut.vaults.back();
            std::string kv;
            is >> cur->label;
            while (is >> kv)
            {
                const size_t eq = kv.find('=');
                const std::string k = kv.substr(0, eq);
                const double v = std::atof(kv.c_str() + eq + 1);
                if (k == "weapon") cur->weapon = int(v);
                else if (k == "detail") cur->detail = int(v);
                else if (k == "release") cur->release = int(v);
                else if (k == "on") cur->on = float(v);
                else if (k == "off") cur->off = float(v);
            }
        }
        else if (tag == "f" && cur)
        {
            Frame fr;
            is >> fr.t;
            for (uint32_t b = 0; b < kBones; ++b)
                for (int k = 0; k < 7; ++k)
                    is >> fr.rec[b][k];
            if (!is)
                return false;
            cur->frames.push_back(fr);
        }
    }
    return aOut.names.size() == kBones && !aOut.vaults.empty();
}

// 48-byte game records: pos @0, quat xyzw @0x10, scale @0x20
void ToRecords(const Frame& aF, uint8_t* aBuf)
{
    std::memset(aBuf, 0, kBones * kStride);
    for (uint32_t b = 0; b < kBones; ++b)
    {
        float* r = reinterpret_cast<float*>(aBuf + b * kStride);
        r[0] = aF.rec[b][0]; r[1] = aF.rec[b][1]; r[2] = aF.rec[b][2]; r[3] = 1.0f;
        r[4] = aF.rec[b][3]; r[5] = aF.rec[b][4]; r[6] = aF.rec[b][5]; r[7] = aF.rec[b][6];
        r[8] = r[9] = r[10] = r[11] = 1.0f;
    }
}
} // namespace vaultfix
} // namespace

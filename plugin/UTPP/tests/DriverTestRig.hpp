// Shared by the motion driver tests: the armed rig taken from a motion database and a field of the driver status line.
#pragma once
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iterator>
#include <memory>
#include <string>
#include <vector>

#include "../src/mm/GameIntegration.hpp"
#include "../src/mm/MotionDatabase.hpp"

namespace
{
namespace drivertest
{
struct Rig
{
    std::vector<uint64_t> hashes;
    std::vector<int16_t> parents;
    uint32_t bones = 0;
};

// The armed rig of a test = the database bones themselves (name hash + parent), as the live player rig must match them.
bool RigFromDb(const std::string& aPath, Rig& aRig, std::unique_ptr<utpp::mm::motion::MotionDatabase>* aKeep = nullptr)
{
    std::ifstream f(aPath, std::ios::binary);
    if (!f)
        return false;
    std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    if (bytes.size() < 32)
        return false;
    uint64_t rig = 0;
    std::memcpy(&rig, bytes.data() + 24, sizeof(rig));
    auto db = std::make_unique<utpp::mm::motion::MotionDatabase>();
    std::string err;
    if (!db->LoadFromMemory(bytes, rig, err))
        return false;
    aRig.bones = db->NumBones();
    for (uint32_t i = 0; i < db->NumBones(); ++i)
    {
        aRig.hashes.push_back(utpp::mm::integ::CNameHash(db->BoneName(i)));
        aRig.parents.push_back(static_cast<int16_t>(db->BoneParent(i)));
    }
    if (aKeep)
        *aKeep = std::move(db);
    return true;
}

// the token after aKey in a status line, up to the next space; empty when the key is missing
std::string StatusField(const std::string& aStatus, const char* aKey)
{
    const size_t p = aStatus.find(aKey);
    if (p == std::string::npos)
        return {};
    const size_t s = p + std::strlen(aKey);
    const size_t e = aStatus.find(' ', s);
    return aStatus.substr(s, e == std::string::npos ? std::string::npos : e - s);
}
} // namespace drivertest
} // namespace

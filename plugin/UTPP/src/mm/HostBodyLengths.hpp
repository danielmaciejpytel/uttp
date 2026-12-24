// Bone lengths and foot rest of the host pose. The host's own motion database (the fallback while the motion driver hands over: fists, a grenade throw, a
// carried body, a time budget pause, the body's database still loading) holds one skeleton for both bodies. Its spine, neck and arms are
// shorter than the bodies', and its legs are longer than the male body's. Shown on V the torso shrank by up to 8 cm while the fists came up.
//
// Apply writes the body's own joint offsets into a copy of that pose and scales the Hips position with the leg length, so the feet stay on
// the floor. It runs on the raw pose (once: its output must not go in again), before the root offset and the foot lock: planted feet are
// locked on the final leg lengths. The feet of the host clips rest like the male body's (ankle to ball 24.6 deg down); the female body
// stands on a raised heel (42.7 deg): her feet are turned by the difference about the ankle and the toes keep their direction, like the
// clips of her own database (tools/mmbake/foot_rest_pitch.py). Every other rotation and every bone that is equal in both skeletons stay
// bit for bit.
//
// The offsets are the rest pose of the body databases (tests/HostBodyLengthsTest.cpp compares them with the shipped files).
#pragma once

#include "Inertializer.hpp" // BoneTransform

#include <cmath>
#include <cstdint>
#include <span>
#include <string_view>

namespace utpp::mm::hostlengths
{
struct Offset
{
    std::string_view bone;
    float p[3]; // metres, in the parent bone
};
inline constexpr Offset kMan[] = {
    {"Spine", {0.1025190f, 0.0f, 0.0f}},
    {"LeftUpLeg", {0.0000006f, -0.0000001f, -0.0829868f}},
    {"RightUpLeg", {-0.0000006f, 0.0000001f, 0.0829868f}},
    {"Spine1", {0.0744906f, 0.0f, 0.0f}},
    {"LeftLeg", {0.4428733f, 0.0f, 0.0f}},
    {"RightLeg", {-0.4428733f, 0.0f, 0.0f}},
    {"Spine2", {0.0939832f, 0.0f, 0.0f}},
    {"LeftFoot", {0.4251166f, 0.0f, 0.0f}},
    {"RightFoot", {-0.4251166f, 0.0f, 0.0f}},
    {"Spine3", {0.1198671f, 0.0f, 0.0f}},
    {"LeftShoulder", {0.1412281f, -0.0891206f, -0.0199200f}},
    {"RightShoulder", {0.1412400f, -0.0891144f, 0.0199499f}},
    {"Neck", {0.1590068f, 0.0f, 0.0f}},
    {"LeftArm", {0.1742253f, 0.0f, 0.0f}},
    {"RightArm", {-0.1741977f, 0.0f, 0.0f}},
    {"Neck1", {0.0789935f, 0.0f, 0.0f}},
    {"Head", {0.0691244f, 0.0f, 0.0f}},
    {"LeftHeel", {0.0778853f, 0.0f, 0.0f}},
    {"RightHeel", {-0.0778853f, 0.0f, 0.0f}},
    {"LeftEye", {0.0519250f, -0.0858399f, -0.0281918f}},
    {"RightEye", {0.0519163f, -0.0856228f, 0.0281740f}},
    {"LeftToeBase", {0.1984023f, 0.0f, 0.0f}},
    {"RightToeBase", {-0.1984023f, 0.0f, 0.0f}},
};
inline constexpr Offset kWoman[] = {
    {"LeftShoulder", {0.1425563f, -0.0869800f, -0.0199201f}},
    {"RightShoulder", {0.1425682f, -0.0869737f, 0.0199498f}},
    {"Neck", {0.1744617f, 0.0f, 0.0f}},
    {"LeftArm", {0.1742253f, 0.0f, 0.0f}},
    {"RightArm", {-0.1741977f, 0.0f, 0.0f}},
    {"Neck1", {0.0633226f, 0.0f, 0.0f}},
    {"Head", {0.0730072f, 0.0f, 0.0f}},
};
// Resting pitch of a body's feet beyond the one of the host clips, degrees (positive = the heel is raised); 0 for an unknown body.
inline float FootRestDeg(int32_t aBody)
{
    return aBody == 0 ? 18.136421f : 0.0f;
}
inline constexpr float kWomanFootTurnZ = -0.1576102f, kWomanFootTurnW = 0.9875014f; // that turn in the foot's own frame (both feet)
inline constexpr float kSame = 1.0e-6f;     // metres: an equal offset is not written
inline constexpr float kLegRatioMin = 0.9f; // another skeleton than the known one: leave the pose alone
inline constexpr float kLegRatioMax = 1.1f;
inline constexpr uint32_t kMaxBones = 512;

// The table of a body (0 woman, 1 man: integ::KnownBody); empty for any other value.
inline std::span<const Offset> TableOf(int32_t aBody)
{
    return aBody == 1 ? std::span<const Offset>(kMan) : aBody == 0 ? std::span<const Offset>(kWoman) : std::span<const Offset>();
}

class HostLengths
{
public:
    // aDb: NumBones() and BoneName(i). False = a bone is missing: Apply returns its input.
    template <class Db>
    bool Init(const Db& aDb)
    {
        m_bones = 0;
        const uint32_t n = aDb.NumBones();
        if (n == 0 || n > kMaxBones)
            return false;
        const auto find = [&](std::string_view aName) {
            for (uint32_t b = 0; b < n; ++b)
                if (aDb.BoneName(b) == aName)
                    return static_cast<int32_t>(b);
            return int32_t(-1);
        };
        m_hips = find("Hips");
        m_leg = find("LeftLeg");
        m_foot = find("LeftFoot");
        bool ok = m_hips >= 0 && m_leg >= 0 && m_foot >= 0;
        static constexpr std::string_view kFeet[2][3] = {{"LeftFoot", "LeftHeel", "LeftToeBase"}, {"RightFoot", "RightHeel", "RightToeBase"}};
        for (int s = 0; s < 2; ++s)
            for (int k = 0; k < 3; ++k)
                ok = (m_feet[s][k] = find(kFeet[s][k])) >= 0 && ok;
        for (int32_t body = 0; body < 2; ++body)
            for (size_t i = 0; i < TableOf(body).size(); ++i)
                ok = (m_index[body][i] = find(TableOf(body)[i].bone)) >= 0 && ok;
        m_bones = ok ? n : 0;
        return ok;
    }

    // Leg length of aBody over that of aPose: what the clips carry the body per step. 1 = the same legs, or Apply leaves the pose alone.
    float LegRatio(std::span<const BoneTransform> aPose, int32_t aBody) const
    {
        if (m_bones == 0 || aPose.size() != m_bones)
            return 1.0f;
        const float r = Ratio(aPose, aBody);
        return r >= kLegRatioMin && r <= kLegRatioMax ? r : 1.0f;
    }

    // aPose with the bone lengths of aBody, in a buffer of this object (valid until the next call); aPose itself when there is nothing to do.
    std::span<const BoneTransform> Apply(std::span<const BoneTransform> aPose, int32_t aBody)
    {
        const std::span<const Offset> table = TableOf(aBody);
        if (m_bones == 0 || aPose.size() != m_bones || table.empty())
            return aPose;
        const float ratio = Ratio(aPose, aBody);
        if (!(ratio >= kLegRatioMin && ratio <= kLegRatioMax))
            return aPose;
        for (uint32_t b = 0; b < m_bones; ++b)
            m_out[b] = aPose[b];
        for (size_t i = 0; i < table.size(); ++i)
        {
            auto& p = m_out[size_t(m_index[aBody][i])].p;
            const float* want = table[i].p;
            if (std::fabs(p.x - want[0]) > kSame || std::fabs(p.y - want[1]) > kSame || std::fabs(p.z - want[2]) > kSame)
                p.x = want[0], p.y = want[1], p.z = want[2];
        }
        if (std::fabs(ratio - 1.0f) > 1.0e-4f)
        {
            auto& h = m_out[size_t(m_hips)].p;
            h.x *= ratio, h.y *= ratio, h.z *= ratio;
        }
        if (aBody == 0)
            for (const auto& f : m_feet)
            {
                const math::Quat turn{0.0f, 0.0f, kWomanFootTurnZ, kWomanFootTurnW}, back{0.0f, 0.0f, -kWomanFootTurnZ, kWomanFootTurnW};
                math::Quat &foot = m_out[size_t(f[0])].q, &toe = m_out[size_t(f[2])].q;
                const math::Quat heel = m_out[size_t(f[1])].q;
                foot = math::QuatNormalize(math::QuatMul(foot, turn));
                toe = math::QuatNormalize(math::QuatMul(math::QuatMul(math::QuatInv(heel), math::QuatMul(back, heel)), toe));
            }
        return {m_out, m_bones};
    }

private:
    float Ratio(std::span<const BoneTransform> aPose, int32_t aBody) const
    {
        float legs = 0.0f; // the body's leg length; 0 = the table has no legs: they are equal
        for (const Offset& o : TableOf(aBody))
            if (o.bone == "LeftLeg" || o.bone == "LeftFoot")
                legs += std::fabs(o.p[0]);
        return legs > 0.0f ? legs / (Length(aPose[size_t(m_leg)]) + Length(aPose[size_t(m_foot)])) : 1.0f;
    }
    static float Length(const BoneTransform& aBone) { return std::sqrt(aBone.p.x * aBone.p.x + aBone.p.y * aBone.p.y + aBone.p.z * aBone.p.z); }

    uint32_t m_bones = 0; // 0 = not resolved
    int32_t m_hips = -1, m_leg = -1, m_foot = -1;
    int32_t m_index[2][32] = {};
    int32_t m_feet[2][3] = {}; // foot, heel, toe
    BoneTransform m_out[kMaxBones];
};
static_assert(std::size(kMan) <= 32 && std::size(kWoman) <= 32);
} // namespace utpp::mm::hostlengths

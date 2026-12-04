// Shared by the turn host tests (real host + motion driver). Include after MotionDriverIntegrationTest.cpp and ../src/mm/Steering.hpp.
#pragma once

namespace
{
constexpr float kDegT = mm::integ::kDegToRad;
float WrapT(float a) { return std::remainder(a, 360.0f); }

// authored ROOT turn of a clip over all its frames (deg, + = left)
float ClipTurnDeg(const mm::motion::MotionDatabase& aDb, int32_t aClip)
{
    if (aClip < 0 || static_cast<uint32_t>(aClip) >= aDb.NumClips())
        return 0.0f;
    const auto& cl = aDb.Clip(static_cast<uint32_t>(aClip));
    double t = 0;
    for (uint32_t f = 0; f < cl.numFrames; ++f)
        t += aDb.Root(cl.firstFrame + f).dyaw;
    return static_cast<float>(t) / kDegT;
}

// clip and clip time of the driver's current pick (status line); false and both untouched when there is none
bool ParsePick(int32_t& aClip, float& aTime)
{
    const std::string pk = drivertest::StatusField(motiondriver::Status(), "pick=clip:");
    const size_t at = pk.find('@'), sl = pk.find("/db");
    if (at == std::string::npos || sl == std::string::npos || sl <= at)
        return false;
    aClip = std::atoi(pk.substr(0, at).c_str());
    aTime = static_cast<float>(std::atof(pk.substr(at + 1, sl - at - 1).c_str()));
    return true;
}

// a grounded third person feed with the weapon state known
motionhost::FeedInput GroundedFeed()
{
    motionhost::FeedInput f;
    f.tppActive = true;
    f.haveAir = true;
    f.onGround = true;
    f.distToGround = 0;
    f.psmBlock = mm::integ::kPsmWeaponKnown;
    return f;
}

// the capsule velocity moves toward the target velocity (aDvx / aDvy = target - current) by at most aLim
void ApproachVelocity(float& aVx, float& aVy, float aDvx, float aDvy, float aLim)
{
    const float dv = std::hypot(aDvx, aDvy);
    if (dv > aLim)
    {
        aVx += aDvx * aLim / dv;
        aVy += aDvy * aLim / dv;
    }
    else
    {
        aVx += aDvx;
        aVy += aDvy;
    }
}

// largest world path of one planted toe (contact >= 0.5) on the drawn root = capsule (integrated feed velocity, fed actor yaw) +
// root offset of the frame (x, y in m, capsule axes; yaw in rad)
struct PlantedToePath
{
    float maxCm = 0;
    float path[2] = {0, 0}, prevToe[2][2] = {{0, 0}, {0, 0}};
    bool prevC[2] = {false, false};
    void Add(bool aHaveClip, const mm::motion::MotionDatabase& aDb, int32_t aClip, float aClipTime, const Rig& aRig,
             const int32_t aToe[2], float aYawDeg, float aPx, float aPy, const float aOff[3])
    {
        const float c0 = std::cos(aYawDeg * kDegT), s0 = std::sin(aYawDeg * kDegT);
        const float rx = aPx + c0 * aOff[0] - s0 * aOff[1], ry = aPy + s0 * aOff[0] + c0 * aOff[1];
        const float ry2 = aYawDeg * kDegT + aOff[2], c = std::cos(ry2), sn = std::sin(ry2);
        for (int side = 0; side < 2; ++side)
        {
            float m[3];
            const bool con = aHaveClip && ContactAt(aDb, aClip, aClipTime, side) >= 0.5f && aToe[side] >= 0 && ModelPos(g_read, aRig, aToe[side], m);
            if (con)
            {
                const float w[2] = {rx + c * m[0] - sn * m[1], ry + sn * m[0] + c * m[1]};
                if (prevC[side])
                    path[side] += std::hypot(w[0] - prevToe[side][0], w[1] - prevToe[side][1]) * 100.0f;
                prevToe[side][0] = w[0];
                prevToe[side][1] = w[1];
            }
            else if (prevC[side])
            {
                maxCm = std::fmax(maxCm, path[side]);
                path[side] = 0;
            }
            prevC[side] = con;
        }
    }
    float Result() const { return std::fmax(maxCm, std::fmax(path[0], path[1])); }
};

void FindToes(const mm::motion::MotionDatabase& aDb, int32_t aToe[2])
{
    aToe[0] = aToe[1] = -1;
    for (uint32_t b = 0; b < aDb.NumBones(); ++b)
    {
        if (aDb.BoneName(b) == "LeftToeBase")
            aToe[0] = static_cast<int32_t>(b);
        if (aDb.BoneName(b) == "RightToeBase")
            aToe[1] = static_cast<int32_t>(b);
    }
}
} // namespace

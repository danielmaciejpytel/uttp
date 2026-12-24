// Run stop foot phase on a recorded session (regression for the legs swinging through each other when V stops from a run): the
// recorded feed is replayed through the real driver and leg tail (tools/analysis/replay_pose_stages.cpp, included below) with the stop
// foot-phase re-rank (motion::MatcherConfig::stopFootPhase, motiondriver::SetStopFootPhase) on, and the legs of the published pose are
// measured around the stop.
//
// The recorded session (female V, fists drawn, guard lowered): a run released at 207.23 s feed time. The stop is picked on a database
// switch (run-to-walk transition -> run stops). Without the shown pose the pick had the right foot behind while the shown right foot
// was in front: the ground blend dragged the right foot 40 cm backwards and then forwards again, and the clip's turned-out right
// touch-down played with the knee 50 deg off the toe line.
//
// Measure (published pose, model space, independent of the code under test), from the first feed of a stop clip:
//   - backward travel: the largest drop of either ankle's forward coordinate below its running maximum within 0.5 s (a foot moving
//     backwards relative to the body while V stops) <= 25 cm;
//   - right knee against the toe line (angle of the knee and toe directions about the hip-ankle axis) <= 30 deg in 207.2..208.6 s,
//     frames with the knee bent less than 95 deg. The toe line is the ankle -> ball line of the foot turned back by the raised heel of
//     her rig (kHeel): on a lifted foot the plain line runs along the leg and has no direction about it;
//   - right toe yaw against the pelvis forward <= 45 deg in the same window, frames with the toe at least 6 cm off the ankle
//     horizontally (a foot pointing down has no meaningful yaw);
//   - horizontal foot lock correction of either foot <= 15 cm in the same window;
//   - a stop clip is picked in the window.
// Usage: utpp_mm_loco_run_stop_foot_test <data dir> <base database> <feed dump> <settings log> <out dir> <on|off>
//   off = the re-rank off (the earlier pick), which must print RUNSTOP FAIL lines (the mutation entry).
// The replay output (<out dir>/run_stop_foot_<mode>.txt/.bin) is removed after the measurement.
#define UTPP_REPLAY_POSE_STAGES_NO_MAIN
#include "../../../tools/analysis/replay_pose_stages.cpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "ReplayPoseMath.hpp"

namespace runstop
{
using replaypose::V3;
using replaypose::Sub;
using replaypose::Add;
using replaypose::Mul;
using replaypose::Dot;
using replaypose::Cross;
using replaypose::Len;
using replaypose::Q;
using replaypose::QMul;
using replaypose::QNorm;
using replaypose::QRot;
using replaypose::Fk;
constexpr double kDeg = 57.29577951308232;
constexpr Q kHeel{0.0, 0.0, -0.15761020, 0.98750141}; // the turn of her resting feet (tools/mmbake/foot_rest_pitch.py), in the foot's frame

struct StopFrame
{
    double t = 0, corr = 0, ankleFwd[2] = {0, 0}, kneeToe = 0, bend = 180, toeYaw = 0, toeHorizCm = 0;
    bool stopClip = false;
};
} // namespace runstop

int main(int argc, char** argv)
{
    using namespace runstop;
    if (argc < 7)
    {
        std::fprintf(stderr, "usage: utpp_mm_loco_run_stop_foot_test <data dir> <base database> <feed dump> <settings log> <out dir> <on|off>\n");
        return 2;
    }
    const std::string mode = argv[6];
    const std::string prefix = std::string(argv[5]) + "\\run_stop_foot_" + mode;
    std::vector<std::string> args = {"utpp_replay_pose_stages", argv[1], argv[2], argv[3], prefix, "--settings-log", argv[4], "--ahead",
                                     "recorded", "--air-feed", "1", "--capsule-stats", "1", "--firm-feet", "1", "--foot-yaw-lock", "1",
                                     "--turn-foot-pin", "1", "--knee-over-foot", "1", "--knee-guard", "1", "--stop-foot-phase",
                                     mode == "on" ? "1" : "0"};
    std::vector<char*> av;
    for (auto& a : args)
        av.push_back(a.data());
    if (ReplayPoseStagesMain(int(av.size()), av.data()) != 0)
    {
        std::printf("RUNSTOP FAIL replay exit code\n");
        return 1;
    }

    // header: bone names / parents, meta layout, clip names
    std::vector<int> stopClips;
    const replaypose::Header hdr = replaypose::ReadHeader(prefix + ".txt", [&](const std::string& k, std::istringstream& ss) {
        if (k != "clip")
            return;
        int idx = -1;
        std::string nm;
        ss >> idx >> nm;
        if (nm.find("_Stop_") != std::string::npos)
            stopClips.push_back(idx);
    });
    const std::vector<std::string>& names = hdr.names, &meta = hdr.meta;
    const std::vector<int>& parents = hdr.parents;
    const size_t metaN = hdr.metaN;
    auto boneOf = [&](const char* aName) { return hdr.BoneOf(aName); };
    auto metaOf = [&](const char* aName) { return hdr.MetaOf(aName); };
    const int hipL = boneOf("LeftUpLeg"), hipR = boneOf("RightUpLeg"), kneeR = boneOf("RightLeg"), ankL = boneOf("LeftFoot"),
              ankR = boneOf("RightFoot"), toeR = boneOf("RightToeBase");
    const int mT = metaOf("t"), mClip = metaOf("clip"), mCorrL = metaOf("corrL_cm"), mCorrR = metaOf("corrR_cm");
    const bool parentsOrdered = hdr.ParentsOrdered();
    if (hipL < 0 || hipR < 0 || kneeR < 0 || ankL < 0 || ankR < 0 || toeR < 0 || mT < 0 || mClip < 0 || mCorrL < 0 || mCorrR < 0 ||
        metaN != meta.size() || !parentsOrdered)
    {
        std::printf("RUNSTOP FAIL replay header (bones %zu meta %zu)\n", names.size(), meta.size());
        return 1;
    }

    const size_t nb = names.size(), rec = metaN + 2 * nb * 7;
    std::ifstream bin(prefix + ".bin", std::ios::binary);
    std::vector<float> r(rec);
    std::vector<StopFrame> frames;
    while (bin.read(reinterpret_cast<char*>(r.data()), std::streamsize(rec * sizeof(float))))
    {
        const std::vector<V3> p = Fk(r.data() + metaN + nb * 7, parents); // published pose
        StopFrame fr;
        fr.t = r[size_t(mT)];
        fr.corr = std::max(r[size_t(mCorrL)], r[size_t(mCorrR)]);
        const int clip = int(r[size_t(mClip)]);
        fr.stopClip = std::find(stopClips.begin(), stopClips.end(), clip) != stopClips.end();
        fr.ankleFwd[0] = p[size_t(ankL)].y * 100.0;
        fr.ankleFwd[1] = p[size_t(ankR)].y * 100.0;
        // pelvis forward: perpendicular to the hip joint line, horizontal (+y = forward in the model frame)
        V3 lat = Sub(p[size_t(hipL)], p[size_t(hipR)]);
        lat.z = 0.0;
        const double ll = Len(lat);
        const V3 fwd = ll > 1e-9 ? V3{lat.y / ll, -lat.x / ll, 0.0} : V3{0.0, 1.0, 0.0};
        const V3 right{fwd.y, -fwd.x, 0.0};
        const V3 hip = p[size_t(hipR)], knee = p[size_t(kneeR)], ank = p[size_t(ankR)], toe = p[size_t(toeR)];
        const V3 ax = Sub(ank, hip);
        const double al = Len(ax);
        if (al > 1e-6)
        {
            const V3 axis = Mul(ax, 1.0 / al);
            const V3 a = Sub(knee, hip), b = Sub(ank, knee);
            const V3 perp = Sub(a, Mul(axis, Dot(a, axis)));
            const V3 tv = Sub(toe, ank);
            Q foot; // model rotation of the right foot
            for (int b = ankR; b >= 0; b = parents[size_t(b)])
            {
                const float* l = r.data() + metaN + nb * 7 + size_t(b) * 7;
                foot = QMul(QNorm(Q{l[3], l[4], l[5], l[6]}), foot);
            }
            const Q back = QMul(QMul(foot, Q{-kHeel.x, -kHeel.y, -kHeel.z, kHeel.w}), Q{-foot.x, -foot.y, -foot.z, foot.w});
            const V3 level = QRot(QNorm(back), tv);
            const V3 tp = Sub(level, Mul(axis, Dot(level, axis)));
            fr.kneeToe = std::atan2(Dot(Cross(tp, perp), axis), Dot(tp, perp)) * kDeg;
            const double la = Len(a), lb = Len(b);
            if (la > 1e-9 && lb > 1e-9)
                fr.bend = std::acos(std::clamp(Dot(a, b) / (la * lb), -1.0, 1.0)) * kDeg;
            fr.toeHorizCm = std::hypot(tv.x, tv.y) * 100.0;
            fr.toeYaw = std::atan2(Dot(tv, right), Dot(tv, fwd)) * kDeg;
        }
        frames.push_back(fr);
    }
    bin.close();
    std::error_code ec;
    std::filesystem::remove(prefix + ".bin", ec);
    std::filesystem::remove(prefix + ".txt", ec);
    if (frames.size() < 1000)
    {
        std::printf("RUNSTOP FAIL only %zu replay records\n", frames.size());
        return 1;
    }

    constexpr double kT0 = 207.2, kT1 = 208.6, kBackMax = 25.0, kKneeToeMax = 30.0, kToeYawMax = 45.0, kCorrMax = 15.0;
    double kneeToe = 0, toeYaw = 0, corr = 0, back = 0, stopAt = -1;
    size_t kneeN = 0, toeN = 0;
    for (const StopFrame& fr : frames)
    {
        if (fr.t < kT0 || fr.t > kT1)
            continue;
        if (fr.stopClip && stopAt < 0)
            stopAt = fr.t;
        corr = std::max(corr, fr.corr);
        if (fr.bend < 95.0)
            kneeToe = std::max(kneeToe, std::fabs(fr.kneeToe)), ++kneeN;
        if (fr.toeHorizCm >= 6.0)
            toeYaw = std::max(toeYaw, std::fabs(fr.toeYaw)), ++toeN;
    }
    if (stopAt >= 0)
        for (int s = 0; s < 2; ++s)
        {
            double top = -1e9;
            for (const StopFrame& fr : frames)
                if (fr.t >= stopAt && fr.t <= stopAt + 0.5)
                    top = std::max(top, fr.ankleFwd[s]), back = std::max(back, top - fr.ankleFwd[s]);
        }
    std::printf("RUNSTOP %s stopAt=%.3f backwardCm=%.1f kneeToeMaxDeg=%.1f (%zu) toeYawMaxDeg=%.1f (%zu) corrMaxCm=%.1f\n", mode.c_str(),
                stopAt, back, kneeToe, kneeN, toeYaw, toeN, corr);
    int fails = 0;
    if (stopAt < 0)
        ++fails, std::printf("RUNSTOP FAIL no stop clip picked in %.1f..%.1f s\n", kT0, kT1);
    if (kneeN < 30 || toeN < 30)
        ++fails, std::printf("RUNSTOP FAIL too few measured frames (knee %zu, toe %zu)\n", kneeN, toeN);
    if (back > kBackMax)
        ++fails, std::printf("RUNSTOP FAIL foot moved backwards %.1f cm after the stop pick (limit %.0f)\n", back, kBackMax);
    if (kneeToe > kKneeToeMax)
        ++fails, std::printf("RUNSTOP FAIL right knee against the toe line %.1f deg (limit %.0f)\n", kneeToe, kKneeToeMax);
    if (toeYaw > kToeYawMax)
        ++fails, std::printf("RUNSTOP FAIL right toe yaw %.1f deg (limit %.0f)\n", toeYaw, kToeYawMax);
    if (corr > kCorrMax)
        ++fails, std::printf("RUNSTOP FAIL foot lock correction %.1f cm (limit %.0f)\n", corr, kCorrMax);
    if (fails)
    {
        std::printf("RunStopFootReplayTest %s: %d FAIL\n", mode.c_str(), fails);
        return 1;
    }
    std::printf("RunStopFootReplayTest %s: all passed\n", mode.c_str());
    return 0;
}

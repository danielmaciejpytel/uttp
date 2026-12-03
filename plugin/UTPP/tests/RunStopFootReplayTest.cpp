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
//     frames with the knee bent less than 95 deg;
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

namespace runstop
{
struct V3
{
    double x = 0, y = 0, z = 0;
};
inline V3 Sub(V3 a, V3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 Add(V3 a, V3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 Mul(V3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline double Dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 Cross(V3 a, V3 b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
inline double Len(V3 a) { return std::sqrt(Dot(a, a)); }
struct Q
{
    double x = 0, y = 0, z = 0, w = 1;
};
inline Q QMul(Q a, Q b)
{
    return {a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y, a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w, a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}
inline Q QNorm(Q q)
{
    const double l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    return l > 1e-12 ? Q{q.x / l, q.y / l, q.z / l, q.w / l} : Q{};
}
inline V3 QRot(Q q, V3 v)
{
    const V3 u{q.x, q.y, q.z};
    const V3 t = Mul(Cross(u, v), 2.0);
    return Add(Add(v, Mul(t, q.w)), Cross(u, t));
}
constexpr double kDeg = 57.29577951308232;

// model positions of the bones of one pose block (numBones x 7: px py pz qx qy qz qw, local), parents before children
inline std::vector<V3> Fk(const float* aPose, const std::vector<int>& aParents)
{
    const size_t n = aParents.size();
    std::vector<V3> p(n);
    std::vector<Q> q(n);
    for (size_t b = 0; b < n; ++b)
    {
        const float* v = aPose + b * 7;
        const V3 tl{v[0], v[1], v[2]};
        const Q ql = QNorm(Q{v[3], v[4], v[5], v[6]});
        const int par = aParents[b];
        if (par < 0)
            p[b] = tl, q[b] = ql;
        else
            p[b] = Add(p[size_t(par)], QRot(q[size_t(par)], tl)), q[b] = QMul(q[size_t(par)], ql);
    }
    return p;
}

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
    std::ifstream txt(prefix + ".txt");
    std::vector<std::string> names, meta;
    std::vector<int> parents;
    std::vector<int> stopClips;
    size_t metaN = 0;
    for (std::string ln; std::getline(txt, ln);)
    {
        std::istringstream ss(ln);
        std::string k;
        ss >> k;
        if (k == "meta")
        {
            ss >> metaN;
            for (std::string m; ss >> m;)
                meta.push_back(m);
        }
        else if (k == "bone")
        {
            int idx = 0, par = -1;
            std::string nm;
            ss >> idx >> nm >> par;
            names.push_back(nm);
            parents.push_back(par);
        }
        else if (k == "clip")
        {
            int idx = -1;
            std::string nm;
            ss >> idx >> nm;
            if (nm.find("_Stop_") != std::string::npos)
                stopClips.push_back(idx);
        }
    }
    txt.close();
    auto boneOf = [&](const char* aName) {
        for (size_t b = 0; b < names.size(); ++b)
            if (names[b] == aName)
                return int(b);
        return -1;
    };
    auto metaOf = [&](const char* aName) {
        for (size_t i = 0; i < meta.size(); ++i)
            if (meta[i] == aName)
                return int(i);
        return -1;
    };
    const int hipL = boneOf("LeftUpLeg"), hipR = boneOf("RightUpLeg"), kneeR = boneOf("RightLeg"), ankL = boneOf("LeftFoot"),
              ankR = boneOf("RightFoot"), toeR = boneOf("RightToeBase");
    const int mT = metaOf("t"), mClip = metaOf("clip"), mCorrL = metaOf("corrL_cm"), mCorrR = metaOf("corrR_cm");
    bool parentsOrdered = true;
    for (size_t b = 0; b < parents.size(); ++b)
        parentsOrdered = parentsOrdered && parents[b] < int(b);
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
            const V3 tp = Sub(tv, Mul(axis, Dot(tv, axis)));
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

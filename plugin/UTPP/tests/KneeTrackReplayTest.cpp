// Knee track on a recorded session (regression for the knee wobble when V stands after a run stop): the recorded feed is replayed
// through the real driver and leg tail (tools/analysis/replay_pose_stages.cpp, included below), and the right knee of the published
// pose is measured against the driver pose of the same feed.
//
// Measure (independent of the code under test): the knee direction about the hip-ankle axis against the pelvis forward of the same pose
// (perpendicular to the hip joint line, horizontal); "added" = final minus driver, wrapped. Only well-conditioned frames count: the knee
// at least 5 cm off the hip-ankle line and bent less than 95 deg in both poses. Stance = contact weight of the leg >= 0.5.
//
// Checks (right knee; the recorded session: female V, fists, a run stop at 145.77 s, an earlier stop at 35.8 s, standing from the load):
//   - added rotation in stance: p95 <= 10 deg and max <= 20 deg in the windows load (0..1.5 s), stop clip (145.77..148.98 s), earlier
//     stop (35.8..38.0 s) and over the whole session;
//   - no rate step: the added rotation changes by at most 60 deg/s in the windows load, stop clip, standing (147.5..149.5 s) and earlier
//     stop (the load ramp and the wobble of the earlier tail ran at 85..110 deg/s);
//   - standing ankle correction (corrR_cm, contact >= 0.5) <= 2 cm while standing after the stop (147.5..149.5 s);
//   - at least 50 measured stance frames per window (the gating must not empty a window).
// Usage: utpp_mm_loco_knee_track_test <data dir> <base database> <feed dump> <settings log> <out dir> <woman|man> <on|off|crouch>
//   on  = knee over the planted foot and knee guard on (the menu defaults); off = both off (the earlier leg tail, bit for bit), which
//         must print KNEETRACK FAIL lines (the mutation entry).
//   crouch = V crouches while standing: the first 16 s of the feed with the stance crouch from 8 s to 12 s (written to <out dir>),
//         knee over the planted foot on and the knee guard OFF (the swivel's own behaviour, not hidden by the guard). The crouch
//         suppresses the knee swivel; the planted right knee must not pop by the swivel share at the crouch entry or the stand-up:
//         rate step between stance frames <= 60 deg/s and added rotation in stance p95 <= 10 / max <= 20 deg in 7.9..9.0 s and
//         11.9..13.0 s (at least 20 measured frames each: the deep crouch bends the knee beyond the 95 deg gate). A foot lifting during
//         the stand-up lets the swing swivel back in as before (about 70 deg/s, also with both options off); not checked here.
// The replay output (<out dir>/knee_track_<body>_<mode>.txt/.bin) is removed after the measurement.
#define UTPP_REPLAY_POSE_STAGES_NO_MAIN
#include "../../../tools/analysis/replay_pose_stages.cpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace kneetrack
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
inline double Wrap(double a) { return std::remainder(a, 360.0); }

struct Leg
{
    double angle = 0, offsetCm = 0, bendDeg = 180;
};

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

inline Leg Measure(const std::vector<V3>& aP, int aHipL, int aHipR, int aHip, int aKnee, int aAnkle)
{
    Leg r;
    const V3 hl = Sub(aP[size_t(aHipR)], aP[size_t(aHipL)]);
    V3 fwd{-hl.y, hl.x, 0.0};
    const double fl = Len(fwd);
    const V3 ax = Sub(aP[size_t(aAnkle)], aP[size_t(aHip)]);
    const double al = Len(ax);
    if (!(fl > 1e-9) || !(al > 1e-6))
        return r;
    fwd = Mul(fwd, 1.0 / fl);
    const V3 axis = Mul(ax, 1.0 / al);
    const V3 a = Sub(aP[size_t(aKnee)], aP[size_t(aHip)]), b = Sub(aP[size_t(aAnkle)], aP[size_t(aKnee)]);
    const V3 perp = Sub(a, Mul(axis, Dot(a, axis)));
    const V3 ref = Sub(fwd, Mul(axis, Dot(fwd, axis)));
    r.angle = std::atan2(Dot(Cross(ref, perp), axis), Dot(ref, perp)) * 57.29577951308232;
    r.offsetCm = Len(perp) * 100.0;
    const double la = Len(a), lb = Len(b);
    if (la > 1e-9 && lb > 1e-9)
        r.bendDeg = std::acos(std::clamp(Dot(a, b) / (la * lb), -1.0, 1.0)) * 57.29577951308232;
    return r;
}

inline double Percentile(std::vector<double> v, double aP)
{
    if (v.empty())
        return 0.0;
    std::sort(v.begin(), v.end());
    const double pos = aP / 100.0 * double(v.size() - 1);
    const size_t lo = size_t(std::floor(pos)), hi = std::min(v.size() - 1, lo + 1);
    return v[lo] + (v[hi] - v[lo]) * (pos - double(lo));
}

struct KneeFrame
{
    double t = 0, contact = 0, corrCm = 0, added = 0;
    bool ok = false;
};

struct Window
{
    const char* name;
    double t0, t1;
    bool stance, rate, corr;
    bool rateStanceOnly = false; // rate step only between two stance frames (the swing leg's own swivel is not checked)
};
} // namespace kneetrack

int main(int argc, char** argv)
{
    using namespace kneetrack;
    if (argc < 8)
    {
        std::fprintf(stderr, "usage: utpp_mm_loco_knee_track_test <data dir> <base database> <feed dump> <settings log> <out dir> <woman|man> "
                             "<on|off>\n");
        return 2;
    }
    const std::string body = argv[6], mode = argv[7];
    const bool man = body == "man", crouch = mode == "crouch", on = mode == "on";
    const std::string prefix = std::string(argv[5]) + "\\knee_track_" + body + "_" + mode;
    std::string feed = argv[3];
    if (crouch)
    {
        // the feed's first 16 s with the loco column (index 9) crouch (2) from 8 s to 12 s
        constexpr double kCrouchFrom = 8.0, kCrouchTo = 12.0, kEnd = 16.0;
        feed = prefix + "_feed.txt";
        std::ifstream src(argv[3]);
        std::ofstream dst(feed, std::ios::binary);
        size_t rows = 0;
        for (std::string ln; std::getline(src, ln);)
        {
            if (!ln.empty() && ln.back() == '\r')
                ln.pop_back();
            if (ln.empty() || ln[0] == '#')
            {
                dst << ln << '\n';
                continue;
            }
            std::istringstream ss(ln);
            std::vector<std::string> col;
            for (std::string c; ss >> c;)
                col.push_back(c);
            const double t = col.empty() ? 0.0 : std::atof(col[0].c_str());
            if (t > kEnd)
                break;
            if (col.size() > 9 && t >= kCrouchFrom && t <= kCrouchTo)
                col[9] = "2", ++rows;
            for (size_t i = 0; i < col.size(); ++i)
                dst << (i ? " " : "") << col[i];
            dst << '\n';
        }
        if (rows < 100)
        {
            std::printf("KNEETRACK FAIL crouch feed: %zu crouch rows\n", rows);
            return 1;
        }
    }
    const bool overFoot = on || crouch, guard = on;
    std::vector<std::string> args = {"utpp_replay_pose_stages", argv[1], argv[2], feed, prefix, "--settings-log", argv[4], "--ahead",
                                     "recorded", "--air-feed", "1", "--knee-over-foot", overFoot ? "1" : "0", "--knee-guard",
                                     guard ? "1" : "0"};
    if (man)
        args.insert(args.end(), {"--body", "man"});
    std::vector<char*> av;
    for (auto& a : args)
        av.push_back(a.data());
    const int rc = ReplayPoseStagesMain(int(av.size()), av.data());
    if (rc != 0)
    {
        std::printf("KNEETRACK FAIL replay exit code %d\n", rc);
        return 1;
    }

    // header: bone names / parents, meta layout
    std::ifstream txt(prefix + ".txt");
    std::vector<std::string> names;
    std::vector<int> parents;
    size_t metaN = 0;
    std::vector<std::string> meta;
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
    const int hipL = boneOf("LeftUpLeg"), hipR = boneOf("RightUpLeg"), kneeR = boneOf("RightLeg"), ankR = boneOf("RightFoot");
    const int mT = metaOf("t"), mC = metaOf("contactR"), mCorr = metaOf("corrR_cm");
    bool parentsOrdered = true;
    for (size_t b = 0; b < parents.size(); ++b)
        parentsOrdered = parentsOrdered && parents[b] < int(b);
    if (hipL < 0 || hipR < 0 || kneeR < 0 || ankR < 0 || mT < 0 || mC < 0 || mCorr < 0 || metaN != meta.size() || !parentsOrdered)
    {
        std::printf("KNEETRACK FAIL replay header (bones %zu meta %zu)\n", names.size(), meta.size());
        return 1;
    }

    // records
    const size_t nb = names.size(), rec = metaN + 2 * nb * 7;
    std::ifstream bin(prefix + ".bin", std::ios::binary);
    std::vector<float> r(rec);
    std::vector<KneeFrame> frames;
    while (bin.read(reinterpret_cast<char*>(r.data()), std::streamsize(rec * sizeof(float))))
    {
        const std::vector<V3> pd = Fk(r.data() + metaN, parents);
        const std::vector<V3> pf = Fk(r.data() + metaN + nb * 7, parents);
        const Leg d = Measure(pd, hipL, hipR, hipR, kneeR, ankR);
        const Leg f = Measure(pf, hipL, hipR, hipR, kneeR, ankR);
        KneeFrame fr;
        fr.t = r[size_t(mT)];
        fr.contact = r[size_t(mC)];
        fr.corrCm = r[size_t(mCorr)];
        fr.added = Wrap(f.angle - d.angle);
        fr.ok = d.offsetCm > 5.0 && f.offsetCm > 5.0 && d.bendDeg < 95.0 && f.bendDeg < 95.0;
        frames.push_back(fr);
    }
    bin.close();
    std::error_code ec;
    std::filesystem::remove(prefix + ".bin", ec);
    std::filesystem::remove(prefix + ".txt", ec);
    if (crouch)
        std::filesystem::remove(feed, ec);
    if (frames.size() < 1000)
    {
        std::printf("KNEETRACK FAIL only %zu replay records\n", frames.size());
        return 1;
    }

    constexpr double kStanceP95 = 10.0, kStanceMax = 20.0, kRateMax = 60.0, kCorrMax = 2.0;
    const size_t kMinStance = crouch ? 20 : 50;
    const std::vector<Window> windows =
        crouch ? std::vector<Window>{{"crouchEntry", 7.9, 9.0, true, true, false, true}, {"crouchExit", 11.9, 13.0, true, true, false, true}}
               : std::vector<Window>{{"load", 0.0, 1.5, true, true, false},
                                     {"stopClip", 145.77, 148.98, true, true, false},
                                     {"standing", 147.5, 149.5, false, true, true},
                                     {"earlierStop", 35.8, 38.0, true, true, false},
                                     {"session", 0.0, 1e9, true, false, false}};
    int fails = 0;
    for (const Window& w : windows)
    {
        std::vector<double> stance;
        double rateMax = 0.0, corrMax = 0.0;
        for (size_t i = 0; i < frames.size(); ++i)
        {
            const KneeFrame& fr = frames[i];
            if (fr.t < w.t0 || fr.t > w.t1)
                continue;
            if (fr.contact >= 0.5)
                corrMax = std::max(corrMax, fr.corrCm);
            if (fr.ok && fr.contact >= 0.5)
                stance.push_back(std::fabs(fr.added));
            const bool rateFrame = !w.rateStanceOnly || (fr.contact >= 0.5 && frames[i > 0 ? i - 1 : 0].contact >= 0.5);
            if (i > 0 && rateFrame && fr.ok && frames[i - 1].ok && frames[i - 1].t >= w.t0)
                rateMax = std::max(rateMax, std::fabs(Wrap(fr.added - frames[i - 1].added)) / std::max(fr.t - frames[i - 1].t, 1e-4));
        }
        const double p95 = Percentile(stance, 95.0);
        const double mx = stance.empty() ? 0.0 : *std::max_element(stance.begin(), stance.end());
        std::printf("KNEETRACK %s %s window=%s stanceFrames=%zu stanceP95=%.2f stanceMax=%.2f rateMax=%.1f corrMax=%.2f\n", body.c_str(),
                    mode.c_str(), w.name, stance.size(), p95, mx, rateMax, corrMax);
        if (stance.size() < kMinStance)
            ++fails, std::printf("KNEETRACK FAIL right knee %s: %zu measured stance frames (< %zu)\n", w.name, stance.size(), kMinStance);
        if (w.stance && (p95 > kStanceP95 || mx > kStanceMax))
            ++fails, std::printf("KNEETRACK FAIL right knee %s: added rotation in stance p95 %.2f max %.2f deg (limits %.0f / %.0f)\n", w.name,
                                 p95, mx, kStanceP95, kStanceMax);
        if (w.rate && rateMax > kRateMax)
            ++fails, std::printf("KNEETRACK FAIL right knee %s: rate step %.1f deg/s (limit %.0f)\n", w.name, rateMax, kRateMax);
        if (w.corr && corrMax > kCorrMax)
            ++fails, std::printf("KNEETRACK FAIL right knee %s: standing ankle correction %.2f cm (limit %.1f)\n", w.name, corrMax, kCorrMax);
    }
    if (fails)
    {
        std::printf("KneeTrackReplayTest %s %s: %d FAIL\n", body.c_str(), mode.c_str(), fails);
        return 1;
    }
    std::printf("KneeTrackReplayTest %s %s: all passed\n", body.c_str(), mode.c_str());
    return 0;
}

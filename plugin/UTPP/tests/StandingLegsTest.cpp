// Straighter standing legs (src/mm/StandingLegs.hpp) on the poses of the real evaluator, both bodies, with the standing posture on:
//   - standing, free hands and every gun state: both knees straighter, the feet on their place, everything above the legs carried along;
//   - never asked for, or released and settled: the pose is not touched;
//   - turns in place (free hands and aimed, 30 to 144 frames per second) and idle breaks: the hips do not hop, no leg beyond its limit, the
//     feet on their place;
//   - starts and stops: the offset goes out in a third of a second, comes in smoothly and never stretches a leg;
//   - the offset keeps its world direction while the character turns, does not depend on the frame rate, starts at once when nothing was
//     shown, and a reset drops it;
//   - a step over uneven ground releases the offset, one on level ground keeps it; what the limit of a leg took comes back over time;
//   - slopes and a step with the ground feet stage behind it: the feet still reach the ground, its fold limit stays the one of the pose
//     before the raise.
#define main StandingPostureMain
#include "StandingPostureTest.cpp"
#undef main

#include "../src/mm/GroundFeet.hpp"
#include "../src/mm/StandingLegs.hpp"
#include "../src/mm/Steering.hpp"

#include <chrono>
#include <functional>

namespace
{
namespace sl = mm::standinglegs;
using Chain = kneeguard::detail::Chain;

struct Fixture
{
    Body* b = nullptr;
    bodyheight::LegRig rig;
    std::vector<BoneTransform> raised;

    Chain Legs(const std::vector<BoneTransform>& aPose) const { return kneeguard::detail::Fk(rig, reinterpret_cast<const float*>(aPose.data())); }
    std::vector<BoneTransform> Model(const std::vector<BoneTransform>& aPose) const
    {
        std::vector<BoneTransform> m(aPose.size());
        for (uint32_t i = 0; i < m.size(); ++i)
            m[i] = b->db->BoneParent(i) < 0 ? aPose[i] : kneeguard::detail::Mul(m[static_cast<size_t>(b->db->BoneParent(i))], aPose[i]);
        return m;
    }
};

float Bend(const Chain& c, int s) // deg, 0 = straight
{
    const math::Vec3 a = legik::Norm(c.knee[s].p - c.hip[s].p), b = legik::Norm(c.ankle[s].p - c.knee[s].p);
    return std::acos(std::clamp(math::Dot(a, b), -1.0f, 1.0f)) * kDeg;
}

struct Watch // what the stage did over a run
{
    float up = 0.0f, level = 0.0f; // m/s, largest speed the stage adds to the hips
    float ankle = 0.0f, foot = 0.0f; // cm, deg: largest change of a foot
    float least = 180.0f; // deg, least knee bend of a raised leg that the pose had not already
    float lift = 0.0f; // m, largest
    float report = 0.0f; // cm, Stage::Shift against the way the pelvis really went
    std::string at;
};

// One frame: the evaluator's pose through the stage. Returns whether the pose was raised.
bool Feed(Fixture& aF, sl::Stage& aStage, const sl::Input& aIn, math::Vec3& aShift, Watch& aW)
{
    const std::vector<BoneTransform>& pose = aF.b->out;
    aF.raised.resize(pose.size());
    const bool on = aStage.Update(aF.rig, pose.data(), static_cast<uint32_t>(pose.size()), aIn, aF.raised.data());
    if (!on)
        aF.raised = pose;
    math::Vec3 s{}; // the way of the pelvis from the pose to the raised one, in world axes
    const Chain a = aF.Legs(pose), b = aF.Legs(aF.raised);
    if (on)
    {
        const math::Vec3 m = b.pelvis.p - a.pelvis.p;
        s = m;
        math::Rot2(aIn.yaw, m.x, m.y, s.x, s.y);
        aW.report = std::max(aW.report, legik::Len(aStage.Shift(aIn.yaw) - m) * 100.0f);
    }
    const math::Vec3 d = s - aShift;
    aShift = s;
    aW.up = std::max(aW.up, std::fabs(d.z) / aIn.dt);
    aW.level = std::max(aW.level, std::sqrt(d.x * d.x + d.y * d.y) / aIn.dt);
    aW.lift = std::max(aW.lift, s.z);
    if (on)
        for (int k = 0; k < 2; ++k)
        {
            aW.ankle = std::max(aW.ankle, legik::Len(b.ankle[k].p - a.ankle[k].p) * 100.0f);
            aW.foot = std::max(aW.foot, ov::AngleDeg(a.ankle[k].q, b.ankle[k].q));
            if (Bend(b, k) < Bend(a, k) - 0.05f)
                aW.least = std::min(aW.least, Bend(b, k));
        }
    return on;
}

float ContactAt(const motion::MotionDatabase& aDb, int aClip, float aTime, int aSide)
{
    const auto& c = aDb.Clip(static_cast<uint32_t>(aClip));
    const float f = std::clamp(aTime * aDb.Header().fps, 0.0f, static_cast<float>(c.numFrames - 1));
    const auto& r = aDb.Contact(c.firstFrame + static_cast<uint32_t>(f));
    return aSide ? r.r : r.l;
}

struct Leg // one part of a played sequence
{
    int clip = -1;
    float start = 0.0f;
    int frames = 0;
    bool stands = true; // the host's gate
    bool loop = true;
    bool turns = false; // the character's axes turn with the root motion of the clip
};
struct Course
{
    Watch w;
    std::vector<math::Vec3> shift; // world, per frame
    std::vector<uint8_t> on;
};
Course Run(Fixture& aF, const State& aS, const std::vector<Leg>& aParts, float aFps)
{
    Course out;
    Body& b = *aF.b;
    b.ev->Reset();
    sl::Stage stage;
    math::Vec3 shift{};
    float yaw = 0.0f;
    int prev = -1;
    bool shown = false;
    for (const Leg& part : aParts)
    {
        const auto& c = b.db->Clip(static_cast<uint32_t>(part.clip));
        const float fps = b.db->Header().fps, len = static_cast<float>(c.numFrames - 1) / fps;
        float t = part.start;
        for (int f = 0; f < part.frames; ++f, t += 1.0f / aFps)
        {
            State s = aS;
            s.moving = !part.stands;
            const auto in = Inputs(b, s, true);
            motion::MatchResult r;
            r.clip = part.clip;
            r.clipTime = part.loop ? std::fmod(t, len) : std::fmin(t, len);
            r.jumped = r.blend.valid = prev >= 0 && prev != part.clip;
            r.blend.blendTime = 0.3f;
            prev = part.clip;
            b.ev->Evaluate(1.0f / aFps, r, in, b.out.data(), b.n);
            if (part.turns && t < len)
                yaw += b.db->Root(c.firstFrame + static_cast<uint32_t>(r.clipTime * fps)).dyaw * fps / aFps;
            sl::Input si;
            si.allowed = part.stands;
            si.planted = std::min(ContactAt(*b.db, part.clip, r.clipTime, 0), ContactAt(*b.db, part.clip, r.clipTime, 1)) >= sl::kPlantedContact;
            si.shown = shown;
            si.yaw = yaw;
            si.dt = 1.0f / aFps;
            si.turning = part.turns;
            Watch w = out.w;
            const bool first = !shown;
            const bool on = Feed(aF, stage, si, shift, w);
            if (first) // nothing was on the screen before the first frame
                w.up = w.level = 0.0f;
            out.w = w;
            shown = true;
            out.shift.push_back(shift);
            out.on.push_back(on ? 1 : 0);
        }
    }
    return out;
}

void StandChecks(Fixture& aF)
{
    Body& b = *aF.b;
    const char* t = b.tag.c_str();
    const State states[] = {{O::Default, false, false, false, false, kIdle, "free hands"},     {O::Pistol2H, false, false, false, false, kIdle, "Pistol2H Relaxed"},
                            {O::Pistol2H, false, false, true, false, kIdle, "Pistol2H Ready"}, {O::Pistol2H, false, false, true, true, kIdle, "Pistol2H Aim"},
                            {O::Pistol1H, false, false, true, true, kIdle, "Pistol1H Aim"},    {O::Rifle, false, false, false, false, kIdle, "Rifle Relaxed"},
                            {O::Rifle, false, false, true, false, kIdle, "Rifle Ready"},       {O::Rifle, false, false, true, true, kIdle, "Rifle Aim"}};
    for (const bool option : {true, false})
        for (const State& s : states)
        {
            if (!option && s.overlay != O::Default)
                continue; // the module itself does not need the posture; the host asks for it with the posture only
            Pose3 mesh;
            motionpose::FrameInfo info;
            bool ok = Settle(b, s, option, mesh, info);
            sl::Stage stage;
            Watch w;
            math::Vec3 shift{};
            sl::Input in{true, true, true, 0.0f, 1.0f / 60.0f};
            float before = 0.0f;
            for (int i = 0; i < 300; ++i)
                before = shift.z, ok = (Feed(aF, stage, in, shift, w) || i < 15) && ok; // after settleTime on every frame
            const Chain a = aF.Legs(b.out), r = aF.Legs(aF.raised);
            const float a0 = Bend(a, 0), a1 = Bend(a, 1), r0 = Bend(r, 0), r1 = Bend(r, 1), level = std::sqrt(shift.x * shift.x + shift.y * shift.y) * 100.0f;
            std::printf("[stand %s %-16s posture %s] knees %.1f / %.1f -> %.1f / %.1f deg, hips %.1f -> %.1f cm, level %+.1f %+.1f cm, up at most %.3f m/s\n", t, s.name,
                        option ? "on " : "off", a0, a1, r0, r1, a.pelvis.p.z * 100.0f, r.pelvis.p.z * 100.0f, shift.x * 100.0f, shift.y * 100.0f, w.up);
            const std::string n = F("%s %s%s", t, s.name, option ? "" : ", posture off");
            Check(ok && std::min(r0, r1) > 7.5f && std::min(r0, r1) < 11.5f && std::max(r0, r1) < std::max(a0, a1) - 5.0f,
                  F("%s: straighter knees, the straighter one near %.0f deg (%.1f / %.1f -> %.1f / %.1f)", n.c_str(), sl::Config{}.kneeDeg, a0, a1, r0, r1));
            Check(shift.z > 0.008f && shift.z <= 0.0251f && level <= 4.01f && std::fabs(shift.z - before) < 1e-5f, F("%s: %.2f cm up and %.2f cm level, at rest", n.c_str(), shift.z * 100.0f, level));
            Check(w.ankle < 0.01f && w.foot < 0.1f, F("%s: the feet stay (%.4f cm, %.3f deg)", n.c_str(), w.ankle, w.foot));
            Check(w.report < 0.001f, F("%s: Shift is the way of the drawn hips (%.5f cm apart)", n.c_str(), w.report));
            // everything that is no part of a leg is carried along: same rotation, moved by the offset
            const auto m0 = aF.Model(b.out), m1 = aF.Model(aF.raised);
            float carried = 0.0f, turned = 0.0f;
            int left = 0;
            for (uint32_t i = 0; i < b.n; ++i)
            {
                bool leg = false, below = false;
                for (int32_t p = static_cast<int32_t>(i); p >= 0; p = b.db->BoneParent(static_cast<uint32_t>(p)))
                    leg = leg || p == aF.rig.chain[0][0] || p == aF.rig.chain[1][0], below = below || p == aF.rig.pelvis;
                if (leg)
                    continue;
                if (!below)
                {
                    bool path = false;
                    for (int32_t k = 0; k < aF.rig.pathLen; ++k)
                        path = path || aF.rig.path[k] == static_cast<int32_t>(i);
                    const std::string_view name = b.db->BoneName(i);
                    left += path || name == "Trajectory" || name == "reference_joint" ? 0 : 1; // any other bone beside the pelvis would stay behind
                    continue;
                }
                carried = std::max(carried, legik::Len(m1[i].p - m0[i].p - shift) * 100.0f);
                turned = std::max(turned, ov::AngleDeg(m0[i].q, m1[i].q));
            }
            Check(left == 0 && carried < 0.001f && turned < 0.05f, F("%s: the body above the legs is carried as one piece (%.5f cm, %.3f deg, %d bones left behind)", n.c_str(), carried, turned, left));
        }
}

void RestChecks(Fixture& aF)
{
    Body& b = *aF.b;
    const char* t = b.tag.c_str();
    Pose3 mesh;
    motionpose::FrameInfo info;
    Settle(b, State{}, true, mesh, info);
    const std::vector<BoneTransform> pose = b.out;
    const auto update = [&](sl::Stage& aStage, sl::Input aIn) {
        aF.raised.resize(pose.size());
        return aStage.Update(aF.rig, pose.data(), b.n, aIn, aF.raised.data());
    };
    // never asked for
    {
        sl::Stage s;
        bool any = false;
        for (int i = 0; i < 120; ++i)
            any = update(s, {false, true, true, 0.01f * static_cast<float>(i), 1.0f / 60.0f}) || any;
        Check(!any && !s.Active() && legik::Len(s.Shift(0.3f)) == 0.0f, F("%s: weight 0 never touches the pose", t));
    }
    // released: 90 % gone in a third of a second, then the pose untouched again
    {
        sl::Stage s;
        for (int i = 0; i < 240; ++i)
            update(s, {true, true, true, 0.0f, 1.0f / 60.0f});
        const float full = legik::Len(s.Shift(0.0f));
        int last = -1;
        float third = 0.0f;
        for (int i = 0; i < 240; ++i)
        {
            if (update(s, {false, true, true, 0.0f, 1.0f / 60.0f}))
                last = i;
            if (i == 19)
                third = legik::Len(s.Shift(0.0f));
        }
        Check(full > 0.01f && third < 0.12f * full && last >= 0 && last < 90, F("%s: released, %.0f %% left after a third of a second, untouched after %.2f s", t, 100.0f * third / full, (last + 1) / 60.0f));
    }
    // a reset, nothing shown before, frame rates, a turning character with a foot up
    {
        sl::Stage s;
        const sl::Input in{true, true, true, 0.0f, 1.0f / 60.0f};
        for (int i = 0; i < 240; ++i)
            update(s, in);
        const float full = legik::Len(s.Shift(0.0f));
        s.Reset();
        const bool zero = legik::Len(s.Shift(0.0f)) == 0.0f;
        update(s, in);
        const float first = legik::Len(s.Shift(0.0f));
        Check(full > 0.01f && zero && first < 0.02f * full, F("%s: a reset drops the offset, it comes in anew (%.2f -> %.3f cm in the first frame)", t, full * 100.0f, first * 100.0f));
        sl::Stage n;
        sl::Input hidden = in;
        hidden.shown = false;
        update(n, hidden);
        Check(std::fabs(legik::Len(n.Shift(0.0f)) - full) < 5e-5f, F("%s: nothing shown before: the offset is there at once (%.2f of %.2f cm)", t, legik::Len(n.Shift(0.0f)) * 100.0f, full * 100.0f));

        const math::Vec3 w1 = n.Shift(0.0f);
        math::Vec3 half[3];
        const int hz[3] = {30, 60, 144};
        for (int k = 0; k < 3; ++k)
        {
            sl::Stage r;
            for (int i = 0; i < hz[k]; ++i)
                update(r, {true, true, true, 0.0f, 1.0f / static_cast<float>(hz[k])});
            half[k] = r.Shift(0.0f);
        }
        const float apart = std::max(legik::Len(half[0] - half[1]), legik::Len(half[2] - half[1])) * 100.0f;
        Check(half[1].z > 0.003f && half[1].z < 0.95f * w1.z && apart < 0.1f, F("%s: the same way at 30, 60 and 144 frames per second (%.3f cm apart after a second: %.2f of %.2f cm up)", t, apart, half[1].z * 100.0f, w1.z * 100.0f));

        // the last steps of a stop: the feet are down together for a tenth of a second at a time, then for good
        sl::Stage q;
        float early = 0.0f;
        int first2 = -1;
        for (int i = 0; i < 180; ++i)
        {
            const bool down = i >= 60 || i % 12 < 6;
            update(q, {true, down, true, 0.0f, 1.0f / 60.0f});
            if (i < 60)
                early = std::max(early, legik::Len(q.Shift(0.0f)));
            else if (first2 < 0 && q.Active())
                first2 = i - 60;
        }
        Check(early == 0.0f && first2 >= 10 && first2 <= 15 && q.Shift(0.0f).z > 0.8f * w1.z, F("%s: no lift while a stop still steps, it starts %.2f s after both feet are down", t, static_cast<float>(first2 + 1) / 60.0f));

        const math::Vec3 w0 = n.Shift(0.0f);
        float drift = 0.0f, own = 0.0f;
        for (int i = 1; i <= 60; ++i)
        {
            const float yaw = 3.0f * static_cast<float>(i) / 60.0f; // 3 rad in a second, a foot up: the goal is held
            update(n, {true, false, true, yaw, 1.0f / 60.0f});
            const math::Vec3 m = aF.Legs(aF.raised).pelvis.p - aF.Legs(pose).pelvis.p; // the character's axes
            math::Vec3 w = m;
            math::Rot2(yaw, m.x, m.y, w.x, w.y);
            drift = std::max(drift, legik::Len(w * (1.0f / std::max(n.Share(), 1e-3f)) - w0));
            own = std::max(own, std::sqrt((m.x - w0.x) * (m.x - w0.x) + (m.y - w0.y) * (m.y - w0.y)));
        }
        const float level = std::sqrt(w0.x * w0.x + w0.y * w0.y);
        Check(drift < 3e-5f && own > 0.5f * level, F("%s: under a turning character with a foot up the offset keeps its world place (%.4f cm; %.2f cm in the character's axes)", t, drift * 100.0f, own * 100.0f));
    }
    // a foot up: on level ground the offset stays, over uneven ground it goes and comes back when the foot is down
    {
        const auto step = [&](float aGround, float& aThird, float& aAfter) {
            sl::Stage s;
            sl::Input in{true, true, true, 0.0f, 1.0f / 60.0f};
            for (int i = 0; i < 240; ++i)
                update(s, in);
            const float full = legik::Len(s.Shift(0.0f));
            in.ground = aGround;
            for (int i = 0; i < 20; ++i)
                in.planted = false, update(s, in);
            aThird = legik::Len(s.Shift(0.0f)) / full;
            for (int i = 0; i < 240; ++i)
                in.planted = true, update(s, in);
            aAfter = legik::Len(s.Shift(0.0f)) / full;
        };
        float level[2], slope[2];
        step(0.0f, level[0], level[1]), step(-0.06f, slope[0], slope[1]);
        Check(level[0] > 0.99f && level[1] > 0.99f && slope[0] < 0.12f && slope[1] > 0.95f, F("%s: a foot up for a third of a second leaves %.0f %% of the offset on level ground and %.0f %% over 6 cm; both feet down again %.0f and %.0f %%", t,
                                                                                               level[0] * 100.0f, slope[0] * 100.0f, level[1] * 100.0f, slope[1] * 100.0f));
    }
    // a leg that was nearly straight for a few frames takes a part of the raise; it comes back over time, not in one frame
    {
        sl::Stage s;
        sl::Input in{true, true, true, 0.0f, 1.0f / 60.0f};
        for (int i = 0; i < 240; ++i)
            update(s, in);
        const float full = s.Shift(0.0f).z;
        std::vector<BoneTransform> high(pose.size());
        const bool ok = sl::Raise(aF.rig, aF.Legs(pose), pose.data(), b.n, s.Shift(0.0f) * 0.8f, high.data());
        for (int i = 0; i < 10; ++i) // a foot up: the goal is held
            in.planted = false, s.Update(aF.rig, high.data(), b.n, in, aF.raised.data());
        const float low = s.Shift(0.0f).z;
        float back[60];
        for (int i = 0; i < 60; ++i)
            update(s, in), back[i] = (s.Shift(0.0f).z - low) / (full - low);
        Check(ok && low < 0.6f * full && back[0] < 0.12f && back[14] > 0.5f && back[14] < 0.75f && back[59] > 0.95f,
              F("%s: the limit of a leg takes the raise down to %.2f of %.2f cm; of that %.0f %% are back after one frame, %.0f %% after a quarter of a second, %.0f %% after a second", t, low * 100.0f,
                full * 100.0f, back[0] * 100.0f, back[14] * 100.0f, back[59] * 100.0f));
    }
    // the bend taken from the knees is handed on, and the ground feet stage folds a leg as far as it did without the raise
    {
        sl::Stage s;
        for (int i = 0; i < 240; ++i)
            update(s, {true, true, true, 0.0f, 1.0f / 60.0f});
        const Chain a = aF.Legs(pose), r = aF.Legs(aF.raised);
        float bend = 0.0f, reach = 0.0f, without = 0.0f;
        const auto limit = [&](const Chain& c, int k, float aStraightened) {
            groundfeet::LegFrame l;
            l.ga = c.hip[k], l.gb = c.knee[k], l.gc = c.ankle[k];
            l.thigh = legik::Len(l.gb.p - l.ga.p), l.shin = legik::Len(l.gc.p - l.gb.p);
            return groundfeet::MinReach(groundfeet::Config{}, l, aStraightened);
        };
        for (int k = 0; k < 2; ++k)
        {
            bend = std::max(bend, std::fabs(Bend(a, k) - Bend(r, k) - s.Straightened(k)));
            reach = std::max(reach, std::fabs(limit(r, k, s.Straightened(k)) - limit(a, k, 0.0f)) * 100.0f);
            without = std::max(without, (limit(r, k, 0.0f) - limit(a, k, 0.0f)) * 100.0f);
        }
        const bool taken = s.Straightened(0) > 5.0f && s.Straightened(1) > 5.0f;
        s.Reset();
        Check(taken && bend < 0.1f && reach < 0.05f && without > 1.0f && s.Straightened(0) == 0.0f, F("%s: the bend taken from the knees is handed on (%.2f deg apart); shortest leg of the ground feet stage %.3f cm apart, %.1f without it", t, bend, reach, without));
    }
    // one update costs little beside the 250 us of a feed
    {
        sl::Stage s;
        const sl::Input in{true, true, true, 0.0f, 1.0f / 60.0f};
        float best = 1e9f;
        for (int k = 0; k < 20; ++k)
        {
            const auto t0 = std::chrono::steady_clock::now();
            for (int i = 0; i < 500; ++i)
                update(s, in);
            best = std::min(best, std::chrono::duration<float, std::micro>(std::chrono::steady_clock::now() - t0).count() / 500.0f);
        }
        Check(best < 25.0f, F("%s: one update takes %.2f us", t, best));
    }
}

void ClipRuns(Fixture& aF)
{
    Body& b = *aF.b;
    const char* t = b.tag.c_str();
    const int idle = b.Clip(kIdle);
    Watch turn, aimed, rest, start, stop;
    int turns = 0, breaks = 0, starts = 0, stops = 0;
    float third = 0.0f, late = 0.0f;
    const auto most = [](Watch& a, const Watch& w, const std::string& aName) {
        if (w.up > a.up)
            a.at = aName;
        a.up = std::max(a.up, w.up), a.level = std::max(a.level, w.level), a.ankle = std::max(a.ankle, w.ankle), a.foot = std::max(a.foot, w.foot);
        a.report = std::max(a.report, w.report), a.least = std::min(a.least, w.least), a.lift = std::max(a.lift, w.lift);
    };
    for (uint32_t c = 0; c < b.db->NumClips(); ++c)
    {
        const std::string n(b.db->ClipName(c));
        const int len = static_cast<int>(static_cast<float>(b.db->Clip(c).numFrames) / b.db->Header().fps * 60.0f);
        if (n.find("Crouch") != n.npos || n.find("Jump") != n.npos || n.rfind("M_", 0) != 0)
            continue;
        const uint8_t cls = steer::ClassifyClip(n);
        if (cls == steer::kClassTurnInPlace)
        {
            ++turns;
            most(turn, Run(aF, State{}, {{idle, 0.3f, 60}, {static_cast<int>(c), 0.0f, len, true, false, true}, {idle, 0.3f, 60}}, 60.0f).w, n);
            for (const State& s : {State{O::Pistol1H, false, false, true, true, kIdle, "Pistol1H Aim"}, State{O::Pistol2H, false, false, true, true, kIdle, "Pistol2H Aim"}, State{O::Rifle, false, false, true, true, kIdle, "Rifle Aim"}})
                for (const int hz : {30, 60, 144})
                    most(aimed, Run(aF, s, {{idle, 0.3f, hz}, {static_cast<int>(c), 0.0f, len * hz / 60, true, false, true}, {idle, 0.3f, hz}}, static_cast<float>(hz)).w, F("%s, %s, %d fps", n.c_str(), s.name, hz));
        }
        else if (n.find("_Idle_Break") != n.npos)
        {
            ++breaks;
            most(rest, Run(aF, State{}, {{idle, 0.3f, 60}, {static_cast<int>(c), 0.0f, len, true, false}, {idle, 0.3f, 60}}, 60.0f).w, n);
        }
        else if (cls == steer::kClassStart || cls == steer::kClassStartSprint)
        {
            ++starts;
            const Course r = Run(aF, State{}, {{idle, 0.3f, 60}, {static_cast<int>(c), 0.0f, 75, false, false}}, 60.0f);
            most(start, r.w, n);
            const float full = legik::Len(r.shift[59]);
            third = std::max(third, legik::Len(r.shift[79]) / full);
            late = std::max(late, legik::Len(r.shift.back()));
        }
        else if (cls == steer::kClassStop)
        {
            ++stops; // the capsule rests 0.3 s after the stop began
            const bool walk = n.find("Walk") != n.npos;
            most(stop, Run(aF, State{}, {{b.Clip(walk ? kWalk : kRun), 0.3f, 20, false}, {static_cast<int>(c), 0.0f, 18, false, false}, {static_cast<int>(c), 0.3f, std::max(len - 18, 1), true, false}, {idle, 0.3f, 60}}, 60.0f).w, n);
        }
    }
    const auto print = [&](const char* aWhat, int aN, const Watch& w) {
        std::printf("[clips %s] %2d %-12s added to the hips at most %.3f m/s up-down (%s), %.3f level; least knee %.1f deg, ankles %.4f cm, feet %.3f deg, lift up to %.2f cm\n", t, aN, aWhat, w.up,
                    w.at.c_str(), w.level, w.least, w.ankle, w.foot, w.lift * 100.0f);
    };
    print("turns", turns, turn), print("turns, aimed", turns * 9, aimed), print("idle breaks", breaks, rest), print("starts", starts, start), print("stops", stops, stop);
    std::printf("[clips %s] starts: at most %.0f %% of the offset left after a third of a second, %.4f cm at the end\n", t, third * 100.0f, late * 100.0f);
    Check(turns >= 8 && turn.up <= 0.2f, F("%s: %d turns in place, the hips do not hop (at most %.3f m/s added)", t, turns, turn.up));
    Check(aimed.up <= 0.2f, F("%s: %d aimed turns in place, one-hand and two-hand pistol and rifle at 30, 60 and 144 frames per second (at most %.3f m/s added, %s)", t, turns * 9, aimed.up, aimed.at.c_str()));
    Check(breaks >= 5 && rest.up <= 0.2f, F("%s: %d idle breaks, at most %.3f m/s added", t, breaks, rest.up));
    Check(starts >= 10 && stops >= 10 && start.up <= 0.3f && stop.up <= 0.2f, F("%s: %d starts add at most %.3f m/s, %d stops %.3f", t, starts, start.up, stops, stop.up));
    Check(third < 0.12f && late < 1e-6f, F("%s: starts, %.0f %% of the offset left after a third of a second, none at the end", t, third * 100.0f));
    for (const Watch* w : {&turn, &aimed, &rest, &start, &stop})
        Check(w->least >= sl::Config{}.kneeFloorDeg - 0.1f && w->ankle < 0.01f && w->foot < 0.1f && w->report < 0.001f, F("%s: no leg stretched beyond %.0f deg (%.1f), the feet stay (%.4f cm, %.3f deg)", t, sl::Config{}.kneeFloorDeg,
                                                                                             w->least, w->ankle, w->foot));
}

// The ground feet stage on the standing pose of the woman and the man, with and without the raise before it.
void SlopeChecks(Fixture& aF)
{
    Body& b = *aF.b;
    const char* t = b.tag.c_str();
    Pose3 mesh;
    motionpose::FrameInfo info;
    Settle(b, State{}, true, mesh, info);
    const std::vector<BoneTransform> stand = b.out;
    using Ground = std::function<float(float, float)>;
    struct Case
    {
        const char* name;
        Ground h;
    };
    const Chain feet = aF.Legs(b.out);
    const float edge = 0.5f * (feet.ankle[0].p.y + feet.ankle[1].p.y); // between the two feet
    const auto slope = [](float aDeg, bool aSide) { const float k = std::tan(aDeg / kDeg); return [k, aSide](float x, float y) { return k * (aSide ? x : y); }; };
    std::vector<Case> cases = {{"slope 10 up", slope(10, false)}, {"slope 20 up", slope(20, false)}, {"slope 10 down", slope(-10, false)}, {"slope 20 down", slope(-20, false)},
                          {"slope 20 to the side", slope(20, true)}, {"step 17 cm up", [edge](float, float y) { return y > edge ? 0.17f : 0.0f; }},
                          {"step 17 cm down", [edge](float, float y) { return y > edge ? -0.17f : 0.0f; }}};
    std::vector<std::string> names;
    names.reserve(16);
    for (int cm = 8; cm <= 22; cm += 2)
        for (const int up : {1, -1})
        {
            names.push_back(F("step %d cm %s", cm, up > 0 ? "up" : "down"));
            cases.push_back({names.back().c_str(), [edge, h = 0.01f * static_cast<float>(up * cm)](float, float y) { return y > edge ? h : 0.0f; }});
        }
    for (const Case& c : cases)
    {
        float miss[2] = {}, drop[2] = {}, knee[2][2] = {}, lift = 0.0f;
        for (int on = 0; on < 2; ++on)
        {
            groundfeet::Stage g;
            groundfeet::Plan plan;
            sl::Stage stage;
            std::vector<BoneTransform> placed;
            groundfeet::ApplyResult r;
            bool ok = true;
            for (int i = 0; i < 300; ++i)
            {
                std::vector<BoneTransform> pose = stand;
                if (on)
                {
                    sl::Input in{true, true, true, 0.0f, 1.0f / 60.0f};
                    in.ground = (plan.foot[1].h - plan.foot[0].h) * std::min(plan.foot[0].w, plan.foot[1].w); // as the host has it from the last update
                    aF.raised.resize(pose.size());
                    if (stage.Update(aF.rig, stand.data(), b.n, in, aF.raised.data()))
                        pose = aF.raised;
                    lift = stage.Shift(0.0f).z;
                }
                groundfeet::PoseFrame f;
                ok = groundfeet::Gather(aF.rig, reinterpret_cast<const float*>(pose.data()), b.n, f) && ok;
                groundfeet::Samples s;
                s.capZ = c.h(0.0f, 0.0f);
                s.ticks = 1 + i;
                for (int k = 0; k < 2; ++k)
                {
                    const auto at = [&](math::Vec3 p) {
                        const float e = 0.001f, gx = (c.h(p.x + e, p.y) - c.h(p.x - e, p.y)) / (2 * e), gy = (c.h(p.x, p.y + e) - c.h(p.x, p.y - e)) / (2 * e);
                        const math::Vec3 n = legik::Norm(math::Vec3{-gx, -gy, 1.0f});
                        return groundfeet::FootSample{1u, p.x, p.y, c.h(p.x, p.y), n.x, n.y, n.z};
                    };
                    s.foot[k] = at(f.leg[k].ball);
                    s.heel[k] = at(f.leg[k].heel);
                }
                const float drawn[3] = {0.0f, 0.0f, s.capZ};
                plan = g.Step(1.0f / 60.0f, &s, true, false, drawn, true, 0.0f, aF.rig, reinterpret_cast<const float*>(pose.data()), b.n);
                placed = pose;
                r = groundfeet::Apply(groundfeet::Config{}, aF.rig, reinterpret_cast<float*>(placed.data()), b.n, plan, 0.0f);
            }
            Check(ok && r.applied, F("%s %s: fixture, the ground feet act", t, c.name));
            const Chain p = aF.Legs(placed);
            miss[on] = r.ankleError * 100.0f, drop[on] = plan.pelvis * 100.0f, knee[on][0] = Bend(p, 0), knee[on][1] = Bend(p, 1);
        }
        std::printf("[ground %s %-20s] pelvis %.1f -> %.1f cm, knees %.0f / %.0f -> %.0f / %.0f, lifted %.1f cm, a foot off its goal by %.3f -> %.3f cm\n", t, c.name, drop[0], drop[1], knee[0][0], knee[0][1],
                    knee[1][0], knee[1][1], lift * 100.0f, miss[0], miss[1]);
        Check(miss[1] <= std::max(miss[0], 0.2f), F("%s %s: the feet reach the ground as before (%.3f -> %.3f cm)", t, c.name, miss[0], miss[1]));
    }
}
} // namespace

int main(int argc, char** argv)
{
    if (argc < 7)
    {
        std::printf("usage: %s woman.utppmm woman.utppov woman_style.txt man.utppmm man.utppov man_style.txt\n", argv[0]);
        return 2;
    }
    for (int k = 0; k < 2; ++k)
    {
        Body b;
        b.man = k == 1;
        b.tag = b.man ? "man" : "woman";
        if (!b.Load(argv[1 + k * 3], argv[2 + k * 3], argv[3 + k * 3]))
            continue;
        Fixture f;
        f.b = &b;
        const bool rig = f.rig.Init(*b.db);
        Check(rig, b.tag + ": leg chains of the database");
        if (!rig)
            continue;
        StandChecks(f);
        RestChecks(f);
        ClipRuns(f);
        SlopeChecks(f);
    }
    std::printf("standing legs: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}

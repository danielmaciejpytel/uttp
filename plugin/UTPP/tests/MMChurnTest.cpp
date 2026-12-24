// Selection churn guard regression (2026-11-11): clip changes per second of the REAL v1 MMDriver + MotionDriver (no RED4ext / game) on slices of the
// 31-column game feed dump of the 2026-11-11 10:29 harness run (Female V), the windows of Source\tools\gametest that failed
// motion_transitions_per_s <= 3.0 (thresholds.json, unchanged): slalom 3.875, flick_180_run / flick 4.0, flick_180_sprint / accel 3.334,
// sprint_dash / dash_left, dash_right, dash_back 4.0; sprint_dash / sprint_again (8 in the game, 9 = exactly 3.0 per second
// after the first guards) is pinned with margin.
// Usage: utpp_mm_loco_churn_test <data dir> <v1 database.utppmm> <slice dir (tests\data)>
// The slices keep the original feed time; each starts a few seconds before its window so the driver warms up. The full-feed replay
// (utpp_motion_driver_decisiondump --full-feed) reproduces the counts of the game report for these windows; the slices reproduce the full-feed
// counts for the windows of the first guards (checked when those budgets were set; the start upshift guard shifted dash_left to 4 here against 5
// in the full-feed replay, its budget stays 5), so a window count here is the number the harness would report within one change. The authoritative
// table of all 63 windows is the full-feed replay (Build\work\mm-churn-20261111\report.txt).
// Checks: A every window stays within its budget = the count with the guards (slalom 16 since the loop dwell override 0.2, 14 with 0.3; flick 7, flick_180_sprint / accel 4, dash_left 5,
//   dash_right 4, dash_back 4, sprint_again 8); the counts without the guards are 31 / 10 / 5 / 9 / 8 / 5 / 9 (a bound of 3.0 per second is 24 / 7 / 4 /
//   6 / 6 / 6 / 9 changes). flick_180_sprint / accel (the gait edges Walk -> Run -> Sprint of a full-stick start with a 180 deg reversal, the same
//   count as the game report, 5 changes in 1.5 s = 3.33 per second) and sprint_again (the same start chain) are held by the start upshift guard
//   (MatcherConfig::startUpshiftHoldS, startUpshiftRefaceWalkHoldS / RunHoldS): a gait upshift during a young Walk start / reface start clip is not
//   an interrupting edge (counts 4 and 8 with the brief reface hold; 3 and 7 with the 0.35 s one). The windows counted like the harness since the metric
//   fix of gt_log.py (a relabel of the same clip is no change). churn_reface_sprint / churn_reface_whip: slices of the 2026-11-11 16:04 Female dump.
//   C a Walk reface start replaced by another reface start (opposite turn side, Run variant) is replaced <= 0.13 s after its pick (no late swap into the
//   turn: footlock_corr_max_cm 16.1 cm with the 0.35 s hold on reface starts, Male camera_whip_180 / accel 2026-11-11 16:25; 6.7 cm before the hold).
//   D (churn guard 7, MatcherConfig::startRestartDwellS, churn_stalled_start.feed = the Female 2026-11-11 17:37 weapon_aim / walk_armed, aim_walk and
//   weapon_walk / walk_unarmed windows, the stick held against a blocked capsule): no start clip is restarted from its first frame by another start of
//   the same speed class more than once per window (game: Run_Start_F_Lfoot <-> Run_Start_F_Rfoot every 0.217 s at ct 0, 13 changes in 3 s = 4.3 per
//   second; the same with every guard off). churn_sprint_flick_man.feed (Male 17:19, needs the Male bundle): 6 changes (9 without the turn commit).
//   E (gait return hold, adapter::MapToChooser, no data files): a slow rising stick 0.3 -> 0.6 after a short run keeps the Run gait for 0.3 s from the last
//   real Run frame, once, without flicker (RunGaitReturnHold; mutation 27 removes the hold: "keeps Run" fails too).
//   B an ordinary release at speed still picks its Stop clip on the release frame (no stick latency): none of the guards may delay a stick edge
//   (the start upshift guard only defers the swap of a young start clip to the faster gait's start; the first start of a press and every release / stop are not held).
//   F (gait return hold, no data files): the hold of check E driven by time with uneven frame times (1/43, 1/60, 1/120 s in turn) lasts as long and
//   changes the gait as often as at a fixed 60 feeds per second (the stick's rise is a rate per second, MapConfig::gaitReturnRiseRate).
//   G (turn commit, MatcherConfig::turnCommit; the flick windows): the turn clip picked on the reversal plays until its authored root turn is done
//   (without the commit the Male sprint flick dropped Run_Turn_L_180 at clip time 0.80 for Run_Loop_B, then a loop / reface chain followed).
//   H (turn commit and release, churn_turn_release.feed = Female keyboard-like strafe taps): the keys released while a committed turn clip
//   plays end the commit at once and the Stop clip is picked on the release frame, as in check B.
//   K (heading catch-up, MatcherConfig::headingCatchUpS; churn_kbd_*.feed = Female 2026-11-14 03:53, full-deflection direction keys): after each
//   heading step (the wanted direction turns >= 35 deg between two feeds) at most two clip changes until the next step for a 45 / 90 deg
//   change and at most one per flip of the left / right taps (0.35 s apart); the windows also keep 3.0 changes per second. A start from rest
//   toward a direction away from the facing counts as a step once its start clip plays, crouched too (churn_crouch_reface_man.feed, Male
//   2026-11-13 09:24: the crouched reface start used to be followed by Loop_B, BR, RR, FR and F).
//   churn_kbd_strafe_taps.feed / churn_kbd_strafe_taps_man.feed (Female 2026-11-14 06:48, Male 06:59; game 9 and 10 changes in 2.8 s): left / right taps
//   0.35 s apart at a run keep one turn clip per tap (8 changes, check K at most one per tap); the finished turn used to hand to a loop one to seven
//   feeds before the next tap (MatcherConfig::turnCommitTailS). churn_flick_run_kbd.feed (Female 06:48 flick, game 8 changes in 2.5 s): 5 changes,
//   6 without MatcherConfig::downshiftDeferS (Run_to_Walk shown for one feed before the Stop of the release), 5 when a new press during the
//   stop does not take the side of the reface start it picks (refacestart::Episode pending press; R_180 used to swap to L_180 at clip time 0.30).
//   The replayed body yaw is the recorded one, so the later L_180 after Walk_to_Run stays in this replay; in game the body turns the picked side.
//   churn_aim_strafe_taps_handgun.feed / churn_aim_strafe_taps_rifle.feed (Female 2026-11-24 18:02, weapon aim_moves / aim_strafe_taps;
//   also run with the Male body): left / right taps 0.35 s apart while aiming at the jog gait; the game counted 15 and 19 changes in 2.8 s
//   (each tap reversal met the 0.5 s aim pivot gate of the previous pivot: a one-feed loop, then the pivot). Budget 10 = 3.75 per second
//   (8 / 8 / 8 / 8 with MapConfig::aimPivotRegateDeg, MatcherConfig::strafePivotTailS and strafePivotTravelEntry; 9 / 10 / 10 / 10 without the travel entry). The slices
//   set the aim jog answer on every feed (Slice::aimJog, an approximation of the per-feed query of the game script); with the vanilla aim
//   walk instead the walk pivots hand to a loop before the next tap (13 - 14 changes).
//   N (MatcherConfig::strafePivotTravelEntry / strafePivotBlendS; the four aimed strafe tap windows): no strafe pivot is picked in its
//   braking phase (up to 0.4 s before its authored travel reversal, the root still running the old way against the reversed capsule), and the
//   longest world path of an animated toe while its pick holds that foot's contact stays below 40 cm (Male rifle 60 cm). The picks used to
//   enter 0.2 s before the reversal and the 0.5 s fade kept the outgoing clip dragging the planted foot: 62 / 65 / 62 / 126 cm with the
//   ordinary fade (mutation 51), 29 / 29 / 28 / 54 cm with the 0.1 s fade.
//   L (FootLockConfig::maxSlipOffset): the replay foot lock correction stays below 15.0 cm (the in-game limit) in the keyboard strafe taps (both
//   bodies), the unarmed walk start, the Male sprint flick and the footlock_*.feed windows (run starts from standing, a start over a capsule that
//   does not move, a walk-to-run transition: 15.2 - 17.7 cm without the bound; the soft slip lagged a toe running away at 3 - 8 m/s while the lock
//   point already slid at about 90 % of its speed).
//   M (swept heading step, MapConfig::headingSweepS, and the dip hold, MatcherConfig::headingDipHoldS; churn_dash_sweep_*.feed): a stick swung
//   90 deg at a run within 0.11 s is one heading step (>= 35 deg within 0.1 s) and its dip into the Walk band keeps the Run gait for the
//   search: one turn clip instead of Walk pivot -> Run pattern -> loop -> start -> loop (dash_left 7 -> 3, dash_back 6 -> 4; from the swing
//   to the dodge impulse 5 -> 1 and 3 -> 2). With the dodge clips loaded the replay shows a clip from the impulse for 0.38 s (left) and
//   0.62 s (back); the changes inside that span are not on screen. The first 10 % of the turn is reached as early as before.
//   UTPP_CHURN_TRACE=1 prints each window's clip changes, the replay foot lock peak between them and the reaction to each heading step;
//   UTPP_CHURN_TRACE=2 also prints every frame around each window's foot lock peak (capsule velocity, lock state, weight and correction per foot).
//   UTPP_CHURN_TRACE=3 prints the trace of 1 and the selection state of every frame of each window (gait, pivot / start flags, interrupt,
//   jump, costs, drawn yaw).
// Mutations (UTPP_MUTATION_JUMPPICK, run-time, src/MutationSelect.hpp): 24 no loop dwell, 25 no young event clip bias, 26 no dodge hold,
// 27 no gait return hold, 28 no start upshift hold, 29 reface starts held 0.35 s (check C), 30 no start restart / stalled dwell
// (check D), 31 the gait return hold's rise test per feed instead of per second (check F), 32 no turn commit (check G and the flick budgets),
// 33 no heading catch-up (check K), 36 no strafe pivot commit (MatcherConfig::strafePivotTailS; the aimed strafe taps windows 11 - 15 > 10),
// 50 no strafe pivot travel entry (check N: picks in the braking phase), 51 the ordinary fade into a committed strafe pivot (check N: Male
// rifle 126 > 60 cm),
// 34 no turn commit tail (the strafe tap windows; not registered), 37 no downshift defer (not registered),
// 38 no swept heading step (check M; not registered), 39 no dip hold (sprint_dash dash_back 4 > 3; not registered), 44 no blocked
// capsule idle (flick_180_sprint cruise (Male, wall) 10 > 6), 45 no loop dwell against a shuffle of the same database (sprint_dash
// dash_right (loop vs shuffle, no dodge facing hold) 7 > 5), 46 no dodge facing hold (MatcherConfig::dodgeFacingHoldS) and 47 no heading catch-up after it
// (Male sprint_dash dash_right 10 and 7 > 6), 48 no reface swap dwell (MatcherConfig::refaceSwapDwellS; flick_180_sprint accel (second run)
// 5 > 4; not registered).
// Each must fail its check
// (tests/motiondriverinteg.cmake).
#define UTPP_DECISIONDUMP_NO_MAIN
#include "MotionDriverDecisionDump.cpp"
namespace utpp::motiondriver
{
void TestSetMapSpeedConverter(int32_t aBits, float aFriction, float aMaxTurnDeg); // MapConfig::speedConverter (-1 = the default)
void TestSetDodgeFacingHold(float aS); // MatcherConfig::dodgeFacingHoldS of the running matcher (0 = off, < 0 = the production value)
}

namespace
{
struct Window
{
    const char* name;
    float t0, t1; // feed time (s), as written in the slice
    int budget;   // clip / database changes allowed in [t0, t1)
    bool reface = false; // check C applies: the Walk reface start swaps of this window
    bool restarts = false; // check D applies: no start clip restarted from its first frame over and over
    bool turnHeld = false; // check G applies: a turn clip picked on the reversal plays through its authored root turn
    int edgeMax = -1;      // check K applies: at most this many clip changes after each digital heading step (-1 = not checked)
    float footPeakCm = -1.0f; // check L applies: the replay foot lock correction stays below this in [t0, t1) (cm, -1 = not checked)
    float plantSlideCm = -1.0f; // check N applies: the longest planted toe world path stays below this in [t0, t1) (cm, -1 = not checked)
    bool strafeEntry = false;   // check N applies: no strafe pivot is picked in the braking phase before its travel reversal
};

// check N (MatcherConfig::strafePivotTravelEntry / strafePivotBlendS): the clip time of the authored travel reversal of a pivot clip with less than
// 45 deg of root yaw (the strafe pivots), computed here from the database the way the matcher does: the first frame from which the root
// step, in the clip's first frame, runs along the clip's final travel direction (mean of its last five steps) for three frames. -1 = none.
float TravelReversalS(const mm::motion::MotionDatabase& aDb, uint32_t aClip)
{
    const auto& cl = aDb.Clip(aClip);
    if (!mm::steer::IsPivot(mm::steer::ClassifyClip(aDb.ClipName(aClip))) || cl.numFrames < 8)
        return -1.0f;
    std::vector<double> ax(cl.numFrames), ay(cl.numFrames);
    double yaw = 0.0;
    for (uint32_t f = 0; f < cl.numFrames; ++f)
    {
        const auto& r = aDb.Root(cl.firstFrame + f);
        ax[f] = std::cos(yaw) * r.dx - std::sin(yaw) * r.dy;
        ay[f] = std::sin(yaw) * r.dx + std::cos(yaw) * r.dy;
        yaw += r.dyaw;
    }
    if (!(std::fabs(yaw) < 3.14159265358979 / 4.0))
        return -1.0f;
    double fx = 0.0, fy = 0.0;
    for (uint32_t f = cl.numFrames - 5; f < cl.numFrames; ++f)
        fx += ax[f], fy += ay[f];
    const auto along = [&](uint32_t f) { return ax[f] * fx + ay[f] * fy; };
    for (uint32_t f = 1; f + 3 <= cl.numFrames; ++f)
        if (along(f - 1) <= 0.0 && along(f) > 0.0 && along(f + 1) > 0.0 && along(f + 2) > 0.0)
            return static_cast<float>(f) / aDb.Header().fps;
    return -1.0f;
}
// strafe pivot picks in [aT0, aT1) and those that start in the braking phase: up to 0.4 s before the reversal and more than one 30 Hz frame plus
// the status resolution before the matcher's entry (the reversal - 0.03 s)
struct StrafeEntries
{
    int picks = 0, early = 0;
    std::string first; // the first early pick: "clip ct (reversal)"
};
StrafeEntries FindStrafeEntries(const mm::motion::MotionDatabase& aDb, const FeedFile& aFeed, const std::vector<FrameOut>& aRun, float aT0, float aT1)
{
    StrafeEntries r;
    int32_t clip = -1;
    for (size_t i = 0; i < aRun.size() && i < aFeed.fr.size(); ++i)
    {
        if (!aRun[i].stepped || aRun[i].clip < 0)
            continue;
        const float t = aFeed.fr[i].t;
        if (aRun[i].clip != clip && t >= aT0 && t < aT1)
        {
            const float rev = TravelReversalS(aDb, static_cast<uint32_t>(aRun[i].clip));
            const float ct = aRun[i].clipTime;
            if (rev > 0.0f && ct < rev + 0.5f)
            {
                ++r.picks;
                if (ct < rev - 0.03f - 1.0f / 30.0f - 0.01f && rev - ct <= 0.4f && !r.early++)
                    r.first = std::string(aDb.ClipName(static_cast<uint32_t>(aRun[i].clip))) + " ct " + std::to_string(ct) + " (reversal " +
                              std::to_string(rev) + ")";
            }
        }
        clip = aRun[i].clip;
    }
    return r;
}
// check N: the longest world path of an animated toe over consecutive frames whose pick holds that foot's contact (>= 0.5; FrameOut::slide of
// the MetricCtx run), in cm, over the frames in [aT0, aT1)
float LongestPlantPathCm(const FeedFile& aFeed, const std::vector<FrameOut>& aRun, float aT0, float aT1)
{
    float best = 0.0f;
    for (int side = 0; side < 2; ++side)
    {
        float path = 0.0f;
        for (size_t i = 0; i < aRun.size() && i < aFeed.fr.size(); ++i)
        {
            const float t = aFeed.fr[i].t;
            if (t < aT0 || t >= aT1 || aRun[i].slide[side] < 0.0f)
            {
                path = 0.0f;
                continue;
            }
            path += aRun[i].slide[side] * 100.0f;
            best = std::fmax(best, path);
        }
    }
    return best;
}

// check G (MatcherConfig::turnCommit): pivot / moving-turn clips (steer::IsPivot / IsMoveTurn) picked in [aT0, aT1) that were replaced before their authored
// root turn was done (more than 1 deg of root yaw left); aPicks = how many such clips were picked
struct TurnDrops
{
    int picks = 0, drops = 0;
    std::string first; // the first early replacement: "clip ct -> clip"
};
float TurnEndS(const mm::motion::MotionDatabase& aDb, uint32_t aClip)
{
    const auto& cl = aDb.Clip(aClip);
    double total = 0.0, done = 0.0;
    for (uint32_t f = 0; f < cl.numFrames; ++f)
        total += std::fabs(aDb.Root(cl.firstFrame + f).dyaw);
    for (uint32_t f = 0; f < cl.numFrames; ++f)
    {
        done += std::fabs(aDb.Root(cl.firstFrame + f).dyaw);
        if (total - done <= 3.14159265358979 / 180.0)
            return static_cast<float>(f) / aDb.Header().fps;
    }
    return 0.0f;
}
TurnDrops FindTurnDrops(const mm::motion::MotionDatabase& aDb, const FeedFile& aFeed, const std::vector<FrameOut>& aRun, float aT0, float aT1)
{
    TurnDrops r;
    int32_t clip = -1;
    float ct = 0.0f, pickT = 0.0f;
    bool turn = false;
    for (size_t i = 0; i < aRun.size() && i < aFeed.fr.size(); ++i)
    {
        if (!aRun[i].stepped || aRun[i].clip < 0)
            continue;
        const float t = aFeed.fr[i].t;
        if (aRun[i].clip != clip)
        {
            // the clip time shown last is one update before the replacement: 0.05 s of tolerance (a 20 Hz update)
            if (turn && pickT >= aT0 && pickT < aT1 && ct + 0.05f < TurnEndS(aDb, static_cast<uint32_t>(clip)))
            {
                if (!r.drops++)
                    r.first = std::string(aDb.ClipName(static_cast<uint32_t>(clip))) + " ct " + std::to_string(ct) + " -> " +
                              std::string(aDb.ClipName(static_cast<uint32_t>(aRun[i].clip)));
            }
            const uint8_t cls = mm::steer::ClassifyClip(aDb.ClipName(static_cast<uint32_t>(aRun[i].clip)));
            turn = mm::steer::IsPivot(cls) || mm::steer::IsMoveTurn(cls);
            pickT = t;
            r.picks += turn && t >= aT0 && t < aT1;
        }
        clip = aRun[i].clip;
        ct = aRun[i].clipTime;
    }
    return r;
}

// check C: a Walk reface start that is replaced by another reface start (the opposite turn side) is replaced by the gait edge, not later: 0.1 s after
// the pick at most (the swap before the start-upshift hold came 50-67 ms after the pick; the 0.35 s hold deferred it to 183 ms, where the foot lock
// corrected 16.1 cm in the Male 2026-11-11 16:25 camera_whip_180 / accel run, 6.7 cm without the hold). The brief reface hold gives ~100 ms.
constexpr float kMaxRefaceSwapS = 0.13f;

struct Slice
{
    const char* file;
    std::vector<Window> windows;
    bool man = false; // Male V bundle (body slot 1)
    bool stickFixed = false; // fixed stick speed model (motiondriver::SetStickSpeedMode 1, the shipped default) for this slice only
    bool converterOff = false; // speed converter off (MapConfig::speedConverter 0) for this slice only
    bool dodgeFacingOff = false; // dodge facing hold off (MatcherConfig::dodgeFacingHoldS 0) for this slice only
    int converterBits = -1; // speed converter bits (MapConfig::speedConverter) for this slice only; -1 = the default
    // the aim jog answers a target (motiondriver::SetAimJogOff(false), the shipped aim jog: utpp.reds UTPPUpdateAimSpeed asks the host after
    // every feed; the recordings of aimed moves ran at the jog gait) for this slice only; otherwise the vanilla aim walk as before
    bool aimJog = false;
};

// the clip / database changes of the frames the v2 driver stepped (what the MOTION trace lines show), counted like gt_log.py _motion_metrics: the same
// clip under another database label whose clip time advanced by the elapsed time (within 0.05 s, MOTION_RELABEL_CT_TOL_S) is no change
int CountChanges(const FeedFile& aFeed, const std::vector<FrameOut>& aRun, float aT0, float aT1)
{
    int n = 0;
    bool have = false;
    int32_t clip = -1, dbi = -1;
    float ct = 0.0f, tPrev = 0.0f;
    for (size_t i = 0; i < aRun.size() && i < aFeed.fr.size(); ++i)
    {
        if (!aRun[i].stepped)
            continue;
        const float t = aFeed.fr[i].t;
        const bool differs = aRun[i].clip != clip || aRun[i].db != dbi;
        const bool relabel = differs && aRun[i].clip == clip && std::fabs((aRun[i].clipTime - ct) - (t - tPrev)) <= 0.05f;
        if (have && t >= aT0 && t < aT1 && differs && !relabel)
            ++n;
        clip = aRun[i].clip;
        dbi = aRun[i].db;
        ct = aRun[i].clipTime;
        tPrev = t;
        have = true;
    }
    return n;
}

// reface start swaps: every replacement of a Walk_Reface_Start clip by another reface start (the opposite turn side, the Run variant, ...) whose pick
// lies in [aT0 - 0.3, aT1); aDelay = seconds between the pick of the replaced clip and the replacement (relabels of the same clip do not count)
struct RefaceSwaps
{
    int count = 0;
    float worstDelayS = 0.0f;
};
RefaceSwaps FindRefaceSwaps(const mm::motion::MotionDatabase& aDb, const FeedFile& aFeed, const std::vector<FrameOut>& aRun, float aT0, float aT1)
{
    RefaceSwaps r;
    int32_t clip = -1;
    float pickT = 0.0f;
    bool have = false;
    for (size_t i = 0; i < aRun.size() && i < aFeed.fr.size(); ++i)
    {
        if (!aRun[i].stepped || aRun[i].clip < 0)
            continue;
        const float t = aFeed.fr[i].t;
        if (have && aRun[i].clip != clip && pickT >= aT0 - 0.3f && pickT < aT1)
        {
            const std::string_view from = aDb.ClipName(static_cast<uint32_t>(clip)), to = aDb.ClipName(static_cast<uint32_t>(aRun[i].clip));
            if (from.find("Walk_Reface_Start_") != std::string_view::npos && to.find("Reface_Start_") != std::string_view::npos)
            {
                ++r.count;
                r.worstDelayS = std::fmax(r.worstDelayS, t - pickT);
            }
        }
        if (!have || aRun[i].clip != clip)
            pickT = t;
        clip = aRun[i].clip;
        have = true;
    }
    return r;
}

// check D: a start clip (Walk / Run / Sprint start, no reface) replaced by another start clip of the same speed class that starts from its first frame (clip time <= 0.05 s): the
// restart of the Female 2026-11-11 17:37 run (Run_Start_F_Lfoot <-> Run_Start_F_Rfoot every 0.217 s at ct 0, the stick held against a blocked capsule)
int CountStartRestarts(const mm::motion::MotionDatabase& aDb, const FeedFile& aFeed, const std::vector<FrameOut>& aRun, float aT0, float aT1)
{
    int n = 0;
    int32_t clip = -1;
    for (size_t i = 0; i < aRun.size() && i < aFeed.fr.size(); ++i)
    {
        if (!aRun[i].stepped || aRun[i].clip < 0)
            continue;
        const float t = aFeed.fr[i].t;
        if (clip >= 0 && aRun[i].clip != clip && t >= aT0 && t < aT1 && aRun[i].clipTime <= 0.05f)
        {
            const std::string_view from = aDb.ClipName(static_cast<uint32_t>(clip)), to = aDb.ClipName(static_cast<uint32_t>(aRun[i].clip));
            const auto isStart = [](std::string_view a) { return a.find("_Start_") != std::string_view::npos && a.find("Reface") == std::string_view::npos; };
            if (isStart(from) && isStart(to) && utpp::mm::steer::SpeedClassOfName(from) == utpp::mm::steer::SpeedClassOfName(to))
                ++n;
        }
        clip = aRun[i].clip;
    }
    return n;
}
constexpr int kMaxStartRestarts = 1;

// check K (MatcherConfig::headingCatchUpS): clip changes after each digital heading step of the window - a feed whose wanted direction (the feed's
// Locomotion target yaw) turned by >= 35 deg from the previous feed - counted until the next step or the key release (target gone)
struct EdgeChanges
{
    int edges = 0, worst = 0;
    float worstT = 0.0f;
};
EdgeChanges ChangesPerHeadingStep(const FeedFile& aFeed, const std::vector<FrameOut>& aRun, float aT0, float aT1)
{
    EdgeChanges r;
    int cur = -1; // changes since the last step (-1 = no step yet)
    float curT = 0.0f;
    const auto close = [&] {
        if (cur > r.worst)
            r.worst = cur, r.worstT = curT;
        cur = -1;
    };
    int32_t clip = -1, dbi = -1;
    float ct = 0.0f, tPrev = 0.0f;
    bool have = false;
    for (size_t i = 1; i < aRun.size() && i < aFeed.fr.size(); ++i)
    {
        const Frame& p = aFeed.fr[i - 1];
        const Frame& f = aFeed.fr[i];
        const float t = f.t;
        if (t >= aT1)
            break;
        if (!f.haveTarget)
            close();
        else if (t >= aT0 && p.haveTarget && std::fabs(std::remainder(f.targetYawDeg - p.targetYawDeg, 360.0f)) >= 35.0f)
        {
            close();
            cur = 0;
            curT = t;
            ++r.edges;
        }
        if (!aRun[i].stepped)
            continue;
        const bool differs = aRun[i].clip != clip || aRun[i].db != dbi;
        const bool relabel = differs && aRun[i].clip == clip && std::fabs((aRun[i].clipTime - ct) - (t - tPrev)) <= 0.05f;
        if (have && differs && !relabel && cur >= 0)
            ++cur;
        clip = aRun[i].clip;
        dbi = aRun[i].db;
        ct = aRun[i].clipTime;
        tPrev = t;
        have = true;
    }
    close();
    return r;
}

// check E (gait return hold, MapConfig::gaitReturnHoldS, no data files): a slow RISING stick (0.3 -> 0.6, below the 0.7 Walk / Run threshold) shortly after a
// short run, the capsule still running, keeps the Run gait for gaitReturnHoldS from the last real Run frame and then returns to Walk ONCE (2 gait
// changes in the ramp: Walk -> Run when the hold starts, Run -> Walk when it expires; 30 before the fix). Before the fix the
// forced gait was stored in st.gait (the next frame saw st.gait == 1 and fell back to Walk) and the forced frame reset the hold clock, so the gait flickered
// 1 / 0 on alternate frames and the hold never expired while the stick kept rising.
constexpr int kGaitHoldDipFrames = 3; // 0.05 s at the dip stick before the ramp
struct GaitHoldRun
{
    int forcedFrames = 0; // ramp frames with gait Run (the hold)
    int flips = 0;        // gait changes in the ramp (1 -> 0, 0 -> 1)
    float lastRunT = 0.0f; // seconds since the ramp start of the last Run frame
    int runsAfterWalk = 0; // Run frames after the first Walk frame of the ramp (the gait must not come back)
};
GaitHoldRun RunGaitReturnHold(float aHoldS)
{
    namespace ad = utpp::mm::adapter;
    const float dt = 1.0f / 60.0f;
    ad::MapConfig mc;
    mc.gaitReturnHoldS = aHoldS;
    ad::MapState ms;
    GaitHoldRun out;
    // 0.5 s full-stick run (3.84 m/s), then the stick dips to 0.3 for 0.1 s (the Walk gait at once, the capsule still runs), then a 0.5 s ramp 0.3 -> 0.6
    // (0.01 per frame) with the capsule at 2.5 m/s, then 0.5 s at 0.6
    const int nRun = 30, nDip = kGaitHoldDipFrames, nRamp = 30, nTail = 30;
    int prevGait = 1;
    bool sawWalk = false;
    for (int i = 0; i < nRun + nDip + nRamp + nTail; ++i)
    {
        float stick = 1.0f, speed = 3.84f;
        if (i >= nRun)
            stick = 0.3f, speed = 3.0f;
        if (i >= nRun + nDip)
            stick = std::fmin(0.6f, 0.3f + 0.01f * static_cast<float>(i - nRun - nDip + 1)), speed = 2.5f;
        const float vel[3] = {0.0f, speed, 0.0f}, mv[2] = {0.0f, stick};
        ad::MotionFeed f = ad::MakeMotionFeed(vel, mv, dt, 0u, 0, ad::AirFeed{}, 0.0f, 0.0f);
        ad::MapContext ctx;
        ctx.rootYawValid = true;
        const utpp::mm::motion::ChooserState cs = ad::MapToChooser(f, mc, ms, ctx);
        if (i < nRun + nDip)
        {
            prevGait = cs.gait;
            continue;
        }
        const float t = static_cast<float>(i - nRun - nDip) * dt;
        if (cs.gait != prevGait)
            ++out.flips;
        sawWalk = sawWalk || cs.gait == 0;
        if (cs.gait >= 1)
        {
            ++out.forcedFrames;
            out.lastRunT = t;
            out.runsAfterWalk += sawWalk ? 1 : 0;
        }
        prevGait = cs.gait;
    }
    return out;
}
// check F (gait return hold under uneven frame times): the same short run, dip and slow rising stick as check E, driven by time instead of by feed
// count. The stick rises at aRampPerS (stick per second) from 0.3 to 0.6; aUneven cycles the feed time through 1/43, 1/60 and 1/120 s (a game that
// does not hold a fixed frame rate), else every feed is 1/60 s. "Rising" is a rate (MapConfig::gaitReturnRiseRate), so the hold must last as long in
// seconds and change the gait as often at any frame time; a fixed rise per feed (mutation 31) drops the hold on every short frame.
GaitHoldRun RunGaitReturnHoldTimed(float aRampPerS, bool aUneven)
{
    namespace ad = utpp::mm::adapter;
    ad::MapConfig mc;
    ad::MapState ms;
    GaitHoldRun out;
    const float dts[3] = {1.0f / 43.0f, 1.0f / 60.0f, 1.0f / 120.0f};
    const float tRun = 0.5f, tDip = 0.05f, tRamp = 0.3f / aRampPerS, tTail = 0.5f;
    float t = 0.0f;
    int prevGait = 1, k = 0;
    bool sawWalk = false;
    while (t < tRun + tDip + tRamp + tTail)
    {
        const float dt = aUneven ? dts[k++ % 3] : 1.0f / 60.0f;
        t += dt;
        float stick = 1.0f, speed = 3.84f;
        if (t > tRun)
            stick = 0.3f, speed = 3.0f;
        if (t > tRun + tDip)
            stick = std::fmin(0.6f, 0.3f + aRampPerS * (t - tRun - tDip)), speed = 2.5f;
        const float vel[3] = {0.0f, speed, 0.0f}, mv[2] = {0.0f, stick};
        ad::MotionFeed f = ad::MakeMotionFeed(vel, mv, dt, 0u, 0, ad::AirFeed{}, 0.0f, 0.0f);
        ad::MapContext ctx;
        ctx.rootYawValid = true;
        const utpp::mm::motion::ChooserState cs = ad::MapToChooser(f, mc, ms, ctx);
        if (t <= tRun + tDip)
        {
            prevGait = cs.gait;
            continue;
        }
        if (cs.gait != prevGait)
            ++out.flips;
        // the first ramp feed may still be Walk (its rise since the dip is below the rate threshold): count Walk only once the hold has begun
        sawWalk = sawWalk || (cs.gait == 0 && out.forcedFrames > 0);
        if (cs.gait >= 1)
        {
            ++out.forcedFrames;
            out.lastRunT = t - tRun - tDip;
            out.runsAfterWalk += sawWalk ? 1 : 0;
        }
        prevGait = cs.gait;
    }
    return out;
}
} // namespace

#include "LegacyDllDefaults.hpp" // earlier DLL startup values for the scenarios below
int main(int argc, char** argv)
{
    DriverOptionBaseline();
    utpp::testdefaults::LegacyDriverDefaults(); // scenarios below were tuned with the earlier DLL startup values
    utpp::testdefaults::LegacyHostDefaults();
    if (argc < 4)
    {
        std::printf("usage: utpp_mm_loco_churn_test <data dir> <v1 database> <slice dir>\n");
        return 2;
    }
    const std::string data = argv[1], sliceDir = argv[3];
    // E: the gait return hold on a slow rising stick after a short run (no data files)
    {
        const GaitHoldRun e = RunGaitReturnHold(0.3f);
        char ed[200];
        std::snprintf(ed, sizeof(ed), "%d Run frames in the ramp, %d gait changes, last Run frame %.3f s after the ramp start, %d Run frames after the first Walk frame",
                      e.forcedFrames, e.flips, static_cast<double>(e.lastRunT), e.runsAfterWalk);
        Check(e.forcedFrames >= 3, "gait return hold keeps Run on the slow rising stick after a short run", ed);
        Check(e.flips <= 2 && e.runsAfterWalk == 0,"gait return hold does not flicker the gait on a slow rising stick", ed);
        Check(e.lastRunT <= 0.3f - static_cast<float>(kGaitHoldDipFrames) / 60.0f + 0.02f, "gait return hold expires 0.3 s after the last real Run frame", ed);
        const GaitHoldRun off = RunGaitReturnHold(0.0f);
        Check(off.forcedFrames == 0, "gait return hold off (knob 0) = the gait of the stick", std::to_string(off.forcedFrames) + " Run frames");
    }
    // F: the gait return hold under uneven frame times (1/43, 1/60, 1/120 s in turn) lasts as long and changes the gait as often as at a fixed 60 per second
    {
        const float ramp = 0.36f; // stick per second: above the 0.3 per second rise rate, 0.003 per feed at 120 per second
        const GaitHoldRun fixed = RunGaitReturnHoldTimed(ramp, false), uneven = RunGaitReturnHoldTimed(ramp, true);
        char fd[240];
        std::snprintf(fd, sizeof(fd), "fixed 60/s: %d gait changes, last Run %.3f s; uneven: %d gait changes, last Run %.3f s, %d Run frames after the first Walk frame",
                      fixed.flips, static_cast<double>(fixed.lastRunT), uneven.flips, static_cast<double>(uneven.lastRunT), uneven.runsAfterWalk);
        Check(fixed.forcedFrames >= 3 && uneven.forcedFrames >= 3, "gait return hold holds under fixed and uneven frame times", fd);
        Check(uneven.flips <= 2 && uneven.runsAfterWalk == 0, "gait return hold does not flicker under uneven frame times", fd);
        Check(std::fabs(uneven.lastRunT - fixed.lastRunT) <= 1.0f / 43.0f + 1e-3f, "gait return hold lasts as long under uneven frame times", fd);
    }
    g_baseDb.assign(argv[2], argv[2] + std::strlen(argv[2]));
    g_fullFeed = true;
    const motiondriver::Paths pw = DataPaths(data, "woman");
    Rig rig;
    std::unique_ptr<mm::motion::MotionDatabase> db;
    if (!RigFromDb(pw.files.db, rig, &db))
    {
        std::printf("FAIL v2 rig of %s\n", pw.files.db.c_str());
        return 3;
    }
    motiondriver::SetPathsOverride(0, pw);
    const motiondriver::Paths pm = DataPaths(data, "man");
    Rig rigM;
    std::unique_ptr<mm::motion::MotionDatabase> dbM;
    if (!RigFromDb(pm.files.db, rigM, &dbM))
    {
        std::printf("FAIL v2 rig of %s\n", pm.files.db.c_str());
        return 3;
    }
    motiondriver::SetPathsOverride(1, pm);
    motionhost::SetMotionHooks(&kHooks);
    // check N: the toe world path of the published pose while the pick holds that foot's contact (MetricCtx of the integration test)
    MetricCtx slideCtx[2];
    for (int b = 0; b < 2; ++b)
    {
        const mm::motion::MotionDatabase& bdb = b ? *dbM : *db;
        slideCtx[b].rig = b ? &rigM : &rig;
        slideCtx[b].db = &bdb;
        for (uint32_t bn = 0; bn < bdb.NumBones(); ++bn)
        {
            if (bdb.BoneName(bn) == "LeftToeBase")
                slideCtx[b].toe[0] = static_cast<int32_t>(bn);
            if (bdb.BoneName(bn) == "RightToeBase")
                slideCtx[b].toe[1] = static_cast<int32_t>(bn);
        }
    }

    const std::vector<Slice> slices = {
        {"churn_slalom.feed", {{"slalom", 118.203f, 126.203f, 16}}},
        // the slalom once more without the speed converter (default since 0.2.0): with the converted query the sibling loops no longer race on a
        // rounding error (1 change in 8 s with or without guard 1), so only this run still shows guard 1 (mutation 24: 31 > 16 changes)
        {"churn_slalom.feed", {{"slalom (no speed converter)", 118.203f, 126.203f, 16}}, false, false, true},
        {"churn_flick_run.feed", {{"flick_180_run flick", 151.308f, 153.808f, 6, false, false, true}}},
        {"churn_flick_sprint.feed", {{"flick_180_sprint accel", 162.384f, 163.884f, 4, true}}},
        {"churn_reface_sprint.feed", {{"flick_180_sprint accel (second run)", 169.529f, 171.029f, 4, true}}},
        {"churn_reface_whip.feed", {{"camera_whip_180 accel", 185.111f, 187.111f, 3, true}}},
        // Female 2026-11-11 17:37: the stick held against a blocked capsule (weapon armed / unarmed walk): the start clips restarted every 0.2 s (13 changes in 3 s).
        // walk_armed budget 7: the trajectory stage of the speed converter (bit 256) swaps the Walk_to_Run transition foot twice during the
        // start acceleration before the wall (5 changes without that stage); the more frequent transition foot swap at starts is accepted.
        {"churn_stalled_start.feed", {{"weapon_aim walk_armed", 307.026f, 310.026f, 7, false, true}, {"weapon_aim aim_walk", 310.026f, 313.026f, 3, false, true},
                                       {"weapon_walk walk_unarmed", 318.44f, 321.442f, 6, false, true, false, -1, 15.0f}}},
        // Male 2026-11-11 17:19: sprint flick; 9 changes in 2.5 s (3.6 per second, game 9) before the turn commit, 6 with it
        {"churn_sprint_flick_man.feed", {{"flick_180_sprint flick (Male)", 181.397f, 183.897f, 6, false, false, true, -1, 15.0f}}, true},
        // Male 2026-11-18 13:07: the sprint of flick_180_sprint / cruise ends against a wall with the stick held (capsule 8-30 cm/s, the
        // direction flipping per feed): Run_Pivot_B_F <-> Run_Diamond_BR_F every 0.3 s (game 10 changes in 3 s); 5 with the blocked capsule
        // idle (MapConfig::blockedIdleS: Stop, then the hold), 10 without (mutation 44)
        {"churn_wall_flick_man.feed", {{"flick_180_sprint cruise (Male, wall)", 289.721f, 292.721f, 6}}, true},
        // Female 2026-11-14 21:00 sprint_dash / dash_right (weapon drawn): after the turn, a young Run_Loop_FR lost one feed later to the
        // shuffle of its own database by 0.023 and came back 0.2 s later; 5 with guard 1c (MatcherConfig::loopDwellShuffle), 7 without
        // (mutation 45); fixed stick speed as shipped (the shuffle needs it). Since the dodge facing hold (MatcherConfig::dodgeFacingHoldS) the
        // turn clip of the dodge plays on, Run_Loop_FR is never picked and the window has 4 changes with or without guard 1c
        {"churn_dash_shuffle.feed", {{"sprint_dash dash_right (loop vs shuffle)", 809.874f, 811.873f, 5}}, false, true},
        // the same window once more without the dodge facing hold: Run_Loop_FR is picked after the turn and races the shuffle as in the game,
        // 5 changes with guard 1c, 7 without (mutation 45) with the stronger converter preset (bits 33); the capsule speed play rate and the aim
        // rotation do not change it. The start / stop window stage (bit 64, default since 0.2.0) keeps the window at 5 also without guard 1c
        {"churn_dash_shuffle.feed", {{"sprint_dash dash_right (loop vs shuffle, no dodge facing hold)", 809.874f, 811.873f, 5}}, false, true, false, true,
         mm::speedconv::PresetFor(mm::speedconv::kPresetStronger).bits},
        {"churn_dash.feed", {{"sprint_dash dash_left", 258.284f, 260.284f, 5}, {"sprint_dash dash_right", 260.284f, 262.284f, 4}, {"sprint_dash dash_back", 262.284f, 264.284f, 3}, {"sprint_dash sprint_again", 264.284f, 267.284f, 7}}},
        // Female 2026-11-14 03:53, keyboard-like input (full-deflection direction keys): the harness step windows keep 3.0 changes per second; check K
        // runs over the key edges of the whole sequence (the key edge of a step reaches the feed ~0.13 s before the harness step window starts)
        {"churn_kbd_switch90.feed", {{"kbd_switch_90 right", 36.10f, 37.50f, 4}, {"kbd_switch_90 back", 37.50f, 38.90f, 4}, {"kbd_switch_90 left", 38.90f, 40.30f, 4},
                                     {"kbd_switch_90 fwd_again", 40.30f, 41.70f, 4}, {"kbd_switch_90 key edges", 35.9f, 41.6f, 99, false, false, false, 2}}},
        {"churn_kbd_diagonals.feed", {{"kbd_diagonals fwd_right", 80.16f, 81.06f, 2}, {"kbd_diagonals right", 81.06f, 81.96f, 2}, {"kbd_diagonals back_right", 81.96f, 82.86f, 2},
                                      {"kbd_diagonals back", 82.86f, 83.76f, 2}, {"kbd_diagonals back_left", 83.76f, 84.66f, 2}, {"kbd_diagonals left", 84.66f, 85.56f, 2},
                                      {"kbd_diagonals fwd_left", 85.56f, 86.46f, 2}, {"kbd_diagonals key edges", 79.9f, 87.2f, 99, false, false, false, 2}}},
        {"churn_kbd_strafe.feed", {{"kbd_strafe_weave weave", 100.56f, 103.76f, 9}, {"kbd_strafe_weave strafe_taps", 103.76f, 106.56f, 8, false, false, false, -1, 15.0f},
                                   {"kbd_strafe_weave weave key edges", 100.4f, 103.6f, 99, false, false, false, 2},
                                   {"kbd_strafe_weave strafe_taps key edges", 103.6f, 106.5f, 99, false, false, false, 1}}},
        {"churn_kbd_switch180.feed", {{"kbd_switch_180 back", 56.77f, 58.37f, 4}, {"kbd_switch_180 fwd_again", 58.37f, 59.97f, 4}, {"kbd_switch_180 right", 62.77f, 64.37f, 4},
                                      {"kbd_switch_180 left_again", 64.37f, 65.97f, 4}}},
        // crouched start from rest with the facing 127 deg off the stick (Male): the reface start, then one forward loop while the body catches up
        {"churn_crouch_reface_man.feed", {{"crouch_walk_turns walk (Male, reface start)", 222.48f, 224.48f, 2}}, true},
        {"churn_crouch_reface_man.feed", {{"crouch_walk_turns walk (same feed, Female body)", 222.48f, 224.48f, 2}}},
        // keyboard left / right taps at a run, both bodies (2026-11-14 06:48 Female, 06:59 Male): the game counted 9 and 10 changes in 2.8 s
        {"churn_kbd_strafe_taps.feed", {{"kbd_strafe_weave strafe_taps (second run)", 103.36f, 106.16f, 8, false, false, false, -1, 15.0f},
                                        {"kbd_strafe_weave strafe_taps key edges (second run)", 103.2f, 106.1f, 99, false, false, false, 1}}},
        {"churn_kbd_strafe_taps_man.feed", {{"kbd_strafe_weave strafe_taps (Male)", 95.91f, 98.71f, 8, false, false, false, -1, 15.0f},
                                            {"kbd_strafe_weave strafe_taps key edges (Male)", 95.75f, 98.65f, 99, false, false, false, 1}}, true},
        // aimed keyboard left / right taps (Female 2026-11-24 18:02, weapon aim_moves / aim_strafe_taps, handgun and rifle; the same feeds once
        // more with the Male body): the game counted 15 and 19 changes in 2.8 s; budget 10 = 3.75 per second
        {"churn_aim_strafe_taps_handgun.feed", {{"aim_moves aim_strafe_taps (handgun)", 265.86f, 268.66f, 10, false, false, false, -1, -1.0f, 40.0f, true}}, false, true, false, false, -1, true},
        {"churn_aim_strafe_taps_rifle.feed", {{"aim_moves aim_strafe_taps (rifle)", 400.81f, 403.61f, 10, false, false, false, -1, -1.0f, 40.0f, true}}, false, true, false, false, -1, true},
        {"churn_aim_strafe_taps_handgun.feed", {{"aim_moves aim_strafe_taps (handgun, Male body)", 265.86f, 268.66f, 10, false, false, false, -1, -1.0f, 40.0f, true}}, true, true, false, false, -1, true},
        {"churn_aim_strafe_taps_rifle.feed", {{"aim_moves aim_strafe_taps (rifle, Male body)", 400.81f, 403.61f, 10, false, false, false, -1, -1.0f, 60.0f, true}}, true, true, false, false, -1, true},
        // Female 2026-11-14 06:48 run flick (game 8 changes in 2.5 s)
        {"churn_flick_run_kbd.feed", {{"flick_180_run flick (second run)", 258.41f, 260.91f, 5}}},
        // Female 2026-11-14 12:47 and 11:35, sprint_dash from its settle: the stick swings 90 deg at a run in 0.11 s (at most 32 deg per feed,
        // its length dips to 0.66 = the Walk gait for one or two feeds), then the dodge. Game 7 and 9 changes; replay 7 and 6 without check M
        // (the swing alone: from its first feed to the dodge impulse, at most two changes; main 5 and 3)
        {"churn_dash_sweep_left.feed", {{"sprint_dash dash_left (stick sweep)", 573.001f, 575.001f, 3}, {"sprint_dash dash_left (swing to the dodge)", 573.05f, 573.50f, 2}}},
        {"churn_dash_sweep_back.feed", {{"sprint_dash dash_back (stick sweep)", 713.182f, 715.182f, 4}, {"sprint_dash dash_back (swing to the dodge)", 713.20f, 713.65f, 2}}},
        // Male 2026-11-18 13:07, sprint_dash dash_right: the dodge comes during a reversal start, the body turn holds the facing 120 deg off the
        // travel for 0.6 s (the dodge clip); 10 changes in 2 s before the dodge facing hold (game 9), 6 with it
        {"churn_dash_facing_man.feed", {{"sprint_dash dash_right (dodge facing, Male)", 427.858f, 429.858f, 6}}, true},
        // check L only (budget 99 = the change count is not checked): Female 2026-11-14 10:00 sprint_again and run_arc_right / accel, 09:02
        // run_arc_left / arc_90, Male 10:45 sprint_start_stop / run_start (game 16.5, 17.6, 16.8 and 15.6 cm)
        {"footlock_sprint_again.feed", {{"sprint_dash sprint_again (foot lock)", 685.775f, 688.775f, 99, false, false, false, -1, 15.0f}}},
        {"footlock_arc_right_accel.feed", {{"run_arc_right accel (foot lock)", 751.766f, 753.766f, 99, false, false, false, -1, 15.0f}}},
        {"footlock_arc_left.feed", {{"run_arc_left arc_90 (foot lock)", 310.361f, 314.361f, 99, false, false, false, -1, 15.0f}}},
        {"footlock_run_start_man.feed", {{"sprint_start_stop run_start (foot lock, Male)", 226.287f, 229.286f, 99, false, false, false, -1, 15.0f}}, true},
    };
    // opt-in: UTPP_CHURN_TRACE=1 prints every clip change of each window with its clip time and the foot lock correction peak after it
    char* traceEnv = nullptr;
    size_t traceEnvLen = 0;
    _dupenv_s(&traceEnv, &traceEnvLen, "UTPP_CHURN_TRACE");
    const bool trace3 = traceEnv && std::strcmp(traceEnv, "3") == 0;
    const bool trace2 = traceEnv && std::strcmp(traceEnv, "2") == 0;
    const bool trace = trace2 || trace3 || (traceEnv && std::strcmp(traceEnv, "1") == 0);
    std::free(traceEnv);
    g_dumpFeet = trace2;
    g_dumpDiag = trace3;
    bool dodgeFacingPinned = false; // a slice set MatcherConfig::dodgeFacingHoldS: the later ones set it back
    for (const Slice& s : slices)
    {
        // check L needs the per-frame foot lock correction of its slice
        g_dumpCorr = trace;
        for (const Window& w : s.windows)
            g_dumpCorr = g_dumpCorr || w.footPeakCm > 0.0f;
        FeedFile f;
        if (!LoadFeedAny(sliceDir + "\\" + s.file, f))
        {
            std::printf("FAIL slice %s missing / unreadable\n", s.file);
            return 3;
        }
        g_dumpBody = s.man ? 1 : 0;
        motiondriver::SetStickSpeedMode(s.stickFixed ? 1 : 0); // DriverOptionBaseline: 0
        motiondriver::TestSetMapSpeedConverter(s.converterOff ? 0 : s.converterBits, 0.0f, 0.0f);
        if (s.dodgeFacingOff || dodgeFacingPinned)
            motiondriver::TestSetDodgeFacingHold(s.dodgeFacingOff ? 0.0f : -1.0f);
        dodgeFacingPinned = dodgeFacingPinned || s.dodgeFacingOff;
        const mm::motion::MotionDatabase& sdb = s.man ? *dbM : *db;
        motiondriver::SetAimJogOff(!s.aimJog);
        bool plantSlide = false;
        for (const Window& w : s.windows)
            plantSlide = plantSlide || w.plantSlideCm > 0.0f;
        g_metrics = plantSlide ? &slideCtx[s.man ? 1 : 0] : nullptr;
        const std::vector<FrameOut> run = RunDriver(s.man ? rigM : rig, f);
        g_metrics = nullptr;
        motiondriver::SetAimJogOff(true); // the driver's start value
        if (trace)
            for (const Window& w : s.windows)
            {
                std::printf("trace %s [%.2f, %.2f)\n", w.name, static_cast<double>(w.t0), static_cast<double>(w.t1));
                int32_t clip = -1;
                float peak = 0.0f;
                for (size_t i = 0; i < run.size() && i < f.fr.size(); ++i)
                {
                    const float t = f.fr[i].t;
                    if (t < w.t0 - 0.5f || t >= w.t1)
                        continue;
                    if (2 * i + 1 < g_corr.size())
                        peak = std::fmax(peak, std::fmax(g_corr[2 * i], g_corr[2 * i + 1]));
                    if (!run[i].stepped || run[i].clip < 0 || run[i].clip == clip)
                        continue;
                    const auto& cl = sdb.Clip(static_cast<uint32_t>(run[i].clip));
                    std::printf("  %.3f tgt %s%.0f  %s ct %.3f of %.3f (turn done %.3f)  (foot lock peak before %.1f cm)\n", static_cast<double>(t),
                                f.fr[i].haveTarget ? "" : "-", static_cast<double>(f.fr[i].targetYawDeg),
                                std::string(sdb.ClipName(static_cast<uint32_t>(run[i].clip))).c_str(), static_cast<double>(run[i].clipTime),
                                static_cast<double>(cl.numFrames) / static_cast<double>(sdb.Header().fps),
                                static_cast<double>(TurnEndS(sdb, static_cast<uint32_t>(run[i].clip))), static_cast<double>(peak));
                    clip = run[i].clip;
                    peak = 0.0f;
                }
                std::printf("  end foot lock peak %.1f cm\n", static_cast<double>(peak));
                // UTPP_CHURN_TRACE=3: the selection state of every frame from 0.2 s before the window start to the window end
                for (size_t i = 0; trace3 && i < f.fr.size() && i < run.size() && i < g_diag.size(); ++i)
                    if (f.fr[i].t >= w.t0 - 0.2f && f.fr[i].t < w.t1)
                    {
                        const motiondriver::SelectionDiag& d = g_diag[i];
                        std::printf("    %.3f mv %.2f tgt %.0f %s ct %.3f g=%d ms=%d piv=%d st=%d int=%d se=%d ju=%d c=%.3f cc=%.3f th=%d v=%.0f vis %.1f\n",
                                    static_cast<double>(f.fr[i].t), static_cast<double>(std::hypot(f.fr[i].mvx, f.fr[i].mvy)),
                                    static_cast<double>(f.fr[i].targetYawDeg),
                                    run[i].clip >= 0 ? std::string(sdb.ClipName(static_cast<uint32_t>(run[i].clip))).c_str() : "-",
                                    static_cast<double>(run[i].clipTime), d.gait, d.movementState, d.isPivoting ? 1 : 0, d.isStarting ? 1 : 0,
                                    d.interrupt, d.searched ? 1 : 0, d.jumped ? 1 : 0, static_cast<double>(d.cost),
                                    static_cast<double>(d.continuingCost), d.turnHold ? 1 : 0, static_cast<double>(d.speedCmS),
                                    static_cast<double>(run[i].haveVisual ? run[i].visualYawDeg : -999.0f));
                    }
                // UTPP_CHURN_TRACE=2: every frame from 0.6 s before to 0.2 s after the window's foot lock peak
                size_t pk = SIZE_MAX;
                float pv = 0.0f;
                for (size_t i = 0; trace2 && i < f.fr.size() && 2 * i + 1 < g_corr.size(); ++i)
                    if (f.fr[i].t >= w.t0 && f.fr[i].t < w.t1 && std::fmax(g_corr[2 * i], g_corr[2 * i + 1]) > pv)
                        pv = std::fmax(g_corr[2 * i], g_corr[2 * i + 1]), pk = i;
                for (size_t i = 0; pk != SIZE_MAX && i < f.fr.size() && i < run.size() && i < g_feet.size(); ++i)
                    if (f.fr[i].t >= f.fr[pk].t - 0.6f && f.fr[i].t <= f.fr[pk].t + 0.2f)
                        std::printf("    %.3f %s ct %.3f  %s\n", static_cast<double>(f.fr[i].t),
                                    run[i].clip >= 0 ? std::string(sdb.ClipName(static_cast<uint32_t>(run[i].clip))).c_str() : "-",
                                    static_cast<double>(run[i].clipTime), g_feet[i].c_str());
                // reaction to each heading step: feeds to the first clip change, seconds until the visual root yaw has made 10 / 50 / 90 % of the
                // turn toward the new wanted direction (before the next step; -1 = not reached)
                for (size_t i = 1; i < run.size() && i < f.fr.size(); ++i)
                {
                    const Frame& p = f.fr[i - 1];
                    const Frame& c = f.fr[i];
                    if (c.t < w.t0 - 0.2f || c.t >= w.t1 || !p.haveTarget || !c.haveTarget ||
                        std::fabs(std::remainder(c.targetYawDeg - p.targetYawDeg, 360.0f)) < 35.0f || !run[i - 1].haveVisual)
                        continue;
                    const float y0 = run[i - 1].visualYawDeg, total = std::remainder(c.targetYawDeg - y0, 360.0f);
                    int pickFeeds = -1;
                    float tf[3] = {-1.0f, -1.0f, -1.0f};
                    for (size_t k = i; k < run.size() && k < f.fr.size(); ++k)
                    {
                        if (k > i && f.fr[k].haveTarget && std::fabs(std::remainder(f.fr[k].targetYawDeg - f.fr[k - 1].targetYawDeg, 360.0f)) >= 35.0f)
                            break;
                        if (pickFeeds < 0 && run[k].stepped && run[k].clip >= 0 && run[k].clip != run[i - 1].clip)
                            pickFeeds = static_cast<int>(k - i);
                        if (!run[k].haveVisual || std::fabs(total) < 1.0f)
                            continue;
                        const float frac = std::remainder(run[k].visualYawDeg - y0, 360.0f) / total;
                        const float lv[3] = {0.1f, 0.5f, 0.9f};
                        for (int q = 0; q < 3; ++q)
                            if (tf[q] < 0.0f && frac >= lv[q])
                                tf[q] = f.fr[k].t - p.t;
                    }
                    std::printf("  step %.3f turn %.0f deg: first change %d feeds, 10/50/90 %% at %.3f / %.3f / %.3f s\n", static_cast<double>(c.t),
                                static_cast<double>(total), pickFeeds, static_cast<double>(tf[0]), static_cast<double>(tf[1]), static_cast<double>(tf[2]));
                }
            }
        size_t stepped = 0;
        for (const FrameOut& o : run)
            stepped += o.stepped;
        Check(stepped > run.size() / 2, std::string("v2 drives ") + s.file, std::to_string(stepped) + " of " + std::to_string(run.size()) + " feeds");
        for (const Window& w : s.windows)
        {
            const int n = CountChanges(f, run, w.t0, w.t1);
            char detail[160];
            std::snprintf(detail, sizeof(detail), "%d changes in %.2f s = %.2f per second, budget %d (bound 3.75 per second)", n, static_cast<double>(w.t1 - w.t0),
                          static_cast<double>(n) / static_cast<double>(w.t1 - w.t0), w.budget);
            Check(n <= w.budget, std::string("churn ") + w.name, detail);
            if (w.reface)
            {
                const RefaceSwaps rs = FindRefaceSwaps(sdb, f, run, w.t0, w.t1);
                char sw[160];
                std::snprintf(sw, sizeof(sw), "%d reface start swaps, slowest %.0f ms after the pick (limit %.0f ms)", rs.count, static_cast<double>(rs.worstDelayS * 1000.0f),
                              static_cast<double>(kMaxRefaceSwapS * 1000.0f));
                Check(rs.count >= 1, std::string("reface swap present ") + w.name, sw);
                Check(rs.worstDelayS <= kMaxRefaceSwapS, std::string("reface swap not delayed ") + w.name, sw);
            }
            if (w.footPeakCm > 0.0f)
            {
                float peak = 0.0f;
                size_t frames = 0;
                for (size_t i = 0; i < f.fr.size() && 2 * i + 1 < g_corr.size(); ++i)
                    if (f.fr[i].t >= w.t0 && f.fr[i].t < w.t1)
                    {
                        peak = std::fmax(peak, std::fmax(g_corr[2 * i], g_corr[2 * i + 1]));
                        ++frames;
                    }
                char fp[120];
                std::snprintf(fp, sizeof(fp), "foot lock correction peak %.1f cm over %zu frames (limit %.1f cm)", static_cast<double>(peak), frames,
                              static_cast<double>(w.footPeakCm));
                Check(frames > 0 && peak < w.footPeakCm, std::string("foot lock peak ") + w.name, fp);
            }
            if (w.plantSlideCm > 0.0f)
            {
                const float path = LongestPlantPathCm(f, run, w.t0, w.t1);
                char ps[120];
                std::snprintf(ps, sizeof(ps), "longest planted toe world path %.1f cm (limit %.1f cm)", static_cast<double>(path),
                              static_cast<double>(w.plantSlideCm));
                Check(path > 0.0f && path < w.plantSlideCm, std::string("planted foot slide ") + w.name, ps);
            }
            if (w.strafeEntry)
            {
                const StrafeEntries se = FindStrafeEntries(sdb, f, run, w.t0, w.t1);
                const std::string sed = std::to_string(se.picks) + " strafe pivot picks, " + std::to_string(se.early) + " in the braking phase" +
                                        (se.first.empty() ? std::string() : " (" + se.first + ")");
                Check(se.picks >= 1 && se.early == 0, std::string("strafe pivot entry ") + w.name, sed);
            }
            if (w.restarts)
            {
                const int nr = CountStartRestarts(sdb, f, run, w.t0, w.t1);
                char rd[120];
                std::snprintf(rd, sizeof(rd), "%d start clips restarted from their first frame by another start (limit %d)", nr, kMaxStartRestarts);
                Check(nr <= kMaxStartRestarts, std::string("start restart ") + w.name, rd);
            }
            if (w.turnHeld)
            {
                const TurnDrops td = FindTurnDrops(sdb, f, run, w.t0, w.t1);
                const std::string tdd = std::to_string(td.picks) + " turn clips picked, " + std::to_string(td.drops) + " replaced before their turn was done" +
                                        (td.first.empty() ? std::string() : " (" + td.first + ")");
                Check(td.picks >= 1 && td.drops == 0, std::string("turn played through ") + w.name, tdd);
            }
            if (w.edgeMax >= 0)
            {
                const EdgeChanges ec = ChangesPerHeadingStep(f, run, w.t0, w.t1);
                char ed[160];
                std::snprintf(ed, sizeof(ed), "%d heading steps, at most %d clip changes after one (the step at %.3f s), limit %d", ec.edges, ec.worst,
                              static_cast<double>(ec.worstT), w.edgeMax);
                Check(ec.edges >= 1 && ec.worst <= w.edgeMax, std::string("changes per heading step ") + w.name, ed);
            }
        }
    }

    g_dumpBody = 0;
    // the first stick release (move input > 0.5, then < 0.05) at or after aFrom: feeds from it to the first Stop clip picked before aTo (-1 = none)
    const auto stopAfterRelease = [&](const char* aFile, float aFrom, float aTo, int& aStopFrame) {
        FeedFile f;
        if (!LoadFeedAny(sliceDir + "\\" + aFile, f))
            return false;
        const std::vector<FrameOut> run = RunDriver(rig, f);
        size_t rel = f.fr.size();
        bool high = false;
        for (size_t i = 0; i < f.fr.size(); ++i)
        {
            const float mag = std::hypot(f.fr[i].mvx, f.fr[i].mvy);
            high = high || (mag > 0.5f && f.fr[i].t >= aFrom);
            if (high && mag < 0.05f && f.fr[i].t >= aFrom)
            {
                rel = i;
                break;
            }
        }
        Check(rel < f.fr.size(), std::string(aFile) + ": the stick release is in the feed");
        aStopFrame = -1;
        int32_t last = -1;
        for (size_t i = rel < f.fr.size() ? rel : 0; i < run.size() && f.fr[i].t < aTo; ++i)
        {
            if (!run[i].stepped || run[i].clip < 0 || run[i].clip == last)
                continue;
            last = run[i].clip;
            if (aStopFrame < 0 && db->ClipName(static_cast<uint32_t>(run[i].clip)).find("_Stop_") != std::string_view::npos)
                aStopFrame = static_cast<int>(i - rel);
        }
        return true;
    };
    // B: an ordinary release at speed (run_arc_left / stop of the same session): the Stop clip is picked on the release frame
    {
        const float tStop0 = 89.092f, tStop1 = 91.591f; // the report window of the 'stop' step
        int stopFrame = -1;
        if (!stopAfterRelease("churn_stop.feed", tStop0 - 0.5f, tStop1, stopFrame))
        {
            std::printf("FAIL slice churn_stop.feed missing / unreadable\n");
            return 3;
        }
        Check(stopFrame >= 0 && stopFrame <= 1, "a stick release at speed picks its Stop clip on the release frame (no stick latency)",
              "stop clip " + std::to_string(stopFrame) + " feeds after the release");
    }
    // H (turn commit and release, churn_turn_release.feed = Female keyboard-like strafe taps, the keys released while Run_Turn_L_135 plays):
    // a release ends the turn commit at once; the Stop clip is picked on the release frame (with a held turn: no Stop, idle 0.2 s later)
    {
        int stopFrame = -1;
        if (!stopAfterRelease("churn_turn_release.feed", 107.0f, 109.41f, stopFrame))
        {
            std::printf("FAIL slice churn_turn_release.feed missing / unreadable\n");
            return 3;
        }
        Check(stopFrame >= 0 && stopFrame <= 1, "a stick release during a turn picks its Stop clip on the release frame (turn commit released)",
              "stop clip " + std::to_string(stopFrame) + " feeds after the release");
    }
    // G (gait downshift during a turn, churn_flick_run.feed): the stick is eased below the run threshold 0.1 s after the pick of the committed
    // turn clip, V slows to a walk; the turn still plays until its authored root turn is done
    {
        const float t0 = 151.308f, t1 = 153.808f;
        FeedFile f;
        if (!LoadFeedAny(sliceDir + "\\churn_flick_run.feed", f))
        {
            std::printf("FAIL slice churn_flick_run.feed missing / unreadable\n");
            return 3;
        }
        const std::vector<FrameOut> run = RunDriver(rig, f);
        float pick = -1.0f;
        for (size_t i = 1; i < run.size() && i < f.fr.size() && pick < 0.0f; ++i)
            if (f.fr[i].t >= t0 && f.fr[i].t < t1 && run[i].stepped && run[i].clip >= 0 && run[i].clip != run[i - 1].clip)
            {
                const uint8_t cls = mm::steer::ClassifyClip(db->ClipName(static_cast<uint32_t>(run[i].clip)));
                if (mm::steer::IsPivot(cls) || mm::steer::IsMoveTurn(cls))
                    pick = f.fr[i].t;
            }
        for (Frame& fr : f.fr)
            if (pick >= 0.0f && fr.t >= pick + 0.1f)
            {
                const float mag = std::hypot(fr.mvx, fr.mvy), stick = mag > 0.6f ? 0.6f / mag : 1.0f;
                const float slow = 1.0f - 0.6f * std::fmin(1.0f, (fr.t - pick - 0.1f) / 0.4f);
                fr.mvx *= stick, fr.mvy *= stick;
                fr.vx *= slow, fr.vy *= slow;
            }
        const TurnDrops td = FindTurnDrops(*db, f, RunDriver(rig, f), pick - 0.01f, pick + 0.01f);
        Check(pick >= 0.0f && td.picks == 1 && td.drops == 0, "turn played through while the stick eases from run to walk",
              std::to_string(td.picks) + " turn clips picked, " + std::to_string(td.drops) + " replaced before their turn was done" +
                  (td.first.empty() ? std::string() : " (" + td.first + ")"));
    }
    std::printf("%s: %d passed, %d failed\n", g_fail ? "FAIL" : "OK", g_pass, g_fail);
    motiondriver::SetEnabled(false);
    motionhost::SetMotionHooks(nullptr);
    motiondriver::Shutdown();
    motionhost::Shutdown();
    return g_fail ? 1 : 0;
}

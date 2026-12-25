// UTPP motion stage 10.8 prep - offline test of src/mm/MotionTraversal.hpp (game climb / vault start -> motion montage,
// warped root motion, pose time, hand-back to MM). Data is motion-derived and outside git.
// Usage: utpp_motion_traversal_test <traversal_table.json> <utpp_traversal_woman.utpptrav> <utpp_traversal_man.utpptrav>
// Synthetic obstacles span the game's ranges (the traversal integration progress log):
//  - climb heights across Low / Mid / High (midThreshold 1.2, highThreshold 1.6 m) up to the motion Mantle limit 2.75 m,
//    standing / walking / running, facing offsets within inputAngleThreshold 30 deg, capsule 0.45-1.0 m from the edge
//    (capsuleRadius 0.4, climb detectionRange 1.0), with and without game hand grab points, plus airborne (catch);
//  - vault heights 0.5-1.2 m (motion Hurdle >= 50 cm back ledge height, <= 125 cm), depth 0.1-0.55 m (< 59 cm, game
//    maxExtent 2.1), landing 0 / +0.2 m (FitTest <= 0.40 m), speeds 3.5-7 m/s (vault minSpeed 3.5), distance within
//    the game's ObstacleLengthCheck range.
// Checks [report 7, stage 10.8 criteria]: contact hand <= 5 cm from the game's hand point at every FrontLedge /
// BackLedge window end; horizontal root step <= 0.30 m per game tick (60 and 30 fps) and per clip frame; warp-added
// root step <= 0.30 m per clip frame; climb: hand-back time = game climb time (ClimbSpeedModifier * (vertical +
// horizontal duration)) within one tick and the root ends on the game's HorizontalDestination (<= 2 cm); vault: plan
// Destination = game formula (inputDirection); expected time / destination / class are computed here from the tweak
// values and LT formulas (GameExpect), not read from the plan; accepted plans per class >= the recorded minimum
// (kMinAccepted); hand-back fires exactly once with justTraversed. Mutations (warp off, injected teleport, injected
// warp jump, duration match off, 1 m/frame drift) must make the corresponding check fail. Vehicle batch (VehicleRules): a vault
// over a vehicle -> Unsupported(vehicle), obstacleEnd > 0.90 m past topPoint -> Unsupported(deep); controls stay Ok. Build
// mutations UTPP_TRAVV2_MUTATION=1 / 2 (tests/motion_traversal.cmake) must fail them. Hood slide (HoodSlideRules, --hood <woman file>):
// legs toward the car front from either side, no slide along the car / with a step in the leg lane / with a weapon / off the ground,
// option off identical to the old path; mutation 3 (always the native clip) must fail the side check. Oblique true depth
// (ObliqueTrueDepth): mutation 4 (no oblique rule) must fail the Unsupported(oblique) check.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <array>
#include <chrono>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "../src/mm/MotionTraversal.hpp"
#include "../src/mm/TraversalContact.hpp"
#include "TestCheck.hpp"

using namespace utpp::mm::traversal;
using namespace utpp::mm::traversal::v2;

using testcheck::failonly::Check;
using testcheck::failonly::g_pass;
using testcheck::failonly::g_fail;
static Config g_baseCfg; // config of the grid cases
static bool g_diag = false; // --diag: one line per planned case (rig, case, montage, result, reason, wanted rate, steps, limit)

static bool ReadAll(const char* aPath, std::string& aOut)
{
    std::ifstream f(aPath, std::ios::binary);
    if (!f)
        return false;
    std::ostringstream ss;
    ss << f.rdbuf();
    aOut = ss.str();
    return true;
}

static constexpr double kContactMax = 0.05;   // [P] report 7, stage 10.8
static constexpr double kStepMax = 0.30;      // [P] report 7, stage 10.8
// TR-dll: a running CLIMB start (>= 2.5 m/s, the table's run row) is allowed 0.40 m per tick, everything slower and every vault the old 0.30 m;
// written out here from the design, not read from the plan.
static constexpr double kRunSpeed = 2.5;
static constexpr double kStepMaxRun = 0.40;
static double ExpectedStepLimit(double aSpeed, bool aClimb)
{
    return aClimb && aSpeed >= kRunSpeed ? kStepMaxRun : kStepMax;
}
static constexpr double kDestMax = 0.02;      // [P] climb end on HorizontalDestination
// Minimum accepted (Ok) plans per rig (woman, man) and class (climb High, Mid, Low, vault) out of 218 / 164 / 166 /
// 756 cases (vault: 378 with hand data + 378 without, as the game sends it): the counts of the run on 2026-10-13 after the
// next review fix (hand-less root centred, data traversal_table.json + utpptrav woman / man). A change that
// silently rejects more plans (gate or formula) fails here; raise the numbers when the acceptance improves.
// TR-dll: classes 4 / 5 = wide vault (depth 0.6-2.0 m -> Vault_1_0 montages) and low hurdle (drop 0.15-0.45 m); the first four are over the
// extended speed grid (0-10 m/s). Recorded after the TR-dll planner change (minRate 0.40, 0.40 m run-climb step limit, low hurdle on; wide
// vault is measured with its key on), as the minimum over the v1, v2 and motion_knee data files; `kLegacyAccepted` is the pre-change result of the original grid (speeds 0 / 1.5 / 4 m/s, original vault cases) that the
// all-new-keys-off configuration must still reproduce exactly.
// With the rejected fallback (Config::rejectedFallback: other montages / neighbouring table rows under the same gate) every grid
// case of these six classes has an accepted plan; before it: woman 504 / 378 / 378 / 588 / 279 / 159, man 504 / 379 / 378 / 624 / 288 / 165.
static constexpr int kMinAccepted[2][6] = {{506, 380, 382, 756, 324, 288}, {506, 380, 382, 756, 324, 288}};
// [min, max]: the man vault count is 624 on the v1 file (ctest) and 630 on the motion_knee file; everything else is exact
static constexpr int kLegacyAccepted[2][4] = {{216, 126, 108, 588}, {216, 126, 108, 624}};
static constexpr int kLegacyAcceptedMax[2][4] = {{216, 126, 108, 588}, {216, 126, 108, 630}};

// Game values used for the expected results, written out here (not taken from GameTweaks / the plan) so a wrong
// formula in MotionTraversal.hpp cannot hide itself. Source: a dump of the game climb tweaks (tweakdb.bin 2.31).
static constexpr double kGameHighThreshold = 1.6;            // climb.highThreshold
static constexpr double kGameMidThreshold = 1.2;             // climb.midThreshold
static constexpr double kGameVertical[3] = {1.0, 0.6, 0.3};  // climb.verticalDuration High / Mid / Low
static constexpr double kGameHorizontal[3] = {0.3, 0.2, 0.1}; // climb.horizontalDuration High / Mid / Low
static constexpr double kGameClimbForwardStep = 0.3;         // climb.forwardStep
static constexpr double kGameVaultForwardStep = 0.5;         // vault.forwardStep

// Expected game result for a case, from the game formulas (LT = decompiled 2.31 locomotionTransitions.script):
//  - climb class: height = topPoint.Z - player.Z, > highThreshold High (0), > midThreshold Mid (1), else Low (2)
//    (LT:2730-2743);
//  - climb time = ClimbSpeedModifier * (verticalDuration<Type> + horizontalDuration<Type>) (LT:2746-2751; the sum is
//    [P], the script stores the two separately);
//  - HorizontalDestination = topPoint + ownerForward * forwardStep (LT:2727), forward(yaw) = (-sin, cos) (+Y at 0);
//  - vault Destination = (obstacleEnd.xy, max(behindPoint.Z, player.Z)) + inputDirection * forwardStep (LT:3058-3063).
struct Expect
{
    int climbClass = -1; // -1 = vault
    double duration = -1;
    V3 dest;
};

static Expect GameExpect(const GameObstacle& aO, const CapsuleState& aC)
{
    Expect e;
    if (aO.action == GameAction::Climb)
    {
        const double h = aO.topPoint.z - aC.pos.z;
        e.climbClass = h > kGameHighThreshold ? 0 : (h > kGameMidThreshold ? 1 : 2);
        const double mod = aC.climbSpeedModifier > 0 ? aC.climbSpeedModifier : 1.0; // [P] stat default 1
        e.duration = mod * (kGameVertical[e.climbClass] + kGameHorizontal[e.climbClass]);
        e.dest = {aO.topPoint.x - std::sin(aC.yaw) * kGameClimbForwardStep,
                  aO.topPoint.y + std::cos(aC.yaw) * kGameClimbForwardStep, aO.topPoint.z};
    }
    else
    {
        const double z = std::max(aO.behindPoint.z, aC.pos.z);
        e.dest = {aO.obstacleEnd.x + aO.inputDirection.x * kGameVaultForwardStep,
                  aO.obstacleEnd.y + aO.inputDirection.y * kGameVaultForwardStep,
                  z + aO.inputDirection.z * kGameVaultForwardStep};
    }
    return e;
}

struct Metrics
{
    double contact = 0;    // max hand window contact error
    double planarTick = 0; // max horizontal root step per game tick
    double planarClip = 0; // max horizontal root step per clip frame (warped)
    double warpAdded = 0;  // max (warped step - animated step) per clip frame
    double durErr = 0;     // |hand-back time - expected game climb time| (climb)
    double destErr = 0;    // climb: root at hand-back vs expected HorizontalDestination
    double planDurErr = 0; // |plan gameDuration - expected| (climb)
    double planDestErr = 0; // |plan gameDestination - expected| (climb and vault)
    // review major 3 (no hand data): root distance from the centred line through topPoint along the facing, and its bound
    // from the sources only (capsule start / game destination off the line + the clip's own lateral root excursion)
    double lateral = 0, lateralBound = 1e9;
    double landErr = 0; // vault without hand data: root at the hand-back vs the game Destination
    int doneCount = 0;
    int ticks = 0;
    bool justTraversedOnDone = false;
};

static double PlanarLen(V3 d) { return std::hypot(d.x, d.y); }

static void ClipMetrics(const Plan& aP, const std::vector<RootKey>& aWarped, Metrics& aM)
{
    const auto& clip = aP.montage->root;
    for (size_t f = static_cast<size_t>(aP.startFrame) + 1; f < aWarped.size() && f <= static_cast<size_t>(aP.endFrame);
         ++f)
    {
        const V3 d = aWarped[f].pos - aWarped[f - 1].pos;
        const V3 anim = RotZ(RotZ(clip[f].pos - clip[f - 1].pos, -clip[f - 1].yaw), aWarped[f - 1].yaw);
        aM.planarClip = std::max(aM.planarClip, PlanarLen(d));
        aM.warpAdded = std::max(aM.warpAdded, Len(d - anim));
    }
}

static std::vector<Frame> Run(const Plan& aP, const Expect& aE, double aDt, Metrics& aM)
{
    std::vector<Frame> out;
    Player pl(aP);
    for (int i = 0; i < 2000; ++i)
    {
        const Frame f = pl.Tick(aDt);
        out.push_back(f);
        if (f.done)
            break;
    }
    // one extra tick after hand-back: no motion, no second justTraversed
    const Frame after = pl.Tick(aDt);
    for (const Frame& f : out)
    {
        aM.planarTick = std::max(aM.planarTick, PlanarLen(f.delta));
        aM.doneCount += f.justTraversed ? 1 : 0;
    }
    aM.doneCount += after.justTraversed ? 1 : 0;
    Check(after.done && Len(after.delta) == 0, "tick after hand-back moves the root");
    aM.ticks = static_cast<int>(out.size());
    aM.justTraversedOnDone = !out.empty() && out.back().done && out.back().justTraversed;
    if (aE.climbClass >= 0)
    {
        aM.durErr = std::fabs(aM.ticks * aDt - aE.duration);
        aM.destErr = out.empty() ? 1e9 : Len(out.back().root.pos - aE.dest);
    }
    else
        aM.landErr = out.empty() ? 1e9 : Len(out.back().root.pos - aE.dest);
    return out;
}

struct Case
{
    std::string tag;
    GameObstacle o;
    CapsuleState c;
};

static Case MakeClimb(double aH, double aSpeed, double aDist, double aYawOff, bool aHands, bool aAir)
{
    Case k;
    k.o.action = GameAction::Climb;
    // obstacle face across +Y at y = aDist from the capsule (feet at origin), normal -Y; capsule yaw 0 faces +Y
    // (.utpptrav convention), plus the yaw offset; left of +Y is -X
    k.c.pos = {0, 0, 0};
    k.c.yaw = aYawOff;
    k.c.speed = aSpeed;
    k.c.airborne = aAir;
    k.o.topPoint = {0.1, aDist, aH};
    k.o.collisionNormal = {0, -1, 0};
    k.o.topExtent = 1.5;
    k.o.obstacleEnd = {0.1, aDist + 1.5, aH};
    k.o.behindPoint = {0.1, aDist + 1.5, aH};
    k.o.inputDirection = {-std::sin(aYawOff), std::cos(aYawOff), 0};
    k.o.hasHands = aHands;
    k.o.leftHand = {0.1 - 0.22, aDist, aH};
    k.o.rightHand = {0.1 + 0.22, aDist, aH};
    char b[160];
    std::snprintf(b, sizeof b, "climb h %.2f v %.1f d %.2f yaw %+.2f%s%s", aH, aSpeed, aDist, aYawOff,
                  aHands ? " hands" : "", aAir ? " air" : "");
    k.tag = b;
    return k;
}

static Case MakeVault(double aH, double aDepth, double aLandDz, double aSpeed, double aDist, double aYawOff,
                      bool aHands = true)
{
    Case k;
    k.o.action = GameAction::Vault;
    k.c.pos = {0, 0, 0};
    k.c.yaw = aYawOff;
    k.c.speed = aSpeed;
    k.o.topPoint = {-0.05, aDist, aH};
    k.o.collisionNormal = {0, -1, 0};
    k.o.topExtent = aDepth;
    k.o.obstacleEnd = {-0.05, aDist + aDepth, aH};
    k.o.behindPoint = {-0.05, aDist + aDepth + 0.3, aLandDz};
    // stick input along the capsule facing (differs from -collisionNormal when yaw != 0, so a facing-based
    // Destination is caught by the plan destination check)
    k.o.inputDirection = {-std::sin(aYawOff), std::cos(aYawOff), 0};
    k.o.hasHands = aHands; // the game's vault sends no hand data (utpp_motion.reds VaultEvents wrap)
    k.o.leftHand = {-0.05 - 0.22, aDist, aH};
    k.o.rightHand = {-0.05 + 0.22, aDist, aH};
    char b[160];
    std::snprintf(b, sizeof b, "vault h %.2f depth %.2f land %+.2f v %.1f d %.2f yaw %+.2f%s", aH, aDepth, aLandDz,
                  aSpeed, aDist, aYawOff, aHands ? " hands" : "");
    k.tag = b;
    return k;
}

// Evaluate one case with one config; returns false if the plan did not start.
static bool Evaluate(const DecisionTable& aT, const TraversalFile& aF, const Case& aC, const Config& aCfg, Plan& aP,
                     Metrics& a60, Metrics& a30)
{
    aP = PlanTraversal(aT, aF, aC.o, aC.c, GameTweaks{}, aCfg);
    if (aP.result != StartResult::Ok)
        return false;
    // contact hand vs the game's hand point, computed here from the obstacle (independent of the plan's targets):
    // FrontLedge = grab point of the window's hand (topPoint without hand data), BackLedge = that point + facing *
    // topExtent at top height; facing = -collisionNormal (horizontal)
    const V3 facing{-aC.o.collisionNormal.x, -aC.o.collisionNormal.y, 0};
    const V3 lat{facing.y, -facing.x, 0}; // horizontal, perpendicular to the facing (facing is unit length here)
    auto latOf = [&](V3 aV) { return aV.x * lat.x + aV.y * lat.y; };
    for (size_t i = 0; i < aP.montage->windows.size(); ++i)
    {
        const TravWindow& w = aP.montage->windows[i];
        if (w.target == "BackFloor")
            continue;
        V3 want = !aC.o.hasHands ? aC.o.topPoint : (w.contactBone == "LeftHand" ? aC.o.leftHand : aC.o.rightHand);
        if (w.target == "BackLedge")
        {
            want = want + facing * aC.o.topExtent;
            want.z = aC.o.topPoint.z;
        }
        const RootKey& r = aP.warped[static_cast<size_t>(w.endFrame)];
        V3 e = r.pos + RotZ(w.offset, r.yaw) - want;
        if (!aC.o.hasHands) // no game hand point: the hand keeps its lateral place, checked along the facing / height only
            e = e - lat * latOf(e);
        if (w.ignoreZ)
            e.z = 0;
        a60.contact = std::max({a60.contact, Len(e), aC.o.hasHands ? WindowContactError(aP, i) : 0.0});
    }
    if (!aC.o.hasHands)
    {
        // review major 3: no lateral root slide. Bound from the sources: the farther of capsule start / game destination
        // from the centred line, plus the clip's own lateral root excursion (clip start facing) over the played frames,
        // plus 2 cm. The pre-review targets (each hand on topPoint) shift the root by the hand's 0.2-0.6 m lateral offset.
        const Expect ge = GameExpect(aC.o, aC.c);
        const auto& clip = aP.montage->root;
        const size_t s0 = static_cast<size_t>(aP.startFrame);
        double clipLat = 0;
        for (size_t f = s0; f < clip.size() && f <= static_cast<size_t>(aP.endFrame); ++f)
            clipLat = std::max(clipLat, std::fabs(RotZ(clip[f].pos - clip[s0].pos, -clip[s0].yaw).x));
        a60.lateralBound = std::max(std::fabs(latOf(aC.c.pos - aC.o.topPoint)), std::fabs(latOf(ge.dest - aC.o.topPoint))) +
                           clipLat + 0.02;
        for (size_t f = s0; f < aP.warped.size() && f <= static_cast<size_t>(aP.endFrame); ++f)
            a60.lateral = std::max(a60.lateral, std::fabs(latOf(aP.warped[f].pos - aC.o.topPoint)));
    }
    ClipMetrics(aP, aP.warped, a60);
    const Expect e = GameExpect(aC.o, aC.c);
    a60.planDestErr = Len(aP.gameDestination - e.dest);
    a60.planDurErr = e.climbClass >= 0 ? std::fabs(aP.gameDuration - e.duration) : 0.0;
    Run(aP, e, 1.0 / 60.0, a60);
    Run(aP, e, 1.0 / 30.0, a30);
    return true;
}

struct Totals
{
    int cases = 0, started = 0;
    std::map<std::string, int> alternatives; // accepted plans by Plan::alternative ("" = direct row evaluation)
    double contact = 0, planarTick = 0, planarClip = 0, warpAdded = 0, durErr60 = 0, destErr = 0, minRate = 1e9,
           maxRate = 0;
    int clamped = 0;
    int rejected = 0;
    double lateral = 0, landErr = 0; // review major 3 (no hand data)
    int noHands = 0;
    int accepted[6] = {0, 0, 0, 0, 0, 0}; // climb High, Mid, Low, vault, wide vault, low hurdle
    int total[6] = {0, 0, 0, 0, 0, 0};
    // TR-dll: per capsule speed (0.1 m/s key) outcome of the climb / vault cases: {planned, Ok, Rejected(rate), Rejected(step),
    // Rejected(warp), other (not Ok / Rejected)}
    std::map<int, std::array<int, 6>> bySpeed;
};

static void RunCase(const DecisionTable& aT, const TraversalFile& aF, const Case& aC, const char* aRig, bool aExpectStart,
                    Totals& aTot, int aVaultCls = 3, const Config* aCfgOverride = nullptr)
{
    Plan p;
    Metrics m60, m30;
    ++aTot.cases;
    const bool ok = Evaluate(aT, aF, aC, aCfgOverride ? *aCfgOverride : g_baseCfg, p, m60, m30);
    if (g_diag && aExpectStart)
        std::printf("DIAG %s %s -> %s %s(%s) cls %d rateWanted %.2f rate %.2f step %.3f warp %.3f limit %.3f start %d end %d\n", aRig,
                    aC.tag.c_str(), p.montage ? p.montage->name.c_str() : "-", ToString(p.result), p.rejectReason, static_cast<int>(p.climbClass),
                    p.rateWanted, p.rate, p.gatePlanarStep, p.gateWarpAdded, p.gateStepLimit, p.startFrame, p.endFrame);
    const std::string tag = std::string(aRig) + " " + aC.tag;
    if (!aExpectStart)
    {
        Check(!ok, tag + ": expected no traversal, got " + (p.montage ? p.montage->name : std::string("?")));
        return;
    }
    const bool climb = aC.o.action == GameAction::Climb;
    const Expect ex = GameExpect(aC.o, aC.c);
    const int cls = climb ? ex.climbClass : aVaultCls;
    const double lim = ExpectedStepLimit(aC.c.speed, climb);
    ++aTot.total[cls];
    {
        auto& row = aTot.bySpeed[static_cast<int>(std::lround(aC.c.speed * 10.0))];
        ++row[0];
        const std::string why = p.rejectReason ? p.rejectReason : "";
        if (p.result == StartResult::Ok)
            ++row[1];
        else if (p.result == StartResult::Rejected)
            ++row[why == "rate" ? 2 : why == "step" ? 3 : why == "warp" ? 4 : 5];
        else
            ++row[5];
        if (p.result == StartResult::Rejected)
            Check(!why.empty(), tag + ": Rejected plan without a reason");
        else
            Check(why.empty(), tag + ": non-rejected plan carries a reject reason");
    }
    if (p.result == StartResult::Rejected) // gate: game animation kept (counted, coverage checked in main)
    {
        ++aTot.rejected;
        return;
    }
    Check(ok, tag + ": no plan (" + ToString(p.result) + ", action " + p.decision.actionName + ")");
    if (!ok)
        return;
    ++aTot.started;
    ++aTot.accepted[cls];
    ++aTot.alternatives[std::string(p.alternative) + " " + (p.alternative[0] ? p.montage->name : std::string())];
    char b[512];
    std::snprintf(b, sizeof b,
                  "%s -> %s start %d rate %.2f: contact %.4f, planar tick60 %.4f tick30 %.4f clip %.4f, warp-added %.4f, "
                  "dur err %.4f (game %.2f s), dest err %.4f",
                  tag.c_str(), p.montage->name.c_str(), p.startFrame, p.rate, m60.contact, m60.planarTick, m30.planarTick,
                  m60.planarClip, m60.warpAdded, m60.durErr, p.gameDuration, m60.destErr);
    Check(m60.contact <= kContactMax, std::string(b) + " (hand contact > 5 cm)");
    Check(m60.planarTick <= lim && m30.planarTick <= lim && m60.planarClip <= lim,
          std::string(b) + " (horizontal root step > the speed-dependent limit)");
    Check(m60.warpAdded <= lim, std::string(b) + " (warp-added root step > the speed-dependent limit)");
    Check(m60.doneCount == 1 && m30.doneCount == 1 && m60.justTraversedOnDone && m30.justTraversedOnDone,
          std::string(b) + " (hand-back / justTraversed not exactly once)");
    Check(m60.planDestErr <= 1e-6, std::string(b) + " (plan gameDestination != game formula)");
    if (!aC.o.hasHands)
    {
        char l[96];
        std::snprintf(l, sizeof l, " lateral %.3f bound %.3f land %.3f", m60.lateral, m60.lateralBound, m60.landErr);
        Check(m60.lateral <= m60.lateralBound, std::string(b) + l + " (no hand data: lateral root slide off the centred line)");
        if (!climb)
            Check(m60.landErr <= kDestMax && m30.landErr <= kDestMax,
                  std::string(b) + l + " (no hand data: vault root does not land at the game Destination)");
        aTot.lateral = std::max(aTot.lateral, m60.lateral);
        aTot.landErr = std::max(aTot.landErr, std::max(m60.landErr, m30.landErr));
        ++aTot.noHands;
    }
    if (climb)
    {
        Check(p.montage->action == "Mantle" || p.montage->action == "ClimbStart" || p.montage->action == "Catch",
              std::string(b) + " (climb montage action " + p.montage->action + ")");
        Check(!p.rateClamped, std::string(b) + " (play rate clamped, duration cannot match)");
        Check(m60.durErr <= 1.0 / 60.0 + 1e-9 && m30.durErr <= 1.0 / 30.0 + 1e-9,
              std::string(b) + " (hand-back time != game climb time)");
        Check(m60.destErr <= kDestMax && m30.destErr <= kDestMax, std::string(b) + " (end != HorizontalDestination)");
        Check(m60.planDurErr <= 1e-9, std::string(b) + " (plan gameDuration != game climb time)");
        Check(static_cast<int>(p.climbClass) == ex.climbClass, std::string(b) + " (climb class)");
        aTot.durErr60 = std::max(aTot.durErr60, m60.durErr);
        aTot.destErr = std::max(aTot.destErr, std::max(m60.destErr, m30.destErr));
        aTot.minRate = std::min(aTot.minRate, p.rate);
        aTot.maxRate = std::max(aTot.maxRate, p.rate);
        aTot.clamped += p.rateClamped ? 1 : 0;
    }
    else
        Check(p.montage->action == "Hurdle" || p.montage->action == "Catch" ||
                  (aVaultCls == 4 && p.montage->action == "Vault"),
              std::string(b) + " (vault montage action " + p.montage->action + ")");
    aTot.contact = std::max(aTot.contact, m60.contact);
    aTot.planarTick = std::max({aTot.planarTick, m60.planarTick, m30.planarTick});
    aTot.planarClip = std::max(aTot.planarClip, m60.planarClip);
    aTot.warpAdded = std::max(aTot.warpAdded, m60.warpAdded);
}

static std::vector<Case> ClimbCases()
{
    std::vector<Case> v;
    const double hs[] = {0.6, 0.9, 1.2, 1.25, 1.45, 1.6, 1.65, 2.0, 2.4, 2.7};
    const double speeds[] = {0.0, 1.5, 4.0, 5.5, 7.0, 8.5, 10.0}; // TR-dll: running climbs up to 10 m/s (field: >= 3 m/s rejected 89%)
    const double dists[] = {0.45, 0.7, 1.0};
    const double yaws[] = {-0.5, 0.0, 0.5}; // inputAngleThreshold 30 deg = 0.52 rad
    for (double h : hs)
        for (double s : speeds)
            for (double d : dists)
                for (double y : yaws)
                    for (int hands = 0; hands < 2; ++hands)
                        v.push_back(MakeClimb(h, s, d, y, hands != 0, false));
    for (double h : {0.6, 0.9, 1.5, 1.9}) // airborne climb (Locomotion 5): catch montages
        for (double d : {0.45, 0.8})
            v.push_back(MakeClimb(h, 3.0, d, 0.0, true, true));
    return v;
}

static std::vector<Case> VaultCases()
{
    std::vector<Case> v;
    for (double h : {0.55, 0.8, 1.0, 1.2})
        for (double depth : {0.1, 0.3, 0.55})
            for (double land : {0.0, 0.2})
                for (double s : {3.5, 5.0, 7.0})
                {
                    // ObstacleLengthCheck: offset < 0.6 + (2.0 - 0.6) * min(1, v / 8.5) + 0.05
                    const double range = 0.6 + 1.4 * std::min(1.0, s / 8.5) + 0.05;
                    for (double d : {0.5, 0.5 * (0.5 + range)})
                        for (double y : {-0.3, 0.0, 0.3})
                            if (h - land >= 0.5)
                                for (bool hands : {true, false}) // false = what the game sends for a vault
                                    v.push_back(MakeVault(h, depth, land, s, d, y, hands));
                }
    return v;
}

// TR-dll: wide vault (obstacle depth 0.6-2.0 m, the game's maxExtent 2.1): the table says Mantle for depth >= 59 cm, the planner
// routes the game vault to the Vault_1_0 montages (landing window to the game Destination).
static std::vector<Case> WideVaultCases()
{
    std::vector<Case> v;
    for (double h : {0.6, 0.9, 1.1})
        for (double depth : {0.7, 1.2, 2.0})
            for (double s : {3.5, 5.0, 7.0})
                for (double d : {0.5, 1.0})
                    for (double y : {-0.3, 0.0, 0.3})
                        for (bool hands : {true, false})
                            v.push_back(MakeVault(h, depth, 0.0, s, d, y, hands));
    return v;
}

// TR-dll: low hurdle (10-50 cm behind the edge: no table row, evaluated as the Hurdle row) over a thin obstacle.
static std::vector<Case> LowHurdleCases()
{
    std::vector<Case> v;
    for (double h : {0.15, 0.25, 0.35, 0.45})
        for (double depth : {0.1, 0.3})
            for (double s : {3.5, 5.0, 7.0})
                for (double d : {0.5, 1.0})
                    for (double y : {-0.3, 0.0, 0.3})
                        for (bool hands : {true, false})
                            v.push_back(MakeVault(h, depth, 0.0, s, d, y, hands));
    return v;
}

// Vehicle batch (TRAV-1 B / C, diag_traversal TESTS 5 / 6): a vault over a vehicle and a vault whose obstacle reaches far past the
// reported top surface go to the game's vault animation (Unsupported, reason "vehicle" / "deep"); the same vault over static
// geometry, a fence and a climb onto a vehicle keep their motion plans. Mutations UTPP_TRAVV2_MUTATION=1 (no vehicle rule) and 2 (no
// depth rule) must fail the respective check (tests/motion_traversal.cmake utpp_motion_traversal_mut1 / mut2).
static void VehicleRules(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    const std::string r(aRig);
    auto plan = [&](const Case& aC) { return PlanTraversal(aT, aF, aC.o, aC.c, GameTweaks{}, Config{}); };
    auto desc = [](const Plan& aP) {
        return std::string(ToString(aP.result)) + "(" + (aP.reason ? aP.reason : "") + ") " + (aP.montage ? aP.montage->name : "-");
    };
    // (5) depth 0.40, landing 0, 5 m/s, no hand data (what the game sends); height / capsule distance = the first of h 0.80 / 1.0 x
    // d 1.0 / 0.8 / 0.5 m whose static-geometry plan is accepted (the woman rig's gate rejects h 0.80), so the control is a real
    // motion Hurdle
    Case stat = MakeVault(0.80, 0.40, 0.0, 5.0, 1.0, 0.0, false);
    bool found = false;
    for (double h : {0.80, 1.0})
        for (double d : {1.0, 0.8, 0.5})
            if (!found)
            {
                stat = MakeVault(h, 0.40, 0.0, 5.0, d, 0.0, false);
                found = plan(stat).result == StartResult::Ok;
            }
    Case veh = stat;
    veh.o.kind = 1;
    const Plan pv = plan(veh), ps = plan(stat);
    std::printf("%s vehicle rule (%s): kind 1 -> %s, kind 0 -> %s\n", aRig, stat.tag.c_str(), desc(pv).c_str(), desc(ps).c_str());
    Check(pv.result == StartResult::Unsupported && std::string(pv.reason) == "vehicle",
          r + " (5) vault over a vehicle (kind 1) must be Unsupported(vehicle), got " + desc(pv));
    Check(ps.result == StartResult::Ok && ps.montage && ps.montage->action == "Hurdle" && std::string(ps.reason).empty(),
          r + " (5) control: the same vault over static geometry (kind 0) must stay an Ok Hurdle, got " + desc(ps));
    {
        Case other = stat; // another entity (kind 2) is not a vehicle
        other.o.kind = 2;
        const Plan po = plan(other);
        Check(po.result == ps.result && po.montage == ps.montage, r + " (5) kind 2 (other entity) must plan like kind 0, got " + desc(po));
        Config off;
        off.vehicleVaultToGame = false;
        const Plan pf = PlanTraversal(aT, aF, veh.o, veh.c, GameTweaks{}, off);
        Check(pf.result == ps.result && pf.montage == ps.montage, r + " (5) vehicleVaultToGame false: kind 1 must plan like kind 0, got " + desc(pf));
    }
    // climb (Mantle) onto a vehicle is unchanged (it looks right in game)
    {
        Case c0 = MakeClimb(1.45, 1.5, 0.7, 0.0, true, false);
        Case c1 = c0;
        c1.o.kind = 1;
        const Plan q0 = plan(c0), q1 = plan(c1);
        Check(q0.result == StartResult::Ok && q1.result == q0.result && q1.montage == q0.montage && q1.startFrame == q0.startFrame,
              r + " (5) climb onto a vehicle must plan exactly like onto static geometry, got " + desc(q1) + " vs " + desc(q0));
    }
    // (6) topExtent 0.40 (fits the Hurdle row) but obstacleEnd 1.60 m past topPoint along the facing: Unsupported(deep)
    {
        Case deep = stat;
        deep.o.obstacleEnd.y = deep.o.topPoint.y + 1.60;
        const Plan pd = plan(deep);
        std::printf("%s depth rule: obstacleEnd +1.60 -> %s\n", aRig, desc(pd).c_str());
        Check(pd.result == StartResult::Unsupported && std::string(pd.reason) == "deep",
              r + " (6) vault with obstacleEnd 1.60 m past topPoint must be Unsupported(deep), got " + desc(pd));
        Case edge = stat; // exactly at the threshold (0.90): not deep
        edge.o.obstacleEnd.y = edge.o.topPoint.y + 0.90;
        const Plan pe = plan(edge);
        Check(std::string(pe.reason) != "deep", r + " (6) obstacleEnd 0.90 m past topPoint is not 'deep', got " + desc(pe));
        // fence 0.30 / 0.30 stays an Ok Hurdle
        const Plan pfence = plan(MakeVault(1.0, 0.30, 0.0, 5.0, 0.8, 0.0, false));
        Check(pfence.result == StartResult::Ok && std::string(pfence.reason).empty(),
              r + " (6) fence (topExtent 0.30, obstacleEnd 0.30) must stay Ok, got " + desc(pfence));
    }
}

static std::string Describe(const Plan& aP)
{
    return std::string(ToString(aP.result)) + "(" + (aP.reason ? aP.reason : "") + ") " + (aP.montage ? aP.montage->name : "-") + " dec " +
           aP.decision.actionName;
}

// TR-dll vault routing: each new key off reproduces the old routing of the same case (the controls), on = the new route.
static void VaultRouting(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    const std::string r(aRig);
    const Case wide = MakeVault(0.9, 1.2, 0.0, 5.0, 1.0, 0.0, false); // wide obstacle, 1.2 m deep, 0.9 m high
    const Case low = MakeVault(0.3, 0.2, 0.0, 5.0, 0.8, 0.0, false);  // 30 cm curb
    const Case flat = MakeVault(0.05, 0.3, 0.0, 5.0, 0.8, 0.0, false); // 5 cm: below lowHurdleMinM
    auto plan = [&](const Case& aC, const Config& aCfg) { return PlanTraversal(aT, aF, aC.o, aC.c, GameTweaks{}, aCfg); };
    Config off;
    off.wideVault = false;
    off.lowHurdle = false;
    Config wideOn;
    wideOn.wideVault = true;
    const Plan wOn = plan(wide, wideOn), wOff = plan(wide, Config{}); // wideVault is off by default
    std::printf("%s routing: wide on -> %s | off -> %s\n", aRig, Describe(wOn).c_str(), Describe(wOff).c_str());
    Check(wOn.montage && wOn.montage->action == "Vault" && wOn.decision.actionName == "Vault" &&
              (wOn.result == StartResult::Ok || wOn.result == StartResult::Rejected),
          r + " wide vault (depth 1.2 m) must route to a Vault montage, got " + Describe(wOn));
    Check(wOff.result == StartResult::Unsupported && wOff.decision.actionName == "Mantle" && !wOff.montage,
          r + " wideVault off (default): a wide vault must be Unsupported (table Mantle) as before, got " + Describe(wOff));
    Config offWide;
    offWide.wideVault = false;
    Config offLow;
    offLow.lowHurdle = false;
    const Plan lOn = plan(low, Config{}), lOff = plan(low, offLow), lWideOff = plan(low, offWide);
    std::printf("%s routing: low on -> %s | off -> %s\n", aRig, Describe(lOn).c_str(), Describe(lOff).c_str());
    Check(lOn.montage && lOn.montage->action == "Hurdle" && lOn.decision.actionName == "Hurdle",
          r + " low hurdle (30 cm curb) must route to a Hurdle montage, got " + Describe(lOn));
    Check(lOff.result == StartResult::CheckFailed && !lOff.montage,
          r + " lowHurdle off: a 30 cm drop must be CheckFailed (no table row) as before, got " + Describe(lOff));
    Check(lWideOff.montage == lOn.montage && lWideOff.result == lOn.result,
          r + " wideVault off must not change a low hurdle, got " + Describe(lWideOff));
    const Plan fl = plan(flat, Config{});
    Check(!fl.montage && fl.result == StartResult::Unsupported, r + " a 5 cm vault stays Unsupported (curb, game), got " + Describe(fl));
    // wide vault over a vehicle stays with the game (vehicle rule first); a hurdle keeps the 'deep' rule
    Case wideVeh = wide;
    wideVeh.o.kind = 1;
    const Plan wv = plan(wideVeh, wideOn);
    Check(wv.result == StartResult::Unsupported && std::string(wv.reason) == "vehicle",
          r + " wide vault over a vehicle must stay Unsupported(vehicle), got " + Describe(wv));
    // the Vault montage ends at its touchdown on the game's Destination, not at the last window (mid-air)
    if (wOn.montage && wOn.result == StartResult::Ok)
    {
        const GameObstacle& o = wide.o;
        const V3 dest{o.obstacleEnd.x + o.inputDirection.x * 0.5, o.obstacleEnd.y + o.inputDirection.y * 0.5,
                      std::max(o.behindPoint.z, wide.c.pos.z)};
        Metrics m;
        Run(wOn, GameExpect(o, wide.c), 1.0 / 60.0, m);
        Check(m.landErr <= kDestMax && wOn.endFrame > wOn.windows.front().endFrame + 3,
              r + " wide vault: the hand-back is at the touchdown on the game Destination (land err " + std::to_string(m.landErr) + ", end frame " +
                  std::to_string(wOn.endFrame) + ")");
        (void)dest;
    }
}

// TR-dll identity: with every new key off (old minRate, fixed step limit, no wide vault / low hurdle) the original grid (speeds 0 / 1.5 / 4
// m/s, original vault cases) must still give exactly the pre-change accepted counts (216 / 126 / 108 / 588 woman, 630 man): the changes are
// all behind keys and do not touch the old routing.
// Start window and lead foot (Config::clampStartWindow / startWindowFallback / leadFootRow, all off by default): over the whole grid
// (climbs, vaults, low hurdles, wide vaults with their key on)
//  - with the window key on, every started plan's start time lies inside the montage's sampling range (start frame / fps within
//    [min, max] + 1e-6 s, or, for a range holding no frame, at most half a frame from its centre) unless the fallback key marked it;
//  - accepted plans per class are not fewer than with all keys off for the variants that keep the fallback or only rank by foot;
//  - with a known lead foot, a start whose planted foot ranks worse (other foot, or neither / both) is allowed only when no other montage
//    of the same decision gives a better rank under the same start rule (checked by planning each of them with forceMontage).
static bool StartInWindow(const Plan& aP)
{
    const StartWindow* w = FindStartWindow(aP.montage->name);
    if (!w)
        return false;
    const double t = static_cast<double>(aP.startFrame) / aP.montage->fps;
    if (t >= w->minS - 1e-6 && t <= w->maxS + 1e-6)
        return true;
    const bool frameInside = std::ceil(w->minS * aP.montage->fps - 1e-6) <= std::floor(w->maxS * aP.montage->fps + 1e-6);
    return !frameInside && std::fabs(t - 0.5 * (w->minS + w->maxS)) <= 0.5 / aP.montage->fps + 1e-9;
}

static void StartWindowAndFoot(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    struct Item
    {
        Case c;
        int cls;
        bool wide;
    };
    std::vector<Item> items;
    for (const Case& c : ClimbCases())
        items.push_back({c, GameExpect(c.o, c.c).climbClass, false});
    for (const Case& c : VaultCases())
        items.push_back({c, 3, false});
    for (const Case& c : WideVaultCases())
        items.push_back({c, 4, true});
    for (const Case& c : LowHurdleCases())
        items.push_back({c, 5, false});
    const std::string r(aRig);
    // variants: 0 keys off, 1 window only (no fallback), 2 window with fallback, 3 / 4 window with fallback + lead foot left / right,
    // 5 / 6 window only + lead foot left / right, 7 / 8 lead foot left / right without the window
    constexpr int kV = 9;
    auto windowOn = [](int v) { return v >= 1 && v <= 6; };
    auto fallbackOn = [](int v) { return v == 2 || v == 3 || v == 4; };
    auto footOf = [](int v) { return v < 3 ? 0 : ((v - 3) % 2 == 0 ? 1 : 2); };
    // the accepted set may not shrink: fallback variants and the foot-only variants (the window-only ones print their loss)
    auto accCheck = [&](int v) { return fallbackOn(v) || v == 7 || v == 8; };
    int acc[kV][6] = {}, inWin[kV] = {}, started[kV] = {}, rank[kV][3] = {}, outside[kV] = {};
    int rowRank[kV][2][3] = {}; // row-order starts (foot key off) ranked against a left / right lead foot, for the report
    int unjustified = 0;
    std::map<std::string, int> rejects[kV];
    for (const Item& it : items)
        for (int v = 0; v < kV; ++v)
        {
            Config cfg = g_baseCfg;
            cfg.wideVault = it.wide;
            cfg.clampStartWindow = windowOn(v);
            cfg.startWindowFallback = fallbackOn(v);
            cfg.leadFootRow = footOf(v) != 0;
            CapsuleState cs = it.c.c;
            cs.leadFoot = static_cast<uint8_t>(footOf(v));
            const Plan p = PlanTraversal(aT, aF, it.c.o, cs, GameTweaks{}, cfg);
            if (p.result != StartResult::Ok || !p.montage)
            {
                if (p.result == StartResult::Rejected)
                    ++rejects[v][std::string(p.rejectReason) + " " + (p.montage ? p.montage->name : std::string("-"))];
                continue;
            }
            ++acc[v][it.cls];
            ++started[v];
            const bool in = StartInWindow(p);
            inWin[v] += in ? 1 : 0;
            outside[v] += p.startOutsideWindow ? 1 : 0;
            Check(!p.startOutsideWindow || fallbackOn(v), r + " " + it.c.tag + ": fallback flag without the fallback key");
            if (windowOn(v) && !p.startOutsideWindow)
                Check(in, r + " " + it.c.tag + ": start frame " + std::to_string(p.startFrame) + " of " + p.montage->name +
                              " outside the sampling range");
            if (footOf(v) == 0)
            {
                for (uint8_t lf = 1; lf <= 2; ++lf)
                    ++rowRank[v][lf - 1][StartFootRank(*p.montage, p.startFrame, lf)];
                continue;
            }
            const int rk = StartFootRank(*p.montage, p.startFrame, cs.leadFoot);
            ++rank[v][rk];
            if (rk == 0)
                continue;
            // a worse-ranked start is allowed only when no montage of the decision gives a better rank under the same start rule
            bool justified = true;
            for (const auto& name : p.decision.montages)
            {
                if (name == p.montage->name || !aF.Find(name))
                    continue;
                Config f = cfg;
                f.leadFootRow = false;
                f.forceMontage = name;
                // the same start rule as the chosen plan: in-window plans are compared with in-window plans (the window outranks the foot)
                f.startWindowFallback = false;
                f.clampStartWindow = cfg.clampStartWindow && !p.startOutsideWindow;
                const Plan q = PlanTraversal(aT, aF, it.c.o, cs, GameTweaks{}, f);
                if (q.result == StartResult::Ok && q.montage && StartFootRank(*q.montage, q.startFrame, cs.leadFoot) < rk)
                    justified = false;
            }
            unjustified += justified ? 0 : 1;
            Check(justified, r + " " + it.c.tag + ": " + p.montage->name + " (foot rank " + std::to_string(rk) +
                                 ") chosen while a montage with a better start foot passes");
        }
    const char* vn[kV] = {"keys off",
                          "window only",
                          "window + fallback",
                          "window + fallback + left foot",
                          "window + fallback + right foot",
                          "window only + left foot",
                          "window only + right foot",
                          "left foot",
                          "right foot"};
    for (int v = 0; v < kV; ++v)
    {
        std::printf("%s start window [%s]: %d started, %d in range (%.1f %%), accepted High %d Mid %d Low %d vault %d wide %d low hurdle %d",
                    aRig, vn[v], started[v], inWin[v], 100.0 * inWin[v] / std::max(started[v], 1), acc[v][0], acc[v][1], acc[v][2],
                    acc[v][3], acc[v][4], acc[v][5]);
        if (fallbackOn(v))
            std::printf(", fallback (start past the window) %d", outside[v]);
        if (footOf(v) != 0)
            std::printf(", start foot: lead %d, unknown %d, other %d", rank[v][0], rank[v][1], rank[v][2]);
        else
            std::printf(", start foot vs a left / right lead: lead %d / %d, unknown %d / %d, other %d / %d", rowRank[v][0][0],
                        rowRank[v][1][0], rowRank[v][0][1], rowRank[v][1][1], rowRank[v][0][2], rowRank[v][1][2]);
        std::printf("\n");
        for (int k = 0; k < 6 && accCheck(v); ++k)
            Check(acc[v][k] >= acc[0][k], r + " " + vn[v] + " class " + std::to_string(k) + ": " + std::to_string(acc[v][k]) +
                                               " accepted < " + std::to_string(acc[0][k]) + " with the keys off");
        if (g_diag)
            for (const auto& [k, n] : rejects[v])
                std::printf("%s start window [%s]: rejected %d x %s\n", aRig, vn[v], n, k.c_str());
        if (footOf(v) != 0)
            Check(rank[v][0] > 0, r + " " + vn[v] + ": no start with the lead foot planted");
    }
    Check(unjustified == 0, r + ": lead foot ignored while a montage with a better start foot passes");
}

// Traversal starts recorded on the test course that the gate rejected (handed back to the game animation). The obstacle geometry
// is rebuilt from the course boxes and the recorded capsule position / facing / height / depth / speed:
//  - three Climbs onto a wall 2.5 m above a 1.0 m platform, started 0.1 s after a jump (capsule 0.55-0.68 m above the platform,
//    rising about 4 m/s): the airborne catch row is rejected (warp), a jump start must play the ground climb of the speed band;
//  - one running Vault over a 0.5 m deep box 1.2 m tall with a 1.0 m drop behind: both montages of the depth row are rejected
//    (warp), the other depth row's run Hurdle passes;
//  - two accepted vaults of the same run (controls: the new keys must not change them).
struct Station
{
    const char* tag;
    bool climb;
    V3 pos;
    double yawDeg, speed, h, faceY, faceDist, ext, depth, back;
    const char* want; // expected montage name prefix with the new keys
    const char* alt;  // expected Plan::alternative
};

static Case MakeStation(const Station& aS, bool aHands)
{
    Case k;
    const double yaw = aS.yawDeg * 3.14159265358979323846 / 180.0;
    const V3 fwd{-std::sin(yaw), std::cos(yaw), 0}, face{0, aS.faceY, 0};
    k.o.action = aS.climb ? GameAction::Climb : GameAction::Vault;
    k.o.topPoint = aS.pos + fwd * (aS.faceDist / (fwd.y * face.y));
    k.o.topPoint.z = aS.pos.z + aS.h;
    k.o.collisionNormal = face * -1.0;
    k.o.topExtent = aS.ext;
    k.o.obstacleEnd = k.o.topPoint + face * aS.depth;
    k.o.behindPoint = k.o.obstacleEnd + face * 0.1;
    k.o.behindPoint.z = k.o.topPoint.z - aS.back;
    k.o.inputDirection = fwd;
    k.o.hasHands = aHands;
    const V3 lat{face.y, -face.x, 0};
    k.o.leftHand = k.o.topPoint - lat * 0.22;
    k.o.rightHand = k.o.topPoint + lat * 0.22;
    k.c.pos = aS.pos;
    k.c.yaw = yaw;
    k.c.speed = aS.speed;
    if (aS.climb)
    {
        k.c.airborne = true;
        k.c.verticalSpeed = 4.0;
        k.c.haveTakeoff = true;
        k.c.takeoffZ = 378.1;
    }
    k.tag = std::string(aS.tag) + (aHands ? " hands" : "");
    return k;
}

static void RecordedStations(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    static const Station kStations[] = {
        {"climb 2.5 m, jump start standing", true, {1581.339, 2208.627, 378.645}, 4.5, 0.6, 1.95, 1, 0.473, 3.40, 3.39, 1.95,
         "AM_M_Neutral_Traversal_Climb_Start_2_5_stand_F", "jumpStart"},
        {"climb 2.5 m, jump start running", true, {1581.055, 2208.142, 378.783}, -4.5, 4.5, 1.82, 1, 0.958, 3.40, 3.39, 1.82,
         "AM_M_Neutral_Traversal_Climb_Start_2_5_run_F", "jumpStart"},
        {"climb 2.5 m, jump start walking", true, {1580.864, 2208.552, 378.647}, 4.5, 2.4, 1.95, 1, 0.548, 3.40, 3.39, 1.95,
         "AM_M_Neutral_Traversal_Climb_Start_2_5_walk_F", "jumpStart"},
        {"running vault 1.2 m", false, {1581.486, 2201.097, 377.100}, 153.3, 4.8, 1.20, -1, 0.497, 0.57, 0.51, 1.00,
         "AM_M_Neutral_Traversal_Hurdle_1_0_run_F_Lfoot", "depthRow"},
        {"running vault 1.0 m thin (control)", false, {1580.472, 2187.168, 377.100}, 2.3, 3.9, 1.00, 1, 0.832, 0.21, 0.20, 1.00,
         "AM_M_Neutral_Traversal_Hurdle_1_0_run_F_Lfoot", ""},
        {"running vault 1.0 m deep (control)", false, {1580.397, 2191.572, 377.100}, -3.2, 3.8, 1.00, 1, 0.528, 0.50, 0.50, 1.00,
         "AM_M_Neutral_Traversal_Hurdle_1_0_run_F_V2_Lfoot", ""},
    };
    const std::string r(aRig);
    Config off;
    off.jumpStartAsGround = false;
    off.rejectedFallback = false;
    for (const Station& st : kStations)
        for (int hands = 0; hands < (st.climb ? 2 : 1); ++hands)
        {
            const Case k = MakeStation(st, hands != 0);
            const std::string tag = r + " " + k.tag;
            const Plan before = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, off);
            const bool control = !st.alt[0];
            Check(before.result == (control ? StartResult::Ok : StartResult::Rejected),
                  tag + ": keys off -> " + ToString(before.result) + " (the recorded result)");
            Plan p;
            Metrics m60, m30;
            const bool ok = Evaluate(aT, aF, k, Config{}, p, m60, m30);
            std::printf("%s station [%s]: keys off %s(%s) %s -> %s(%s) %s alt %s, rate %.2f, warp-added %.3f / limit %.2f, "
                        "contact %.4f\n",
                        aRig, k.tag.c_str(), ToString(before.result), before.rejectReason,
                        before.montage ? before.montage->name.c_str() : "-", ToString(p.result), p.rejectReason,
                        p.montage ? p.montage->name.c_str() : "-", p.alternative, p.rate, p.gateWarpAdded, p.gateStepLimit,
                        m60.contact);
            Check(ok && p.montage, tag + ": not accepted");
            if (!ok || !p.montage)
                continue;
            Check(p.montage->name.rfind(st.want, 0) == 0, tag + ": montage " + p.montage->name + ", expected " + st.want);
            Check(std::string(p.alternative) == st.alt, tag + ": alternative '" + p.alternative + "', expected '" + st.alt + "'");
            if (control)
                Check(p.montage == before.montage && p.startFrame == before.startFrame && p.endFrame == before.endFrame,
                      tag + ": the new keys changed an accepted plan");
            const double lim = ExpectedStepLimit(k.c.speed, st.climb);
            Check(m60.contact <= kContactMax, tag + ": hand contact " + std::to_string(m60.contact));
            Check(m60.planarTick <= lim && m30.planarTick <= lim && m60.planarClip <= lim && m60.warpAdded <= lim,
                  tag + ": root step above the limit");
            Check(m60.doneCount == 1 && m60.justTraversedOnDone, tag + ": hand-back not exactly once");
            if (!control)
            {
                // the same start onto a vehicle (kind 1): neither alternative route, the recorded rejection / refusal stays
                Case veh = k;
                veh.o.kind = 1;
                const Plan v = PlanTraversal(aT, aF, veh.o, veh.c, GameTweaks{}, Config{});
                const Plan vOff = PlanTraversal(aT, aF, veh.o, veh.c, GameTweaks{}, off);
                Check(v.result == vOff.result && v.montage == vOff.montage && !v.alternative[0] && v.result != StartResult::Ok,
                      tag + ": the new keys changed a vehicle plan");
            }
            if (st.climb)
            {
                // jump start by height: the start moves on towards the height the capsule already has (never earlier than the
                // distance-aligned start, never past the FrontLedge window)
                Config byDistance;
                byDistance.jumpStartByHeight = false;
                const Plan d = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, byDistance);
                Check(d.result == StartResult::Ok && d.montage == p.montage && d.heightStartFrames == 0 &&
                          p.startFrame >= d.startFrame && p.startFrame - d.startFrame == p.heightStartFrames,
                      tag + ": jump start by height " + std::to_string(p.startFrame) + " vs by distance " + std::to_string(d.startFrame));
                std::printf("%s station [%s]: start frame by distance %d, by height %d (rise %.2f m), warp-added %.3f -> %.3f\n",
                            aRig, k.tag.c_str(), d.startFrame, p.startFrame, k.c.pos.z - k.c.takeoffZ, d.gateWarpAdded,
                            p.gateWarpAdded);
                Check(m60.durErr <= 1.0 / 60.0 + 1e-9, tag + ": hand-back time differs from the game climb time");
                Check(m60.destErr <= kDestMax, tag + ": does not end on the game destination");
                // a capsule that is not rising (falling / unknown) keeps the airborne catch row as the direct evaluation
                CapsuleState fall = k.c;
                fall.verticalSpeed = -3.0;
                Config direct = Config{};
                direct.rejectedFallback = false;
                const Plan q = PlanTraversal(aT, aF, k.o, fall, GameTweaks{}, direct);
                Check(q.montage && q.montage->name.find("_Catch_") != std::string::npos,
                      tag + ": falling start does not take the catch row");
                const Plan fb = PlanTraversal(aT, aF, k.o, fall, GameTweaks{}, Config{});
                Check(fb.result == StartResult::Ok && std::string(fb.alternative) == "ground",
                      tag + ": rejected catch does not fall back to the ground rows (" + ToString(fb.result) + ")");
                // no takeoff height (older feed): the height above the capsule picks the same ground row
                CapsuleState noTakeoff = k.c;
                noTakeoff.haveTakeoff = false;
                const Plan n = PlanTraversal(aT, aF, k.o, noTakeoff, GameTweaks{}, Config{});
                Check(n.result == StartResult::Ok && n.montage && n.montage->name.rfind(st.want, 0) == 0,
                      tag + ": jump start without a takeoff height");
            }
        }
}

// Config::dropVault: recorded starts before a 3.5 m drop behind a 1 m box (the game clamps its landing to the feet height, so
// the old input read a floor 1.0 m below the top). Key off or a floor within reach = the recorded Hurdle plan unchanged; key on
// with a deep floor = the table's Vault row (no back floor), ending at the last ledge window (no touchdown window), also with
// wideVault on.
static void DropVault(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    static const Station kDrops[] = {
        {"vault before a drop, running", false, {1581.096, 2211.750, 380.600}, 4.5, 3.9, 1.00, 1, 0.9, 0.21, 0.20, 1.00,
         "AM_M_Neutral_Traversal_Vault_1_0_run_F", ""},
        {"vault before a drop, standing", false, {1581.009, 2212.400, 380.600}, 2.2, 0.0, 1.00, 1, 0.5, 0.21, 0.20, 1.00,
         "AM_M_Neutral_Traversal_Vault_1_0_stand_F", ""},
        {"vault before a drop, walking", false, {1580.600, 2212.100, 380.600}, 4.5, 1.9, 1.00, 1, 0.6, 0.21, 0.20, 1.00,
         "AM_M_Neutral_Traversal_Vault_1_0_walk_F", ""},
    };
    const std::string r(aRig);
    for (const Station& st : kDrops)
    {
        Case k = MakeStation(st, false);
        const std::string tag = r + " " + k.tag;
        const Plan unmeasured = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, Config{});
        k.o.floorDepthM = 4.5;
        const Plan off = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, Config{});
        Config on;
        on.dropVault = true;
        const Plan p = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, on);
        std::printf("%s drop [%s]: key off %s | on %s start %d end %d, planar %.3f warp-added %.3f / %.2f", aRig, k.tag.c_str(),
                    Describe(off).c_str(), Describe(p).c_str(), p.startFrame, p.endFrame, p.gatePlanarStep, p.gateWarpAdded,
                    p.gateStepLimit);
        if (p.montage && !p.warped.empty())
        {
            const size_t e = static_cast<size_t>(std::clamp(p.endFrame, 0, static_cast<int>(p.warped.size()) - 1));
            const V3 end = p.warped[e].pos;
            const double ahead = end.y - k.o.topPoint.y;
            double apex = -1e9;
            for (size_t f = static_cast<size_t>(p.startFrame); f <= e; ++f)
                apex = std::max(apex, p.warped[f].pos.z - k.c.pos.z);
            std::printf(", root at hand-back %.2f m past the front edge, %.2f m above the feet (apex %.2f), clip %.2f s", ahead,
                        end.z - k.c.pos.z, apex, (p.endFrame - p.startFrame) / p.montage->fps);
        }
        std::printf("\n");
        if (p.montage && !p.warped.empty())
        {
            // the moment the game ended its own vault at these presses (recorded: running / standing 0.35 s, walking 0.43 s):
            // the montage is cut there, so the root must by then be over the obstacle and high, not still in front of it
            const double gameS = k.c.speed > 1.0 && k.c.speed < 2.5 ? 0.43 : 0.35;
            const double frame = std::min(p.startFrame + gameS * p.rate * p.montage->fps, static_cast<double>(p.endFrame));
            const V3 at = p.warped[static_cast<size_t>(std::clamp(static_cast<int>(frame), 0, static_cast<int>(p.warped.size()) - 1))].pos;
            std::printf("%s drop [%s]: rate %.2f; at the game's vault end (%.2f s) root %.2f m past the front edge, %.2f m above the feet\n",
                        aRig, k.tag.c_str(), p.rate, gameS, at.y - k.o.topPoint.y, at.z - k.c.pos.z);
            Check(at.y - k.o.topPoint.y >= 0.0 && at.z - k.c.pos.z >= 0.6,
                  tag + ": cut by the game's vault end while still in front of the obstacle");
        }
        Check(off.montage == unmeasured.montage && off.startFrame == unmeasured.startFrame && off.endFrame == unmeasured.endFrame &&
                  off.result == unmeasured.result && off.montage && off.montage->action == "Hurdle",
              tag + ": key off must keep the Hurdle plan whatever the measured floor, got " + Describe(off));
        Check(p.result == StartResult::Ok && p.montage && p.montage->name.rfind(st.want, 0) == 0 && p.decision.actionName == "Vault",
              tag + ": key on must take the " + st.want + " montage, got " + Describe(p));
        if (p.montage)
        {
            Check(p.windows.size() == p.montage->windows.size() && p.endFrame >= p.windows.back().endFrame &&
                      p.endFrame < motion_detail::VaultLandingFrame(*p.montage, p.windows.back().endFrame),
                  tag + ": no added window; hand-back after the last ledge window and before the touchdown-height frame");
            if (!p.warped.empty())
            {
                const V3 end = p.warped[static_cast<size_t>(std::clamp(p.endFrame, 0, static_cast<int>(p.warped.size()) - 1))].pos;
                Check(end.y - k.o.topPoint.y >= k.o.topExtent && end.z >= k.c.pos.z + 0.5,
                      tag + ": at the hand-back the root must be past the back edge and still high (no touchdown)");
            }
            Config both = on;
            both.wideVault = true;
            const Plan w = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, both);
            Check(w.montage == p.montage && w.endFrame == p.endFrame, tag + ": wideVault must not add a window to a drop vault");
        }
        if (p.result == StartResult::Ok)
        {
            Metrics m60;
            const Expect e = GameExpect(k.o, k.c);
            Run(p, e, 1.0 / 60.0, m60);
            Check(m60.doneCount == 1 && m60.justTraversedOnDone, tag + ": hand-back not exactly once");
            Check(m60.planarTick <= kStepMax && m60.warpAdded <= kStepMax, tag + ": root step above the limit");
        }
        Case flat = k;
        flat.o.floorDepthM = 1.20; // a floor within reach behind the box
        const Plan f = PlanTraversal(aT, aF, flat.o, flat.c, GameTweaks{}, on);
        Check(f.montage == unmeasured.montage && f.endFrame == unmeasured.endFrame && f.result == unmeasured.result,
              tag + ": a floor 1.2 m below the top must keep the Hurdle plan, got " + Describe(f));
        Case none = k;
        none.o.floorDepthM = kNoFloorDepthM;
        const Plan n = PlanTraversal(aT, aF, none.o, none.c, GameTweaks{}, on);
        Check(n.montage == p.montage && n.result == p.result, tag + ": no floor within the ray = drop");
        Case veh = k;
        veh.o.kind = 1;
        const Plan v = PlanTraversal(aT, aF, veh.o, veh.c, GameTweaks{}, on);
        Check(v.result == StartResult::Unsupported && std::string(v.reason) == "vehicle", tag + ": vehicle rule first");
    }
}

// Release tail and offset fade (finish traversal animations) on a running vault and a drop vault.
static void ReleaseRules(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    const std::string r(aRig);
    const ReleaseConfig rc;
    const Case k = MakeVault(1.0, 0.3, 0.0, 3.9, 0.8, 0.0);
    const Plan p = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, Config{});
    Check(p.result == StartResult::Ok && p.montage && !p.dropBehind, r + " release: running vault plan");
    if (p.result == StartResult::Ok && p.montage)
    {
        // the game releases 0.1 s before the end, the capsule 0.2 m behind and 0.4 m under the plan root
        const double fps = p.montage->fps, t0 = p.endClipTime - 0.1;
        const V3 atRelease{0.05, -0.2, motion_detail::Sample(p.warped, t0 * fps).pos.z -
                                           motion_detail::Sample(p.warped, p.endClipTime * fps).pos.z + 0.1};
        Check(TailTimeLeftS(p, t0) > rc.minTailS && TailTimeLeftS(p, p.endClipTime) < 1e-6, r + " release: tail time left");
        ReleaseTail tail;
        tail.Begin(p, atRelease, t0, rc);
        const V3 first = tail.Step(p, 0.0, t0);
        Check(Len(first - atRelease) < 1e-6, r + " release: the tail starts on the offset of the release");
        V3 prev = first, last = first;
        double maxStep = 0, elapsed = 0;
        for (int i = 1; i <= 12; ++i)
        {
            last = tail.Step(p, 1.0 / 60.0, std::min(t0 + i / 60.0, p.endClipTime));
            maxStep = std::max(maxStep, Len(last - prev));
            prev = last;
            elapsed += 1.0 / 60.0;
        }
        Check(std::fabs(last.z) < 1e-6 && maxStep < 0.2, r + " release: the height reaches 0 at the end without a step, max " +
                                                             std::to_string(maxStep));
        OffsetCarry carry;
        carry.Start(last, rc, tail.HorizontalLeftS());
        for (int i = 0; i < 90 && carry.active; ++i)
        {
            const V3 v = carry.Step(1.0 / 60.0);
            maxStep = std::max(maxStep, Len(v - prev));
            prev = v;
        }
        Check(!carry.active && Len(prev) < 1e-6 && maxStep < 0.2, r + " release: the rest fades to zero without a step");
        std::printf("%s release: offset at release %.3f m, tail + fade max step %.3f m per 1/60 s\n", aRig, Len(atRelease), maxStep);
    }
    OffsetCarry big;
    big.Start({0.0, 0.0, 1.1}, rc);
    Check(big.active && std::fabs(big.zS - rc.heightFadePerM * 1.1) < 1e-9 && std::fabs(big.Value().z - 1.1) < 1e-9,
          r + " release: a 1.1 m height left (drop vault) starts unchanged and fades over its length-based time");
    Plan drop = p;
    drop.dropBehind = true;
    Check(TailTimeLeftS(drop, 0.2) == 0.0, r + " release: a drop vault has no tail");
    TailInputs in;
    in.velY = 3.9;
    Check(!TailAbortReason(in, rc)[0], r + " release: running on keeps the tail");
    auto why = [&](TailInputs x) { return std::string(TailAbortReason(x, rc)); };
    TailInputs x = in;
    x.velY = 0.0;
    x.velX = 3.9;
    Check(why(x) == "turn", r + " release: a 90 degree turn ends the tail");
    x.turnConfirmed = false;
    Check(why(x).empty() && TailTurned(x, rc), r + " release: a turn that has not lasted yet keeps the tail");
    x = in;
    x.velY = 0.0;
    Check(why(x).empty(), r + " release: standing still keeps the tail");
    x = in;
    x.groundOrFall = false;
    Check(why(x) == "movement", r + " release: a jump / slide ends the tail");
    x = in;
    x.weaponBusy = true;
    Check(why(x) == "weapon", r + " release: a weapon action ends the tail");
    x = in;
    x.crouch = true;
    Check(why(x) == "crouch", r + " release: crouching ends the tail");
    x = in;
    x.newTraversal = true;
    Check(why(x) == "traversal", r + " release: a new traversal ends the tail");
    x = in;
    x.capsuleDropM = 0.2;
    Check(why(x).empty(), r + " release: a 0.2 m step down keeps the tail");
    x.capsuleDropM = 0.6;
    Check(why(x) == "fall", r + " release: a 0.6 m fall ends the tail");
    x = in;
    x.elapsedS = rc.maxTailS + 0.01;
    Check(why(x) == "time", r + " release: the tail is bounded in time");
}

// Plans equal field by field, the warped root track included (an option that is off must not change a plan).
static bool SamePlan(const Plan& aA, const Plan& aB)
{
    if (aA.result != aB.result || std::string(aA.reason) != aB.reason || aA.montage != aB.montage ||
        aA.decision.actionName != aB.decision.actionName || aA.startFrame != aB.startFrame || aA.endFrame != aB.endFrame ||
        aA.endClipTime != aB.endClipTime || aA.rate != aB.rate || aA.windows.size() != aB.windows.size() ||
        aA.gatePlanarStep != aB.gatePlanarStep || aA.gateWarpAdded != aB.gateWarpAdded || aA.dropBehind != aB.dropBehind ||
        aA.dropFinish != aB.dropFinish || aA.trueDepth != aB.trueDepth || std::string(aA.alternative) != aB.alternative ||
        aA.warped.size() != aB.warped.size() || aA.windowTargets.size() != aB.windowTargets.size())
        return false;
    for (size_t i = 0; i < aA.windowTargets.size(); ++i)
        if (aA.windowTargets[i].x != aB.windowTargets[i].x || aA.windowTargets[i].y != aB.windowTargets[i].y ||
            aA.windowTargets[i].z != aB.windowTargets[i].z)
            return false;
    for (size_t i = 0; i < aA.warped.size(); ++i)
        if (aA.warped[i].pos.x != aB.warped[i].pos.x || aA.warped[i].pos.y != aB.warped[i].pos.y ||
            aA.warped[i].pos.z != aB.warped[i].pos.z || aA.warped[i].yaw != aB.warped[i].yaw)
            return false;
    return true;
}

// A vault whose topExtent differs from its depth along the facing (MakeVault ties obstacleEnd to topExtent).
static Case MakeShallowVault(double aH, double aExtent, double aDepth, double aSpeed, double aDist)
{
    Case k = MakeVault(aH, aExtent, 0.0, aSpeed, aDist, 0.0, false);
    k.o.obstacleEnd = k.o.topPoint + V3{0, aDepth, 0};
    k.o.behindPoint = V3{k.o.obstacleEnd.x, k.o.obstacleEnd.y + 0.3, 0.0};
    char b[160];
    std::snprintf(b, sizeof b, "vault h %.2f ext %.2f depth %.2f v %.1f", aH, aExtent, aDepth, aSpeed);
    k.tag = b;
    return k;
}

// Config::trueDepthVault: off = every plan bit-identical; on = a game vault reported wide (topExtent >= 0.59) over a block shallow
// along the facing (< 0.59) takes the Hurdle row with that depth as the back edge; a block that is wide both ways stays Unsupported.
static void TrueDepthVault(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    const std::string r(aRig);
    Config on;
    on.trueDepthVault = true;
    auto plan = [&](const Case& aC, const Config& aCfg) { return PlanTraversal(aT, aF, aC.o, aC.c, GameTweaks{}, aCfg); };
    // not applicable: identical plans for the grid vaults, the wide grid and the climbs (topExtent = depth along the facing)
    int same = 0, n = 0;
    std::vector<Case> all = VaultCases();
    for (const Case& c : WideVaultCases())
        all.push_back(c);
    for (const Case& c : ClimbCases())
        all.push_back(c);
    for (const Case& c : all)
    {
        ++n;
        const Plan a = plan(c, Config{}), b = plan(c, on);
        if (SamePlan(a, b))
            ++same;
        else
            std::printf("%s true depth: changed %s: %s -> %s\n", aRig, c.tag.c_str(), Describe(a).c_str(), Describe(b).c_str());
    }
    Check(same == n, r + " true depth: obstacles whose topExtent equals the depth along the facing must plan identically (" +
                         std::to_string(same) + " of " + std::to_string(n) + ")");
    // the logged events: ext 0.78 / depth 0.29 at a sprint, ext 0.66 / 0.50, 0.60 / 0.44 and 0.63 / 0.50 at run and sprint
    struct Shallow
    {
        double h, ext, depth, speed;
    };
    static const Shallow kShallow[] = {{1.00, 0.78, 0.29, 8.2}, {1.20, 0.66, 0.50, 3.9}, {1.00, 0.60, 0.44, 3.9},
                                       {1.20, 0.63, 0.50, 8.3}, {1.00, 0.78, 0.29, 3.9}, {1.00, 0.78, 0.29, 1.5}};
    for (const Shallow& s : kShallow)
    {
        const Case k = MakeShallowVault(s.h, s.ext, s.depth, s.speed, 0.8);
        const std::string tag = r + " true depth [" + k.tag + "]";
        const Plan off = plan(k, Config{}), p = plan(k, on);
        Config offExplicit;
        offExplicit.trueDepthVault = false;
        Check(SamePlan(off, plan(k, offExplicit)), tag + ": key off must be the default plan");
        Check(off.result == StartResult::Unsupported && off.decision.actionName == "Mantle" && !off.trueDepth,
              tag + ": key off must stay Unsupported (table Mantle), got " + Describe(off));
        std::printf("%s true depth [%s]: off %s | on %s alt '%s' depth %.2f end %d rate %.2f planar %.3f warp %.3f\n", aRig,
                    k.tag.c_str(), Describe(off).c_str(), Describe(p).c_str(), p.alternative, p.tableDepthM, p.endFrame, p.rate,
                    p.gatePlanarStep, p.gateWarpAdded);
        Check(p.trueDepth && std::fabs(p.tableDepthM - s.depth) < 1e-9 && p.decision.actionName == "Hurdle" &&
                  p.result != StartResult::Unsupported && p.montage && p.montage->action == "Hurdle",
              tag + ": key on must take the Hurdle row with the depth along the facing, got " + Describe(p));
        // no BackLedge target past the obstacle's real back edge (the window's hand offset aside)
        if (p.montage)
            for (size_t w = 0; w < p.montage->windows.size() && w < p.windowTargets.size(); ++w)
                if (p.montage->windows[w].target == "BackLedge")
                    Check(p.windowTargets[w].y <= k.o.obstacleEnd.y + 0.25,
                          tag + ": BackLedge target lies past the obstacle's back edge");
        if (p.result == StartResult::Ok)
        {
            Metrics m60;
            Run(p, GameExpect(k.o, k.c), 1.0 / 60.0, m60);
            Check(m60.doneCount == 1 && m60.planarTick <= kStepMax && m60.warpAdded <= kStepMax,
                  tag + ": accepted plan breaks the step limit or the hand-back");
        }
        else
            Check(p.result == StartResult::Rejected && p.reason[0], tag + ": a plan that is not Ok must be a gate rejection");
        // a drop behind it: the drop rule decides, the true depth is not used
        Case drop = k;
        drop.o.floorDepthM = 4.5;
        Config dropOn;
        dropOn.dropVault = true;
        Config dropBoth = dropOn;
        dropBoth.trueDepthVault = true;
        Check(SamePlan(plan(drop, dropOn), plan(drop, dropBoth)), tag + ": a drop vault must ignore the true depth");
        Case veh = k;
        veh.o.kind = 1;
        const Plan v = plan(veh, on);
        Check(v.result == StartResult::Unsupported && std::string(v.reason) == "vehicle", tag + ": vehicle rule first");
    }
    // wide both ways (logged ext 2.09 / depth 2.00): still Unsupported
    const Case wide = MakeShallowVault(1.00, 2.09, 2.00, 8.2, 0.8);
    const Plan w = plan(wide, on);
    Check(w.result == StartResult::Unsupported && w.decision.actionName == "Mantle" && !w.trueDepth,
          r + " true depth: a block 2.0 m deep along the facing must stay Unsupported, got " + Describe(w));
    // depth along the facing not positive (bad obstacleEnd): topExtent as before
    const Case bad = MakeShallowVault(1.00, 0.78, -0.10, 8.2, 0.8);
    Check(SamePlan(plan(bad, Config{}), plan(bad, on)), r + " true depth: a non-positive depth along the facing keeps topExtent");
}

// A vault started very obliquely at the side of a box (logged: course 68-70 deg off the facing, sprint): the game's obstacleEnd lies
// on the course (topExtent along the course), so the depth along the facing is only topExtent * cos(off), and the landing
// (obstacleEnd + inputDirection * forwardStep) lies topExtent * sin(off) to the side of the facing line.
static Case MakeObliqueVault(double aH, double aExtent, double aOffDeg, double aSpeed, double aDist)
{
    const double off = aOffDeg * 3.14159265358979323846 / 180.0;
    Case k;
    k.o.action = GameAction::Vault;
    k.c.pos = {0, 0, 0};
    k.c.yaw = off; // facing = +Y (yaw 0); course = forward(off)
    k.c.speed = aSpeed;
    const V3 course{-std::sin(off), std::cos(off), 0};
    k.o.topPoint = V3{course.x * aDist / course.y, aDist, aH}; // the hit point on the course, aDist from the face along the facing
    k.o.collisionNormal = {0, -1, 0};
    k.o.topExtent = aExtent;
    k.o.obstacleEnd = k.o.topPoint + course * aExtent;
    k.o.behindPoint = V3{k.o.obstacleEnd.x + course.x * 0.3, k.o.obstacleEnd.y + course.y * 0.3, 0.0};
    k.o.inputDirection = course;
    k.o.hasHands = false;
    char b[160];
    std::snprintf(b, sizeof b, "oblique vault h %.2f ext %.2f off %.1f v %.1f", aH, aExtent, aOffDeg, aSpeed);
    k.tag = b;
    return k;
}

// Config::trueDepthVault at an oblique start (the logged corner of a 1 m box beside a tall stack, Female sprint at 7.0-7.1 m/s, true
// depth 0.57-0.70 = topExtent 1.58-1.86 * cos 68 deg; and the shallow block at 42-44 deg that the key was made for), planned with the
// options the DLL sets by default. Nothing of the box's top along the course is measured for a non-vehicle obstacle (the hood lanes
// are traced for vehicles only), so the course part past the true-depth back edge cannot be checked for clearance: an oblique corner
// must never be Ok (the vault verdict refuses it and the game climbs), the shallow block keeps its Hurdle.
static void ObliqueTrueDepth(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    const std::string r(aRig);
    Config dll; // the DLL's defaults (MotionDriver TravPlanInputsLocked)
    dll.trueDepthVault = true;
    dll.dropVaultFinish = true;
    dll.leadFootRow = true;
    dll.clampStartWindow = true;
    dll.vehicleHoodSlide = true;
    auto depthOf = [](const Case& aC) { return FacingDepthM(aC.o); };
    // the logged corner event: ext 1.81, depth along the facing 0.68 (face 90, course 158)
    {
        const Case k = MakeObliqueVault(1.00, 1.81, 68.0, 7.1, 0.5);
        Check(std::fabs(depthOf(k) - 0.68) < 0.005, r + " oblique: the logged corner geometry must give depth 0.68 along the facing");
        for (uint8_t foot = 0; foot <= 2; ++foot)
        {
            Case kf = k;
            kf.c.leadFoot = foot;
            Plan p;
            const VaultVerdict v = PlanVaultVerdict(aT, aF, kf.o, kf.c, GameTweaks{}, dll, &p);
            std::printf("%s oblique [%s foot %d]: %s depth %.2f true %d verdict %d\n", aRig, k.tag.c_str(), foot, Describe(p).c_str(),
                        p.tableDepthM, p.trueDepth ? 1 : 0, static_cast<int>(v));
            Check(p.result == StartResult::Unsupported && p.decision.actionName == "Mantle" && !p.trueDepth &&
                      v == VaultVerdict::GameAnimation,
                  r + " oblique [" + k.tag + "]: a true depth of 0.68 (past the 0.59 edge) must stay the table's Mantle, refused, got " +
                      Describe(p));
        }
    }
    // the same corner reported with the true depth just under the edge, at every speed row and lead foot, and the steeper logged
    // corner (ext 1.27, depth 0.44): never Ok
    struct Corner
    {
        double ext, off, dist;
    };
    static const Corner kCorner[] = {{1.58, 68.7, 0.5}, {1.58, 68.6, 0.3}, {1.27, 69.7, 0.5}, {1.86, 68.0, 0.5}, {1.58, 68.7, 0.8}};
    static const double kSpeed[] = {7.1, 5.0, 3.8, 2.5, 1.6, 0.0};
    int corners = 0;
    for (const Corner& cr : kCorner)
        for (double v : kSpeed)
            for (uint8_t foot = 0; foot <= 2; ++foot)
            {
                Case k = MakeObliqueVault(1.00, cr.ext, cr.off, v, cr.dist);
                k.c.leadFoot = foot;
                Plan p;
                const VaultVerdict vd = PlanVaultVerdict(aT, aF, k.o, k.c, GameTweaks{}, dll, &p);
                ++corners;
                if (foot == 0)
                    std::printf("%s oblique [%s d %.2f]: %s depth %.2f true %d planar %.3f warp %.3f verdict %d\n", aRig,
                                k.tag.c_str(), cr.dist, Describe(p).c_str(), p.tableDepthM, p.trueDepth ? 1 : 0, p.gatePlanarStep,
                                p.gateWarpAdded, static_cast<int>(vd));
                Check(p.result != StartResult::Ok && vd == VaultVerdict::GameAnimation,
                      r + " oblique [" + k.tag + " foot " + std::to_string(foot) + "]: a corner crossed " +
                          std::to_string(cr.ext) + " m along the course must not be played, got " + Describe(p));
                // under the 0.59 edge the true depth applies: refused by the oblique rule before any gate or fallback
                if (FacingDepthM(k.o) < dll.trueDepthEdgeM)
                    Check(p.result == StartResult::Unsupported && std::string(p.reason) == "oblique" && p.trueDepth,
                          r + " oblique [" + k.tag + "]: a true-depth corner must be Unsupported(oblique), got " + Describe(p));
            }
    std::printf("%s oblique: %d corner plans refused\n", aRig, corners);
    // the same corners with Config::wideVault on (off in the DLL): the wide path must not plan them either
    {
        Config wideCfg = dll;
        wideCfg.wideVault = true;
        for (const Corner& cr : kCorner)
            for (double v : kSpeed)
            {
                const Case k = MakeObliqueVault(1.00, cr.ext, cr.off, v, cr.dist);
                Plan p;
                const VaultVerdict vd = PlanVaultVerdict(aT, aF, k.o, k.c, GameTweaks{}, wideCfg, &p);
                Check(p.result != StartResult::Ok && vd == VaultVerdict::GameAnimation,
                      r + " oblique wide [" + k.tag + "]: a corner crossed " + std::to_string(cr.ext) +
                          " m along the course must not be played with wideVault on, got " + Describe(p));
            }
    }
    // the shallow block the key was made for (logged: ext 0.66 / 0.70, depth 0.50, 42-44 deg, run 3.8-3.9): Hurdle kept
    static const Corner kBlock[] = {{0.66, 41.7, 0.5}, {0.70, 43.8, 0.5}};
    for (const Corner& cr : kBlock)
    {
        const Case k = MakeObliqueVault(1.20, cr.ext, cr.off, 3.9, cr.dist);
        Plan p;
        const VaultVerdict vd = PlanVaultVerdict(aT, aF, k.o, k.c, GameTweaks{}, dll, &p);
        std::printf("%s oblique block [%s]: %s depth %.2f true %d verdict %d\n", aRig, k.tag.c_str(), Describe(p).c_str(), p.tableDepthM,
                    p.trueDepth ? 1 : 0, static_cast<int>(vd));
        Check(p.trueDepth && p.decision.actionName == "Hurdle" && p.result == StartResult::Ok && vd == VaultVerdict::Montage,
              r + " oblique block [" + k.tag + "]: the shallow block must keep its Hurdle, got " + Describe(p));
    }
    // the deep box (logged wide box: ext 2.09, depth 2.00 along a straight course): refused
    {
        const Case k = MakeObliqueVault(1.00, 2.09, 17.0, 7.1, 0.5);
        Plan p;
        const VaultVerdict vd = PlanVaultVerdict(aT, aF, k.o, k.c, GameTweaks{}, dll, &p);
        Check(std::fabs(depthOf(k) - 2.00) < 0.005, r + " oblique: the v06 geometry must give depth 2.00 along the facing");
        Check(p.result == StartResult::Unsupported && !p.trueDepth && vd == VaultVerdict::GameAnimation,
              r + " oblique [" + k.tag + "]: the 2 m deep box must stay refused, got " + Describe(p));
    }
}

// Vault verdict (option traversal.noClipVault, PlanVaultVerdict): 0 where the start of the game vault would hand it to the game's own
// vault animation, 1 where the motion montage plays, 2 for a vault over a vehicle; always the verdict of the plan PlanTraversal returns
// for the same inputs. Prints how many grid vaults would be refused (verdict 0) and the time of one plan.
static void VaultVerdicts(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    const std::string r(aRig);
    const Config cfg; // the driver's defaults (finish clip, jump start, rejected fallback on; true depth / drop vault off)
    auto verdict = [&](const Case& aC, const Config& aCfg, Plan* aP = nullptr) {
        return PlanVaultVerdict(aT, aF, aC.o, aC.c, GameTweaks{}, aCfg, aP);
    };
    // the logged block: 1 m high, 2.0 m deep along the course, topExtent 2.06-2.09, sprint / run
    for (const Case& k : {MakeShallowVault(1.00, 2.09, 2.00, 8.2, 0.8), MakeShallowVault(1.00, 2.06, 1.99, 6.7, 1.2),
                          MakeShallowVault(1.00, 2.08, 2.00, 3.8, 0.8)})
    {
        Plan p;
        const VaultVerdict v = verdict(k, cfg, &p);
        Check(v == VaultVerdict::GameAnimation && p.result == StartResult::Unsupported && p.decision.actionName == "Mantle",
              r + " verdict [" + k.tag + "]: a block 2 m deep must be refused (0, table Mantle), got " + std::to_string(int(v)) + " " +
                  Describe(p));
        Case veh = k;
        veh.o.kind = 1;
        Check(verdict(veh, cfg) == VaultVerdict::Vehicle, r + " verdict [" + k.tag + "]: over a vehicle it stays the game's (2)");
        Case other = k;
        other.o.kind = 2;
        Check(verdict(other, cfg) == VaultVerdict::GameAnimation, r + " verdict [" + k.tag + "]: another entity is refused like geometry");
    }
    // a normal hurdle block (1.0 / 1.2 m high, 0.2-0.5 m deep) at walk, run and sprint: the motion montage plays
    for (const Case& k : {MakeVault(1.0, 0.2, 0.0, 3.9, 0.8, 0.0, false), MakeVault(1.0, 0.45, 0.0, 3.9, 0.8, 0.0, false),
                          MakeVault(1.2, 0.5, 0.0, 6.7, 1.2, 0.0, false), MakeVault(1.0, 0.2, 0.0, 1.6, 0.6, 0.0, false)})
    {
        Plan p;
        const VaultVerdict v = verdict(k, cfg, &p);
        Check(v == VaultVerdict::Montage && p.result == StartResult::Ok && p.montage && p.montage->action == "Hurdle",
              r + " verdict [" + k.tag + "]: a hurdle block must play the montage (1), got " + std::to_string(int(v)) + " " + Describe(p));
        Case veh = k;
        veh.o.kind = 1;
        Check(verdict(veh, cfg) == VaultVerdict::Vehicle, r + " verdict [" + k.tag + "]: over a vehicle it stays the game's (2)");
    }
    // a vault into a drop with the drop option on (the default menu value): the vault-and-fall montage plays
    {
        Case k = MakeVault(1.0, 0.2, 0.0, 3.9, 0.9, 0.0, false);
        k.o.floorDepthM = 4.5;
        Config drop = cfg;
        drop.dropVault = true;
        Plan p;
        const VaultVerdict v = verdict(k, drop, &p);
        std::printf("%s verdict [%s, drop 4.5 m]: %d %s\n", aRig, k.tag.c_str(), int(v), Describe(p).c_str());
        Check(v == VaultVerdict::Montage, r + " verdict: a vault into a drop must play the montage (1), got " + Describe(p));
    }
    // the verdict is the plan's: over the grids, VaultVerdictOf(plan) equals PlanVaultVerdict and only Ok plans count as 1
    struct Grid
    {
        const char* name;
        std::vector<Case> cases;
    };
    const Grid grids[] = {{"vault", VaultCases()}, {"wide vault", WideVaultCases()}, {"low hurdle", LowHurdleCases()}};
    for (const Grid& g : grids)
    {
        int n = 0, refused = 0, mismatch = 0;
        std::map<std::string, int> why;
        for (const Case& c : g.cases)
        {
            ++n;
            Plan p;
            const VaultVerdict v = verdict(c, cfg, &p);
            const Plan q = PlanTraversal(aT, aF, c.o, c.c, GameTweaks{}, cfg);
            if (v != VaultVerdictOf(c.o, cfg, q) || (v == VaultVerdict::Montage) != (q.result == StartResult::Ok))
                ++mismatch;
            if (v == VaultVerdict::GameAnimation)
            {
                ++refused;
                ++why[std::string(ToString(p.result)) + "(" + (p.reason && p.reason[0] ? p.reason : "-") + ")"];
            }
        }
        std::printf("%s verdict %s grid: %d of %d refused (0)", aRig, g.name, refused, n);
        for (const auto& [k, c] : why)
            std::printf(" %s %d", k.c_str(), c);
        std::printf("\n");
        Check(mismatch == 0, r + " verdict " + g.name + " grid: the verdict must be the plan's (" + std::to_string(mismatch) + " differ)");
    }
    // cost of one verdict (one PlanTraversal): the deep block and a hurdle
    for (const Case& k : {MakeShallowVault(1.00, 2.09, 2.00, 8.2, 0.8), MakeVault(1.0, 0.2, 0.0, 3.9, 0.8, 0.0, false)})
    {
        const int reps = 50;
        const auto t0 = std::chrono::steady_clock::now();
        int sink = 0;
        for (int i = 0; i < reps; ++i)
            sink += int(verdict(k, cfg));
        const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / reps;
        std::printf("%s verdict cost [%s]: %.1f us per call (verdict %d)\n", aRig, k.tag.c_str(), us, sink / reps);
    }
}

// Config::dropVaultFinish on the recorded drop stations: off = identical plans; on = the hand-back moves on to the first searchable
// exit frame of the montage (rate, start and the vault part unchanged), the plan keeps a release tail, and the tail is not ended by
// the fall (the other aborts unchanged).
static void DropVaultFinish(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    static const Station kDrops[] = {
        {"vault before a drop, running", false, {1581.096, 2211.750, 380.600}, 4.5, 3.9, 1.00, 1, 0.9, 0.21, 0.20, 1.00, "", ""},
        {"vault before a drop, standing", false, {1581.009, 2212.400, 380.600}, 2.2, 0.0, 1.00, 1, 0.5, 0.21, 0.20, 1.00, "", ""},
        {"vault before a drop, walking", false, {1580.600, 2212.100, 380.600}, 4.5, 1.9, 1.00, 1, 0.6, 0.21, 0.20, 1.00, "", ""},
        {"vault before a drop, sprinting", false, {1581.096, 2211.750, 380.600}, 4.5, 7.8, 1.00, 1, 0.9, 0.21, 0.20, 1.00, "", ""},
    };
    constexpr int kExitFrame = 38; // first searchable exit row of the running vault-and-fall clip in the game data (1.267 s at 30 fps)
    const std::string r(aRig);
    std::vector<int> exits(aF.montages.size(), -1);
    for (size_t i = 0; i < aF.montages.size(); ++i)
        if (aF.montages[i].name.find("_Vault_1_0_") != std::string::npos)
            exits[i] = kExitFrame;
    const ReleaseConfig rc;
    for (const Station& st : kDrops)
    {
        Case k = MakeStation(st, false);
        k.o.floorDepthM = 4.5;
        const std::string tag = r + " drop finish [" + k.tag + "]";
        Config drop;
        drop.dropVault = true;
        Config offWithFrames = drop;
        offWithFrames.exitSearchFrames = &exits;
        Config on = offWithFrames;
        on.dropVaultFinish = true;
        Config onUnknown = drop;
        onUnknown.dropVaultFinish = true;
        const Plan off = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, drop);
        const Plan p = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, on);
        const Plan u = PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, onUnknown);
        std::printf("%s drop finish [%s]: off %s start %d end %d rate %.2f | on %s start %d end %d rate %.2f planar %.3f warp %.3f\n",
                    aRig, k.tag.c_str(), Describe(off).c_str(), off.startFrame, off.endFrame, off.rate, Describe(p).c_str(),
                    p.startFrame, p.endFrame, p.rate, p.gatePlanarStep, p.gateWarpAdded);
        Check(SamePlan(off, PlanTraversal(aT, aF, k.o, k.c, GameTweaks{}, offWithFrames)),
              tag + ": key off must plan identically with the exit frames given");
        Check(off.result == StartResult::Ok && off.dropBehind && !off.dropFinish && TailTimeLeftS(off, 0.0) == 0.0,
              tag + ": key off: an accepted drop vault without a tail, got " + Describe(off));
        if (!off.montage || off.result != StartResult::Ok)
            continue;
        Check(p.montage == off.montage && p.startFrame == off.startFrame && p.rate == off.rate && p.dropFinish,
              tag + ": key on keeps the montage, the start and the rate");
        Check(p.endFrame == std::min(std::max(off.endFrame, kExitFrame), p.montage->frames - 1) && p.endFrame >= kExitFrame,
              tag + ": key on must hand back at the first searchable exit frame, got " + std::to_string(p.endFrame));
        bool vaultPart = p.warped.size() == off.warped.size();
        for (int f = 0; vaultPart && f <= off.endFrame && f < static_cast<int>(p.warped.size()); ++f)
            vaultPart = p.warped[static_cast<size_t>(f)].pos.x == off.warped[static_cast<size_t>(f)].pos.x &&
                        p.warped[static_cast<size_t>(f)].pos.y == off.warped[static_cast<size_t>(f)].pos.y &&
                        p.warped[static_cast<size_t>(f)].pos.z == off.warped[static_cast<size_t>(f)].pos.z;
        Check(vaultPart, tag + ": the vault part of the root track must not change");
        Check(u.dropFinish && u.endFrame == off.endFrame && u.rate == off.rate,
              tag + ": an unknown exit frame keeps the hand-back frame and only adds the tail");
        Check(p.result == StartResult::Ok, tag + ": key on must stay accepted (gate), got " + Describe(p));
        if (p.result == StartResult::Ok)
        {
            Metrics m60;
            Run(p, GameExpect(k.o, k.c), 1.0 / 60.0, m60);
            Check(m60.doneCount == 1 && m60.justTraversedOnDone && m60.planarTick <= kStepMax && m60.warpAdded <= kStepMax,
                  tag + ": hand-back once and root steps within the limit");
            // the game ends its vault 0.27 s after the start (logged): the tail plays the rest of the montage
            const double tRelease = static_cast<double>(p.startFrame) / p.montage->fps + 0.27 * p.rate;
            const double left = TailTimeLeftS(p, tRelease);
            std::printf("%s drop finish [%s]: tail after a release 0.27 s in: %.3f s\n", aRig, k.tag.c_str(), left);
            Check(left > rc.minTailS && left < rc.maxTailS,
                  tag + ": a release 0.27 s in must leave a tail within the tail limit, got " + std::to_string(left));
        }
    }
    // tail aborts of a drop vault tail: the fall goes on, the other reasons stay
    TailInputs in;
    in.velY = 4.0;
    in.dropFinish = true;
    in.capsuleDropM = 2.5;
    Check(!TailAbortReason(in, rc)[0], r + " drop finish: the fall does not end a drop vault tail");
    TailInputs x = in;
    x.groundOrFall = false;
    Check(std::string(TailAbortReason(x, rc)) == "movement", r + " drop finish: a jump still ends the tail");
    x = in;
    x.velY = 0.0;
    x.velX = 4.0;
    Check(std::string(TailAbortReason(x, rc)) == "turn", r + " drop finish: a turn still ends the tail");
    x = in;
    x.elapsedS = rc.maxTailS + 0.01;
    Check(std::string(TailAbortReason(x, rc)) == "time", r + " drop finish: the tail is still bounded in time");
    x = in;
    x.weaponBusy = true;
    Check(std::string(TailAbortReason(x, rc)) == "weapon", r + " drop finish: a weapon action still ends the tail");
    x = in;
    x.dropFinish = false;
    Check(std::string(TailAbortReason(x, rc)) == "fall", r + " drop finish: without the flag the fall ends the tail as before");
    // a vault with a floor behind it: the key changes nothing
    const Case hurdle = MakeVault(1.0, 0.3, 0.0, 3.9, 0.8, 0.0);
    Config hOn;
    hOn.dropVault = true;
    hOn.exitSearchFrames = &exits;
    Config hBoth = hOn;
    hBoth.dropVaultFinish = true;
    Check(SamePlan(PlanTraversal(aT, aF, hurdle.o, hurdle.c, GameTweaks{}, hOn),
                   PlanTraversal(aT, aF, hurdle.o, hurdle.c, GameTweaks{}, hBoth)),
          r + " drop finish: a hurdle with a floor behind it must plan identically");
}

static void LegacyIdentity(const DecisionTable& aT, const TraversalFile& aF, const char* aRig, int aRigIdx)
{
    Config legacy;
    legacy.minRate = 0.5;
    legacy.maxStepRunM = 0.0;
    legacy.wideVault = false;
    legacy.lowHurdle = false;
    legacy.scaleGateByRig = false;
    legacy.jumpStartAsGround = false;
    legacy.rejectedFallback = false;
    int ok[4] = {0, 0, 0, 0};
    std::vector<Case> all;
    for (const Case& c : ClimbCases())
        if (c.c.speed <= 4.0)
            all.push_back(c);
    for (const Case& c : VaultCases())
        all.push_back(c);
    for (const Case& c : all)
    {
        const Plan p = PlanTraversal(aT, aF, c.o, c.c, GameTweaks{}, legacy);
        if (p.result != StartResult::Ok)
            continue;
        const Expect e = GameExpect(c.o, c.c);
        ++ok[c.o.action == GameAction::Climb ? e.climbClass : 3];
    }
    std::printf("%s legacy config (old keys, original grid): %d / %d / %d / %d accepted\n", aRig, ok[0], ok[1], ok[2], ok[3]);
    {
        // information only: the same old keys over the extended grid (speeds to 10 m/s) = the pre-change acceptance to compare kMinAccepted with
        int ext[4] = {0, 0, 0, 0}, extN[4] = {0, 0, 0, 0};
        std::vector<Case> grid = ClimbCases();
        for (const Case& c : VaultCases())
            grid.push_back(c);
        for (const Case& c : grid)
        {
            const Expect e = GameExpect(c.o, c.c);
            const int k = c.o.action == GameAction::Climb ? e.climbClass : 3;
            ++extN[k];
            ext[k] += PlanTraversal(aT, aF, c.o, c.c, GameTweaks{}, legacy).result == StartResult::Ok ? 1 : 0;
        }
        std::printf("%s legacy config (extended grid): %d/%d, %d/%d, %d/%d, %d/%d accepted of High, Mid, Low, vault\n", aRig, ext[0], extN[0],
                    ext[1], extN[1], ext[2], extN[2], ext[3], extN[3]);
    }
    for (int k = 0; k < 4; ++k)
        Check(ok[k] >= kLegacyAccepted[aRigIdx][k] && ok[k] <= kLegacyAcceptedMax[aRigIdx][k],
              std::string(aRig) + " legacy config class " + std::to_string(k) + ": " + std::to_string(ok[k]) + " accepted, expected " +
                  std::to_string(kLegacyAccepted[aRigIdx][k]) + ".." + std::to_string(kLegacyAcceptedMax[aRigIdx][k]));
}

static void Mutations(const DecisionTable& aT, const TraversalFile& aF)
{
    // reference cases that pass with the default config
    const Case climb = MakeClimb(1.45, 1.5, 0.7, 0.3, true, false);
    const Case vault = MakeVault(1.0, 0.3, 0.0, 5.0, 0.8, 0.0);
    Plan p;
    Metrics a, b;
    // M1: warp off -> contact error must exceed 5 cm, destination missed
    {
        Config cfg;
        cfg.warp = false;
        Metrics m60, m30;
        const bool ok = Evaluate(aT, aF, climb, cfg, p, m60, m30);
        Check(ok && m60.contact > kContactMax, "mutation warp off not detected by contact check (climb)");
        Check(ok && m60.destErr > kDestMax, "mutation warp off not detected by destination check (climb)");
        Metrics v60, v30;
        const bool okv = Evaluate(aT, aF, vault, cfg, p, v60, v30);
        Check(okv && v60.contact > kContactMax, "mutation warp off not detected by contact check (vault)");
        std::printf("mutation warp off: climb contact %.4f dest %.4f, vault contact %.4f\n", m60.contact, m60.destErr,
                    v60.contact);
    }
    // M2: duration match off -> hand-back time differs from the game climb time
    {
        Config cfg;
        cfg.matchDuration = false;
        Metrics m60, m30;
        const bool ok = Evaluate(aT, aF, climb, cfg, p, m60, m30);
        Check(ok && m60.durErr > 1.0 / 60.0, "mutation duration match off not detected");
        std::printf("mutation duration off: dur err %.4f s\n", m60.durErr);
    }
    // M3: teleport injected into the per-tick root track -> planar tick check must fail
    {
        Evaluate(aT, aF, climb, Config{}, p, a, b);
        Player pl(p);
        double maxStep = 0;
        RootKey prev = p.warped.front();
        for (int i = 0; i < 2000; ++i)
        {
            Frame f = pl.Tick(1.0 / 60.0);
            if (i == 10)
                f.root.pos.y += 0.5; // teleport
            maxStep = std::max(maxStep, PlanarLen(f.root.pos - prev.pos));
            prev = f.root;
            if (f.done)
                break;
        }
        Check(maxStep > kStepMax, "mutation teleport not detected by planar step check");
        std::printf("mutation teleport: max planar tick step %.4f\n", maxStep);
    }
    // M4: warp jump injected into the warped clip track -> warp-added check must fail
    {
        Evaluate(aT, aF, vault, Config{}, p, a, b);
        std::vector<RootKey> w = p.warped;
        for (size_t f = static_cast<size_t>(p.startFrame) + 3; f < w.size(); ++f)
            w[f].pos.z += 0.5;
        Metrics m;
        ClipMetrics(p, w, m);
        Check(m.warpAdded > kStepMax, "mutation warp jump not detected by warp-added check");
        std::printf("mutation warp jump: warp-added %.4f\n", m.warpAdded);
    }
    // M5: wrong ledge (target 1 m higher than the plan used) -> contact check must fail
    {
        Evaluate(aT, aF, climb, Config{}, p, a, b);
        Plan q = p;
        q.windowTargets[0].z += 1.0;
        Check(WindowContactError(q, 0) > kContactMax, "mutation wrong ledge height not detected");
    }
    // M6 review major 3: pre-review hand-less targets (every hand on topPoint) -> lateral root slide beyond the source bound
    // (low climb without hand data, as the game sends it) and the vault root off the game Destination
    {
        Config cfg;
        cfg.centreRootWithoutHands = false;
        cfg.gate = false; // the slide must be caught by the checks, not hidden by a gate rejection
        int caught = 0, ran = 0;
        for (const Case& k : {MakeClimb(0.9, 1.5, 0.7, 0.0, false, false), MakeClimb(0.9, 0.0, 0.45, 0.3, false, false),
                              MakeVault(1.0, 0.3, 0.0, 5.0, 0.8, 0.0, false), MakeVault(0.8, 0.1, 0.0, 3.5, 0.5, -0.3, false)})
        {
            Metrics m60, m30;
            if (!Evaluate(aT, aF, k, cfg, p, m60, m30))
                continue;
            ++ran;
            const bool isVault = k.o.action == GameAction::Vault;
            const bool bad = m60.lateral > m60.lateralBound || (isVault && m60.landErr > kDestMax);
            caught += bad ? 1 : 0;
            std::printf("mutation hand-less targets: %s lateral %.3f (bound %.3f) land %.3f -> %s\n", k.tag.c_str(), m60.lateral,
                        m60.lateralBound, m60.landErr, bad ? "caught" : "MISSED");
        }
        Check(ran == 4 && caught == ran, "mutation hand-less hands-on-topPoint not detected by the lateral / landing checks");
    }
}

// Body height (mm/BodyScale.hpp, Config::bodyScale): the same obstacles with V drawn at the sizes of the height sliders (both ends, the
// default, the upper end with the longest body) and 10 cm shorter and taller than the game's body. The hand drawn at root + factor x the
// clip's hand offset lies on the ledge, the game's destination and the gate limits stay those of the game's size, and about as many plans
// start. Factor 1 = the plan of a config without the field, bit for bit.
static void BodyHeights(const DecisionTable& aT, const TraversalFile& aF, const char* aRig)
{
    auto cases = ClimbCases();
    const auto vs = VaultCases();
    cases.insert(cases.end(), vs.begin(), vs.end());
    constexpr double kSizes[] = {1.0, 0.9444, 0.9861, 1.0417, 1.0553, 1.0556, 1.0972, 1.1106, 1.1301, 1.1439};
    constexpr int kCount = static_cast<int>(std::size(kSizes));
    int started[kCount] = {};
    double worst[kCount] = {}, unscaled = 0;
    bool dest = true, limits = true;
    for (const Case& c : cases)
        for (int k = 0; k < kCount; ++k)
        {
            Config cfg = g_baseCfg;
            cfg.bodyScale = kSizes[k];
            const Plan p = PlanTraversal(aT, aF, c.o, c.c, GameTweaks{}, cfg);
            if (p.result != StartResult::Ok)
                continue;
            ++started[k];
            const bool climb = c.o.action == GameAction::Climb;
            dest = dest && Len(p.gameDestination - GameExpect(c.o, c.c).dest) <= 1e-6;
            const double lim = ExpectedStepLimit(c.c.speed, climb);
            for (size_t f = static_cast<size_t>(p.startFrame) + 1; f < p.warped.size() && f <= static_cast<size_t>(p.endFrame); ++f)
                limits = limits && PlanarLen(p.warped[f].pos - p.warped[f - 1].pos) <= lim;
            const V3 facing{-c.o.collisionNormal.x, -c.o.collisionNormal.y, 0};
            for (const TravWindow& w : p.montage->windows)
            {
                if (w.target == "BackFloor" || !c.o.hasHands)
                    continue;
                V3 want = w.contactBone == "LeftHand" ? c.o.leftHand : c.o.rightHand;
                if (w.target == "BackLedge")
                {
                    want = want + facing * c.o.topExtent;
                    want.z = c.o.topPoint.z;
                }
                const RootKey& r = p.warped[static_cast<size_t>(w.endFrame)];
                V3 e = r.pos + RotZ(w.offset * cfg.bodyScale, r.yaw) - want;
                V3 e1 = r.pos + RotZ(w.offset, r.yaw) - want;
                if (w.ignoreZ)
                    e.z = e1.z = 0;
                worst[k] = std::max(worst[k], Len(e));
                if (kSizes[k] == 1.0556)
                    unscaled = std::max(unscaled, Len(e1));
            }
        }
    const std::string tag = std::string(aRig) + " body height: ";
    bool onLedge = true, start = true;
    for (int k = 0; k < kCount; ++k)
    {
        std::printf("%sfactor %.4f: %d of %d plans start, drawn hand off the ledge max %.3f m\n", tag.c_str(), kSizes[k], started[k],
                    static_cast<int>(cases.size()), worst[k]);
        onLedge = onLedge && worst[k] <= kContactMax;
        start = start && started[k] * 10 >= started[0] * 9;
    }
    std::printf("%swithout the factor the hand is off by %.3f m\n", tag.c_str(), unscaled);
    Check(onLedge, tag + "the drawn hand lies on the ledge at every size");
    Check(unscaled > kContactMax, tag + "control: the unscaled offset misses the ledge");
    Check(dest && limits, tag + "the game's destination and the step limits hold");
    Check(start, tag + "at most a tenth fewer plans start");
}

// Obstacle contact (TraversalContact.hpp) on synthetic input: the box model, the way out of it, the curve smoothing and the
// limits of the two-bone solve.
static void ObstacleContactRules()
{
    namespace tc = utpp::mm::traversal::contact;
    namespace um = utpp::mm::math;
    GameObstacle o;
    o.action = GameAction::Vault;
    o.topPoint = {0, 1, 1};
    o.collisionNormal = {0, -1, 0};
    o.topExtent = 0.2;
    o.obstacleEnd = {0, 1.5, 1};
    const tc::Box vault = tc::MakeBox(o, 0.0);
    o.action = GameAction::Climb;
    o.obstacleEnd = {0, 9, 1};
    o.topExtent = 2.0;
    const tc::Box climb = tc::MakeBox(o, 0.0);
    Check(vault.valid && std::fabs(vault.depth - 0.5) < 1e-9 && std::fabs(climb.depth - 2.0) < 1e-9 && vault.bottomZ <= 0.0,
          "contact box: a vault reaches the obstacle end, a climb its top extent");
    Check(tc::Penetration(vault, {0, 1.1, 1.2}, 0.1) == 0.0 && tc::Penetration(vault, {3, 0.7, 0.9}, 0.1) == 0.0 &&
              tc::Penetration(vault, {0, 1.1, 0.95}, 0.05) > 0.09 && tc::Penetration(vault, {0, 0.95, 0.9}, 0.1) > 0.049,
          "contact penetration: outside above and in front 0, inside and touching the face positive");
    bool cleared = true;
    for (int iy = 0; iy < 80; ++iy)
        for (int iz = 0; iz < 45; ++iz)
        {
            const double y = 0.85 + 0.01 * iy, z = 0.7 + 0.01 * iz;
            const V3 p{0, y, z};
            if (tc::Penetration(vault, p, 0.1) <= 0)
                continue;
            const tc::WayOut w = tc::Clearance(vault, p, 0.1);
            cleared = cleared && tc::Penetration(vault, {0, y, z + w.up}, 0.1) < 1e-6;
            if (w.back >= 0)
                cleared = cleared && tc::Penetration(vault, {0, y - w.back, z}, 0.1) < 1e-6;
        }
    Check(cleared, "contact clearance: both ways out leave the box");
    {
        std::vector<double> raw(30, 0.0);
        raw[12] = 0.2;
        raw[13] = 0.18;
        std::vector<double> v = raw;
        tc::detail::Smooth(v, tc::kSmoothFrames);
        bool above = true;
        double step = 0;
        for (size_t i = 0; i < v.size(); ++i)
        {
            above = above && v[i] >= raw[i] - 1e-9;
            if (i > 0)
                step = std::max(step, std::fabs(v[i] - v[i - 1]));
        }
        Check(above && step < 0.2 / (2 * tc::kSmoothFrames + 1) + 1e-9 && v[0] == 0.0 && v.back() == 0.0,
              "contact smoothing: never below the need, no step larger than one window share");
    }
    // two-bone limits on a bent chain: root(0,1) -> parent(2) -> upper(3) -> lower(4) -> end(5)
    const int32_t parents[6] = {-1, 0, 1, 2, 3, 4};
    tc::Rig rig;
    rig.n = 6;
    rig.parents = parents;
    rig.firstBone = 2;
    rig.ok = true;
    const um::Quat id{0, 0, 0, 1};
    const std::vector<utpp::mm::BoneTransform> base = {{{0, 0, 0}, id},      {{0, 0, 0}, id},         {{0, 0, 1.4f}, id},
                                                       {{0.2f, 0, 0}, id},   {{0.1f, 0.05f, -0.3f}, id}, {{-0.1f, 0.15f, -0.25f}, id}};
    const um::Vec3 end0 = tc::ModelOf(rig, base.data(), 5).p;
    auto inner = [&](const std::vector<utpp::mm::BoneTransform>& aPose) {
        const um::Vec3 a = tc::ModelOf(rig, aPose.data(), 3).p, b = tc::ModelOf(rig, aPose.data(), 4).p,
                       c = tc::ModelOf(rig, aPose.data(), 5).p;
        return tc::AngleDeg(a - b, c - b);
    };
    std::vector<utpp::mm::BoneTransform> pose = base;
    (void)tc::SolveLimb(rig, pose.data(), 3, 4, 5, end0, 1.0, 55.0, 30.0, 0.995f, 0.96f);
    Check(utpp::mm::legik::Len(tc::ModelOf(rig, pose.data(), 5).p - end0) < 2e-3f, "contact solve: the clip target leaves the limb");
    pose = base;
    const um::Vec3 reach = end0 + um::Vec3{0.05f, 0.08f, 0.06f};
    const tc::LimbResult near1 = tc::SolveLimb(rig, pose.data(), 3, 4, 5, reach, 1.0, 55.0, 30.0, 0.995f, 0.96f);
    Check(near1.applied && near1.errorM < 0.01 && near1.swingDeg < 55.5, "contact solve: a near target is reached");
    for (const um::Vec3 far : {um::Vec3{-0.6f, -0.6f, 1.9f}, um::Vec3{0.2f, 0.0f, 1.39f}, um::Vec3{1.5f, 1.0f, 1.0f}})
    {
        pose = base;
        const tc::LimbResult r = tc::SolveLimb(rig, pose.data(), 3, 4, 5, far, 1.0, 55.0, 30.0, 0.995f, 0.96f);
        const bool lengths = std::fabs(utpp::mm::legik::Len(pose[4].p) - utpp::mm::legik::Len(base[4].p)) < 1e-6f &&
                             std::fabs(utpp::mm::legik::Len(pose[5].p) - utpp::mm::legik::Len(base[5].p)) < 1e-6f;
        Check(lengths && (!r.applied || r.swingDeg <= 63.5) && inner(pose) >= std::min(inner(base), 30.0) - 1.5,
              "contact solve: segment swing and inner angle stay within the limits, bone lengths unchanged");
    }
}

// The flesh about the joints grows with the drawn body (contact::Space::scale). A made-up body whose joints stand at the same world points at
// every size: only the radii differ, so the drawn pelvis sinks into the top by 11 cm x (size - 1) and the ankle by 4 cm x (size - 1) when
// the contact works with the game's radii.
static void ObstacleContactAtBodyHeights()
{
    namespace tc = utpp::mm::traversal::contact;
    namespace um = utpp::mm::math;
    // Root, Trajectory, then the bones of the contact in their own order
    const int32_t parents[] = {-1, 0, 1, 2, 3, 4, 2, 6, 7, 8, 8, 2, 11, 12, 13, 13, 4, 16, 17, 18, 4, 20, 21, 22};
    constexpr int kBones = static_cast<int>(std::size(parents));
    const tc::Rig rig = tc::FindRig(kBones, parents, 2, [](int b) { return std::string_view(b < 2 ? "" : tc::kBoneNames[b - 2]); });
    GameObstacle o;
    o.action = GameAction::Climb;
    o.topPoint = {0, 1, 0.9};
    o.collisionNormal = {0, -1, 0};
    o.topExtent = 2.0;
    TravMontage m;
    m.name = "made-up";
    m.fps = 30;
    m.frames = 40;
    for (const bool torso : {true, false})
        for (const double size : {0.9861, 1.0, 1.0417, 1.0553, 1.0972, 1.1106, 1.1301, 1.1439})
        {
            const float top = 0.9f, hips = top + (torso ? 0.06f : 0.80f), foot = torso ? top + 0.3f : top + 0.02f;
            // world points: the pelvis just over the top with the legs drawn up, or standing with both ankles too low
            um::Vec3 at[kBones] = {{0, 0, 0}, {0, 0, 0}, {0, 2.0f, hips}, {0, 2.0f, hips + 0.2f}, {0, 2.0f, hips + 0.4f}, {0, 2.0f, hips + 0.6f}};
            for (int side = 0; side < 2; ++side)
            {
                const float x = side ? 0.1f : -0.1f;
                const int leg = side ? 11 : 6, arm = side ? 20 : 16;
                at[leg] = {x, 2.0f, hips};
                at[leg + 1] = {x, 2.22f, 0.5f * (hips + foot) + 0.05f};
                at[leg + 2] = {x, 2.0f, foot};
                at[leg + 3] = {x, 2.15f, foot + 0.02f};
                at[leg + 4] = {x, 1.95f, foot + 0.02f};
                at[arm] = {2 * x, 2.0f, hips + 0.45f};
                at[arm + 1] = {2 * x, 2.2f, hips + 0.65f};
                at[arm + 2] = {2 * x, 2.1f, hips + 0.85f};
                at[arm + 3] = {2 * x, 2.1f, hips + 0.95f};
            }
            std::vector<utpp::mm::BoneTransform> clip(kBones), pose;
            for (int b = 0; b < kBones; ++b)
                clip[static_cast<size_t>(b)] = {(b < 3 ? at[b] : at[b] - at[parents[b]]) * static_cast<float>(1.0 / size), um::Quat{0, 0, 0, 1}};
            Plan plan;
            plan.result = StartResult::Ok;
            plan.montage = &m;
            plan.bodyScale = size;
            plan.warped.assign(40, utpp::mm::traversal::RootKey{});
            plan.startFrame = 0;
            plan.endFrame = 39;
            pose = clip;
            const tc::Track track = tc::Build(plan, o, 0.0, rig, pose.data(), [&](int, utpp::mm::BoneTransform* to) { std::copy(clip.begin(), clip.end(), to); });
            pose = clip;
            tc::HandState hands;
            const tc::Space space{{0, 0, 0}, 0.0, size};
            tc::Apply(track, rig, pose.data(), space, 20.0 / 30.0, {false, false}, hands, 1.0 / 30.0);
            double before = 0, after = 0;
            for (const tc::BodyPoint& bp : tc::kBodyPoints)
            {
                before = std::max(before, tc::Penetration(track.box, tc::PointWorld(rig, clip.data(), space, bp), bp.radius * size));
                after = std::max(after, tc::Penetration(track.box, tc::PointWorld(rig, pose.data(), space, bp), bp.radius * size));
            }
            std::printf("contact at body size %.4f, %s: %.1f mm deep, after the contact %.2f mm\n", size, torso ? "torso" : "legs", before * 1000.0, after * 1000.0);
            Check(rig.ok && track.valid && before > 0.015 && after < 0.001, std::string("contact at the drawn size: the ") + (torso ? "torso comes" : "legs come") + " to rest on the top (< 1 mm)");
        }
}

// The hands of the obstacle contact (contact::Apply) on a made-up body that stands before a ledge with the root raised by 8 cm: the weight
// stays on a hand that is already where it is held, a hand that a weapon takes away in the middle leaves the ledge without a jump, a hand
// that a weapon has starts no contact, a hand that is given back in the middle comes in without a jump, and at 25, 60 and 144 frames a second
// the weight keeps to its rate whenever the weapon comes.
static void ObstacleContactHands()
{
    namespace tc = utpp::mm::traversal::contact;
    namespace um = utpp::mm::math;
    const int32_t parents[] = {-1, 0, 1, 2, 3, 4, 2, 6, 7, 8, 8, 2, 11, 12, 13, 13, 4, 16, 17, 18, 4, 20, 21, 22};
    constexpr int kBones = static_cast<int>(std::size(parents));
    const tc::Rig rig = tc::FindRig(kBones, parents, 2, [](int b) { return std::string_view(b < 2 ? "" : tc::kBoneNames[b - 2]); });
    um::Vec3 at[kBones] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0.95f}, {0, 0, 1.1f}, {0, 0, 1.4f}, {0, 0, 1.65f}};
    for (int side = 0; side < 2; ++side)
    {
        const float x = side ? 1.0f : -1.0f;
        const int leg = side ? 11 : 6, arm = side ? 20 : 16;
        at[leg] = {0.1f * x, 0, 0.9f};
        at[leg + 1] = {0.1f * x, 0.04f, 0.5f};
        at[leg + 2] = {0.1f * x, 0, 0.1f};
        at[leg + 3] = {0.1f * x, 0.15f, 0.03f};
        at[leg + 4] = {0.1f * x, -0.05f, 0.03f};
        at[arm] = {0.18f * x, 0, 1.4f};
        at[arm + 1] = {0.24f * x, 0.05f, 1.13f};
        at[arm + 2] = {0.22f * x, 0.28f, 1.05f};
        at[arm + 3] = {0.22f * x, 0.37f, 1.05f};
    }
    std::vector<utpp::mm::BoneTransform> clip(kBones), pose;
    for (int b = 0; b < kBones; ++b)
        clip[static_cast<size_t>(b)] = {b < 3 ? at[b] : at[b] - at[parents[b]], um::Quat{0, 0, 0, 1}};
    constexpr int kFrames = 60;
    const double lift = 0.08;
    tc::Track track;
    track.valid = true;
    track.box.valid = true;
    track.box.top = {0, 0.3, 1.0};
    track.box.facing = {0, 1, 0};
    track.fps = 30;
    track.last = kFrames;
    track.root.assign(kFrames + 1, V3{0, 0, lift});
    for (auto& leg : track.leg)
        leg.assign(kFrames + 1, V3{});
    const tc::Space space;
    const um::Vec3 wrist0 = at[18]; // of the left hand before the root is raised
    double fps = 60.0;
    const auto play = [&](const um::Vec3& aFromClip, auto aAllowed, auto aEach) {
        track.hand[0] = tc::HandPlant{true, 10, 50, 30, V3{wrist0.x + aFromClip.x, wrist0.y + aFromClip.y, wrist0.z + lift + aFromClip.z}, true, 0};
        tc::HandState hands;
        for (int i = 0; i <= 2 * fps; ++i)
        {
            pose = clip;
            const bool allow[2] = {aAllowed(i), false};
            const tc::Applied a = tc::Apply(track, rig, pose.data(), space, i / fps, allow, hands, 1.0 / fps);
            const um::Vec3 w = tc::ModelOf(rig, pose.data(), 18).p;
            aEach(i, a.arm[0].weight, 100.0 * utpp::mm::legik::Len(w - (wrist0 + um::Vec3{0, 0, static_cast<float>(lift)})), w);
        }
    };
    const auto always = [](int) { return true; };
    double least = 1.0, moved = 0.0;
    play({0, 0, 0}, always, [&](int i, double w, double away, const um::Vec3&) {
        if (i >= 30 && i <= 90)
            least = std::min(least, w), moved = std::max(moved, away);
    });
    std::printf("contact hand that rests where the clip has it: weight at least %.3f, moved %.2f mm\n", least, 10 * moved);
    Check(rig.ok && least > 0.999 && moved < 0.05, "contact hands: the weight stays on a hand that is already where it is held");
    // 12 cm further onto the ledge than the clip has it
    const um::Vec3 onto{0, 0.12f, 0};
    for (const int taken : {24, 40, 60, 200}) // picture in which a weapon takes the hand; 200 = never
    {
        double step = 0, rise = 0, at0 = -1, free = 0, before = 0;
        um::Vec3 last{};
        play(onto, [&](int i) { return i < taken; }, [&](int i, double w, double away, const um::Vec3& p) {
            if (i > 0)
                step = std::max(step, 100.0 * utpp::mm::legik::Len(p - last));
            if (i >= taken)
                rise = std::max(rise, w - before);
            if (i == taken - 1)
                at0 = away;
            if (i == taken + 9)
                free = away;
            before = w;
            last = p;
        });
        std::printf("contact hand taken at picture %d: %.1f cm from the clip there, %.2f cm 0.15 s later, largest step %.2f cm a picture\n", taken, at0, free, step);
        Check(step < 2.6 && rise <= 0 && (taken > 120 || (at0 > 5 && free < 0.05)),
              "contact hands: a hand that a weapon takes leaves the ledge in 0.13 s, without a jump");
    }
    // The weapon comes at any moment, also while the hand is still on its way onto the ledge or already leaves it.
    for (const double rate : {25.0, 60.0, 144.0})
    {
        fps = rate;
        const double most = tc::kHandWeightRatePerS / fps, far = 2.6 * 60.0 / fps; // cm, the speed of the check above
        double change = 0, rise = 0, step = 0;
        for (int taken = 1; taken <= 2 * fps; ++taken)
        {
            double before = 0;
            um::Vec3 last{};
            play(onto, [&](int i) { return i < taken; }, [&](int i, double w, double, const um::Vec3& p) {
                change = std::max(change, std::fabs(w - before));
                rise = i >= taken ? std::max(rise, w - before) : rise;
                step = i > 0 ? std::max(step, 100.0 * utpp::mm::legik::Len(p - last)) : step;
                before = w;
                last = p;
            });
        }
        std::printf("contact hand taken at any moment, %.0f fps: the weight changes by at most %.3f a picture (its rate %.3f), the hand moves by at most %.2f cm\n",
                    fps, change, most, step);
        Check(change < most + 1e-6 && step < far, "contact hands: the weight keeps to its rate, and the hand goes without a jump");
        Check(rise <= 0, "contact hands: the weight never grows once a weapon has the hand");
    }
    fps = 60.0;
    double most = 0, away0 = 0;
    for (const int taken : {0, 5, 12}) // the hand comes onto the ledge from picture 12 on
        play(onto, [&](int i) { return i < taken; }, [&](int, double w, double away, const um::Vec3&) { most = std::max(most, w), away0 = std::max(away0, away); });
    Check(most == 0 && away0 < 1e-3, "contact hands: a hand that a weapon has starts no contact");
    double step = 0, end = 0;
    um::Vec3 last{};
    play({0, 0, 0}, [](int i) { return i >= 40; }, [&](int i, double w, double, const um::Vec3& p) {
        step = i > 0 ? std::max(step, 100.0 * utpp::mm::legik::Len(p - last)) : step;
        end = i == 60 ? w : end;
        last = p;
    });
    std::printf("contact hand given back: largest step %.2f cm a picture\n", step);
    Check(step < 1.5 && end > 0.999, "contact hands: a hand that is given back comes onto the ledge without a jump");
}

// Hood slide (Config::vehicleHoodSlide, menu option traversal.hoodSlide): a vault over a parked car. Synthetic car: its forward axis
// carYaw, V crossing it along facingYaw (capsule at the origin, front edge aDist ahead, top aHeight above the feet, 1.8 m across);
// hood profile flat unless a case raises one lane. The expected leg side is computed here from the cross product of V's facing and the
// car's forward axis (the car's front on V's left -> 'L'), not through the planner's helper. Checks:
//  - across the car from either side at a sprint (empty hands / fists): a hood slide montage whose SIDE is the car-front side, with
//    the native clip on one side and the mirrored one on the other (Female file); the mutation "always the native clip"
//    (UTPP_TRAVV2_MUTATION=3) fails the side check;
//  - along the car, a windshield step in the leg lane, a ranged / melee weapon, walking speed, airborne, a top outside 0.55-1.20 m:
//    never a slide; the result is a Hurdle or not Ok (verdict 0 = refused, the game climbs); a step on the OTHER lane (the support
//    hand's side, toward the windshield) refuses the slide too;
//  - a shallow vehicle (motorcycle, 0.4 m) along its axis: the table's Hurdle with the profile clear, refused with a raised lane;
//  - the option off: exactly the old path (Unsupported "vehicle", verdict 2) for every case;
//  - with the option on the verdict equals VaultVerdictOf(plan) for every case; it is never 2 with hood slide montages, and without
//    them (man rig) it is 2 exactly when no Hurdle fits (the game's vault, as with the option off).
struct CarCase
{
    std::string tag;
    GameObstacle o;
    CapsuleState c;
};

static CarCase MakeCar(double aFacingYaw, double aCarYaw, double aSpeed, double aHeight, double aDist, double aDepth = 1.8)
{
    CarCase k;
    const V3 f{-std::sin(aFacingYaw), std::cos(aFacingYaw), 0};
    k.c.pos = {0, 0, 0};
    k.c.yaw = aFacingYaw;
    k.c.speed = aSpeed;
    k.o.action = GameAction::Vault;
    k.o.kind = 1;
    k.o.topPoint = f * aDist;
    k.o.topPoint.z = aHeight;
    k.o.collisionNormal = f * -1.0;
    k.o.topExtent = aDepth;
    k.o.obstacleEnd = k.o.topPoint + f * aDepth;
    k.o.behindPoint = k.o.topPoint + f * (aDepth + 0.3);
    k.o.behindPoint.z = 0.0;
    k.o.inputDirection = f;
    k.o.hasHands = false; // the game's vault sends no hand data
    k.o.haveVehicleForward = true;
    k.o.vehicleForward = {-std::sin(aCarYaw), std::cos(aCarYaw), 0};
    k.o.haveHoodProfile = true; // flat hood
    char b[160];
    std::snprintf(b, sizeof b, "car facing %+.0f car %+.0f deg v %.1f h %.2f d %.2f depth %.2f", aFacingYaw * 57.29578, aCarYaw * 57.29578,
                  aSpeed, aHeight, aDist, aDepth);
    k.tag = b;
    return k;
}

// 'L' when the car's front lies on V's left of the facing, 'R' on the right, 0 when the car's axis is within 75.5 deg of the facing
// line (|sin| < 0.25: along the car)
static char ExpectedLegSide(const CarCase& aK)
{
    const double fx = -std::sin(aK.c.yaw), fy = std::cos(aK.c.yaw);
    const double vx = aK.o.vehicleForward.x, vy = aK.o.vehicleForward.y;
    const double crossZ = fx * vy - fy * vx; // > 0: the car's forward axis turns left from V's facing
    if (std::fabs(crossZ) < 0.25)
        return 0;
    return crossZ > 0 ? 'L' : 'R';
}

static void HoodSlideRules(const DecisionTable& aT, const TraversalFile& aF, const char* aRig, bool aHasHood)
{
    const std::string r = std::string(aRig) + " hood";
    Config on;
    on.vehicleHoodSlide = true;
    const Config off; // the library default: the option off, vehicleVaultToGame
    auto plan = [&](const CarCase& aK, const Config& aCfg) { return PlanTraversal(aT, aF, aK.o, aK.c, GameTweaks{}, aCfg); };
    auto desc = [](const Plan& aP) {
        return std::string(ToString(aP.result)) + "(" + (aP.reason ? aP.reason : "") + ") " + (aP.montage ? aP.montage->name : "-") +
               " hood=" + (aP.hoodNote ? aP.hoodNote : "") + " want=" + std::to_string(aP.hoodWant);
    };
    auto isSlide = [](const Plan& aP) { return aP.result == StartResult::Ok && aP.montage && aP.montage->side != 0; };
    int hoodMontages = 0;
    for (const auto& m : aF.montages)
        hoodMontages += m.side != 0 ? 1 : 0;
    std::printf("%s: %d hood slide montages in the file\n", r.c_str(), hoodMontages);
    Check(aHasHood == (hoodMontages > 0), r + ": hood montages present exactly when the hood file is given");
    std::vector<CarCase> all;
    // option off: the old path bit for bit, verdict 2
    auto offIdentity = [&](const CarCase& aK) {
        const Plan p = plan(aK, off);
        Config old;
        old.vehicleVaultToGame = true;
        old.vehicleHoodSlide = false;
        const Plan q = plan(aK, old);
        Check(p.result == StartResult::Unsupported && std::string(p.reason) == "vehicle" && !p.montage && q.result == p.result &&
                  std::string(p.hoodNote).empty(),
              r + " [" + aK.tag + "] option off: Unsupported(vehicle) as before, got " + desc(p));
        Check(PlanVaultVerdict(aT, aF, aK.o, aK.c, GameTweaks{}, off) == VaultVerdict::Vehicle,
              r + " [" + aK.tag + "] option off: verdict stays 2 (the game's slide)");
    };
    // (a) across the car from both sides at a sprint, car facing +Y; V crossing along +X (car front on V's left) or -X (on V's right)
    const double kPi = 3.14159265358979323846;
    int slides[2] = {0, 0}; // per expected side L / R
    std::string sideMontage[2];
    for (double facing : {-kPi / 2, kPi / 2, -kPi / 2 + 0.35, kPi / 2 - 0.35})
        for (double h : {0.85, 0.95, 1.05})
            for (double d : {0.8, 1.0, 1.2, 1.4})
                for (uint8_t hands : {kHandsEmpty, kHandsFists})
                {
                    CarCase k = MakeCar(facing, 0.0, 7.0, h, d);
                    k.c.hands = hands;
                    k.tag += hands == kHandsFists ? " fists" : " empty";
                    all.push_back(k);
                    const char want = ExpectedLegSide(k);
                    const Plan p = plan(k, on);
                    if (g_diag)
                        std::printf("%s [%s] -> %s\n", r.c_str(), k.tag.c_str(), desc(p).c_str());
                    Check(want != 0, r + " [" + k.tag + "] case setup: across the car");
                    if (isSlide(p))
                    {
                        Check(p.montage->side == want, r + " [" + k.tag + "] hood slide legs must go toward the car front (" +
                                                           std::string(1, want) + "), got " + desc(p));
                        const int si = want == 'L' ? 0 : 1;
                        ++slides[si];
                        sideMontage[si] = p.montage->name;
                        Check(std::string(p.hoodNote) == "slide" && p.hoodWant == (want == 'L' ? 1 : -1),
                              r + " [" + k.tag + "] slide note / want, got " + desc(p));
                    }
                    else
                        Check(p.result != StartResult::Ok || (p.montage && p.montage->action == "Hurdle"),
                              r + " [" + k.tag + "] across a car: slide, hurdle or refused only, got " + desc(p));
                }
    std::printf("%s across the car at a sprint: %d slides with the legs to V's left, %d to V's right (%s / %s)\n", r.c_str(), slides[0],
                slides[1], sideMontage[0].c_str(), sideMontage[1].c_str());
    if (aHasHood)
    {
        Check(slides[0] > 0 && slides[1] > 0, r + ": the hood slide must be accepted from both sides of the car (driver / passenger)");
        Check(!sideMontage[0].empty() && sideMontage[0] != sideMontage[1],
              r + ": the two sides must use different clips (native and mirrored)");
    }
    else
        Check(slides[0] == 0 && slides[1] == 0, r + ": no hood file, no slide");
    // a reference case accepted on both sides (for the variations below)
    CarCase refL = MakeCar(kPi / 2, 0.0, 7.0, 0.95, 1.0), refR = MakeCar(-kPi / 2, 0.0, 7.0, 0.95, 1.0);
    for (double d : {1.0, 1.2, 0.8, 1.4})
    {
        CarCase a = MakeCar(kPi / 2, 0.0, 7.0, 0.95, d), b = MakeCar(-kPi / 2, 0.0, 7.0, 0.95, d);
        if (isSlide(plan(a, on)) && !isSlide(plan(refL, on)))
            refL = a;
        if (isSlide(plan(b, on)) && !isSlide(plan(refR, on)))
            refR = b;
    }
    for (CarCase* ref : {&refL, &refR})
    {
        const char want = ExpectedLegSide(*ref);
        const int legLane = want == 'L' ? 0 : 2, otherLane = 2 - legLane;
        const bool refSlides = isSlide(plan(*ref, on));
        if (aHasHood)
            Check(refSlides, r + " [" + ref->tag + "] reference slide accepted");
        // windshield / rear window step under the leg lane: no slide, and no hurdle (the path is not clear): refused
        {
            CarCase k = *ref;
            for (int s = 2; s < kHoodStations; ++s)
                k.o.hoodRise[s][legLane] = 0.40;
            k.tag += " windshield in the leg lane";
            all.push_back(k);
            const Plan p = plan(k, on);
            Check(!isSlide(p) && p.result != StartResult::Ok && std::string(p.hoodNote) == "profile",
                  r + " [" + k.tag + "] must be refused (climb), got " + desc(p));
        }
        // the same step only on the other lane (the support hand's side: the planted hand and the leaning torso go toward the
        // windshield there): refused too, the hand must not go into the windshield / A-pillar
        {
            CarCase k = *ref;
            for (int s = 2; s < kHoodStations; ++s)
                k.o.hoodRise[s][otherLane] = 0.40;
            k.tag += " windshield on the support hand's side";
            all.push_back(k);
            const Plan p = plan(k, on);
            Check(!isSlide(p) && p.result != StartResult::Ok && std::string(p.hoodNote) == "profile",
                  r + " [" + k.tag + "] must be refused (climb), got " + desc(p));
        }
        // the rays missed the vehicle (every sample "no surface"): treated as not measured, never a slide
        {
            CarCase k = *ref;
            for (int s = 0; s < kHoodStations; ++s)
                for (int l = 0; l < kHoodLanes; ++l)
                    k.o.hoodRise[s][l] = kNoHoodM;
            k.tag += " rays missed";
            all.push_back(k);
            const Plan p = plan(k, on);
            Check(!isSlide(p) && p.result != StartResult::Ok && std::string(p.hoodNote) == "profile",
                  r + " [" + k.tag + "] must be refused, got " + desc(p));
        }
        // no profile measured: never a slide
        {
            CarCase k = *ref;
            k.o.haveHoodProfile = false;
            k.tag += " no profile";
            all.push_back(k);
            const Plan p = plan(k, on);
            Check(!isSlide(p) && p.result != StartResult::Ok, r + " [" + k.tag + "] must be refused, got " + desc(p));
        }
        // ranged / melee weapon, walking, standing, airborne, too low / too high, no vehicle axis: no slide
        struct Var
        {
            const char* tag;
            const char* note;
            void (*apply)(CarCase&);
        };
        const Var vars[] = {
            {" pistol", "hands", [](CarCase& k) { k.c.hands = kHandsRanged; }},
            {" katana", "hands", [](CarCase& k) { k.c.hands = kHandsMelee; }},
            {" walk 3.0", "speed", [](CarCase& k) { k.c.speed = 3.0; }},
            {" idle 0.5", "speed", [](CarCase& k) { k.c.speed = 0.5; }},
            {" airborne", "air", [](CarCase& k) { k.c.airborne = true; }},
            {" top 0.45", "height", [](CarCase& k) { k.o.topPoint.z = k.o.obstacleEnd.z = 0.45; }},
            {" top 1.35", "height", [](CarCase& k) { k.o.topPoint.z = k.o.obstacleEnd.z = 1.35; }},
            {" no axis", "noAxis", [](CarCase& k) { k.o.haveVehicleForward = false; }},
        };
        for (const Var& v : vars)
        {
            CarCase k = *ref;
            v.apply(k);
            k.tag += v.tag;
            all.push_back(k);
            const Plan p = plan(k, on);
            const bool expectNote = aHasHood || std::string(v.note) == "air" || std::string(v.note) == "height" ||
                                    std::string(v.note) == "noAxis" || std::string(v.tag) == " katana";
            Check(!isSlide(p) && (!expectNote || std::string(p.hoodNote) == v.note) &&
                      (p.result != StartResult::Ok || (p.montage && p.montage->action == "Hurdle")),
                  r + " [" + k.tag + "] no slide (" + v.note + "), got " + desc(p));
        }
    }
    // (b) along the car (V running along its axis over the hood: the windshield is ahead): never a slide
    for (double carYaw : {0.0, kPi, 0.2})
    {
        CarCase k = MakeCar(0.0, carYaw, 7.0, 0.95, 1.0, 4.2);
        k.tag += " along the car";
        all.push_back(k);
        const Plan p = plan(k, on);
        Check(ExpectedLegSide(k) == 0 && !isSlide(p) && std::string(p.hoodNote) == "along" && p.result != StartResult::Ok,
              r + " [" + k.tag + "] must be refused (no slide, too deep for a hurdle), got " + desc(p));
    }
    // (c) shallow vehicle (motorcycle seat, 0.40 m deep, 0.80 m high) crossed at a run: the table's Hurdle when the path is clear
    {
        CarCase k = MakeCar(0.0, kPi / 2, 5.0, 0.80, 1.0, 0.40);
        k.tag += " motorcycle";
        all.push_back(k);
        Plan p = plan(k, on);
        Plan ps; // the same vault over static geometry (the control)
        {
            CarCase s = k;
            s.o.kind = 0;
            ps = plan(s, off);
        }
        std::printf("%s [%s] -> %s (static geometry: %s)\n", r.c_str(), k.tag.c_str(), desc(p).c_str(), desc(ps).c_str());
        Check(std::string(p.hoodNote) == "shallow" && !isSlide(p), r + " [" + k.tag + "] a shallow vehicle is no slide, got " + desc(p));
        Check(p.result == ps.result && p.montage == ps.montage, r + " [" + k.tag + "] the hurdle decision equals the static obstacle's, got " +
                                                                    desc(p) + " vs " + desc(ps));
        CarCase raised = k;
        raised.o.hoodRise[3][1] = 0.30;
        raised.tag += " raised centre";
        all.push_back(raised);
        const Plan pr = plan(raised, on);
        Check(pr.result != StartResult::Ok, r + " [" + raised.tag + "] a raised path refuses the hurdle, got " + desc(pr));
    }
    // option off identity + verdict parity with the option on, over every case above
    int n = 0, verdicts[3] = {0, 0, 0};
    for (const CarCase& k : all)
    {
        offIdentity(k);
        Plan p;
        const VaultVerdict v = PlanVaultVerdict(aT, aF, k.o, k.c, GameTweaks{}, on, &p);
        ++n;
        ++verdicts[static_cast<int>(v)];
        if (aHasHood)
            Check(v != VaultVerdict::Vehicle, r + " [" + k.tag + "] option on: the verdict is never 2 (the game's slide)");
        else
            Check((v == VaultVerdict::Vehicle) == (p.result != StartResult::Ok) && p.hoodToGame == (v == VaultVerdict::Vehicle),
                  r + " [" + k.tag + "] option on, no hood slide montage: the game's vault (2) unless the Hurdle fits, got " +
                      std::to_string(int(v)) + " " + desc(p));
        Check(v == VaultVerdictOf(k.o, on, p) && (v == VaultVerdict::Montage) == (p.result == StartResult::Ok),
              r + " [" + k.tag + "] verdict = plan (" + std::to_string(int(v)) + " vs " + desc(p) + ")");
    }
    std::printf("%s verdicts over %d car cases: %d refused (climb), %d montage, %d game slide\n", r.c_str(), n, verdicts[0], verdicts[1],
                verdicts[2]);
}

int main(int argc, char** argv)
{
    bool badArg = argc < 4;
    const char* hoodPath = nullptr; // hood slide montages of the woman rig (utpp_hoodslide_woman.utpptrav); the man rig has none
    for (int i = 4; i < argc; ++i)
    {
        const std::string a = argv[i];
        if (a == "--diag")
            g_diag = true;
        else if (a == "--hood" && i + 1 < argc)
            hoodPath = argv[++i];
        else
            badArg = true;
    }
    if (badArg)
    {
        std::printf("usage: utpp_motion_traversal_test <traversal_table.json> <woman.utpptrav> <man.utpptrav> [--hood <woman hood file>] [--diag]\n");
        return 2;
    }
    std::string json, err;
    DecisionTable table;
    Check(ReadAll(argv[1], json), std::string("read ") + argv[1]);
    const bool tok = table.Load(json, err);
    Check(tok, "table load: " + err);
    TraversalFile files[2];
    const char* rigs[2] = {"woman", "man"};
    for (int i = 0; i < 2; ++i)
        Check(LoadTraversalFile(argv[i + 2], files[i], err), std::string("load ") + argv[i + 2] + ": " + err);
    if (!tok || files[0].montages.empty() || files[1].montages.empty())
    {
        std::printf("utpp_motion_traversal_test: %d passed, %d failed (data missing)\n", g_pass, g_fail + 1);
        return 1;
    }
    const auto climbs = ClimbCases();
    const auto vaults = VaultCases();
    const auto wideVaults = WideVaultCases();
    const auto lowHurdles = LowHurdleCases();
    for (int i = 0; i < 2; ++i)
    {
        Totals tc, tv;
        for (const Case& c : climbs)
            RunCase(table, files[i], c, rigs[i], true, tc);
        for (const Case& c : vaults)
            RunCase(table, files[i], c, rigs[i], true, tv);
        Config wideCfg; // wide vault is off by default (Vault_1_0 = vault-and-fall clips): the route is exercised with the key on
        wideCfg.wideVault = true;
        for (const Case& c : wideVaults)
            RunCase(table, files[i], c, rigs[i], true, tv, 4, &wideCfg);
        for (const Case& c : lowHurdles)
            RunCase(table, files[i], c, rigs[i], true, tv, 5);
        // outside the ranges: climb above the motion Mantle table (2.75 m), vault with < 10 cm back ledge height (the table's Mantle
        // row, Unsupported for a vault: a curb the game handles)
        RunCase(table, files[i], MakeClimb(3.0, 0.0, 0.6, 0.0, true, false), rigs[i], false, tc);
        RunCase(table, files[i], MakeVault(0.05, 0.3, 0.0, 5.0, 0.8, 0.0), rigs[i], false, tv);
        VehicleRules(table, files[i], rigs[i]);
        BodyHeights(table, files[i], rigs[i]);
        VaultRouting(table, files[i], rigs[i]);
        LegacyIdentity(table, files[i], rigs[i], i);
        StartWindowAndFoot(table, files[i], rigs[i]);
        RecordedStations(table, files[i], rigs[i]);
        ReleaseRules(table, files[i], rigs[i]);
        DropVault(table, files[i], rigs[i]);
        TrueDepthVault(table, files[i], rigs[i]);
        ObliqueTrueDepth(table, files[i], rigs[i]);
        DropVaultFinish(table, files[i], rigs[i]);
        VaultVerdicts(table, files[i], rigs[i]);
        {
            // hood slide: the driver appends the body's hood slide montages to its playable traversal montages; the same here
            TraversalFile merged = files[i];
            bool hood = false;
            if (i == 0)
            {
                TraversalFile hf;
                const bool ok = hoodPath && LoadTraversalFile(hoodPath, hf, err);
                Check(ok, std::string("load hood slide file ") + (hoodPath ? hoodPath : "(--hood not given)") + ": " + err);
                for (auto& m : hf.montages)
                    merged.montages.push_back(std::move(m));
                hood = ok && !hf.montages.empty();
            }
            HoodSlideRules(table, merged, rigs[i], hood);
        }
        const char* cn[6] = {"High", "Mid", "Low", "vault", "wide vault", "low hurdle"};
        for (int k = 0; k < 2; ++k)
            for (const auto& [alt, n] : (k == 0 ? tc : tv).alternatives)
                std::printf("%s %s grid, plan source [%s]: %d\n", rigs[i], k == 0 ? "climb" : "vault",
                            alt == " " ? "direct" : alt.c_str(), n);
        for (int k = 0; k < 6; ++k)
        {
            const Totals& t = k < 3 ? tc : tv;
            std::printf("%s %s: accepted %d of %d (minimum %d)\n", rigs[i], cn[k], t.accepted[k], t.total[k],
                        kMinAccepted[i][k]);
            Check(t.accepted[k] > 0, std::string(rigs[i]) + " " + cn[k] + ": no accepted traversal (coverage)");
            Check(t.accepted[k] >= kMinAccepted[i][k],
                  std::string(rigs[i]) + " " + cn[k] + ": fewer accepted traversals than the recorded minimum");
        }
        std::printf("%s climb: %d cases (%d started), max contact %.4f m, max planar step %.4f m/tick, %.4f m/clip "
                    "frame, max warp-added %.4f m, max dur err %.4f s, max dest err %.4f m, rate %.2f..%.2f, clamped "
                    "%d\n",
                    rigs[i], tc.cases, tc.started, tc.contact, tc.planarTick, tc.planarClip, tc.warpAdded, tc.durErr60,
                    tc.destErr, tc.minRate, tc.maxRate, tc.clamped);
        std::printf("%s vault: %d cases (%d started), max contact %.4f m, max planar step %.4f m/tick, %.4f m/clip "
                    "frame, max warp-added %.4f m\n",
                    rigs[i], tv.cases, tv.started, tv.contact, tv.planarTick, tv.planarClip, tv.warpAdded);
        for (int k = 0; k < 2; ++k)
            for (const auto& [sp, r] : (k == 0 ? tc : tv).bySpeed)
                std::printf("%s %s v %4.1f: %d cases, Ok %d, Rejected rate %d step %d warp %d, other %d\n", rigs[i],
                            k == 0 ? "climb" : "vault", sp / 10.0, r[0], r[1], r[2], r[3], r[4], r[5]);
        std::printf("%s no hand data: climb %d started (max lateral %.3f m), vault %d started (max lateral %.3f m, max land err "
                    "%.4f m)\n",
                    rigs[i], tc.noHands, tc.lateral, tv.noHands, tv.lateral, tv.landErr);
    }
    ObstacleContactRules();
    ObstacleContactAtBodyHeights();
    ObstacleContactHands();
    Mutations(table, files[0]);
    // M6: gate off -> the criteria above must catch the plans the gate rejects (the gate is load-bearing)
    {
        Config cfg;
        cfg.gate = false;
        int bad = 0, n = 0;
        auto all = ClimbCases();
        const auto vs = VaultCases();
        all.insert(all.end(), vs.begin(), vs.end());
        for (const Case& c : all)
        {
            Plan p;
            Metrics m60, m30;
            if (!Evaluate(table, files[0], c, cfg, p, m60, m30))
                continue;
            ++n;
            const double lim = ExpectedStepLimit(c.c.speed, c.o.action == GameAction::Climb);
            if (m60.contact > kContactMax || m60.planarTick > lim || m30.planarTick > lim ||
                m60.planarClip > lim || m60.warpAdded > lim ||
                (c.o.action == GameAction::Climb && (m60.durErr > 1.0 / 60.0 + 1e-9 || p.rateClamped)))
                ++bad;
        }
        Check(bad > 0, "mutation gate off: no criterion violation found (gate not load-bearing or checks blind)");
        std::printf("mutation gate off: %d of %d plans violate a criterion\n", bad, n);
    }
    std::printf("utpp_motion_traversal_test: %d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}

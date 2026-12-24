#pragma once
// UTPP motion stage 10.8 prep - MotionTraversal: drives one motion traversal montage from a Cyberpunk 2077 climb / vault
// start (PSM Climb / Vault OnEnter). Header only, offline, no game hooks (the seam is not wired here).
//
// Game side (decompiled 2.31 redscript, cyberpunk/player/psm/locomotionTransitions.script = LT):
//  - obstacle = PlayerObstacleSystem.GetCurrentClimbInfo(owner): descResult.topPoint / collisionNormal / topNormal /
//    topExtent / behindPoint / left+rightHandData, obstacleEnd, inputDirection (orphans.script:58976, 27659);
//  - Climb (ClimbEvents.GetClimbParameter LT:2713): obstacleHeight = topPoint.Z - player.Z, High > highThreshold,
//    Mid > midThreshold, else Low; durations = ClimbSpeedModifier * vertical/horizontalDuration<Type> (LT:2750-2751);
//    HorizontalDestination = topPoint + ownerForward * forwardStep; hand IK target per hand = grabPointEnd +
//    0.5 * (grabPointStart - grabPointEnd) (LT:2767/2770);
//  - Vault (VaultEvents.GetVaultParameter LT:3046): landing = (obstacleEnd.xy, max(behindPoint.Z, player.Z)),
//    Destination = landing + inputDirection * forwardStep, depth = topExtent; no duration in script (native body).
//
// motion side: BaseTraversal.hpp DecisionTable (CHT_TraversalAnims) picks the action + montage set, TraversalFile.hpp
// supplies the baked root track and the FrontLedge / BackLedge / BackFloor warp windows, SolveWarp bends the root.
//
// Mapping [P] (offline design, to be confirmed in game):
//  - Climb -> motion Mantle (the game always ends on top): HasFrontLedge, no back ledge, depth = max(topExtent,
//    climbMinMantleDepthM) so the table's depth >= 59 cm Mantle row applies; any other action is Unsupported.
//  - Vault -> motion Hurdle: front + back ledge + back floor (VaultDecisions.FitTest guarantees a floor behind,
//    LT:2901), depth = topExtent, BackLedgeHeight = topPoint.Z - landing Z; Mantle / Vault results are Unsupported
//    (they would not follow the game capsule over the obstacle). Vehicle batch: a vault over a vehicle (kind 1, reason
//    "vehicle") and a Hurdle whose obstacleEnd lies more than hurdleMaxTrueDepthM past topPoint (reason "deep") are
//    Unsupported too, so the game's vault animation plays (Config::vehicleVaultToGame / hurdleMaxTrueDepthM). With
//    Config::vehicleHoodSlide a vault over a vehicle is decided by the planner instead: hood slide montage (legs toward the
//    vehicle front), the table's Hurdle, or Unsupported (the vault verdict then refuses it and the game climbs instead). A body
//    whose traversal file has no hood slide montage keeps the game's vault over a vehicle unless the Hurdle fits (Plan::hoodToGame).
//  - MovementMode Walking (1) on the ground, Falling (3) when airborne (catch montages).
//  - Montage: the first montage of the decision (row order) present in the file with solvable windows and a
//    FrontLedge window (motion picks by MotionMatch over the set; no pose history here).
//  - Warp targets: FrontLedge = the game's grab point of the window's contact hand, yaw facing -collisionNormal;
//    BackLedge = that hand point + facing * topExtent at top height; BackFloor = game landing point. Without hand data
//    (vault, low climb: the game IKs no hand) the ROOT is warped to the centred line through topPoint (the hand keeps the
//    clip's lateral offset from the root: topPoint + lateral part of the window offset) and BackFloor = gameDestination
//    (review major 3: forcing each hand onto topPoint slid the root 0.2-0.6 m sideways and snapped it at the handback). Climb adds one root window FrontLedge end -> arrival frame toward HorizontalDestination so the
//    capsule path ends where the game puts the capsule.
//  - Climb game time = ClimbSpeedModifier * (verticalDuration<Type> + horizontalDuration<Type>) [P]: the script
//    only stores the two durations separately (SetVerticalDuration / SetHorizontalDuration, LT:2750-2751); that the
//    native body plays them back to back (sum) is an assumption to confirm in game.
//  - Duration: Climb plays at rate = clip arrival time / game climb time (clamped to [minRate, maxRate]); Vault
//    plays at rate 1 (no game duration). The montage hands back to MM (justTraversed) at the arrival frame
//    (climb) / the last warp window end (vault).
//  - Start frame: the frame (up to the FrontLedge window start) whose distance to the front contact point matches the
//    capsule's (stand-in for the MotionMatch start time).
//  - Gate: a plan whose warped root steps > maxStepM horizontally (per clip frame or per gateDt tick), whose warp adds
//    > maxStepM per clip frame, or whose climb rate had to be clamped is Rejected (the game animation is kept
//    when no alternative passes: Config::rejectedFallback).
//  - Jump start: a climb / vault that starts just after a jump (capsule still rising) uses the ground rows (Config::jumpStartAsGround).
// Units: metres, seconds, yaw radians about +Z. Facing convention of the baked .utpptrav root tracks (CP axes): yaw 0
// faces +Y (the clips move along +Y), forward(yaw) = (-sin yaw, cos yaw).
#include "TraversalFile.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace utpp::mm::traversal::v2
{
// Game action that started the traversal (gamePSMDetailedLocomotionStates Climb / Vault).
enum class GameAction : uint8_t
{
    Climb = 8,
    Vault = 9
};

// playerStateMachineLocomotion.climb / .vault static parameters (tweakdb.bin 2.31, read by
// tools/traversal/read_climb_tweaks.py). Runtime should pass the
// live values; the defaults are the 2.31 data, not tuning.
struct GameTweaks
{
    double highThreshold = 1.6;
    double midThreshold = 1.2;
    double verticalDuration[3] = {1.0, 0.6, 0.3}; // High, Mid, Low (CpClimbClass order)
    double horizontalDuration[3] = {0.3, 0.2, 0.1};
    double climbForwardStep = 0.3;
    double vaultForwardStep = 0.5;
};

// Obstacle data readable from redscript at Climb / Vault OnEnter (PlayerClimbInfo + GeometryDescriptionResult).
struct GameObstacle
{
    GameAction action = GameAction::Climb;
    V3 topPoint;        // descResult.topPoint (front edge, top surface)
    V3 collisionNormal; // descResult.collisionNormal (points away from the obstacle toward the player)
    V3 obstacleEnd;     // PlayerClimbInfo.obstacleEnd (vault)
    V3 behindPoint;     // descResult.behindPoint (vault)
    V3 inputDirection;  // PlayerClimbInfo.inputDirection (vault Destination direction, LT:3053/3063; used as given)
    double topExtent = 0; // descResult.topExtent (obstacle depth along the top)
    bool hasHands = false;
    V3 leftHand, rightHand; // grabPointEnd + 0.5 * (grabPointStart - grabPointEnd) per hand
    int kind = 0; // vehicle batch (TRAV-1 B): descResult.climbedEntity, 0 static geometry, 1 vehicle, 2 other entity
    // Measured by the script's own downward ray just behind a vaulted obstacle: topPoint.z minus the first floor below
    // (kNoFloorDepthM or more = nothing within the ray); < 0 = not measured. Read only with Config::dropVault.
    double floorDepthM = -1.0;
    // Hood slide (Config::vehicleHoodSlide), sent by the script for a vault over a vehicle: the vehicle's forward axis (world, only xy
    // is read) and the vehicle surface under the vault. hoodRise[s][l] = height of the vehicle's collision above topPoint.z at station s
    // (kHoodStations points from the front edge across the obstacle depth along the facing, kHoodStationFrac) and lane l (0 = V's left
    // at kHoodLaneM, 1 = centre, 2 = V's right; left / right of the facing -collisionNormal); >= kNoHoodM = no vehicle surface there.
    bool haveVehicleForward = false;
    V3 vehicleForward;
    bool haveHoodProfile = false;
    double hoodRise[5][3] = {};
};
inline constexpr double kNoFloorDepthM = 99.0;
inline constexpr int kHoodStations = 5;
inline constexpr int kHoodLanes = 3;
inline constexpr double kHoodLaneM = 0.35;                                       // half the shoulder width
inline constexpr double kHoodStationFrac[kHoodStations] = {0.1, 0.3, 0.5, 0.7, 0.9}; // of the depth along the facing
inline constexpr double kNoHoodM = 99.0;

struct CapsuleState
{
    V3 pos;                       // feet position (DefaultTransition.GetPlayerPosition)
    double yaw = 0;               // owner facing
    double speed = 0;             // horizontal linear speed, m/s
    bool airborne = false;        // Locomotion == 5 / dodgeAir / fall
    double climbSpeedModifier = 1; // gamedataStatType.ClimbSpeedModifier (<= 0 -> 1 as in LT:2746-2749)
    double verticalSpeed = 0;      // vertical velocity of the capsule before the event, m/s (+ up); 0 = unknown
    bool haveTakeoff = false;      // takeoffZ = capsule height of the last grounded feed shortly before an airborne event
    double takeoffZ = 0;
    uint8_t leadFoot = 0;          // foot planted at the event (contacts of the shown pose): 0 unknown (both / none), 1 left, 2 right (Config::leadFootRow)
    uint8_t hands = 0;             // what V holds (hood slide): kHandsEmpty / kHandsFists / kHandsRanged / kHandsMelee
};
inline constexpr uint8_t kHandsEmpty = 0;  // nothing in the hands
inline constexpr uint8_t kHandsFists = 1;  // fists / arm cyberware: nothing to hold, the empty-hand clips fit
inline constexpr uint8_t kHandsRanged = 2; // a ranged weapon: only the _equipped clips (support hand = the free hand) fit
inline constexpr uint8_t kHandsMelee = 3;  // another melee weapon in the hand: no slide clip fits

struct Config
{
    // Factor the body is drawn with (mm/BodyScale.hpp): the clip's root track and hand offsets are planned at drawn size against the
    // obstacle; the table, the climb class and the gate limits stay in game metres. 1 = the file's own lengths.
    double bodyScale = 1.0;
    double climbMinMantleDepthM = 0.60; // [P] > 59 cm table edge
    // TR-dll: 0.5 -> 0.40. Field 2026-11: running Mid climbs (Mantle_1_0_run_*, ~0.33 s of clip between the aligned start and the arrival
    // against the game's 0.8 s Mid climb) want rate 0.37-0.45 and were all Rejected(rate); the clip then plays slower than the clip,
    // like the game's own climb does. 0.5 reproduces the old behaviour.
    double minRate = 0.40;              // [P]
    double maxRate = 4.0;               // [P]
    bool warp = true;                   // false = play the clip unwarped (test mutation)
    bool matchDuration = true;          // false = rate 1 for climbs (test mutation)
    bool alignStart = true;             // false = always start at frame 0 (test mutation)
    double backFloorClearM = 0.30;      // [P] vault landing at least this far past the back edge
    bool gate = true;                   // reject plans that break the no-teleport / duration criteria
    double gateDt = 1.0 / 30.0;         // [P] slowest game tick the gate simulates
    double maxStepM = 0.30;             // report 7, stage 10.8: horizontal root step and warp-added step per frame (woman rig)
    // male parity (TR-dll): maxStepM is defined for the woman rig (root length 1.0); the gate limit is maxStepM * RigScale so a
    // rig whose clips are baked smaller (man = woman * 0.944, the hip ratio of the two skeletons) gets the same relative limit
    // instead of the same absolute 0.30 m. false = the old fixed limit for every rig.
    // Measured (motion_traversal_test, motion_knee data): scaling the limit makes the man rig reject MORE (Low 108 -> 81, vault 630 -> 558 accepted),
    // because the warp stretches the smaller rig towards the same world geometry; it only equalises man with woman. Default off.
    bool scaleGateByRig = false;
    double manRigScale = 0.944;         // player_man_skeleton root / limb length relative to player_woman_skeleton
    // TR-dll: a running CLIMB start (capsule speed >= runSpeedMs, the table's run speed row = 250 cm/s) uses the larger limit maxStepRunM
    // (vaults keep maxStepM: their planar step never exceeded it, only the warp-added step did, and that was not investigated).
    // Measured (--diag of motion_traversal_test): the run Mantle clips hold the capsule nearly still while the clip runs in towards the ledge
    // (the capsule is closer than the clip's FrontLedge window start) and then cover the rest in the 3 arrival frames at 0.33-0.37 m per
    // 30 fps tick (10-11 m/s, ~2x the clip's own 5.4 m/s run), independent of height / distance / speed, so the fixed 0.30 m rejected every
    // running Low / Mid climb (field: climbs >= 3 m/s rejected 34 of 38). 0 = the fixed limit for every speed.
    double runSpeedMs = 2.5;
    double maxStepRunM = 0.40;
    // TR-dll vault routing (table untouched, so any installed utpp_traversal_table.json behaves the same):
    //  - wideVault: a game vault the table maps to Mantle (depth >= 59 cm) is evaluated again as "no back floor" (the table's Vault row,
    //    depth clamped under 59 cm) so the Vault_1_0 / Catch_Vault montages are reachable; their landing is a root window to the game
    //    Destination (the clips have no BackFloor window). DEFAULT OFF: the Vault_1_0 / Catch_Vault clips are vault-and-FALL clips (root z
    //    keeps dropping at free-fall speed, -6 .. -12 m by the clip end; at the frame the root passes the start height it still descends
    //    at ~5.7 m/s), the table's own "HasBackFloor = false" row, so the planned hand-back is mid-fall, not a touchdown. The route is kept
    //    behind the key for a drop-off vault / a later landing clip.
    //  - lowHurdle: a drop of lowHurdleMinM .. 50 cm behind the edge (table: no row, CheckFailed) is evaluated as 50 cm -> the Hurdle rows.
    bool wideVault = false;
    bool lowHurdle = true;
    //  - dropVault (menu option, off by default): the game's behindPoint is clamped to the feet height (VaultEvents landing
    //    formula), so a drop behind the obstacle reads as a floor and picks a Hurdle that ends on thin air. With the key on and a
    //    measured floor more than dropVaultMinFloorDepthM below the obstacle top (the reference traces its back floor from the
    //    back ledge down to about 1.36 m below it; nothing found = no back floor), the table gets HasBackFloor = false, which is
    //    its Vault row (the Vault_1_0 vault-and-fall montages). No window is added: after the last ledge window the clip runs on
    //    until its root is dropVaultClearM past the back edge (the running / walking clips have only the FrontLedge window, which
    //    ends with the body still in front of the obstacle), never past the frame back at the start height. The game's fall and
    //    the air / landing selection take over from there (the game leaving its vault ends the montage earlier).
    bool dropVault = false;
    double dropVaultMinFloorDepthM = 1.40;
    double dropVaultClearM = 0.35; // [P] root past the back edge at the hand-back (the standing clip's BackLedge end)
    //    The game ends its vault by itself, which ends the montage: logged vaults before a drop lasted 0.35 s running and
    //    standing, 0.43 s walking (all logged vaults 0.20..0.55 s at montage rate 1). At rate 1 the standing and walking clips
    //    were cut with the root still in front of the obstacle, so a drop vault plays at the rate that reaches its end frame in
    //    dropVaultGameS (never slower than the clip, at most dropVaultMaxRate; the root step gate applies at that rate).
    double dropVaultGameS = 0.38;
    double dropVaultMaxRate = 1.6;
    //  - dropVaultFinish (menu option, on by default in the DLL; off in a default Config; acts on dropVault plans): the hand-back of a
    //    drop vault moves on to the first montage frame motion matching can continue the montage's sequence from (exitSearchFrames: the
    //    first searchable row of the traversal-exit databases; the frames before it are excluded from the search, so a hand-back before
    //    it made the fresh search jump the pose forward), and the montage keeps a release tail when the game ends its vault first; the
    //    expected fall does not end that tail (TailInputs::dropFinish). The play rate stays the one that reaches the clearance end in
    //    dropVaultGameS.
    bool dropVaultFinish = false;
    // Per montage of the planned traversal file (index in TraversalFile::montages): the first montage frame with a searchable
    // traversal-exit row, -1 = unknown. Filled by the caller, not owned; nullptr = unknown for every montage.
    const std::vector<int>* exitSearchFrames = nullptr;
    //  - trueDepthVault (menu option, on by default in the DLL; off in a default Config): the game's topExtent can be much longer than
    //    the obstacle's depth along the facing (obstacleEnd - topPoint projected on -collisionNormal), which sends a hurdle-sized block
    //    to the table's Mantle row (depth >= 59 cm), Unsupported for a game vault, so the game's own vault plays. With the key on, a game
    //    vault without a drop whose topExtent reaches trueDepthEdgeM but whose depth along the facing lies in (0, trueDepthEdgeM) gives
    //    the table that depth (VaultTableDepthM), and the BackLedge / BackFloor targets use it as the back edge. Such a vault (Hurdle or wide Vault) whose
    //    course crosses more than hurdleMaxTrueDepthM of the top (|obstacleEnd - topPoint|; a wide Vault: its part across the
    //    facing; an oblique start) is Unsupported
    //    ("oblique").
    bool trueDepthVault = false;
    double trueDepthEdgeM = 0.59; // the table's Hurdle / Mantle depth edge
    double lowHurdleMinM = 0.10;
    bool centreRootWithoutHands = true; // false = pre-review hand-less targets: every hand on topPoint (test mutation)
    // vehicle batch (TRAV-1 B): a vault over a vehicle (GameObstacle::kind 1) is Unsupported ("vehicle"): motion has no
    // slide-over-hood montage and a Hurdle stretched over a car body passes the legs through it; the game's vault animation
    // plays instead (v1 gate release). Mantle / climb onto a vehicle is unchanged.
    bool vehicleVaultToGame = true;
    // Hood slide (menu option traversal.hoodSlide, on by default in the DLL; off in a default Config): a vault over a vehicle (kind 1)
    // is decided here instead of being left to the game (vehicleVaultToGame is not read then). PlanTraversal tries in order:
    //  1. a hood slide montage of the traversal file (montages with a SIDE line), with the legs toward the vehicle's FRONT from either
    //     side (never toward the windshield / rear window): the side is V's left when V's left points along the vehicle forward axis
    //     (|cos| >= kHoodAlongCos), else V's right; the montage whose SIDE equals that side (native or mirrored clip). Only on the
    //     ground, inside the height range the montages were checked for (hoodMinHeightM .. hoodMaxHeightM), in the montage's speed
    //     band, at least hoodMinDepthM deep, with empty hands / fists (a ranged weapon needs an _equipped montage, another melee
    //     weapon has none), and when the hood profile under all three lanes (centre, the leg lane and the support hand's lane
    //     toward the windshield) stays within hoodMaxRiseM of the front edge top. The table and its depth rule are skipped, the
    //     gate applies;
    //  2. the table's Hurdle (depth rule kept), when the whole profile (three lanes) stays within hoodMaxRiseM;
    //  3. nothing: Unsupported, so the vault verdict refuses the game's vault and the game climbs onto the vehicle instead. When the
    //     traversal file has no hood slide montage at all (a body without the hood file), the mod has nothing of its own for the
    //     vehicle: the vault stays the game's (Plan::hoodToGame, verdict 2) as with the option off.
    // Plan::hoodNote says why the slide was not taken.
    bool vehicleHoodSlide = false;
    double hoodMaxRiseM = 0.15;    // [P] profile step above the front edge top that blocks the path (windshield, roof, rear window)
    double hoodMinHeightM = 0.55;  // top above the feet: the range the slide montages were checked for offline (bake, hood heights)
    double hoodMaxHeightM = 1.20;
    double hoodMinDepthM = 0.80;   // [P] shallower obstacles (a motorcycle, a car's nose) take the Hurdle: the clips plant the hand
                                   // and slide the hips across a top at least 1 m deep (bake clearance box)
    double hoodIdleMaxMs = 1.0;    // speed bands of the game's vault clips (idle / walk / sprint), as its animation graph picks them
    double hoodWalkMaxMs = 6.5;
    double hoodWalkMaxArmedMs = 4.5;
    // vehicle batch (TRAV-1 C): a Hurdle whose true depth (obstacleEnd - topPoint along the facing) exceeds this is Unsupported
    // ("deep") even when topExtent fits the Hurdle row (fallback when climbedEntity is not filled) [P]
    double hurdleMaxTrueDepthM = 0.90;
    // Start window: the montage start frame is searched only inside the montage's pose-search sampling range (kStartWindows,
    // seconds from the montage start; frames whose time lies in [min, max], or the frame nearest to the range when none does).
    // A montage without an entry keeps the full search. Default off: the old search runs from frame 0 to the FrontLedge window start.
    bool clampStartWindow = false;
    // Lead foot: with CapsuleState::leadFoot known, every montage of the decision is planned and the accepted plans are ranked by the
    // foot the montage has planted at its planned start frame (kStartContacts): the same foot first, then an unknown / both / no foot
    // planted, then the other foot (row order inside each rank). The name suffix ("Lfoot" / "Rfoot") is not used: it names the foot
    // planted at the montage start, and the planned start usually lies one step later. When every candidate is rejected the
    // row-order choice's rejection is returned, so the accepted set can only grow. Default off (row order only).
    bool leadFootRow = false;
    // With clampStartWindow: when every in-window plan is rejected by the gate, plan again with the full start search (the start may then
    // lie past the window; Plan::startOutsideWindow), so the accepted set is never smaller than without the window.
    bool startWindowFallback = true;
    // Jump start: the game starts a climb / vault a moment after V jumps, with the capsule off the ground and still going up. The
    // reference starts that traversal from the ground (same button press); its airborne catch montages are authored for a fast fall
    // (the clip root drops about half a metre per frame inside the FrontLedge window, which the warp would have to cancel:
    // Rejected(warp)). An airborne start with the capsule rising faster than jumpRisingMinMs is therefore evaluated with the table's
    // ground rows: first with the obstacle height above the takeoff height (CapsuleState::takeoffZ, rise 0 .. jumpTakeoffMaxRiseM),
    // then above the capsule; when neither gives an accepted plan, with the airborne rows. The game's climb class / duration, the
    // warp targets and the gate are those of the real event.
    bool jumpStartAsGround = true;
    double jumpRisingMinMs = 0.5;
    double jumpTakeoffMaxRiseM = 1.3;
    // Rejected fallback: when the plan is Rejected by the gate, plan again with the other montages of the row and with neighbouring
    // table rows (airborne: the ground rows; the other Hurdle depth row; the neighbouring speed rows) instead of handing the
    // traversal back to the game. The same gate applies, so the accepted set can only grow; when nothing passes, the first
    // rejection is returned. Neither this nor the jump start applies to a climb onto a vehicle.
    bool rejectedFallback = true;
    // Jump start by height (climbs): the distance alignment alone starts the clip standing on the ground while the capsule is
    // already in the air, so the shown pose waits at the clip's take-off. With a known take-off height the start frame moves on
    // (not past the FrontLedge window end minus jumpStartMinWindowFrames) to the first frame whose root has risen as far as the
    // capsule has. A start the gate rejects is planned again without this.
    bool jumpStartByHeight = true;
    double jumpStartMinRiseM = 0.15;
    int jumpStartMinWindowFrames = 3;
    // trav tests only: non-empty = skip the decision table / action mapping and plan this montage of the file
    // (still needs solvable windows and a FrontLedge window); empty (default) = the table decides
    std::string forceMontage;
};

enum class StartResult : uint8_t
{
    Ok,
    BadInput,
    CheckFailed,   // table: no traversal for these inputs
    MontageFailed, // table action without montages / none of them in the file
    Unsupported,   // action does not fit the game action (e.g. Mantle for a vault)
    Rejected       // gate: the warped root would teleport or the climb time cannot be matched -> keep the game anim
};

inline const char* ToString(StartResult r)
{
    switch (r)
    {
    case StartResult::Ok: return "Ok";
    case StartResult::BadInput: return "BadInput";
    case StartResult::CheckFailed: return "CheckFailed";
    case StartResult::MontageFailed: return "MontageFailed";
    case StartResult::Unsupported: return "Unsupported";
    case StartResult::Rejected: return "Rejected";
    }
    return "?";
}

// A montage at the drawn size of the body: root track and hand offsets x aScale, everything the planner reads, without the pose data.
inline TravMontage DrawnSize(const TravMontage& aM, double aScale)
{
    TravMontage m;
    m.name = aM.name;
    m.sequence = aM.sequence;
    m.lengthS = aM.lengthS;
    m.rateScale = aM.rateScale;
    m.blendInS = aM.blendInS;
    m.blendInOption = aM.blendInOption;
    m.blendOutS = aM.blendOutS;
    m.blendOutOption = aM.blendOutOption;
    m.autoBlendOut = aM.autoBlendOut;
    m.blendOutTriggerS = aM.blendOutTriggerS;
    m.action = aM.action;
    m.fps = aM.fps;
    m.frames = aM.frames;
    m.rootZFromRtz = aM.rootZFromRtz;
    m.sections = aM.sections;
    m.windows = aM.windows;
    m.root = aM.root;
    m.side = aM.side;
    for (RootKey& k : m.root)
        k.pos = k.pos * aScale;
    for (TravWindow& w : m.windows)
        w.offset = w.offset * aScale;
    return m;
}

struct Plan
{
    StartResult result = StartResult::BadInput;
    const char* reason = ""; // static string: game-side rule behind an Unsupported plan ("vehicle", "deep") or the gate criterion behind a
                             // Rejected one ("rate", "step", "warp", = rejectReason); "" otherwise
    Decision decision;
    const TravMontage* montage = nullptr;
    double bodyScale = 1.0; // Config::bodyScale of this plan (the contact pass measures the body at the same size)
    CpClimbClass climbClass = CpClimbClass::Low;
    double obstacleHeight = 0;
    double landingZ = 0;
    std::vector<WarpWindow> windows;  // SolveWarp windows (baked windows + climb arrival window)
    std::vector<V3> windowTargets;    // world target per window (warp point target)
    std::vector<V3> windowOffsets;    // warp point offset per window (root space)
    std::vector<int> windowIgnoreZ;
    std::vector<RootKey> warped;      // world root per clip frame (frames before startFrame repeat the start)
    int startFrame = 0;               // montage start frame (distance alignment, motion MotionMatch start time)
    int endFrame = 0;                 // hand-back frame
    double endClipTime = 0;           // endFrame / fps
    double rate = 1;                  // pose time per game second
    double gameDuration = -1;         // climb: ClimbSpeedModifier * (vertical + horizontal) [P] sum, the script stores
                                      // them separately (LT:2750-2751); vault: -1 (not in data)
    bool rateClamped = false;
    double rateWanted = 1;            // clip time / game duration before the [minRate, maxRate] clamp (1 = no duration match)
    bool startOutsideWindow = false;  // clampStartWindow: planned again without the window after a gate rejection (startWindowFallback)
    const char* alternative = "";     // static string: not the direct row evaluation gave this plan ("jumpStart", "montage", "ground",
                                      // "depthRow", "speedRow"); "" = direct
    const char* rejectReason = "";    // static string: why the gate rejected the plan ("rate", "step", "warp"); "" when not rejected
    double gateStepLimit = 0;         // horizontal step limit the gate applied (Config::maxStepM scaled by the rig), metres
    double gatePlanarStep = 0;        // max horizontal root step per clip frame and per gateDt tick
    double gateWarpAdded = 0;         // max (warped - animated) root step per clip frame
    V3 gameDestination;               // HorizontalDestination (climb) / Destination (vault)
    bool dropBehind = false;          // vault with no floor behind (Config::dropVault): the game's fall takes over, no release tail
    bool dropFinish = false;          // drop vault with Config::dropVaultFinish: keeps a release tail, the fall does not end it
    double tableDepthM = 0;           // obstacle depth given to the table and used as the back edge (VaultTableDepthM)
    bool trueDepth = false;           // tableDepthM is the depth along the facing instead of topExtent (Config::trueDepthVault)
    int heightStartFrames = 0;        // jump start: frames the start moved on by the root height (Config::jumpStartByHeight)
    // hood slide (Config::vehicleHoodSlide, vault over a vehicle only): "slide" = a hood slide montage was planned, otherwise why not
    // (static string: "air", "noAxis", "along", "height", "shallow", "hands", "profile", "noMontage", "speed", "side", "gate");
    // "" = not a hood decision
    const char* hoodNote = "";
    int hoodWant = 0;                 // legs side toward the vehicle front: +1 V's left, -1 V's right, 0 none (along / no axis)
    bool hoodToGame = false;          // hood decision without a playable plan for a body with no hood slide montage: the vault
                                      // stays the game's (verdict 2), as with the option off
};

struct Frame
{
    RootKey root;       // world root after this tick
    V3 delta;           // root translation this tick
    double poseTime = 0; // montage time to sample the pose at
    bool done = false;  // montage handed back to MM
    bool justTraversed = false; // true on the hand-back tick only (MM chooser JustTraversed)
};

namespace motion_detail
{
// Root-length scale of the rig a traversal file was baked for, relative to the woman rig: "player_man_skeleton" -> manRigScale,
// anything else (woman / unknown) -> 1.
inline double RigScale(const TraversalFile& aFile, const Config& aCfg)
{
    if (!aCfg.scaleGateByRig)
        return 1.0;
    const std::string& n = aFile.rigName;
    return n.find("man") != std::string::npos && n.find("woman") == std::string::npos ? aCfg.manRigScale : 1.0;
}
// Horizontal step limit of the gate (m per clip frame / per gateDt tick): Config::maxStepM scaled by the rig; a running climb start (speed >=
// Config::runSpeedMs) may use the larger Config::maxStepRunM.
inline double StepLimit(const TraversalFile& aFile, const CapsuleState& aC, const Config& aCfg, bool aClimb)
{
    const double base = aCfg.maxStepM * RigScale(aFile, aCfg);
    if (!aClimb || aCfg.maxStepRunM <= 0.0 || !std::isfinite(aC.speed) || aC.speed < aCfg.runSpeedMs)
        return base;
    return std::max(base, aCfg.maxStepRunM);
}
inline V3 Horizontal(V3 v) { return {v.x, v.y, 0}; }
inline V3 Forward(double aYaw) { return {-std::sin(aYaw), std::cos(aYaw), 0}; }
inline double YawOf(V3 aDir) { return std::atan2(-aDir.x, aDir.y); }
inline V3 Normalized(V3 v)
{
    const double l = Len(v);
    return l > 1e-9 ? v * (1.0 / l) : V3{};
}
inline RootKey Sample(const std::vector<RootKey>& aKeys, double aFrame)
{
    if (aKeys.empty())
        return {};
    if (aFrame <= 0)
        return aKeys.front();
    const double last = static_cast<double>(aKeys.size() - 1);
    if (aFrame >= last)
        return aKeys.back();
    const size_t i = static_cast<size_t>(aFrame);
    const double a = aFrame - static_cast<double>(i);
    const RootKey& p = aKeys[i];
    const RootKey& q = aKeys[i + 1];
    return {p.pos + (q.pos - p.pos) * a, p.yaw + WrapPi(q.yaw - p.yaw) * a};
}
// First frame after aFrom whose root height reaches the top of the clip's climb (max z after aFrom - aTolM).
inline int ArrivalFrame(const TravMontage& aM, int aFrom, double aTolM)
{
    const size_t n = aM.root.size();
    double zMax = -1e9;
    for (size_t f = static_cast<size_t>(std::max(aFrom, 0)); f < n; ++f)
        zMax = std::max(zMax, aM.root[f].pos.z);
    for (size_t f = static_cast<size_t>(std::max(aFrom, 0)); f < n; ++f)
        if (aM.root[f].pos.z >= zMax - aTolM)
            return static_cast<int>(f);
    return static_cast<int>(n) - 1;
}
// First frame after the apex (highest root z at or after aFrom) whose root z is back within 3 cm of the clip's start height = the
// touchdown of a vault / drop clip; the last frame when the clip never comes back down.
inline int VaultLandingFrame(const TravMontage& aM, int aFrom)
{
    const size_t n = aM.root.size();
    if (n == 0)
        return 0;
    size_t apex = static_cast<size_t>(std::clamp(aFrom, 0, static_cast<int>(n) - 1));
    for (size_t f = apex; f < n; ++f)
        if (aM.root[f].pos.z > aM.root[apex].pos.z)
            apex = f;
    for (size_t f = apex; f < n; ++f)
        if (aM.root[f].pos.z <= aM.root.front().pos.z + 0.03)
            return static_cast<int>(f);
    return static_cast<int>(n) - 1;
}
} // namespace motion_detail

// Pose-search sampling range per traversal montage (seconds from the montage start): the reference picks the montage start time only
// inside this range (Config::clampStartWindow).
struct StartWindow
{
    const char* montage;
    double minS, maxS;
};
inline constexpr StartWindow kStartWindows[] = {
    {"AM_M_Neutral_Traversal_Vault_1_0_walk_F_Rfoot", 0.0, 0.5068},
    {"AM_M_Neutral_Traversal_Vault_1_0_stand_F_Lfoot", 0.0, 0.0846},
    {"AM_M_Neutral_Traversal_Vault_1_0_run_F_Lfoot", 0.0, 0.6141},
    {"AM_M_Neutral_Traversal_Mantle_1_0_walk_F_Rfoot", 0.0, 0.7452},
    {"AM_M_Neutral_Traversal_Mantle_1_0_walk_F_Lfoot", 0.0, 0.3689},
    {"AM_M_Neutral_Traversal_Mantle_1_0_stand_F_Rfoot", 0.0, 0.1006},
    {"AM_M_Neutral_Traversal_Mantle_1_0_stand_F_Lfoot", 0.0, 0.0999},
    {"AM_M_Neutral_Traversal_Mantle_1_0_run_F_Rfoot", 0.0, 0.3229},
    {"AM_M_Neutral_Traversal_Mantle_1_0_run_F_Lfoot", 0.0, 0.3292},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_V2_Rfoot", 0.0, 0.4994},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_V2_Lfoot", 0.0, 0.5040},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_Rfoot", 0.0, 0.8422},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_Lfoot", 0.0, 0.7256},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_stand_F_V2_Rfoot", 0.0, 0.1211},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_stand_F_V2_Lfoot", 0.0, 0.0746},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_V2_Rfoot", 0.0, 0.6668},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_V2_Lfoot", 0.0, 0.6653},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_Rfoot", 0.0, 0.4784},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_Lfoot", 0.0, 0.4865},
    {"AM_M_Neutral_Traversal_Climb_Start_2_5_walk_F_Rfoot", 0.0, 1.0308},
    {"AM_M_Neutral_Traversal_Climb_Start_2_5_walk_F_Lfoot", 0.0, 0.9535},
    {"AM_M_Neutral_Traversal_Climb_Start_2_5_stand_F_Rfoot", 0.0, 0.1619},
    {"AM_M_Neutral_Traversal_Climb_Start_2_5_stand_F_Lfoot", 0.0, 0.1686},
    {"AM_M_Neutral_Traversal_Climb_Start_2_5_run_F_Rfoot", 0.0, 0.5090},
    {"AM_M_Neutral_Traversal_Climb_Start_2_5_run_F_Lfoot", 0.0, 0.5090},
    {"AM_M_Neutral_Traversal_Catch_Vault_med", 0.8679, 0.9014},
    {"AM_M_Neutral_Traversal_Catch_Vault_low", 0.8798, 0.9133},
    {"AM_M_Neutral_Traversal_Catch_Vault_high", 0.8530, 0.8865},
    {"AM_M_Neutral_Traversal_Catch_Mantle_med_stand", 0.8393, 0.8726},
    {"AM_M_Neutral_Traversal_Catch_Mantle_low_stand", 0.8663, 0.9001},
    {"AM_M_Neutral_Traversal_Catch_Hurdle_med_stand", 0.8344, 0.8693},
    {"AM_M_Neutral_Traversal_Catch_Hurdle_low_stand", 0.8320, 0.8669},
    {"AM_M_Neutral_Traversal_Catch_Hurdle_high_stand", 0.8775, 0.9124},
    {"AM_M_Neutral_Traversal_Catch_Cliff_high_standF", 0.9053, 0.9402},
};

inline const StartWindow* FindStartWindow(const std::string& aMontage)
{
    for (const StartWindow& w : kStartWindows)
        if (aMontage == w.montage)
            return &w;
    return nullptr;
}

// Frames [aFirst, aLast] whose time f / fps lies inside the montage's start window (1e-6 s tolerance); when no frame does (a range
// narrower than one frame), the single frame nearest to the range centre. false = no window for this montage.
inline bool StartWindowFrames(const TravMontage& aM, int& aFirst, int& aLast)
{
    const StartWindow* w = FindStartWindow(aM.name);
    if (!w || aM.frames < 1 || aM.fps <= 0)
        return false;
    const int last = aM.frames - 1;
    aFirst = std::clamp(static_cast<int>(std::ceil(w->minS * aM.fps - 1e-6)), 0, last);
    aLast = std::clamp(static_cast<int>(std::floor(w->maxS * aM.fps + 1e-6)), 0, last);
    if (aFirst > aLast)
        aFirst = aLast = std::clamp(static_cast<int>(std::lround(0.5 * (w->minS + w->maxS) * aM.fps)), 0, last);
    return true;
}

// Foot contact spans of the montage sources (contact curves > 0.5, seconds from the montage start; spans and gaps shorter than one
// 30 fps frame removed), from 0 to the montage's start window max + kStartContactTailS. Montages without a row have no contact data.
struct StartContact
{
    const char* montage;
    uint8_t foot; // 1 left, 2 right
    double fromS, toS;
};
inline constexpr double kStartContactTailS = 0.6;
inline constexpr StartContact kStartContacts[] = {
    {"AM_M_Neutral_Traversal_Vault_1_0_stand_F_Lfoot", 1, 0.0000, 0.2667},
    {"AM_M_Neutral_Traversal_Vault_1_0_stand_F_Lfoot", 2, 0.0000, 0.2333},
    {"AM_M_Neutral_Traversal_Vault_1_0_run_F_Lfoot", 1, 0.0000, 0.0500},
    {"AM_M_Neutral_Traversal_Vault_1_0_run_F_Lfoot", 2, 0.3167, 0.4000},
    {"AM_M_Neutral_Traversal_Mantle_1_0_walk_F_Rfoot", 1, 0.2667, 0.7333},
    {"AM_M_Neutral_Traversal_Mantle_1_0_walk_F_Rfoot", 2, 0.0000, 0.2333},
    {"AM_M_Neutral_Traversal_Mantle_1_0_walk_F_Rfoot", 2, 0.8167, 1.0667},
    {"AM_M_Neutral_Traversal_Mantle_1_0_walk_F_Lfoot", 1, 0.0000, 0.2833},
    {"AM_M_Neutral_Traversal_Mantle_1_0_walk_F_Lfoot", 1, 0.6333, 0.7000},
    {"AM_M_Neutral_Traversal_Mantle_1_0_walk_F_Lfoot", 2, 0.3167, 0.6667},
    {"AM_M_Neutral_Traversal_Mantle_1_0_run_F_Rfoot", 1, 0.2500, 0.3667},
    {"AM_M_Neutral_Traversal_Mantle_1_0_run_F_Rfoot", 2, 0.0000, 0.0667},
    {"AM_M_Neutral_Traversal_Mantle_1_0_run_F_Lfoot", 2, 0.2667, 0.4333},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_V2_Rfoot", 1, 0.0000, 0.2833},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_V2_Rfoot", 1, 0.6833, 0.8167},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_V2_Rfoot", 2, 0.3000, 0.8000},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_V2_Lfoot", 1, 0.0000, 0.2833},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_V2_Lfoot", 1, 0.6167, 0.7500},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_V2_Lfoot", 2, 0.3000, 0.6833},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_Rfoot", 1, 0.3167, 0.9000},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_Rfoot", 2, 0.0000, 0.3000},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_Rfoot", 2, 0.8833, 1.2000},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_Lfoot", 1, 0.0000, 0.2833},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_Lfoot", 1, 0.7833, 0.9833},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_walk_F_Lfoot", 2, 0.3000, 0.7333},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_V2_Rfoot", 1, 0.0000, 0.0833},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_V2_Rfoot", 1, 0.5833, 0.6833},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_V2_Rfoot", 2, 0.3000, 0.3833},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_V2_Lfoot", 1, 0.3000, 0.3667},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_V2_Lfoot", 2, 0.0000, 0.0500},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_V2_Lfoot", 2, 0.5833, 0.7000},
    {"AM_M_Neutral_Traversal_Hurdle_1_0_run_F_Rfoot", 1, 0.2333, 0.3000},
};

// Feet planted at a montage frame (kStartContacts): 0 unknown (no contact data for the montage, or the frame lies past the covered
// range), 1 left only, 2 right only, 3 both, 4 none.
inline uint8_t StartPlantedFoot(const TravMontage& aM, int aFrame)
{
    const StartWindow* w = FindStartWindow(aM.name);
    if (!w || aM.fps <= 0)
        return 0;
    const double t = static_cast<double>(aFrame) / aM.fps;
    bool known = false, left = false, right = false;
    for (const StartContact& c : kStartContacts)
    {
        if (aM.name != c.montage)
            continue;
        known = true;
        if (t >= c.fromS - 1e-6 && t <= c.toS + 1e-6)
            (c.foot == 1 ? left : right) = true;
    }
    if (!known || t > w->maxS + kStartContactTailS + 1e-6)
        return 0;
    return left && right ? 3 : (left ? 1 : (right ? 2 : 4));
}

// Lead-foot rank of a planned start (Config::leadFootRow): 0 the lead foot is the montage's only planted foot at the start frame,
// 1 unknown / both / none planted, 2 the other foot only.
inline int StartFootRank(const TravMontage& aM, int aStartFrame, uint8_t aLeadFoot)
{
    const uint8_t f = StartPlantedFoot(aM, aStartFrame);
    if (aLeadFoot == 0 || f == 0 || f > 2)
        return 1;
    return f == aLeadFoot ? 0 : 2;
}

// Lead foot of a montage from its name suffix: 1 "Lfoot", 2 "Rfoot", 0 none.
inline uint8_t MontageLeadFoot(const std::string& aName)
{
    auto ends = [&](const char* s) {
        const size_t n = std::char_traits<char>::length(s);
        return aName.size() >= n && aName.compare(aName.size() - n, n, s) == 0;
    };
    return ends("Lfoot") ? 1 : (ends("Rfoot") ? 2 : 0);
}

// A vault with no floor behind (Config::dropVault and a measured floor depth).
inline bool IsDropBehind(const GameObstacle& aO, const Config& aCfg)
{
    return aCfg.dropVault && aO.action == GameAction::Vault && std::isfinite(aO.floorDepthM) &&
           aO.floorDepthM > aCfg.dropVaultMinFloorDepthM;
}

// Depth of the obstacle along the facing (-collisionNormal, horizontal): obstacleEnd - topPoint projected on it, metres
// (0 when the normal has no horizontal part).
inline double FacingDepthM(const GameObstacle& aO)
{
    const double fx = -aO.collisionNormal.x, fy = -aO.collisionNormal.y, fl = std::hypot(fx, fy);
    if (!(fl > 1e-9))
        return 0.0;
    return ((aO.obstacleEnd.x - aO.topPoint.x) * fx + (aO.obstacleEnd.y - aO.topPoint.y) * fy) / fl;
}

// Obstacle depth the table and the back-edge targets use: topExtent, or (Config::trueDepthVault) the depth along the facing for a
// game vault without a drop whose topExtent reaches the Mantle edge while the depth along the facing lies under it.
inline double VaultTableDepthM(const GameObstacle& aO, const Config& aCfg, bool* aTrueDepth = nullptr)
{
    if (aTrueDepth)
        *aTrueDepth = false;
    if (!aCfg.trueDepthVault || aO.action != GameAction::Vault || IsDropBehind(aO, aCfg) || !(aO.topExtent >= aCfg.trueDepthEdgeM))
        return aO.topExtent;
    const double d = FacingDepthM(aO);
    if (!std::isfinite(d) || !(d > 0.0) || !(d < aCfg.trueDepthEdgeM))
        return aO.topExtent;
    if (aTrueDepth)
        *aTrueDepth = true;
    return d;
}

// Chooser inputs (motion units) for a game climb / vault start.
inline Inputs MakeGameInputs(const GameObstacle& aO, const CapsuleState& aC, const Config& aCfg, double& aHeightM,
                             double& aLandingZ)
{
    aHeightM = aO.topPoint.z - aC.pos.z;
    aLandingZ = std::max(aO.behindPoint.z, aC.pos.z);
    const int mode = aC.airborne ? 3 : 1; // EMovementMode Falling / Walking
    if (aO.action == GameAction::Climb)
        return MakeInputsFromMetres(true, false, false, aHeightM, std::max(aO.topExtent, aCfg.climbMinMantleDepthM), 0.0,
                                    aC.speed, mode);
    const bool drop = IsDropBehind(aO, aCfg); // aLandingZ stays the game's own landing formula (its capsule destination)
    return MakeInputsFromMetres(true, true, !drop, aHeightM, VaultTableDepthM(aO, aCfg),
                                drop ? aO.floorDepthM : aO.topPoint.z - aLandingZ, aC.speed, mode);
}

namespace motion_detail
{
// Table inputs changed for an alternative evaluation (jump start / rejected fallback); everything else is that of the real event.
struct RowVariant
{
    bool ground = false;   // MovementMode Walking
    double heightM = -1;   // > 0: ObstacleHeight input (metres)
    double depthCm = -1;   // >= 0: ObstacleDepth input
    double speedCmS = -1;  // >= 0: Speed input
};
inline Plan PlanOnce(const DecisionTable& aTable, const TraversalFile& aFile, const GameObstacle& aO,
                          const CapsuleState& aC, const GameTweaks& aT, const Config& aCfg, const RowVariant& aRow = {})
{
    using namespace motion_detail;
    Plan p;
    const V3 facing = Normalized(Horizontal(aO.collisionNormal * -1.0));
    if (Len(facing) < 0.5 || !std::isfinite(aO.topPoint.x + aO.topPoint.y + aO.topPoint.z) || aO.topExtent < 0)
        return p; // BadInput
    const Inputs in = MakeGameInputs(aO, aC, aCfg, p.obstacleHeight, p.landingZ);
    p.tableDepthM = VaultTableDepthM(aO, aCfg, &p.trueDepth);
    if (p.obstacleHeight <= 0)
        return p;
    p.gateStepLimit = StepLimit(aFile, aC, aCfg, aO.action == GameAction::Climb);
    // TRAV-1 B (vehicle batch). Mutation UTPP_TRAVV2_MUTATION=1 (test builds only): no vehicle rule.
#if !defined(UTPP_TRAVV2_MUTATION) || UTPP_TRAVV2_MUTATION != 1
    if (aO.action == GameAction::Vault && aO.kind == 1 && aCfg.vehicleVaultToGame)
    {
        p.result = StartResult::Unsupported;
        p.reason = "vehicle";
        return p;
    }
#endif
    std::vector<std::string> forced;
    const bool drop = IsDropBehind(aO, aCfg);
    p.dropBehind = drop;
    if (aCfg.forceMontage.empty())
    {
        Inputs tin = in;
        if (aRow.ground)
            tin.movementMode = 1;
        if (aRow.heightM > 0)
            tin.obstacleHeight = aRow.heightM * 100.0;
        if (aRow.depthCm >= 0)
            tin.obstacleDepth = aRow.depthCm;
        if (aRow.speedCmS >= 0)
            tin.speed = aRow.speedCmS;
        // lowHurdle: 10..50 cm behind the edge has no row (BackLedgeHeight >= 50 -> Hurdle, <= 10 -> Mantle): evaluate it as 50 cm
        if (aO.action == GameAction::Vault && !drop && aCfg.lowHurdle && in.backLedgeHeight >= aCfg.lowHurdleMinM * 100.0 &&
            in.backLedgeHeight < 50.0)
        {
            tin.backLedgeHeight = 50.0;
        }
        p.decision = aTable.Evaluate(tin);
        bool wide = false;
        if (aO.action == GameAction::Vault && !drop && aCfg.wideVault && p.decision.actionName == "Mantle" &&
            in.backLedgeHeight >= aCfg.lowHurdleMinM * 100.0)
        {
            // wide obstacle (table: Mantle): the table's Vault row (no back floor, depth under the 59 cm edge)
            Inputs vin = tin;
            vin.backLedgeHeight = in.backLedgeHeight;
            vin.hasBackFloor = false;
            vin.obstacleDepth = std::min(tin.obstacleDepth, 58.9);
            const Decision dv = aTable.Evaluate(vin);
            if (dv.status == Status::Ok && dv.actionName == "Vault")
            {
                p.decision = dv;
                wide = true;
            }
        }
        if (p.decision.status == Status::CheckFailed)
        {
            p.result = StartResult::CheckFailed;
            return p;
        }
        const std::string want = aO.action == GameAction::Climb ? "Mantle" : (wide || drop ? "Vault" : "Hurdle");
        if (p.decision.actionName != want)
        {
            p.result = StartResult::Unsupported;
            return p;
        }
        // TRAV-1 C (vehicle batch): the Hurdle row fits topExtent, but the obstacle reaches farther along the facing (a car
        // body whose top surface is reported short): a stretched Hurdle would pass the legs through it. Mutation
        // UTPP_TRAVV2_MUTATION=2 (test builds only): no depth rule.
#if !defined(UTPP_TRAVV2_MUTATION) || UTPP_TRAVV2_MUTATION != 2
        if (aO.action == GameAction::Vault && !wide)
        {
            const V3 span = Horizontal(aO.obstacleEnd - aO.topPoint);
            if (span.x * facing.x + span.y * facing.y > aCfg.hurdleMaxTrueDepthM)
            {
                p.result = StartResult::Unsupported;
                p.reason = "deep";
                return p;
            }
        }
#endif
        // trueDepthVault at an oblique start: the game's obstacleEnd lies on the course, so the depth along the facing is only
        // topExtent * cos(course off the facing) and the root runs from the true-depth back edge sideways to the game's landing,
        // over the top the course crosses (a box approached nearly along its side: 1.27-1.86 m). That top is not measured for a
        // non-vehicle obstacle, so a course that crosses more than hurdleMaxTrueDepthM of it is refused like a deep obstacle.
        // The wide path (Config::wideVault: deep tops by design, no depth rule) refuses a course whose part across the facing
        // exceeds hurdleMaxTrueDepthM (the same corner at a depth past the 0.59 edge). Mutation UTPP_TRAVV2_MUTATION=4 (test
        // builds only): no oblique rule.
#if !defined(UTPP_TRAVV2_MUTATION) || UTPP_TRAVV2_MUTATION != 4
        if (aO.action == GameAction::Vault && (p.trueDepth || wide))
        {
            const V3 span = Horizontal(aO.obstacleEnd - aO.topPoint);
            const double across = std::fabs(span.x * facing.y - span.y * facing.x);
            if ((p.trueDepth ? std::hypot(span.x, span.y) : across) > aCfg.hurdleMaxTrueDepthM)
            {
                p.result = StartResult::Unsupported;
                p.reason = "oblique";
                return p;
            }
        }
#endif
    }
    else
        forced.push_back(aCfg.forceMontage);
    auto usable = [&](const std::string& aName) -> const TravMontage* {
        const TravMontage* m = aFile.Find(aName);
        if (!m || !WindowsSolvable(*m) || m->root.size() < 2)
            return nullptr;
        for (const auto& w : m->windows)
            if (w.target == "FrontLedge")
                return m;
        return nullptr;
    };
    if (aCfg.leadFootRow && aC.leadFoot != 0 && aCfg.forceMontage.empty())
    {
        // lead foot: every usable montage planned; the accepted plan with the best start-frame foot rank wins (row order breaks ties)
        std::vector<std::string> rowOrder;
        for (const auto& name : p.decision.montages)
            if (usable(name))
                rowOrder.push_back(name);
        if (!rowOrder.empty())
        {
            Config sub = aCfg;
            sub.leadFootRow = false;
            Plan best;
            int bestRank = 3;
            for (const auto& name : rowOrder)
            {
                sub.forceMontage = name;
                Plan q = PlanOnce(aTable, aFile, aO, aC, aT, sub, aRow);
                if (q.result != StartResult::Ok || !q.montage)
                    continue;
                const int rank = StartFootRank(*q.montage, q.startFrame, aC.leadFoot);
                if (rank < bestRank)
                {
                    best = std::move(q);
                    best.decision = p.decision;
                    bestRank = rank;
                    if (rank == 0)
                        break;
                }
            }
            if (bestRank < 3)
                return best;
            sub.forceMontage = rowOrder.front(); // every candidate rejected: the row-order choice's rejection
            Plan q = PlanOnce(aTable, aFile, aO, aC, aT, sub, aRow);
            q.decision = p.decision;
            return q;
        }
    }
    for (const auto& name : aCfg.forceMontage.empty() ? p.decision.montages : forced)
    {
        if (const TravMontage* m = usable(name))
        {
            p.montage = m;
            break;
        }
    }
    if (!p.montage)
    {
        p.result = StartResult::MontageFailed;
        return p;
    }
    TravMontage drawn; // the montage at drawn size (no pose data)
    if (aCfg.bodyScale != 1.0)
        drawn = DrawnSize(*p.montage, aCfg.bodyScale);
    const TravMontage& m = aCfg.bodyScale != 1.0 ? drawn : *p.montage;
    p.bodyScale = aCfg.bodyScale;
    const double faceYaw = YawOf(facing);
    const V3 ownerFwd = Forward(aC.yaw);
    p.climbClass = ClassifyCpObstacle(p.obstacleHeight, aT.highThreshold, aT.midThreshold);
    if (aO.action == GameAction::Climb)
    {
        p.gameDestination = aO.topPoint + ownerFwd * aT.climbForwardStep;
        p.gameDestination.z = aO.topPoint.z;
    }
    else // LT:3053/3063: Destination = landing + climbInfo.inputDirection * forwardStep (not the obstacle facing)
        p.gameDestination =
            V3{aO.obstacleEnd.x, aO.obstacleEnd.y, p.landingZ} + aO.inputDirection * aT.vaultForwardStep;
    const bool centred = !aO.hasHands && aCfg.centreRootWithoutHands;
    const V3 lateral{facing.y, -facing.x, 0}; // horizontal, perpendicular to the facing

    auto handPoint = [&](const TravWindow& w) {
        if (!aO.hasHands)
        {
            if (!centred)
                return aO.topPoint;
            // root on the centred line: the warp point keeps its lateral offset from the root (root facing the wall)
            const V3 off = RotZ(w.offset, faceYaw);
            return aO.topPoint + lateral * (off.x * lateral.x + off.y * lateral.y);
        }
        return w.contactBone == "LeftHand" ? aO.leftHand : aO.rightHand;
    };
    std::vector<RootKey> targets;
    int frontEnd = -1, frontWin = -1;
    V3 frontClipContact, frontTarget;
    double frontClipYaw = 0;
    for (const auto& w : m.windows)
    {
        V3 t;
        if (w.target == "FrontLedge")
        {
            t = handPoint(w);
            if (frontEnd < 0)
            {
                frontEnd = w.endFrame;
                frontWin = static_cast<int>(targets.size());
                const RootKey& re = m.root[static_cast<size_t>(w.endFrame)];
                frontClipContact = re.pos + RotZ(w.offset, re.yaw);
                frontClipYaw = re.yaw;
                frontTarget = t;
            }
        }
        else if (w.target == "BackLedge")
        {
            t = handPoint(w) + facing * p.tableDepthM;
            t.z = aO.topPoint.z;
        }
        else if (centred) // BackFloor without hand data: the game's landing (Destination / HorizontalDestination)
            t = p.gameDestination;
        else // BackFloor [P]: the clip's own front-contact -> landing root vector, at least backFloorClearM past
        {    // the game's back edge (topExtent), at the game landing height
            const V3 rel = RotZ(m.root[static_cast<size_t>(w.endFrame)].pos - frontClipContact, faceYaw - frontClipYaw);
            t = frontTarget + Horizontal(rel);
            const double ahead = rel.x * facing.x + rel.y * facing.y;
            if (ahead < p.tableDepthM + aCfg.backFloorClearM)
                t = t + facing * (p.tableDepthM + aCfg.backFloorClearM - ahead);
            t.z = p.landingZ;
        }
        targets.push_back({t, faceYaw});
    }
    p.windows = MakeWarpWindows(m, targets);
    for (size_t i = 0; i < p.windows.size(); ++i)
    {
        p.windowTargets.push_back(p.windows[i].target);
        p.windowOffsets.push_back(p.windows[i].warpPointOffset);
        p.windowIgnoreZ.push_back(p.windows[i].ignoreZ ? 1 : 0);
    }
    if (aO.action == GameAction::Climb)
    {
        p.endFrame = std::max(ArrivalFrame(m, frontEnd, 0.03), frontEnd);
        const int lastEnd = p.windows.empty() ? 0 : p.windows.back().endFrame;
        if (p.endFrame > lastEnd && p.endFrame > frontEnd)
        {
            WarpWindow ww;
            ww.startFrame = std::max(lastEnd, frontEnd);
            ww.endFrame = p.endFrame;
            ww.target = p.gameDestination;
            ww.targetYaw = faceYaw;
            ww.warpYaw = false;
            p.windows.push_back(ww);
            p.windowTargets.push_back(ww.target);
            p.windowOffsets.push_back({});
            p.windowIgnoreZ.push_back(0);
        }
        const double mod = aC.climbSpeedModifier > 0 ? aC.climbSpeedModifier : 1.0;
        const int k = static_cast<int>(p.climbClass);
        // [P] sum: LT:2750-2751 only stores the two durations separately; back-to-back playback is assumed
        p.gameDuration = mod * (aT.verticalDuration[k] + aT.horizontalDuration[k]);
    }
    int rateEnd = -1; // drop vault with dropVaultFinish: the clearance end the play rate is computed for
    if (aO.action != GameAction::Climb)
    {
        p.endFrame = p.windows.empty() ? m.frames - 1 : p.windows.back().endFrame;
        // TR-dll: a vault montage without a BackFloor window (Vault_1_0_*, Catch_Vault_*: the clip only has FrontLedge / BackLedge
        // windows and carries on across the obstacle) would hand back to MM in mid-air at the last window. Add a root window from
        // there to the clip's touchdown frame towards the game's landing (Destination) and hand back at the touchdown.
        bool floorWindow = false;
        for (const auto& w : m.windows)
            floorWindow = floorWindow || w.target == "BackFloor";
        if (drop && frontWin >= 0)
        {
            const int last = std::max(p.endFrame, frontEnd);
            const int land = VaultLandingFrame(m, last);
            const TravWindow* front = nullptr;
            for (const auto& w : m.windows)
                if (!front && w.target == "FrontLedge")
                    front = &w;
            const RootKey& re = m.root[static_cast<size_t>(front->endFrame)];
            const V3 contact = re.pos + RotZ(front->offset, re.yaw), fwd = Forward(re.yaw);
            int end = last;
            for (; end < land; ++end)
            {
                const V3 d = m.root[static_cast<size_t>(end)].pos - contact;
                if (d.x * fwd.x + d.y * fwd.y >= aO.topExtent + aCfg.dropVaultClearM)
                    break;
            }
            p.endFrame = end;
            if (aCfg.dropVaultFinish)
            {
                // the hand-back moves on to the first frame the exit search can continue the sequence from; the rate stays
                // that of the clearance end
                p.dropFinish = true;
                rateEnd = end;
                const ptrdiff_t mi = p.montage - aFile.montages.data();
                if (aCfg.exitSearchFrames && mi >= 0 && static_cast<size_t>(mi) < aCfg.exitSearchFrames->size())
                    p.endFrame = std::max(p.endFrame, (*aCfg.exitSearchFrames)[static_cast<size_t>(mi)]);
            }
        }
        if (!floorWindow && aCfg.wideVault && !drop && frontEnd >= 0)
        {
            const int lastEnd = std::max(p.endFrame, frontEnd);
            const int land = VaultLandingFrame(m, lastEnd);
            if (land > lastEnd)
            {
                WarpWindow ww;
                ww.startFrame = lastEnd;
                ww.endFrame = land;
                ww.target = p.gameDestination;
                ww.targetYaw = faceYaw;
                ww.warpYaw = false;
                p.windows.push_back(ww);
                p.windowTargets.push_back(ww.target);
                p.windowOffsets.push_back({});
                p.windowIgnoreZ.push_back(0);
                p.endFrame = land;
            }
        }
    }
    p.endFrame = std::clamp(p.endFrame, 1, m.frames - 1);
    // Start frame [P]: motion starts the montage where the pose search matches (start time from MotionMatch); here the
    // frame whose distance to the front contact point (along the clip facing at the window end) best matches the
    // capsule's distance to the game's contact point, searched up to the FrontLedge window start.
    p.startFrame = 0;
    int winFirst = 0, winLast = 0;
    const bool clampWin = aCfg.clampStartWindow && StartWindowFrames(m, winFirst, winLast);
    if (clampWin)
        p.startFrame = winFirst;
    if (aCfg.alignStart && frontWin >= 0)
    {
        const WarpWindow& fw = p.windows[static_cast<size_t>(frontWin)];
        const RootKey& re = m.root[static_cast<size_t>(fw.endFrame)];
        const V3 clipContact = re.pos + RotZ(fw.warpPointOffset, re.yaw);
        const V3 clipFwd = Forward(re.yaw);
        const V3 toTarget = fw.target - aC.pos;
        const double wantDist = toTarget.x * facing.x + toTarget.y * facing.y;
        double best = 1e9;
        int f0 = 0, f1 = fw.startFrame;
        if (clampWin) // the start window, cut at the FrontLedge window start unless the window lies past it (catch montages)
        {
            f0 = winFirst;
            f1 = winFirst <= fw.startFrame ? std::min(winLast, fw.startFrame) : winLast;
        }
        for (int f = f0; f <= f1; ++f)
        {
            const V3 d = clipContact - m.root[static_cast<size_t>(f)].pos;
            const double err = std::fabs(d.x * clipFwd.x + d.y * clipFwd.y - wantDist);
            if (err < best - 1e-9)
            {
                best = err;
                p.startFrame = f;
            }
        }
    }
    if (aCfg.jumpStartByHeight && aCfg.alignStart && frontWin >= 0 && aO.action == GameAction::Climb && aC.airborne &&
        aC.haveTakeoff && std::isfinite(aC.verticalSpeed) && aC.verticalSpeed > aCfg.jumpRisingMinMs)
    {
        const double rise = aC.pos.z - aC.takeoffZ;
        if (std::isfinite(rise) && rise >= aCfg.jumpStartMinRiseM && rise <= aCfg.jumpTakeoffMaxRiseM)
        {
            const int latest = std::min(p.windows[static_cast<size_t>(frontWin)].endFrame - aCfg.jumpStartMinWindowFrames,
                                        p.endFrame - 1);
            const double z0 = m.root.front().pos.z;
            int f = p.startFrame;
            while (f < latest && m.root[static_cast<size_t>(f)].pos.z - z0 < rise)
                ++f;
            p.heightStartFrames = f - p.startFrame;
            p.startFrame = f;
        }
    }
    p.endClipTime = static_cast<double>(p.endFrame) / m.fps;
    p.rate = 1.0;
    if (p.gameDuration > 0 && aCfg.matchDuration)
    {
        const double r = (p.endClipTime - static_cast<double>(p.startFrame) / m.fps) / p.gameDuration;
        p.rateWanted = r;
        p.rate = std::clamp(r, aCfg.minRate, aCfg.maxRate);
        p.rateClamped = p.rate != r;
    }
    else if (drop && aCfg.matchDuration && aCfg.dropVaultGameS > 0)
    {
        const double rateEndS = rateEnd >= 0 ? static_cast<double>(std::clamp(rateEnd, 1, m.frames - 1)) / m.fps : p.endClipTime;
        p.rate = std::clamp((rateEndS - static_cast<double>(p.startFrame) / m.fps) / aCfg.dropVaultGameS, 1.0,
                            aCfg.dropVaultMaxRate);
    }
    // solve on the clip from startFrame (start key re-based to the capsule), then pad the skipped frames
    const size_t s = static_cast<size_t>(p.startFrame);
    std::vector<RootKey> sub(m.root.begin() + static_cast<std::ptrdiff_t>(s), m.root.end());
    std::vector<WarpWindow> subWin;
    if (aCfg.warp)
        for (WarpWindow w : p.windows)
        {
            w.startFrame = std::max(w.startFrame - p.startFrame, 0);
            w.endFrame -= p.startFrame;
            if (w.endFrame > 0)
                subWin.push_back(w);
        }
    const RootKey start{aC.pos, aC.yaw};
    const std::vector<RootKey> solved = SolveWarp(sub, start, subWin);
    p.warped.assign(s, start);
    p.warped.insert(p.warped.end(), solved.begin(), solved.end());
    // gate metrics: per clip frame (start..end) and per gateDt tick at the play rate
    for (size_t f = s + 1; f < p.warped.size() && f <= static_cast<size_t>(p.endFrame); ++f)
    {
        const V3 d = p.warped[f].pos - p.warped[f - 1].pos;
        const V3 anim = RotZ(RotZ(m.root[f].pos - m.root[f - 1].pos, -m.root[f - 1].yaw), p.warped[f - 1].yaw);
        p.gatePlanarStep = std::max(p.gatePlanarStep, std::hypot(d.x, d.y));
        p.gateWarpAdded = std::max(p.gateWarpAdded, Len(d - anim));
    }
    {
        const double t0 = static_cast<double>(p.startFrame) / m.fps;
        RootKey prev = p.warped[s];
        for (double t = t0; t < p.endClipTime - 1e-9;)
        {
            t = std::min(t + aCfg.gateDt * p.rate, p.endClipTime);
            const RootKey r = Sample(p.warped, t * m.fps);
            p.gatePlanarStep = std::max(p.gatePlanarStep, std::hypot(r.pos.x - prev.pos.x, r.pos.y - prev.pos.y));
            prev = r;
        }
    }
    p.result = StartResult::Ok;
    if (aCfg.gate)
    {
        // reason in priority order rate > step > warp: the first failing criterion explains the rejection in the log
        if (p.rateClamped)
            p.rejectReason = "rate";
        else if (p.gatePlanarStep > p.gateStepLimit)
            p.rejectReason = "step";
        else if (p.gateWarpAdded > p.gateStepLimit)
            p.rejectReason = "warp";
        if (p.rejectReason[0])
        {
            p.result = StartResult::Rejected;
            p.reason = p.rejectReason; // the "UTPP trav:" line prints result=Rejected(<reason>)
            if (p.heightStartFrames > 0) // the start moved on by height does not pass: the distance-aligned start
            {
                Config byDistance = aCfg;
                byDistance.jumpStartByHeight = false;
                return PlanOnce(aTable, aFile, aO, aC, aT, byDistance, aRow);
            }
        }
    }
    return p;
}

} // namespace motion_detail

namespace motion_detail
{
// One row evaluation, with the start-window retry (Config::startWindowFallback).
inline Plan PlanRows(const DecisionTable& aTable, const TraversalFile& aFile, const GameObstacle& aO, const CapsuleState& aC,
                     const GameTweaks& aT, const Config& aCfg, const RowVariant& aRow)
{
    Plan p = PlanOnce(aTable, aFile, aO, aC, aT, aCfg, aRow);
    if (p.result == StartResult::Rejected && aCfg.clampStartWindow && aCfg.startWindowFallback)
    {
        Config full = aCfg;
        full.clampStartWindow = false;
        Plan q = PlanOnce(aTable, aFile, aO, aC, aT, full, aRow);
        if (q.result == StartResult::Ok)
        {
            q.startOutsideWindow = true;
            return q;
        }
    }
    return p;
}
// PlanRows, then (when Rejected) every other montage of the same row evaluation: the first accepted one in row order, else the
// first rejection.
inline Plan PlanAnyOfRow(const DecisionTable& aTable, const TraversalFile& aFile, const GameObstacle& aO, const CapsuleState& aC,
                         const GameTweaks& aT, const Config& aCfg, const RowVariant& aRow)
{
    Plan first = PlanRows(aTable, aFile, aO, aC, aT, aCfg, aRow);
    if (first.result != StartResult::Rejected)
        return first;
    for (const std::string& name : first.decision.montages)
    {
        if ((first.montage && first.montage->name == name) || !aFile.Find(name))
            continue;
        Config one = aCfg;
        one.forceMontage = name;
        one.leadFootRow = false;
        Plan q = PlanRows(aTable, aFile, aO, aC, aT, one, aRow);
        if (q.result == StartResult::Ok)
        {
            q.decision = first.decision;
            return q;
        }
    }
    return first;
}
// Representative Speed inputs (cm/s) of the table's stand / walk / run rows (bands 0-100, 100-250, 250+).
inline constexpr double kRowSpeedStand = 50.0, kRowSpeedWalk = 175.0, kRowSpeedRun = 400.0;
} // namespace motion_detail

inline Plan PlanTraversal(const DecisionTable& aTable, const TraversalFile& aFile, const GameObstacle& aO,
                          const CapsuleState& aC, const GameTweaks& aT, const Config& aCfg);

// Along the vehicle (|cos| below this between V's lateral axis and the vehicle forward axis) neither side is the front: no slide
// (same rule as slidemirror::kVehicleAlongCos).
inline constexpr double kHoodAlongCos = 0.25;

// Legs side toward the vehicle's front for a vault along aFacing: +1 V's left, -1 V's right, 0 along the vehicle / no axis.
inline int HoodSlideSide(const GameObstacle& aO, const V3& aFacing)
{
    if (!aO.haveVehicleForward)
        return 0;
    const double vl = std::hypot(aO.vehicleForward.x, aO.vehicleForward.y), fl = std::hypot(aFacing.x, aFacing.y);
    if (!(vl > 1e-6) || !(fl > 1e-6))
        return 0;
    const double leftX = -aFacing.y / fl, leftY = aFacing.x / fl; // z up: V's left of the facing
    const double c = (leftX * aO.vehicleForward.x + leftY * aO.vehicleForward.y) / vl;
    if (!(std::fabs(c) >= kHoodAlongCos))
        return 0;
    return c > 0.0 ? 1 : -1;
}

// Centre-lane stations whose ray hit the vehicle (the profile only counts when the rays see the vehicle at all).
inline int HoodCentreHits(const GameObstacle& aO)
{
    int n = 0;
    for (int s = 0; aO.haveHoodProfile && s < kHoodStations; ++s)
        n += std::isfinite(aO.hoodRise[s][1]) && aO.hoodRise[s][1] < kNoHoodM ? 1 : 0;
    return n;
}
inline constexpr int kHoodMinCentreHits = 3; // fewer: the probe did not see the vehicle, the profile is treated as not measured

// Hood profile lane (0 V's left, 1 centre, 2 V's right) free of any step above aMaxRiseM over the front edge top. Fails closed when
// the profile is missing or the centre rays missed the vehicle (HoodCentreHits < kHoodMinCentreHits).
inline bool HoodLaneClear(const GameObstacle& aO, int aLane, double aMaxRiseM)
{
    if (!aO.haveHoodProfile || aLane < 0 || aLane >= kHoodLanes || HoodCentreHits(aO) < kHoodMinCentreHits)
        return false;
    for (int s = 0; s < kHoodStations; ++s)
    {
        const double r = aO.hoodRise[s][aLane];
        if (!std::isfinite(r))
            return false;
        if (r < kNoHoodM && r > aMaxRiseM)
            return false;
    }
    return true;
}

// Speed band of a vault clip from its source sequence name: 0 "_idle", 1 "_walk", 2 "_sprint", -1 none.
inline int HoodMontageBand(const TravMontage& aM)
{
    const std::string& s = aM.sequence;
    return s.find("_idle") != std::string::npos    ? 0
           : s.find("_walk") != std::string::npos  ? 1
           : s.find("_sprint") != std::string::npos ? 2
                                                    : -1;
}
inline bool HoodMontageEquipped(const TravMontage& aM) { return aM.sequence.find("_equipped") != std::string::npos; }
inline bool HoodMontageMirrored(const TravMontage& aM) { return aM.sequence.rfind("mirror_", 0) == 0; }

namespace motion_detail
{
// Config::vehicleHoodSlide: the decision for a vault over a vehicle (see Config). The returned plan is the slide, the table's Hurdle or
// an Unsupported plan (reason "hoodClimb", "deep", ... from the Hurdle attempt); Plan::hoodNote / hoodWant always set.
inline Plan PlanVehicleVault(const DecisionTable& aTable, const TraversalFile& aFile, const GameObstacle& aO, const CapsuleState& aC,
                             const GameTweaks& aT, const Config& aCfg)
{
    Config base = aCfg;
    base.vehicleHoodSlide = false;
    base.vehicleVaultToGame = false; // the vehicle is decided here, the planner sees a plain vault
    const V3 facing = Normalized(Horizontal(aO.collisionNormal * -1.0));
    const int want = HoodSlideSide(aO, facing);
    const double height = aO.topPoint.z - aC.pos.z;
    const char* why = "";
    if (aC.airborne)
        why = "air";
    else if (!aO.haveVehicleForward)
        why = "noAxis";
    else if (want == 0)
        why = "along";
    else if (!(height >= aCfg.hoodMinHeightM && height <= aCfg.hoodMaxHeightM))
        why = "height";
    else if (!(std::max(aO.topExtent, FacingDepthM(aO)) >= aCfg.hoodMinDepthM))
        why = "shallow";
    else if (aC.hands == kHandsMelee)
        why = "hands";
    else if (!(HoodLaneClear(aO, 0, aCfg.hoodMaxRiseM) && HoodLaneClear(aO, 1, aCfg.hoodMaxRiseM) &&
               HoodLaneClear(aO, 2, aCfg.hoodMaxRiseM)))
        why = "profile"; // the leg lane, the centre and the support hand's lane (the torso leans toward the windshield side)
    if (!why[0])
    {
        const bool armed = aC.hands == kHandsRanged;
        const int band = !(aC.speed >= aCfg.hoodIdleMaxMs) ? 0 : aC.speed < (armed ? aCfg.hoodWalkMaxArmedMs : aCfg.hoodWalkMaxMs) ? 1 : 2;
        const char wantSide = want > 0 ? 'L' : 'R';
        const TravMontage* pick = nullptr;
        bool anyHood = false, anyHands = false, anyBand = false;
        for (const TravMontage& m : aFile.montages)
        {
            if (m.side != 'L' && m.side != 'R') // '?' (legs cross from one side to the other) is never a slide
                continue;
            anyHood = true;
            if (m.action != "Vault" || HoodMontageEquipped(m) != armed)
                continue;
            anyHands = true;
            if (HoodMontageBand(m) != band)
                continue;
            anyBand = true;
#if defined(UTPP_TRAVV2_MUTATION) && UTPP_TRAVV2_MUTATION == 3
            // mutation 3 (test builds only): always the native clip, whatever side its legs go to
            (void)wantSide;
            if (!HoodMontageMirrored(m))
#else
            if (m.side == wantSide)
#endif
            {
                pick = &m;
                break;
            }
        }
        if (!pick)
            why = !anyHood ? "noMontage" : !anyHands ? "hands" : !anyBand ? "speed" : "side";
        else
        {
            Config one = base;
            one.forceMontage = pick->name;
            one.leadFootRow = false;
            Plan q = PlanRows(aTable, aFile, aO, aC, aT, one, {});
            if (q.result == StartResult::Ok)
            {
                q.decision.actionName = "HoodSlide";
                q.alternative = "hoodSlide";
                q.hoodNote = "slide";
                q.hoodWant = want;
                return q;
            }
            why = "gate";
        }
    }
    // a body without any hood slide montage: nothing of the mod's own over a vehicle but the Hurdle, otherwise the game's vault
    bool hoodFile = false;
    for (const TravMontage& m : aFile.montages)
        hoodFile = hoodFile || m.side == 'L' || m.side == 'R';
    const bool toGame = !hoodFile && aCfg.vehicleVaultToGame;
    // the table's Hurdle (depth rule kept), only with the whole path clear of a step (no roof, no windshield across the line)
    Plan h = PlanTraversal(aTable, aFile, aO, aC, aT, base);
    h.hoodNote = why;
    h.hoodWant = want;
    if (h.result == StartResult::Ok &&
        !(HoodLaneClear(aO, 0, aCfg.hoodMaxRiseM) && HoodLaneClear(aO, 1, aCfg.hoodMaxRiseM) && HoodLaneClear(aO, 2, aCfg.hoodMaxRiseM)))
    {
        Plan u;
        u.result = StartResult::Unsupported;
        u.reason = "hoodClimb";
        u.decision = h.decision;
        u.obstacleHeight = h.obstacleHeight;
        u.landingZ = h.landingZ;
        u.tableDepthM = h.tableDepthM;
        u.hoodNote = why;
        u.hoodWant = want;
        u.hoodToGame = toGame;
        return u;
    }
    if (h.result != StartResult::Ok && (!h.reason || !h.reason[0]))
        h.reason = "hoodClimb";
    h.hoodToGame = toGame && h.result != StartResult::Ok;
    return h;
}
} // namespace motion_detail

inline Plan PlanTraversal(const DecisionTable& aTable, const TraversalFile& aFile, const GameObstacle& aO,
                          const CapsuleState& aC, const GameTweaks& aT, const Config& aCfg)
{
    using motion_detail::RowVariant;
    if (aCfg.vehicleHoodSlide && aO.action == GameAction::Vault && aO.kind == 1 && aCfg.forceMontage.empty())
        return motion_detail::PlanVehicleVault(aTable, aFile, aO, aC, aT, aCfg);
    // a climb onto a vehicle (kind 1) uses neither alternative route: its rejected plans stay with the game animation (a vault over one
    // is already decided by vehicleVaultToGame)
    const bool tableRoute = aCfg.forceMontage.empty() && !(aO.kind == 1 && aO.action == GameAction::Climb);
    if (tableRoute && aCfg.jumpStartAsGround && aC.airborne && std::isfinite(aC.verticalSpeed) &&
        aC.verticalSpeed > aCfg.jumpRisingMinMs)
    {
        RowVariant row;
        row.ground = true;
        const double rise = aC.pos.z - aC.takeoffZ;
        const bool takeoff = aC.haveTakeoff && std::isfinite(rise) && rise > 0.0 && rise <= aCfg.jumpTakeoffMaxRiseM;
        for (int k = takeoff ? 0 : 1; k < 2; ++k) // height above the takeoff, then above the capsule
        {
            row.heightM = k == 0 ? aO.topPoint.z - aC.takeoffZ : -1.0;
            Plan q = motion_detail::PlanAnyOfRow(aTable, aFile, aO, aC, aT, aCfg, row);
            if (q.result == StartResult::Ok)
            {
                q.alternative = "jumpStart";
                return q;
            }
        }
    }
    Plan p = motion_detail::PlanRows(aTable, aFile, aO, aC, aT, aCfg, {});
    if (p.result != StartResult::Rejected || !tableRoute || !aCfg.rejectedFallback || !aCfg.gate)
        return p;
    // neighbouring rows, closest first
    const double speedCmS = aC.speed * 100.0;
    const double depthCm = VaultTableDepthM(aO, aCfg) * 100.0;
    struct Step
    {
        double depthCm, speedCmS;
        const char* tag;
    };
    std::vector<Step> steps;
    steps.push_back({-1.0, -1.0, aC.airborne ? "ground" : "montage"}); // the other montages of the direct / ground row
    if (aO.action == GameAction::Vault && depthCm < 60.0)
        steps.push_back({depthCm < 25.0 ? 42.0 : 12.0, -1.0, "depthRow"}); // the other Hurdle depth row (0-25 / 25-60 cm)
    if (speedCmS >= 250.0)
        steps.push_back({-1.0, motion_detail::kRowSpeedWalk, "speedRow"});
    else if (speedCmS >= 100.0)
    {
        steps.push_back({-1.0, motion_detail::kRowSpeedRun, "speedRow"});
        steps.push_back({-1.0, motion_detail::kRowSpeedStand, "speedRow"});
    }
    else
        steps.push_back({-1.0, motion_detail::kRowSpeedWalk, "speedRow"});
    for (const Step& st : steps)
    {
        RowVariant row;
        row.ground = aC.airborne;
        row.depthCm = st.depthCm;
        row.speedCmS = st.speedCmS;
        Plan q = motion_detail::PlanAnyOfRow(aTable, aFile, aO, aC, aT, aCfg, row);
        if (q.result == StartResult::Ok)
        {
            q.alternative = st.tag;
            return q;
        }
    }
    return p;
}

// Verdict on a game vault before the game starts it (option "climb instead of passing through"): what the start of that vault
// would do with this plan. The plan is the one PlanTraversal returns for the same obstacle, capsule, tweaks and config.
enum class VaultVerdict : int32_t
{
    GameAnimation = 0, // not a vehicle and no accepted plan: the game's own vault animation would play (Unsupported, Rejected, ...)
    Montage = 1,       // accepted plan: the motion montage plays
    Vehicle = 2        // a vault over a vehicle: the game's hood slide (Config::vehicleVaultToGame), left to the game
};
// A vault over a vehicle with Config::vehicleHoodSlide on is decided like any other vault (1 the hood slide / hurdle plays, 0 refused:
// the game climbs onto the vehicle; 2 when the body has no hood slide montage and no Hurdle fits, Plan::hoodToGame); with it off it
// stays the game's (2, Config::vehicleVaultToGame).
inline VaultVerdict VaultVerdictOf(const GameObstacle& aO, const Config& aCfg, const Plan& aP)
{
    if (aO.action == GameAction::Vault && aO.kind == 1 &&
        ((!aCfg.vehicleHoodSlide && aCfg.vehicleVaultToGame) || (aCfg.vehicleHoodSlide && aP.hoodToGame)))
        return VaultVerdict::Vehicle;
    return aP.result == StartResult::Ok && aP.montage ? VaultVerdict::Montage : VaultVerdict::GameAnimation;
}
inline VaultVerdict PlanVaultVerdict(const DecisionTable& aTable, const TraversalFile& aFile, const GameObstacle& aO,
                                     const CapsuleState& aC, const GameTweaks& aT, const Config& aCfg, Plan* aPlanOut = nullptr)
{
    Plan p = PlanTraversal(aTable, aFile, aO, aC, aT, aCfg);
    const VaultVerdict v = VaultVerdictOf(aO, aCfg, p);
    if (aPlanOut)
        *aPlanOut = std::move(p);
    return v;
}

// Per-tick player of a planned traversal: root motion + pose time until the hand-back frame.
class Player
{
public:
    explicit Player(const Plan& aPlan) : m_plan(&aPlan)
    {
        if (!aPlan.warped.empty())
            m_root = aPlan.warped.front();
        if (aPlan.montage)
            m_time = static_cast<double>(aPlan.startFrame) / aPlan.montage->fps;
    }
    Frame Tick(double aDt)
    {
        Frame f;
        const Plan& p = *m_plan;
        if (p.result != StartResult::Ok || !p.montage || m_done)
        {
            f.root = m_root;
            f.poseTime = m_time;
            f.done = true;
            return f;
        }
        m_time = std::min(m_time + std::max(aDt, 0.0) * p.rate, p.endClipTime);
        const RootKey r = motion_detail::Sample(p.warped, m_time * p.montage->fps);
        f.delta = r.pos - m_root.pos;
        f.root = r;
        f.poseTime = m_time;
        m_root = r;
        if (m_time >= p.endClipTime - 1e-9)
        {
            m_done = true;
            f.done = true;
            f.justTraversed = true;
        }
        return f;
    }

private:
    const Plan* m_plan;
    RootKey m_root;
    double m_time = 0;
    bool m_done = false;
};

// ---- release: the game ends its vault before the clip has landed ----
//
// The game's vault only covers the stretch over the obstacle: its capsule stays at the floor height, so the whole height of
// the jump is the visual root offset of the montage. When the game releases first, the montage keeps playing to its end frame
// (touchdown / arrival) as a "tail" whose visual root is referenced to the LIVE capsule, which the player keeps steering:
//  - height: the clip's remaining height above its end frame, plus the difference present at the release, faded over the tail;
//  - horizontal: the offset present at the release, faded to zero.
// Whatever offset is left when the montage is handed back (end of the tail, abort, a drop vault, a climb that arrived before
// the game released) fades out on the following frames (OffsetCarry) instead of being dropped in one frame.
struct ReleaseConfig
{
    double maxTailS = 0.9;        // [P] longest tail after the game's release
    double minTailS = 0.02;       // less montage time left than this: hand back at once
    double turnDeg = 60.0;        // [P] capsule velocity this far off the clip's end heading: V turned away
    double turnMinSpeedMs = 1.5;  // [P] slower than this no turn is judged
    double turnHoldS = 0.10;      // [P] a turn lasts at least this long: the game can push the capsule back for 1-2 feeds as its vault ends
    double fallM = 0.45;          // [P] capsule this far below its release height: a real fall
    double fadeMinS = 0.30;       // [P] horizontal offset fade: at least this long ...
    double fadePerM = 0.40;       // [P] ... and this long per metre of offset
    double heightFadeMinS = 0.25; // [P] height left at a hand-back: fade at least this long ...
    double heightFadePerM = 0.32; // [P] ... and this long per metre
};

inline double SmoothStep01(double u)
{
    u = std::clamp(u, 0.0, 1.0);
    return u * u * (3.0 - 2.0 * u);
}

// A world offset of the visual root that fades to zero (horizontal and height separately; smoothstep, no rate step at the ends).
struct OffsetCarry
{
    V3 from;
    double hS = 1, zS = 1, t = 0;
    bool active = false;
    void Reset() { *this = OffsetCarry{}; }
    void Start(const V3& aFrom, double aHorizontalS, double aHeightS)
    {
        from = aFrom;
        hS = std::max(aHorizontalS, 1e-3);
        zS = std::max(aHeightS, 1e-3);
        t = 0;
        active = std::isfinite(aFrom.x + aFrom.y + aFrom.z) && Len(aFrom) > 1e-4;
        if (!active)
            from = {};
    }
    void Start(const V3& aFrom, const ReleaseConfig& aCfg, double aHorizontalS = 0.0)
    {
        Start(aFrom, std::max({aCfg.fadeMinS, aCfg.fadePerM * std::hypot(aFrom.x, aFrom.y), aHorizontalS}),
              std::max(aCfg.heightFadeMinS, aCfg.heightFadePerM * std::fabs(aFrom.z)));
    }
    V3 Value() const
    {
        if (!active)
            return {};
        const double h = 1.0 - SmoothStep01(t / hS), z = 1.0 - SmoothStep01(t / zS);
        return {from.x * h, from.y * h, from.z * z};
    }
    V3 Step(double aDt) // the value aDt after the last one
    {
        if (!active)
            return {};
        t += std::max(aDt, 0.0);
        const V3 v = Value();
        if (t >= hS && t >= zS)
            active = false;
        return v;
    }
};

// Visual root offset (visual root - live capsule) while the tail plays.
class ReleaseTail
{
public:
    // aOffset / aPoseTime: visual root - capsule and montage time of the last frame before the release.
    void Begin(const Plan& aPlan, const V3& aOffset, double aPoseTime, const ReleaseConfig& aCfg)
    {
        m_off = aOffset;
        m_t0 = aPoseTime;
        m_t1 = std::max(aPlan.endClipTime, aPoseTime + 1e-3);
        m_fps = aPlan.montage ? aPlan.montage->fps : 30.0;
        m_zEnd = motion_detail::Sample(aPlan.warped, m_t1 * m_fps).pos.z;
        m_zRel = aOffset.z - (motion_detail::Sample(aPlan.warped, m_t0 * m_fps).pos.z - m_zEnd);
        const double remaining = (m_t1 - m_t0) / std::max(aPlan.rate, 1e-3);
        m_hS = std::max({aCfg.fadeMinS, aCfg.fadePerM * std::hypot(aOffset.x, aOffset.y), remaining});
        m_elapsed = 0;
    }
    // aDt = time since the last frame, aPoseTime = montage time shown now.
    V3 Step(const Plan& aPlan, double aDt, double aPoseTime)
    {
        m_elapsed += std::max(aDt, 0.0);
        const double h = 1.0 - SmoothStep01(m_elapsed / m_hS);
        const double u = (aPoseTime - m_t0) / (m_t1 - m_t0);
        const double clipZ = motion_detail::Sample(aPlan.warped, aPoseTime * m_fps).pos.z - m_zEnd;
        double z = clipZ + m_zRel * (1.0 - SmoothStep01(u));
        z = std::max(z, std::min(0.0, m_off.z) * (1.0 - SmoothStep01(u))); // never sinks below where the release had it
        return {m_off.x * h, m_off.y * h, z};
    }
    double Elapsed() const { return m_elapsed; }
    double HorizontalLeftS() const { return std::max(m_hS - m_elapsed, 0.0); }

private:
    V3 m_off;
    double m_t0 = 0, m_t1 = 0, m_fps = 30, m_zEnd = 0, m_zRel = 0, m_hS = 0.3, m_elapsed = 0;
};

// Wall time a tail would still play at the release (0 = no tail: nothing left, no plan, or a drop whose fall the game owns unless
// Config::dropVaultFinish kept the tail).
inline double TailTimeLeftS(const Plan& aPlan, double aPoseTime)
{
    if (aPlan.result != StartResult::Ok || !aPlan.montage || (aPlan.dropBehind && !aPlan.dropFinish))
        return 0.0;
    return std::max(aPlan.endClipTime - aPoseTime, 0.0) / std::max(aPlan.rate, 1e-3);
}

// What ends a running tail early. Velocity and height are those of the live capsule.
struct TailInputs
{
    bool groundOrFall = true;  // PSM detail is a ground / fall / landing state (no jump, slide, dodge, ladder, traversal, ...)
    bool weaponBusy = false;   // aiming, shooting, reloading, another weapon action
    bool crouch = false;
    bool newTraversal = false; // another traversal event is waiting
    double velX = 0, velY = 0; // world, m/s
    double heading = 0;        // yaw of the clip at its end frame, rad (forward = (-sin, cos))
    bool turnConfirmed = true; // the velocity has been off the heading for ReleaseConfig::turnHoldS (the caller keeps the time)
    double capsuleDropM = 0;   // capsule height at the release - capsule height now
    double elapsedS = 0;
    bool dropFinish = false;   // the tail of a drop vault (Plan::dropFinish): the capsule's fall is expected, not an abort
};

// The velocity of this feed points away from the clip's end heading.
inline bool TailTurned(const TailInputs& aIn, const ReleaseConfig& aCfg)
{
    const double speed = std::hypot(aIn.velX, aIn.velY);
    if (!std::isfinite(speed) || speed <= aCfg.turnMinSpeedMs)
        return false;
    const double along = (-std::sin(aIn.heading) * aIn.velX + std::cos(aIn.heading) * aIn.velY) / speed;
    return along < std::cos(aCfg.turnDeg * 3.14159265358979323846 / 180.0);
}

// "" = the tail goes on, otherwise the reason it ends.
inline const char* TailAbortReason(const TailInputs& aIn, const ReleaseConfig& aCfg)
{
    if (aIn.newTraversal)
        return "traversal";
    if (!aIn.groundOrFall)
        return "movement";
    if (aIn.weaponBusy)
        return "weapon";
    if (aIn.crouch)
        return "crouch";
    if (!aIn.dropFinish && aIn.capsuleDropM > aCfg.fallM)
        return "fall";
    if (aIn.turnConfirmed && TailTurned(aIn, aCfg))
        return "turn";
    if (aIn.elapsedS > aCfg.maxTailS)
        return "time";
    return "";
}

// World warp point of window i of the plan at its end frame minus its target (ignoreZ respected), metres.
inline double WindowContactError(const Plan& aP, size_t aI)
{
    if (aI >= aP.windows.size() || aP.warped.empty())
        return 1e9;
    const WarpWindow& w = aP.windows[aI];
    const RootKey& r = aP.warped[static_cast<size_t>(std::clamp(w.endFrame, 0, static_cast<int>(aP.warped.size()) - 1))];
    V3 e = r.pos + RotZ(aP.windowOffsets[aI], r.yaw) - aP.windowTargets[aI];
    if (aP.windowIgnoreZ[aI])
        e.z = 0;
    return Len(e);
}
} // namespace utpp::mm::traversal::v2

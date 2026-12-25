// Replays a recorded game feed dump through the real motion driver and leg tail and writes the local pose of every database bone at two
// stages per feed: the driver output handed to the leg tail ("driver": sampled clips, blends, root frame not yet applied) and the published
// snapshot ("final": root offset applied, stance guard, foot locker, head lead, hand-in). No game or input access.
//
//   utpp_replay_pose_stages <data dir> <base database> <feed dump> <out prefix> [--from T] [--to T] [--settings-log LOG] [--ahead recorded]
//                           [--body man]
//
// <out prefix>.txt  header: bone names and parents, the record layout, the clip names seen
// <out prefix>.bin  per feed one record of float32: kMetaFloats meta values (see kMeta below), then driver pose, then final pose
//                   (numBones x [px py pz qx qy qz qw] each, database local space)
// --from / --to limit the written records to feed times in [T0, T1]; every feed is still stepped.
// --settings-log applies the setting calls of a game log of the session (the ones this tool knows, in their order) before the first feed.
// The body stays at the game's height: a session recorded at another one (UTPPSetBodyHeight in the log, a NOTE line here) is replayed with
// the game's stride. Record a session for this tool with the height sliders at -7.5 (female) and -10 (male).
// --ahead recorded passes the recorded turn of the coming tick (next feed's yaw minus this one) as the drawn capsule's turn.
// --closed-yaw 1 closes the capsule yaw loop: each feed gets the yaw the driver's own body yaw command (motionhost::BodyYawCommand,
// as the script applies it) gave after the previous feed; where no command applies (pass-through) the recorded turn is kept. The
// recorded yaw ahead is not passed. Off / not passed: output unchanged.
// --body man replays with the male motion database and rig (default: woman); the clip dump (--clips) is always the woman database.
// --history 1 turns the live pose history on (mm/LivePoseHistory.hpp; default off as in the game): the published pose after the leg
// tail is fed back to the next search through the same host hook the game uses.
// --turn-foot-phase 0|1 switches the turn foot-phase re-rank (MatcherConfig::turnFootPhase; default off as in the game); a TURNFOOT line
// reports the reversal searches that received the shown pose.
// --stop-foot-phase 0|1 switches the stop foot-phase re-rank (MatcherConfig::stopFootPhase, motiondriver::SetStopFootPhase); a STOPFOOT
// line reports the stop searches that received the shown pose and the re-rank outcomes. Not passed: the build default.
// Off-by-default options of the runtime path (each absent = the build default, bit for bit):
//   --steering h,t      blend stack steering half-life / animation lookahead (s), e.g. 0.4,2.0
//   --signals N         per-bone root-motion signals: bit 0 root on the Root weight, bit 1 contacts on the leg weights
//   --pelvis 1          pelvis stage of the foot locker
//   --capsule-query 1   chooser query trajectory in capsule units
//   --capsule-rate M    play rate from the capsule speed, the search on the mapped query (MapConfig::capsuleSpeedRate: 0 off, 1 both
//                       ways, 2 raise only, 3 lower only); --capsule-rate-scope S: the picks that take it (MapConfig::capsuleRateScope:
//                       0 every pick, 1 loop clips only, 2 every pick but a start clip)
//   --capsule-rate-guards G  guards of that rate (MapConfig::capsuleRateGuards bits: 1 direction ratio, 2 dodge, 4 start, 8 crouch
//                       loops only); --capsule-rate-blend S: time constant of its blend between feeds (MapConfig::capsuleRateBlendS)
//   --speed-converter B query velocity of the reference character movement chasing the game velocity (MapConfig::speedConverter bits:
//                       1 query and predicates, 2 also starts and stops, 4 loop clips at the capsule speed, 8 heading only, 16 loop
//                       rate only at a steady speed, 32 converted feeds play at the game speed, 64 starts and stops in a short window
//                       (speedconv::StartStopStep), 128 a gait ramp, 256 the query prediction from the converted state, 512 strafe
//                       travel, 1024 a stair step dip of the game speed keeps the speed before it, 2048 the landing stage);
//                       --speed-converter-friction F
//                       its turn friction per second (default: the gait ground friction); --speed-converter-max-turn D: larger turns
//                       keep the game velocity (default: every turn is converted); --speed-converter-preset P: a named setting
//                       (speedconv::PresetFor: 0 off, 1 safe, 2 stronger; replaces the three values above)
//   --velocity-predicates 1  moving / pivot predicates from the current velocity and the input acceleration
//   --tip-deg D         turn-in-place angle of the chooser (deg)
//   --pick-dump 1       one PICKDUMP line per stop / start pick (inspection)
//   --capsule-stats 1   after every feed, report the capsule Acceleration / Deceleration stats and keep the script's stat multipliers
//                       as the game does after each locomotion feed (AccelTarget / DecelTarget, see CapsuleStatReplay below); the
//                       stats are the per-state values of the recorded sessions (default off: no stat reported, motion fallback)
//   --air-feed 1        hand each feed's air fields (onGround, distToGround, psmFall of the dump) to the driver right before the feed,
//                       as the game's feed entry does (motiondriver::FeedAirFromInput); default off: the driver never receives an air feed
//   --qpc-feed 1        every clock the host reads during a feed (feed and publish stamps, capsule stat ages, command dt) is the recorded
//                       feed time instead of the wall clock (motionhost::TestSetQpcTicks); default off: wall clock
//   --neutral-aim 1     neutral aim offset on (motiondriver::SetNeutralAimOffset, the mm.neutralAim setting), set after --settings-log
//   --aim-world-smooth H  world aim target on, smoothed at H Hz (motiondriver::SetAimWorldSmoothing, mm.aimWorldSmooth; the script sends
//                       0 = no smoothing), after --settings-log
//   --shooter-mode 1    shooter facing on after --settings-log (exposure probe: the recorded sessions ran with it off, and the neutral
//                       aim offset only acts in a strafe / shooter facing)
//                       Any of these three adds one AIMOPT line: feeds with a neutral aim offset weight / a world aim smoothing delta.
//   --aim-camera P      feed the camera and aim targets the script sends (the dumps do not record them): every feed a level point 60 m
//                       along the recorded camera yaw, the aim target while the PSM upper body is Aim; overlay inputs pose P with a
//                       drawn weapon (0 Default, 1 Rifle, 2 Pistol1H, 3 Pistol2H; the weapon is not recorded), Aiming / Ready / Relaxed
//                       from the PSM; mm.aimGameUpper false (the script default). No camera pitch in the dumps: level only. One AIMCAM line.
//   --aim-camera-alt Q  with --aim-camera P: while the weapon is drawn the overlay pose alternates P / Q every 90 drawn feeds (feed
//                       count over the whole run: P for drawn feeds 0..89, Q for 90..179, ...), so the replay contains weapon class changes
//                       The settings log calls MMNeutralAimOffset and MMAimWorldSmoothing are applied as well (later sessions).
//   --stride-warp 0|1   stride warping of the blend stack off / on after --settings-log (motiondriver::SetStrideWarp, the mm.strideWarp
//                       setting; the settings log call MMStrideWarp of later sessions is applied as well); not passed: the log / build default
//   --overlay-inertial-switch 0|1  inertialized overlay switch off / on after --settings-log (motiondriver::SetOverlayInertialSwitch,
//                       the mm.overlayInertialSwitch setting; the settings log call MMOverlayInertialSwitch is applied as well); it acts on
//                       overlay changes only, so a replay without --aim-camera (overlay always Default) is unchanged by it
//   --step-down-reach 0|1 short step-downs kept on the ground off / on (the mm.stepDownReach setting: chooser mapping and air
//                       state, motiondriver::SetStepDownReach + motionhost::SetAirStepDownReach)
//   --swivel-pole 0|1|2 knee swivel pole of the stance guard: capsule forward / pelvis forward (build default) / foot forward
//                       (motionhost::SetStancePoleMode)
//   --stick-speed 0|1   stick speed model of the driver analog / fixed after --settings-log (motiondriver::SetStickSpeedMode, the
//                       mm.stickSpeed setting; the settings log call MotionStickSpeedMode of later sessions is applied as well)
//   --steady-air 0|1    steady picks in flights, landings and traversal exits off / on after --settings-log
//                       (motiondriver::SetSteadyAirPicks, the mm.steadyAirPicks setting; the settings log call MMSteadyAirPicks is
//                       applied as well)
//   --trav-handback FILE  the dumps carry no traversal events. FILE holds one "<feed time s> <sequence name>" line per montage that
//                       played (time of its game log line). On the first feed after a run of Vault PSM detail (9) feeds that began
//                       within 2 s after such a time, hand back like after that montage, to replay the exit picks
//   --fast-turn-exit 0|1 quick straightening after turns off / on after --settings-log (motionhost::SetFastTurnExit, the
//                       mm.fastTurnExit setting; the settings log call MMFastTurnExit is applied as well); adds one TURNEXIT line
//                       (exit windows opened). Use with --closed-yaw 1 so the body turns as the command asks.
//   --firm-feet 0|1     firm feet in turns and stops off / on after --settings-log (motionhost::SetFirmFeet, the mm.firmFeet setting;
//                       the settings log call MMFirmFeet is applied as well); adds one FIRMFEET line (latches, held updates, of them
//                       lowered by a leg limit, hand-backs)
//   --firm-limit L      hold limit (m), --firm-handback V hand-back speed (m/s), --firm-knee D knee fold margin (deg),
//                       --firm-release V release speed (m/s), --firm-latch-speed V latch capsule speed (m/s) and --firm-turn-knee D
//                       knee fold margin of a latch in a turn-in-place clip (deg) of the firm feet
//                       (motionhost::SetFirmFeetParams; not passed = build default)
//   --foot-lock 0|1     foot locker off / on after --settings-log (motionhost::SetFootLock; off = the animated feet, for inspection)
//   --turn-foot-pin 0|1 firm pivot foot in turns in place off / on after --settings-log (motionhost::SetTurnFootPin, the
//                       mm.turnFootPin setting; the settings log call MMTurnFootPin is applied as well)
//                       --firm-strafe-latch-speed V the latch capsule speed while an aimed strafe pivot plays
//                       (FirmFeetConfig::strafeLatchSpeed, 0 = the latch speed), --firm-strafe-limit L the hold limit
//                       of such a latch (m, FirmFeetConfig::strafeLimit)
//   --foot-yaw-lock 0|1 planted foot yaw lock off / on (motionhost::SetFootYawLock); adds one YAWLOCK line (yaw lock updates, unplants,
//                       replants, updates held at the correction bound)
//   --foot-yaw-twist R  twist reduction of the yaw lock (0..0.99), --foot-yaw-corr M its correction bound (m),
//                       --foot-yaw-unplant DEG its unplant angle
//                       (motionhost::SetFootYawLockParams; not passed = build default)
//   --knee-over-foot 0|1  knee over the planted foot off / on after --settings-log (motionhost::SetKneeOverFoot, the mm.kneeOverFoot
//                       setting; the settings log call MMKneeOverFoot is applied as well)
//   --upright 0|1       upright posture with a drawn two-handed gun off / on after --settings-log (motiondriver::SetUprightPosture, the
//                       mm.uprightPosture setting; the settings log call MMUprightPosture is applied as well); use with --aim-camera 1 | 3
//   --knee-guard 0|1    knee guard off / on after --settings-log (motionhost::SetKneeGuard, the body.kneeGuard setting; the settings
//                       log call KneeGuard is applied as well; its animation-thread part runs after the body height / ground feet
//                       stages as in FkHook ApplyBodyHeight); --knee-guard-after D / --knee-guard-rate R its limits (deg, deg/s;
//                       motionhost::SetKneeGuardParams; not passed = build default). Either option adds one KNEEGUARD line (clamps).
//                       Both are off before a settings log's calls (sessions recorded before them), so an older log replays as recorded.
//                       With --settings-log, the driver first gets the values a game session held before its first setting call in
//                       builds whose defaults were off (lean, head lean, slide, orientation warp, stride warping off, analog stick),
//                       then the logged calls: an older log without one of these calls replays as recorded with any build default.
//                       The same baseline holds the earlier DLL values of the settings whose calls the game log does not carry in a
//                       form this parser applies (aim game upper body on, world aim smoothing off, weapon upper body on, Pistol2H
//                       shot transfer off, magazine top-up off, air steering off, melee guard off, inertialized overlay switch off):
//                       with or without a log entry the
//                       replay keeps the state of the earlier replays for them, whatever the build default.
//                       The settings log calls MMSteerMode / MMSteerActiveOnly of test builds are ignored (turn steering has no
//                       option: the newest layer steered, carried through the layer mix).
//   --body-height-smooth 0|1  body height smoothing on uneven ground (motionhost::SetBodyHeightSmooth, the mm.bodyHeightSmooth setting;
//                       the settings log call MMBodyHeightSmooth is applied as well). The game runs the stage where the pose is drawn,
//                       with the drawn world height; here it runs after each feed on the published pose, with the drawn height of
//                       --draw-z next (default: the next feed's capsule z, the capsule after the tick's movement) or same (this feed's
//                       capsule z) and the gate the host published. One BODYHEIGHT line. Off / not passed: output unchanged.
//   --ground-feet 0|1   feet on uneven ground (motionhost::SetGroundFeet, the mm.groundFeet setting; the settings log call MMGroundFeet
//                       is applied as well). The game's per-foot traces are emulated before each feed at the points the DLL hands out
//                       (the balls of the previous published pose, with this feed's capsule: one frame late, as in the game), against
//                       the --terrain ground; the stage then runs on the published pose with the drawn capsule of --draw-z, through the
//                       same rt::StepAndApply the game calls (the body height offset first, as FkHook ApplyBodyHeight). The driver feed
//                       is not changed (the clip choice is the recorded one). One GROUNDFEET line.
//   --stair-steps 0|1   steps fitted to stair treads (mm/StairSteps.hpp, the mm.stairSteps setting; the settings log call MMStairSteps
//                       is applied as well): the emulated ground traces feed the stair detector, the feed plays a stand loop at the
//                       cadence of a whole number of treads per step. --stair-min-scale S: shortest step (fraction of the clip's own;
//                       not passed = build default). With --terrain, <out prefix>.stairs.txt gets per written feed the tread, the
//                       weight, the cadence and the treads per step; one STAIRSTEPS line. With --terrain the stair slowdown
//                       (stairsteps::rt::SpeedMul, read after each feed as the script does) is emulated on the recorded path: the next
//                       feed's horizontal velocity is scaled by it and V falls behind the recorded positions by what it did not cover
//                       (the drawn height is taken at the shifted position). --stair-speed M (0 < M <= 1): a fixed multiplier on a
//                       fitted flight instead (eased in and out, 0.2 s), for tests.
//   --terrain flat|slope|stairs|stairs-down|curb|rubble  ground under the recorded path, h(x, y) above the capsule height at the first
//                       written feed: along the direction of the written path (--terrain-dir side: across the facing at that feed, for
//                       standing across a step edge); slope --slope-deg (15), stairs / curb rise --step-rise (0.17) and run --step-run
//                       (0.28), the pattern shifted by --terrain-offset (m, curb: the edge). The drawn capsule height follows the base of
//                       a 0.3 m bottom sphere resting on the ground (on stairs it rides the step noses); what is left of a jump is taken
//                       over about 0.4 s (the game's step-up smoothing), a slope at once. With
//                       --terrain the body height stage reads that height too, and <out prefix>.ground.txt gets per written feed the
//                       drawn capsule height and the stage values (for the film tools). Not passed: no terrain, no traces.
//   --turn-rate 0|1     turn clip rate of the legacy matcher off / on after --settings-log (motionhost::SetTurnRate, the bodyturn.turnRate
//                       setting); not passed: the build default (on)
//   --turn-rate-max M   turn clip rate cap after --settings-log (motionhost::SetTurnRateParams(0.9, M), bodyturn.turnRateMax; the
//                       settings log call MMTurnRateParams is applied as well); either option adds one TURNRATE line (the host
//                       turn rate status: raised feeds, turns, cap)
//   --aim-game-upper 0|1  mm.aimGameUpper off / on (motiondriver::SetAimGameUpper), set after --settings-log and after the
//                       --aim-camera script default (false); not passed: unchanged. On, the published pose keeps the motion upper body
//                       without the aim offset (the game's upper body is not recorded): barrel measurements of it are not the shown pose.
//   --capsule-forecast 0|1  capsule forecast for turning and partial-stick starts (motiondriver::SetCapsuleForecast, the
//                       mm.capsuleForecast setting; the settings log call MMCapsuleForecast is applied as well). Off / not passed: unchanged.
//   --aim-rotation 0|1  aim rotation sub-mode while aiming (motiondriver::SetAimRotation, the mm.aimRotation setting; the settings
//                       log call MMAimRotation is applied as well). Off / not passed: unchanged.
//   --aim-root-accumulate 0|1  moving-aim root accumulate off / on (motiondriver::SetAimRootAccumulate, the mm.aimRootAccumulate setting;
//                       the settings log call MMAimRootAccumulate is applied as well). Not passed: unchanged.
//   --aim-pivot-deg D   with --aim-rotation 1: the Aim pivot threshold (deg, default 10) (test override of MapConfig::aimPivotDeg)
//   --aim-pivot-gate S  with --aim-rotation 1: the pivot / start elapsed-time gate (s, default 0.5; 0 = no gate)
//   --aim-pivot-regate D  with --aim-rotation 1: a new reversal of at least D deg skips that gate (default 150; 0 = the gate as before)
//   --strafe-pivot-tail S  commit of pivots entered past their authored turn (MatcherConfig::strafePivotTailS, default 0.3; 0 = off)
//   --strafe-pivot-entry 0|1  a committed strafe pivot picked before its authored travel reversal starts just before that reversal
//                       (MatcherConfig::strafePivotTravelEntry, default 1; 0 = it plays from the picked row)
//   --strafe-pivot-blend S  longest fade into a committed strafe pivot (MatcherConfig::strafePivotBlendS, default 0.1; 0 = the ordinary fade)
//   --aim-tip-settle S[,C]  an aimed turn in place whose goal moved on to the same side plays until both foot contacts are >= C for S
//                       seconds (MatcherConfig::aimTipSettleS / aimTipSettleContact, default 0.1 / 0.98; 0 = off)
//   --force-aim 1       synthetic aim: every feed reads the PSM upper body Aim with a drawn weapon (the recordings have almost no
//                       aiming while moving); combine with --aim-camera P for the overlay and the aim target. Default off.
//   --forecast-dump 1   also write <out prefix>.forecast.txt: per feed the feed time, the query trajectory's current sample position and
//                       its predicted displacement 0.35 / 0.7 s ahead (adapter cm) and the applied capsule acceleration of the forecast
//                       (inspection only; the other outputs are unchanged)
//   --aim-dump 1        also write <out prefix>.aim.txt: per written feed with a root step the feed time, the root inputs (aimFacing,
//                       movingGround), the committed visual root world yaw and the fed camera yaw (deg), and the barrel probe of the
//                       same evaluation (measured, active, excluded, heading error and pitch error after the aim offset, deg)
//                       (inspection only; the other outputs are unchanged)
//   --crouch-stop LIST  crouch stop options of the chooser switched on (motion::ApplyCrouchStopOptions names, comma separated; set as
//                       UTPP_TEST_CROUCH_STOP for the matcher's Init). Not passed: the build configuration.
//   --test-env N=V      set one UTPP_TEST_* switch of the matcher (e.g. UTPP_TEST_GUARD_OFF=crouchrate,stopgate) for this process only;
//                       repeatable. Lets one side of a before / after comparison differ from the other.
//   --sel-dump 1        also write <out prefix>.sel.txt: per feed the picked clip / database and the selection diagnostics of the
//                       driver (pivoting / starting flags, turn angle, searched / jumped / turn hold, interrupt, cost, continuing cost,
//                       speed, gait, movement state) (inspection only; the other outputs are unchanged)
//   --lean-pack 0|1     1: the driver loads the motion lean pack <data>\utpp_lean_<body>.bin for both bodies, as the game does from the
//                       mod data folder, so the lean body / head layers run and the head lead gives way to the lean head layer when the
//                       settings ask for both (mm.lean + mm.leanHead, the menu defaults). Not passed / 0: no lean pack (earlier replays:
//                       lean unavailable, the head lead runs instead). Either value adds one LEANPACK line (requested, loaded).
//   --lean-scale B,H    body / head lean amounts after --settings-log (motiondriver::SetLeanParams, the mm.leanScale / mm.leanHeadScale
//                       settings); not passed: the log / build default
//   --lean-coverage C   lean coverage 0 standard / 1 wide after --settings-log (motiondriver::SetLeanCoverage, mm.leanCoverage)
//   --idle-breaks T     idle animations 0 off / 1 Neutral / 2 Relaxed after --settings-log (motiondriver::SetIdleBreaks, mm.idleBreaks;
//                       the settings log call MMIdleBreaks is applied as well; off before it); --idle-breaks-weapon M: 0 always /
//                       1 unarmed / 2 holster (mm.idleBreaksWeapon, log call MMIdleBreaksWeapon). Not passed: the log / build default.
//                       --idle-break-seed S: fixed seed of the break row picks (motiondriver::SetIdleBreakSeed); not passed: the first
//                       seed of the settings log ("UTPP MOTION idle breaks: ... seed=S"; the driver keeps one RNG sequence over its
//                       controller rebuilds, so that seed replays the session's picks), else a clock seed.
//   --force-drawn 1     every feed reports a drawn weapon (PSM weapon known + drawn bits; probe of weapon-in-hand locomotion on
//                       sessions recorded without one; only the motion side sees the flag, the game's weapon layer is not replayed)
//   --aim-jog-query 1   after every feed ask the host for the aim jog target with the feed's stick and hand the answer to the driver, as
//                       the locomotion script does right after each feed (utpp.reds UTPPUpdateAimSpeed: UTPPMMAimJogTarget, which also
//                       sets motiondriver::SetAimJogOff); without it the driver keeps the vanilla aim walk mapping while aiming. Adds
//                       one AIMJOG line (queries, feeds with a jog target). Off / not passed: unchanged.
//   --motion-log 1      also write <out prefix>.motion.log: the driver's MOTION trace lines (the game log format, 2 Hz plus every pick
//                       change), each stamped with the feed time as a wall time of 2000-01-01 (00:00:00 = feed time 0); the world
//                       slide tools rebuild the contact track from it exactly as they do from a game log (no effect on the pose)
// Recommended gate settings (both sides the same): --capsule-stats 1 --air-feed 1 --motion-log 1 (see tools/replay/gate_eval.py);
// --qpc-feed 1 leaves the outputs of the recorded sessions unchanged and is a guard only (it covers the host clocks; driver-side
// clocks such as the recoil clock still read the real counter). --air-feed 1 adds one AIRFEED line to the summary.
// <feed dump> = --clips [name part] writes the stored frames of the woman database clips whose name contains the part (all without it)
// instead (same layout, see the clip mode below).
// <out prefix> = - writes no files (summary only).
//
// Offline measurement split (one command: tools/replay/compare_runs.py runs both tools over the same game dumps):
//   - utpp_motion_replay = the matcher / evaluator / foot locker lab (fast, deterministic, the slide tables FLTAB / FLROB / FLPEL);
//   - this tool = the real runtime path (MotionDriver with the blend stack and root frame, MotionHost leg tail with the foot locker).
// Both read the per-frame game dumps directly. The runtime path is not ported into utpp_motion_replay: it needs the whole driver and
// host (this tool links them through the integration test harness), and the lab tables must stay comparable with earlier runs.
//
// Every run ends with one line
//   RUNTIME run=<name> secs clipChangesPerS ikCorrMaxCm ikCorrP95Cm turns procYawPerTurnDeg procYawShare feedUsP50 feedUsP95
// clipChangesPerS: changes of the driver pick clip (Status pick=clip:) per second of feed time. shownClipChangesPerS: changes of the clip the
// evaluator plays (the pick, or an idle break / the idle-break loop shown over it) per second of feed time.
// ikCorr*: foot locker correction of either foot (host Status corrL= / corrR=, cm), max and p95 over the frames with a correction.
// Procedural yaw of a step: the visual root turn not carried by the sampled animation, capsule yaw delta + (offset yaw after - offset yaw
// before) - animation root yaw delta (root frame probe, deg). A turn: a run of consecutive feeds whose recorded body yaw changes faster
// than 30 deg/s, at least 0.1 s long and 20 deg in total. procYawPerTurnDeg = mean over the turns of the summed |procedural yaw| inside
// the turn; procYawShare = summed |procedural yaw| / summed |capsule yaw| over all steps. feedUs: wall time of MotionHost Feed (this
// machine, single run; a cost comparison needs repeats). historySearches: searches that read the live pose history (--history 1).
// A second line PICKS covers the picks into stop / start clips: the first-frame foot offset (the picked clip frame's LeftFoot /
// RightFoot against the shown feet of the previous feed, Root space, horizontal, max of both feet; wrong foot = above 10 cm) and the
// planted toe drift in the world during the first 0.3 s after the pick (toes of the published pose put into the world with the next
// feed's capsule and yaw, max distance from where each foot planted while the tail contact >= 0.5). PlantedN / PlantedKept /
// PlantedOffP50Cm: the same offset for the foot(s) planted in the shown pose (tail contact >= 0.5 on the previous feed) only, and how
// many picks keep that foot within 10 cm.
#include <chrono>
#include <filesystem>
#define main FullIntegrationSuiteNotRun
#include "../../plugin/UTPP/tests/MotionDriverIntegrationTest.cpp"
#undef main
#include "../../plugin/UTPP/src/mm/ExitPoseHistory.hpp"
#include "../../plugin/UTPP/src/mm/MotionBlendStack.hpp"
#include "../../plugin/UTPP/src/mm/BodyHeightRuntime.hpp"
#include "../../plugin/UTPP/src/mm/GroundFeetRuntime.hpp"
#include "../../plugin/UTPP/src/mm/KneeGuard.hpp"

namespace utpp::motiondriver
{
void TestForceTravHandback(const char* aSequence);
void TestSetMapOverrides(int32_t aCapsuleSpeedQuery, int32_t aVelocityPredicates, float aTurnInPlaceDeg);
void TestSetMapStepDownReach(int32_t aOn);
void SetStepDownReach(bool aOn);
void TestSetMapAimPivot(float aPivotDeg, float aGateS);
void TestSetMapAimPivotRegate(float aRegateDeg);
void TestSetStrafePivotTail(float aS);
void TestSetAimTipSettle(float aS, float aContact);
void TestSetStrafePivotEntry(int aOn);
void TestSetStrafePivotBlend(float aS);
void TestSetMapCapsuleRate(int32_t aMode, int32_t aScope);
void TestSetMapCapsuleRateGuards(int32_t aGuards, float aBlendS);
void TestSetMapSpeedConverter(int32_t aBits, float aFriction, float aMaxTurnDeg);
void TestAimOptionFeeds(uint64_t& aNeutralAo, uint64_t& aAimSmooth);
bool SetNeutralAimOffset(bool aOn);
bool SetAimWorldSmoothing(bool aOn, float aHz);
bool SetLeanCoverage(int32_t aCoverage);
float TestAoGridShare();
void TestAoDiag(float aOut[15]);
}
namespace utpp::motionhost
{
void TestSetPelvisPlacement(bool aOn);
void SetBodyHeightSmooth(bool aOn);
void SetAirStepDownReach(bool aOn);
void SetGroundFeet(bool aOn);
bool SetKneeOverFoot(bool aOn);
bool SetKneeGuard(bool aOn);
bool SetKneeGuardParams(float aMaxAfterSwivelDeg, float aMaxRateDegS);
void KneeGuardStats(uint64_t* aAfterClamps, uint64_t* aRateClamps, uint64_t* aStageClamps, float* aMaxCorrDeg);
}

namespace
{
constexpr const char* kMeta[] = {"t", "dt", "owned", "published", "tailed", "clip", "clipTime", "db", "contactL", "contactR",
                                 "rootVelX", "rootVelY", "rootYawRate", "providedRoot", "rootOffX", "rootOffY", "rootOffYaw",
                                 "offX_cm", "offY_cm", "offYaw_deg", "offClamps", "offResets", "offTeleports",
                                 "lockL", "wL", "corrL_cm", "lockR", "wR", "corrR_cm", "playRate", "capX", "capY", "yawDeg",
                                 "mvx", "mvy", "loco", "rpPrepared", "rpCapDX", "rpCapDY", "rpCapDYaw", "rpAnimDX", "rpAnimDY",
                                 "rpAnimDYaw", "rpMovingGround", "rpMontage", "rpBeforeX", "rpBeforeY", "rpBeforeYaw", "rpAfterX", "rpAfterY",
                                 "rpAfterYaw", "rpYawAhead", "aoGrid", "aoW", "aoGridShare", "aoYaw", "aoGridYaw", "aoPitch",
                                 "aoSpineYaw", "aoHcIn", "aoHcGrid", "aoHcOut", "nYaw", "nPitch", "nW", "aimW", "haveAim", "aoSrcYaw",
                                 "barrelEx", "leanBarrelBefore", "leanBarrelAfter", "leanApplied"};
constexpr size_t kMetaFloats = sizeof(kMeta) / sizeof(kMeta[0]);

motionhost::MotionSetFrame g_tail;
std::vector<float> g_driverPose;
bool g_tailValid = false;

// Lean pack state in the driver status (" lean=<setting>/<pack loaded>/..."): 1 / 0, -1 = no bundle installed.
int LeanPackLoaded(const std::string& aStatus)
{
    const size_t p = aStatus.find(" lean=");
    if (p == std::string::npos)
        return -1;
    const size_t s = aStatus.find('/', p);
    return s == std::string::npos ? -1 : std::atoi(aStatus.c_str() + s + 1);
}

bool CaptureTail(const int32_t* aMap, uint32_t aN, motionhost::MotionSetFrame& aFrame)
{
    const bool ok = motiondriver::Frame(aMap, aN, aFrame);
    if (ok)
    {
        g_tailValid = true;
        g_tail = aFrame;
        g_driverPose.assign(size_t(aFrame.numBones) * 7, 0.0f);
        for (uint32_t k = 0; k < aFrame.numBones; ++k)
        {
            const auto& v = aFrame.pose[k];
            float* p = &g_driverPose[size_t(k) * 7];
            p[0] = v.p.x, p[1] = v.p.y, p[2] = v.p.z, p[3] = v.q.x, p[4] = v.q.y, p[5] = v.q.z, p[6] = v.q.w;
        }
    }
    return ok;
}

// 0 = stop clip, 1 = start clip, -1 = other (clip name convention of the databases)
int StopStartClass(const std::string& aName)
{
    const auto has = [&](const char* k) { return aName.find(k) != std::string::npos; };
    if (has("Transition_") || has("Pivot") || has("Reface"))
        return -1;
    if (has("_Stop") || has("Stop_"))
        return 0;
    if (has("_Start") || has("Start_"))
        return 1;
    return -1;
}

// Positions of two bones by forward kinematics from aFirstBone (0 = with the root offset, 2 = Root space); false if a bone is missing.
template <class LocalAt>
bool FeetAt(const mm::motion::MotionDatabase& aDb, const int32_t (&aBones)[2], uint32_t aFirstBone, LocalAt&& aLocalAt, math::Vec3 (&aOut)[2])
{
    if (aBones[0] < 0 || aBones[1] < 0 || aDb.NumBones() > mm::motion::kExitSeedMaxDbBones)
        return false;
    math::Vec3 gp[mm::motion::kExitSeedMaxDbBones];
    math::Quat gq[mm::motion::kExitSeedMaxDbBones];
    bool ok[mm::motion::kExitSeedMaxDbBones];
    mm::motion::RootSpaceFk(aDb, aFirstBone, aLocalAt, gp, gq, ok);
    for (int s = 0; s < 2; ++s)
    {
        if (!ok[aBones[s]])
            return false;
        aOut[s] = gp[aBones[s]];
    }
    return true;
}

float Num(const std::string& aStatus, const char* aKey)
{
    const std::string v = StatusField(aStatus, aKey);
    return v.empty() ? std::nanf("") : std::strtof(v.c_str(), nullptr);
}

// The first idle-break seed of a game log ("UTPP MOTION idle breaks: ... seed=<S>"); false when the log has none.
bool FirstLoggedIdleBreakSeed(const std::string& aLog, uint64_t& aSeed)
{
    std::ifstream in(aLog);
    std::string line;
    while (std::getline(in, line))
    {
        if (line.find("UTPP MOTION idle breaks:") == std::string::npos)
            continue;
        const size_t at = line.find(" seed=");
        if (at == std::string::npos)
            continue;
        aSeed = std::strtoull(line.c_str() + at + 6, nullptr, 10);
        return aSeed != 0;
    }
    return false;
}

float g_loggedHeightCm[2] = {0.0f, 0.0f}; // UTPPSetBodyHeight of the settings log furthest from 0, female / male: not applied

// The setting calls of a game log ("UTPPSet<Name>(<args>) -> 1"), applied in their order through the C++ API; unknown names are counted.
void ApplyLoggedSettings(const std::string& aLog, int& aApplied, int& aUnknown)
{
    std::ifstream in(aLog);
    std::string line;
    while (std::getline(in, line))
    {
        const size_t at = line.find("UTPPSet");
        const size_t open = at == std::string::npos ? at : line.find('(', at);
        const size_t close = open == std::string::npos ? open : line.find(')', open);
        if (close == std::string::npos || line.find("-> 1", close) == std::string::npos)
            continue;
        const std::string name = line.substr(at + 7, open - at - 7);
        std::vector<float> a;
        std::vector<std::string> toks;
        std::istringstream args(line.substr(open + 1, close - open - 1));
        std::string tok;
        while (std::getline(args, tok, ','))
        {
            a.push_back(std::strtof(tok.c_str(), nullptr));
            toks.push_back(tok);
        }
        const auto arg = [&](size_t i) { return i < a.size() ? a[i] : 0.0f; };
        // a Bool argument as the script logs it ("true" / "false") or as a number
        const auto flag = [&](size_t i) { return i < toks.size() && (toks[i].find("true") != std::string::npos || a[i] != 0.0f); };
        bool known = true;
        if (name == "BodyHeight")
            for (int b = 0; b < 2; ++b)
                if (std::fabs(arg(static_cast<size_t>(b))) > std::fabs(g_loggedHeightCm[b]))
                    g_loggedHeightCm[b] = arg(static_cast<size_t>(b));
        if (name == "MotionOrientWarp") motiondriver::SetOrientWarp(arg(0) != 0);
        else if (name == "MotionPelvisYawTrim") motiondriver::SetPelvisYawTrim(arg(0));
        else if (name == "MotionBodyYawOffset" || name == "MotionBodyYawOffsets") {} // setting of earlier builds: no option now
        else if (name == "MMStrideWarp") motiondriver::SetStrideWarp(flag(0));
        else if (name == "MMOverlayInertialSwitch") motiondriver::SetOverlayInertialSwitch(flag(0));
        else if (name == "MMKeepStanceOnDraw") motiondriver::SetKeepStanceOnDraw(flag(0));
        else if (name == "MMUprightPosture") motiondriver::SetUprightPosture(flag(0));
        else if (name == "MMNaturalStance") motiondriver::SetNaturalStance(flag(0));
        else if (name == "MMSteerMode" || name == "MMSteerActiveOnly") {} // turn steering options of test builds: no option now
        else if (name == "MotionLean") motiondriver::SetLean(arg(0) != 0);
        else if (name == "MotionLeanHead") motiondriver::SetLeanHead(arg(0) != 0);
        else if (name == "MotionLeanParams") motiondriver::SetLeanParams(arg(0), arg(1));
        else if (name == "MMHeadLead") motiondriver::SetHeadLead(arg(0) != 0);
        else if (name == "MotionWalkSpeed") motiondriver::SetWalkSpeed(arg(0));
        else if (name == "MotionMinAnalogWalk") motiondriver::SetMinAnalogWalk(arg(0));
        else if (name == "MotionSlide") motiondriver::SetSlide(arg(0) != 0);
        else if (name == "MotionStickSpeedMode") motiondriver::SetStickSpeedMode(static_cast<int>(arg(0)));
        else if (name == "MotionBarrelLoop") motiondriver::SetBarrelLoop(arg(0) != 0);
        else if (name == "MotionShooterMode") motiondriver::SetShooterMode(arg(0) != 0);
        else if (name == "MMTurnRateParams") motionhost::SetTurnRateParams(arg(0), arg(1));
        else if (name == "MMStrafeParams") motionhost::SetStrafeParams(arg(0) != 0, arg(1), arg(2), arg(3), arg(4));
        else if (name == "MMAir") motionhost::SetAir(static_cast<int32_t>(arg(0)));
        else if (name == "MMFootReplant") motionhost::SetFootReplant(static_cast<int32_t>(arg(0)));
        else if (name == "MMKneeFix") motionhost::SetKneeFix(static_cast<int32_t>(arg(0)));
        else if (name == "MMClimbRelease") motionhost::SetClimbRelease(arg(0) != 0);
        else if (name == "MMFirmFeet") motionhost::SetFirmFeet(flag(0));
        else if (name == "MMFastTurnExit") motionhost::SetFastTurnExit(flag(0));
        else if (name == "MMTraversalExitKeepPace") motionhost::SetTraversalExitKeepPace(flag(0));
        else if (name == "MMTraversalKeepFacing") {} // game look option (no effect on the replayed pose)
        else if (name == "MMSteadyAirPicks") motiondriver::SetSteadyAirPicks(flag(0));
        else if (name == "MMFootYawLock") motionhost::SetFootYawLock(flag(0));
        else if (name == "MMKneeOverFoot") motionhost::SetKneeOverFoot(flag(0));
        else if (name == "KneeGuard") motionhost::SetKneeGuard(flag(0));
        else if (name == "MMTurnFootPin") motionhost::SetTurnFootPin(flag(0));
        else if (name == "MMStopFootPhase") motiondriver::SetStopFootPhase(flag(0));
        else if (name == "MMNeutralAimOffset") motiondriver::SetNeutralAimOffset(flag(0));
        else if (name == "MMAimWorldSmoothing") motiondriver::SetAimWorldSmoothing(flag(0), arg(1));
        else if (name == "MMBodyHeightSmooth") motionhost::SetBodyHeightSmooth(flag(0));
        else if (name == "MMGroundFeet") motionhost::SetGroundFeet(flag(0));
        else if (name == "MMStairSteps") mm::stairsteps::rt::SetEnabled(flag(0));
        else if (name == "MMCapsuleForecast") motiondriver::SetCapsuleForecast(flag(0));
        else if (name == "MMAimRotation") motiondriver::SetAimRotation(flag(0));
        else if (name == "MMAimRootAccumulate") motiondriver::SetAimRootAccumulate(flag(0));
        else if (name == "MMLoadPose") motionhost::SetLoadPose(flag(0));
        else if (name == "MMIdleBreaks") motiondriver::SetIdleBreaks(static_cast<int32_t>(arg(0)));
        else if (name == "MMIdleBreaksWeapon") motiondriver::SetIdleBreaksWeapon(static_cast<int32_t>(arg(0)));
        else known = false;
        (known ? aApplied : aUnknown) += 1;
    }
}
// The driver state of a recorded session before its first logged setting call: the settings whose game logs only carry a call when
// the value differed from the earlier DLL defaults (off / analog). Applied before the log so the replay does not depend on the build's
// own defaults.
void ApplyLogBaseline()
{
    motiondriver::SetLean(false);
    motiondriver::SetLeanHead(false);
    motiondriver::SetSlide(false);
    motiondriver::SetOrientWarp(false);
    motiondriver::SetStrideWarp(false);
    motiondriver::SetStickSpeedMode(0);
    // earlier DLL values of settings the parser does not read from a game log (Bool lines without "-> 1", or no log line at all)
    motiondriver::SetAimGameUpper(true);
    motiondriver::SetAimWorldSmoothing(false, 0.0f);
    motiondriver::SetWeaponUpper(true);
    motionhost::SetWeaponUpper(true);
    motiondriver::SetShootTransferEnabled(false);
    motiondriver::SetMagTapEnabled(false);
    motionhost::SetAirSteer(false);
    motionhost::SetMeleeGuardSetting(false);
    motionhost::SetFirmFeet(false);
    motionhost::SetFootYawLock(false);
    motionhost::SetTurnFootPin(false);
    motionhost::SetKneeOverFoot(false); // knee over the planted foot / knee guard: absent before their builds
    motionhost::SetKneeGuard(false);
    motiondriver::SetOverlayInertialSwitch(false);
    motiondriver::SetKeepStanceOnDraw(false);
    motiondriver::SetUprightPosture(false);
    motiondriver::SetNaturalStance(false);
    motiondriver::SetIdleBreaks(0); // idle animations: absent before their build
}
// --motion-log: driver trace lines -> file, stamped with the feed time of the feed being stepped
FILE* g_motionLog = nullptr;
double g_motionLogT = 0.0;
void MotionLogLine(const char* aLine)
{
    if (!g_motionLog || !aLine)
        return;
    const double t = g_motionLogT < 0.0 ? 0.0 : g_motionLogT;
    const long long whole = static_cast<long long>(t);
    const long long micros = static_cast<long long>((t - double(whole)) * 1e6 + 0.5);
    std::fprintf(g_motionLog, "[2000-01-01 %02lld:%02lld:%02lld.%06lld] %s\n", (whole / 3600) % 24, (whole / 60) % 60, whole % 60,
                 micros > 999999 ? 999999 : micros, aLine);
}
} // namespace

// The locomotion script queries the capsule stats right after every feed (UTPPUpdateAccel, then UTPPUpdateDecel): it reports the
// stat without its own multiplier and the multiplier it applies, then keeps, replaces or removes that multiplier from the returned
// target. The stats come from the session's log when it has the stat samples (CAPSTAT lines, logged while the feed dump is on: the
// latest sample before the next feed row); a log without them falls back to the values that were constant per locomotion state in the
// recorded sessions (trace lines: Acceleration 24 in every state, Deceleration 24 while moving and 48 standing still).
struct CapsuleStatReplay
{
    float accelBase = 24.0f, decelMoving = 24.0f, decelIdle = 48.0f;
    float accelMul = 1.0f, decelMul = 1.0f;
    bool accelMod = false, decelMod = false;
    uint64_t accelQueries = 0, decelQueries = 0, accelKept = 0, decelKept = 0, logged = 0, segments = 0;
    struct Sample
    {
        double t;
        float base;
    };
    std::vector<Sample> samples[2]; // accel, decel; sorted by dump time
    size_t next[2] = {0, 0};
    float current[2] = {-1.0f, -1.0f};

    void ReadLog(const std::string& aPath)
    {
        // every feed dump restarts its time: a sample earlier than the one before it starts the samples of a new dump; only the
        // last dump's samples are kept (the replayed feed file is the newest dump of the session)
        std::ifstream in(aPath);
        std::string line;
        double last = -1.0;
        while (std::getline(in, line))
        {
            const size_t at = line.find("UTPP CAPSTAT t=");
            if (at == std::string::npos)
                continue;
            double t = 0;
            char stat[16] = {};
            float base = 0, mul = 0;
            if (std::sscanf(line.c_str() + at, "UTPP CAPSTAT t=%lf stat=%15s base=%f mul=%f", &t, stat, &base, &mul) != 4)
                continue;
            const int k = std::strcmp(stat, "accel") == 0 ? 0 : (std::strcmp(stat, "decel") == 0 ? 1 : -1);
            if (k < 0)
                continue;
            if (segments == 0 || t < last)
            {
                ++segments;
                samples[0].clear();
                samples[1].clear();
                logged = 0;
            }
            last = t;
            samples[k].push_back({t, base});
            ++logged;
        }
        for (auto& v : samples)
            std::stable_sort(v.begin(), v.end(), [](const Sample& a, const Sample& b) { return a.t < b.t; });
    }
    // logged stat k for the query after a feed whose next row starts at aNextT; aFallback without samples
    float Base(int k, double aNextT, float aFallback)
    {
        if (samples[k].empty())
            return aFallback;
        while (next[k] < samples[k].size() && samples[k][next[k]].t < aNextT)
            current[k] = samples[k][next[k]++].base;
        return current[k] >= 0.0f ? current[k] : aFallback;
    }

    static void Keep(float aTarget, float aBase, float aMin, float& aMul, bool& aMod, uint64_t& aKept)
    {
        const float applied = aMod && aMul > 0.0001f ? aMul : 1.0f;
        float want = 1.0f;
        if (aTarget > 0.0f && aBase > aTarget)
            want = std::clamp(aTarget / aBase, aMin, 1.0f);
        if (want >= 0.999f)
        {
            aMod = false;
            aMul = 1.0f;
            return;
        }
        if (aMod && std::fabs(want - applied) < 0.02f)
            return;
        aMod = true;
        aMul = want;
        ++aKept;
    }
    void AfterFeed(int32_t aLoco, double aNextT)
    {
        const float accelApplied = accelMod && accelMul > 0.0001f ? accelMul : 1.0f;
        const float aBase = Base(0, aNextT, accelBase);
        Keep(motionhost::AccelTarget(aBase, accelApplied), aBase, 0.05f, accelMul, accelMod, accelKept);
        ++accelQueries;
        const float decelBase = Base(1, aNextT, aLoco >= 1 && aLoco <= 3 ? decelMoving : decelIdle);
        const float decelApplied = decelMod && decelMul > 0.0001f ? decelMul : 1.0f;
        Keep(motionhost::DecelTarget(decelBase, decelApplied), decelBase, 0.1f, decelMul, decelMod, decelKept);
        ++decelQueries;
    }
};

// --terrain: the emulated ground under the recorded path (world z = anchor z + H).
struct Terrain
{
    enum Kind { None, Flat, Slope, Stairs, StairsDown, Curb, Rubble } kind = None;
    double ax = 0, ay = 0, az = 0; // anchor (capsule at the first written feed)
    double ux = 0, uy = 1;         // pattern direction
    double rise = 0.17, run = 0.28, slopeDeg = 15.0, offset = 0.0;
    static Kind Parse(const char* aName)
    {
        const std::string n(aName);
        return n == "flat" ? Flat : n == "slope" ? Slope : n == "stairs" ? Stairs : n == "stairs-down" ? StairsDown : n == "curb" ? Curb
               : n == "rubble" ? Rubble : None;
    }
    double S(double aX, double aY) const { return (aX - ax) * ux + (aY - ay) * uy + offset; }
    double H(double aX, double aY) const
    {
        const double s = S(aX, aY);
        switch (kind)
        {
        case Slope: return std::tan(slopeDeg * 3.14159265358979 / 180.0) * s;
        case Stairs: return rise * std::floor(s / run);
        case StairsDown: return -rise * std::floor(s / run);
        case Curb: return s >= 0.0 ? rise : 0.0;
        case Rubble:
        {
            // smooth bumps up to about +-8 cm, a few dm wide
            const double x = aX - ax, y = aY - ay;
            return 0.045 * std::sin(x * 6.9813) * std::sin(y * 8.9760) + 0.03 * std::sin((x + y) * 13.9626 + 0.7) +
                   0.015 * std::sin((x - 2.0 * y) * 21.0);
        }
        default: return 0.0;
        }
    }
    double Ground(double aX, double aY) const { return az + H(aX, aY); }
    // Base height of the capsule standing at (x, y): the bottom sphere (radius aR) rests on the highest ground under it, so on stairs it
    // rides the step noses and a curb lifts it before the centre is over the edge (sampled every 2 cm inside the sphere's footprint).
    double CapsuleBase(double aX, double aY, double aR) const
    {
        double best = -1e30;
        const int n = int(std::ceil(aR / 0.02));
        for (int i = -n; i <= n; ++i)
            for (int j = -n; j <= n; ++j)
            {
                const double dx = i * 0.02, dy = j * 0.02, d2 = dx * dx + dy * dy;
                if (d2 > aR * aR)
                    continue;
                best = std::max(best, H(aX + dx, aY + dy) + std::sqrt(aR * aR - d2) - aR);
            }
        return az + best;
    }
    void Normal(double aX, double aY, float (&aN)[3]) const
    {
        double gx = 0, gy = 0;
        if (kind == Slope || kind == Rubble)
        {
            const double e = 0.005;
            gx = (H(aX + e, aY) - H(aX - e, aY)) / (2 * e);
            gy = (H(aX, aY + e) - H(aX, aY - e)) / (2 * e);
        }
        const double l = std::sqrt(gx * gx + gy * gy + 1.0);
        aN[0] = float(-gx / l), aN[1] = float(-gy / l), aN[2] = float(1.0 / l);
    }
};

// The tool's entry point; a test that includes this file (tests/KneeTrackReplayTest.cpp) defines UTPP_REPLAY_POSE_STAGES_NO_MAIN and
// calls it with its own arguments.
int ReplayPoseStagesMain(int argc, char** argv)
{
    if (argc < 5)
    {
        std::fprintf(stderr, "usage: utpp_replay_pose_stages <data dir> <base database> <feed dump> <out prefix> [--from T] [--to T]\n");
        return 2;
    }
    const std::string data = argv[1], feedPath = argv[3], out = argv[4];
    float from = -1e30f, to = 1e30f;
    std::string settingsLog;
    int fastTurnExit = -1;
    int steadyAir = -1;
    std::vector<std::pair<double, std::string>> travHandback;
    uint64_t travHandbacksForced = 0;
    bool closedYaw = false, aheadRecorded = false, man = false, liveHistory = false, pelvis = false, pickDump = false;
    int turnFootPhase = -1; // -1 = build default
    int stopFootPhase = -1; // -1 = build default
    int32_t capsuleQuery = -1, velocityPredicates = -1, capsuleRate = -1, capsuleRateScope = -1;
    int32_t capsuleRateGuards = -1; // -1 = not passed
    float capsuleRateBlendS = std::numeric_limits<float>::quiet_NaN();
    int32_t speedConverter = -1; // -1 = not passed
    float speedConverterFriction = 0.0f, speedConverterMaxTurnDeg = 0.0f;
    bool capsuleStats = false, airFeed = false, qpcFeed = false, motionLog = false;
    int32_t neutralAim = -1, shooterMode = -1, strideWarp = -1, stickSpeed = -1; // -1 = not passed (the settings log / build default)
    int32_t firmFeet = -1;                     // -1 = not passed
    int32_t footLock = -1;                     // -1 = not passed
    int32_t footYawLock = -1;                  // -1 = not passed
    int32_t kneeOverFoot = -1, kneeGuard = -1; // -1 = not passed
    int32_t upright = -1;                      // --upright: -1 = not passed
    float kneeAfterDeg = -1.0f, kneeRateDeg = -1.0f; // < 0 = not passed (build defaults)
    int32_t turnFootPin = -1;                  // -1 = not passed
    float footYawTwist = -1.0f, footYawCorr = -1.0f, footYawUnplant = -1.0f; // < 0 = not passed (build defaults)
    uint64_t yawTotal[4] = {}, yawLast[4] = {}; // --foot-yaw-lock: YAWLOCK counters (summed over the foot locker resets)
    uint64_t firmTotal[4] = {}, firmLast[4] = {}; // --firm-feet: FIRMFEET counters (summed over the foot locker resets)
    // < 0 = not passed (build defaults)
    float firmLimit = -1.0f, firmHandBack = -1.0f, firmKnee = -1.0f, firmRelease = -1.0f, firmLatch = -1.0f, firmTurnKnee = -1.0f,
          firmStrafeLatch = -1.0f, firmStrafeLimit = -1.0f;
    int32_t turnRate = -1;                     // -1 = not passed
    float turnRateMax = -1.0f;                 // < 0 = not passed
    int32_t swivelPole = -1;                   // -1 = not passed
    int32_t stepDownReach = -1;                // -1 = not passed
    int32_t overlayInertialSwitch = -1;                                          // -1 = not passed
    float aimWorldSmoothHz = -1.0f;            // < 0 = not passed
    int32_t aimCameraPose = -1;                // --aim-camera: overlay pose of a drawn weapon, < 0 = not passed (no aim target fed)
    int32_t bodyHeight = -1;                   // --body-height-smooth: < 0 = not passed (the settings log / build default)
    bool drawZNext = true;                     // --draw-z next (default) | same
    int32_t stairSteps = -1;                   // --stair-steps: < 0 = not passed
    float stairMinScale = -1.0f;               // --stair-min-scale: < 0 = not passed
    float stairSpeed = -1.0f;                  // --stair-speed: <= 0 = the native slowdown
    int32_t groundFeet = -1;                   // --ground-feet: < 0 = not passed
    Terrain terrain;                           // --terrain (None = not passed) and its parameters
    bool terrainSide = false;                  // --terrain-dir side
    int32_t aimCameraAlt = -1;                 // --aim-camera-alt: second overlay pose of a drawn weapon, < 0 = not passed
    uint64_t aimCameraDrawnFeeds = 0;
    int32_t aimGameUpper = -1;                 // --aim-game-upper: < 0 = not passed
    int32_t capsuleForecast = -1;              // --capsule-forecast: < 0 = not passed (the settings log / build default)
    bool forecastDump = false;                 // --forecast-dump 1
    bool selDump = false;                      // --sel-dump 1
    bool aimDump = false;                      // --aim-dump 1
    int32_t leanPack = -1;                     // --lean-pack: < 0 = not passed (no lean pack)
    float leanScaleBody = -1.0f, leanScaleHead = -1.0f; // --lean-scale B,H: < 0 = not passed
    int32_t leanCoverage = -1;                 // --lean-coverage: < 0 = not passed
    int32_t idleBreaks = -1, idleBreaksWeapon = -1; // --idle-breaks / --idle-breaks-weapon: < 0 = not passed
    long long idleBreakSeed = -1;                   // --idle-break-seed: < 0 = not passed
    bool forceDrawn = false;                   // --force-drawn 1: every feed reports a drawn weapon
    // --budget-trip-at T: the feed cost budget reads fixed times (no trip from the replaying machine), except 60 feeds from time T
    // that read 800 us, so the budget trips once at T (about the 31st of them).
    float budgetTripAt = std::numeric_limits<float>::quiet_NaN();
    int budgetSlowFeeds = 60;
    std::vector<std::pair<float, float>> shootWindows; // --shoot T0:T1[,T0:T1..]: weapon action Shoot (8) inside the windows
    bool shooting = false;
    int leanLoaded = -1;                       // with --lean-pack: lean pack state of the bundles seen (LEANPACK line)
    bool aimJogQuery = false;                  // --aim-jog-query 1
    uint64_t aimJogQueries = 0, aimJogOnFeeds = 0;
    int32_t aimRotation = -1;                  // --aim-rotation: < 0 = not passed (the settings log / build default)
    int32_t aimRootAccumulate = -1;            // --aim-root-accumulate: < 0 = not passed (the settings log / build default)
    float aimPivotDeg = std::numeric_limits<float>::quiet_NaN(), aimPivotGateS = std::numeric_limits<float>::quiet_NaN();
    float aimPivotRegateDeg = std::numeric_limits<float>::quiet_NaN(); // --aim-pivot-regate
    float strafePivotTailS = -1.0f;                                     // --strafe-pivot-tail (< 0 = not passed)
    int strafePivotEntry = -1;                                          // --strafe-pivot-entry (< 0 = not passed)
    float strafePivotBlendS = -1.0f;                                    // --strafe-pivot-blend (< 0 = not passed)
    float aimTipSettleS = -1.0f, aimTipSettleContact = -1.0f;           // --aim-tip-settle S[,C] (< 0 = not passed)
    bool forceAim = false;                     // --force-aim 1
    uint64_t aimCameraFeeds = 0, aimCameraAimFeeds = 0;
    uint64_t airFeeds = 0, airFeedRows = 0; // --air-feed: feeds handed to the driver / of them with air fields in the dump
    float tipDeg = std::numeric_limits<float>::quiet_NaN();
    auto& stackOverrides = mm::motionstack::g_testStackOverrides;
    for (int i = 5; i + 1 < argc; i += 2)
    {
        if (std::strcmp(argv[i], "--from") == 0)
            from = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--to") == 0)
            to = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--settings-log") == 0)
            settingsLog = argv[i + 1];
        else if (std::strcmp(argv[i], "--ahead") == 0)
            aheadRecorded = std::strcmp(argv[i + 1], "recorded") == 0;
        else if (std::strcmp(argv[i], "--closed-yaw") == 0)
            closedYaw = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--body") == 0)
            man = std::strcmp(argv[i + 1], "man") == 0;
        else if (std::strcmp(argv[i], "--history") == 0)
            liveHistory = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--turn-foot-phase") == 0)
            turnFootPhase = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--stop-foot-phase") == 0)
            stopFootPhase = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--steering") == 0)
        {
            stackOverrides.steering = std::sscanf(argv[i + 1], "%f,%f", &stackOverrides.halfLife, &stackOverrides.targetTime) == 2;
            if (!stackOverrides.steering)
                return 2;
        }
        else if (std::strcmp(argv[i], "--signals") == 0)
            stackOverrides.signalMode = std::atoi(argv[i + 1]) & 3;
        else if (std::strcmp(argv[i], "--pelvis") == 0)
            pelvis = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--capsule-query") == 0)
            capsuleQuery = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--capsule-rate") == 0)
            capsuleRate = std::atoi(argv[i + 1]) & 3;
        else if (std::strcmp(argv[i], "--speed-converter") == 0)
            speedConverter = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--speed-converter-preset") == 0)
        {
            const utpp::mm::speedconv::Preset p = utpp::mm::speedconv::PresetFor(std::atoi(argv[i + 1]));
            speedConverter = p.bits;
            speedConverterFriction = p.friction;
            speedConverterMaxTurnDeg = p.maxTurnDeg;
        }
        else if (std::strcmp(argv[i], "--speed-converter-max-turn") == 0)
            speedConverterMaxTurnDeg = static_cast<float>(std::atof(argv[i + 1]));
        else if (std::strcmp(argv[i], "--speed-converter-friction") == 0)
            speedConverterFriction = static_cast<float>(std::atof(argv[i + 1]));
        else if (std::strcmp(argv[i], "--capsule-rate-scope") == 0)
            capsuleRateScope = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--capsule-rate-guards") == 0)
            capsuleRateGuards = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--capsule-rate-blend") == 0)
            capsuleRateBlendS = static_cast<float>(std::atof(argv[i + 1]));
        else if (std::strcmp(argv[i], "--velocity-predicates") == 0)
            velocityPredicates = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--budget-trip-at") == 0)
            budgetTripAt = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--shoot") == 0)
        {
            std::istringstream list(argv[i + 1]);
            for (std::string item; std::getline(list, item, ',');)
            {
                const size_t colon = item.find(':');
                if (colon == std::string::npos)
                    return 2;
                shootWindows.emplace_back(std::stof(item.substr(0, colon)), std::stof(item.substr(colon + 1)));
            }
        }
        else if (std::strcmp(argv[i], "--tip-deg") == 0)
            tipDeg = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--pick-dump") == 0)
            pickDump = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--capsule-stats") == 0)
            capsuleStats = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--air-feed") == 0)
            airFeed = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--qpc-feed") == 0)
            qpcFeed = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--motion-log") == 0)
            motionLog = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--neutral-aim") == 0)
            neutralAim = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--aim-world-smooth") == 0)
            aimWorldSmoothHz = std::max(0.0f, std::stof(argv[i + 1]));
        else if (std::strcmp(argv[i], "--shooter-mode") == 0)
            shooterMode = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--stride-warp") == 0)
            strideWarp = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--overlay-inertial-switch") == 0)
            overlayInertialSwitch = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--stick-speed") == 0)
            stickSpeed = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--steady-air") == 0)
            steadyAir = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--trav-handback") == 0)
        {
            std::ifstream list(argv[i + 1]);
            double t = 0.0;
            std::string seq;
            while (list >> t >> seq)
                travHandback.emplace_back(t, seq);
        }
        else if (std::strcmp(argv[i], "--fast-turn-exit") == 0)
            fastTurnExit = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--firm-feet") == 0)
            firmFeet = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--foot-lock") == 0)
            footLock = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--foot-yaw-lock") == 0)
            footYawLock = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--knee-over-foot") == 0)
            kneeOverFoot = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--upright") == 0)
            upright = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--knee-guard") == 0)
            kneeGuard = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--knee-guard-after") == 0)
            kneeAfterDeg = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--knee-guard-rate") == 0)
            kneeRateDeg = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--turn-foot-pin") == 0)
            turnFootPin = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--foot-yaw-twist") == 0)
            footYawTwist = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--foot-yaw-corr") == 0)
            footYawCorr = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--foot-yaw-unplant") == 0)
            footYawUnplant = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--firm-limit") == 0)
            firmLimit = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--firm-handback") == 0)
            firmHandBack = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--firm-knee") == 0)
            firmKnee = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--firm-turn-knee") == 0)
            firmTurnKnee = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--firm-release") == 0)
            firmRelease = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--firm-latch-speed") == 0)
            firmLatch = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--firm-strafe-latch-speed") == 0)
            firmStrafeLatch = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--firm-strafe-limit") == 0)
            firmStrafeLimit = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--turn-rate") == 0)
            turnRate = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--turn-rate-max") == 0)
            turnRateMax = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--aim-camera") == 0)
            aimCameraPose = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--body-height-smooth") == 0)
            bodyHeight = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--draw-z") == 0)
            drawZNext = std::strcmp(argv[i + 1], "same") != 0;
        else if (std::strcmp(argv[i], "--aim-camera-alt") == 0)
            aimCameraAlt = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--aim-game-upper") == 0)
            aimGameUpper = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--aim-jog-query") == 0)
            aimJogQuery = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--capsule-forecast") == 0)
            capsuleForecast = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--forecast-dump") == 0)
            forecastDump = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--step-down-reach") == 0)
            stepDownReach = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--sel-dump") == 0)
            selDump = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--aim-dump") == 0)
            aimDump = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--swivel-pole") == 0)
            swivelPole = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--lean-pack") == 0)
            leanPack = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--lean-scale") == 0)
        {
            if (std::sscanf(argv[i + 1], "%f,%f", &leanScaleBody, &leanScaleHead) != 2)
            {
                std::fprintf(stderr, "--lean-scale %s rejected (B,H)\n", argv[i + 1]);
                return 2;
            }
        }
        else if (std::strcmp(argv[i], "--lean-coverage") == 0)
            leanCoverage = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--idle-breaks") == 0)
            idleBreaks = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--idle-breaks-weapon") == 0)
            idleBreaksWeapon = std::atoi(argv[i + 1]);
        else if (std::strcmp(argv[i], "--idle-break-seed") == 0)
            idleBreakSeed = std::atoll(argv[i + 1]);
        else if (std::strcmp(argv[i], "--force-drawn") == 0)
            forceDrawn = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--crouch-stop") == 0)
            _putenv_s("UTPP_TEST_CROUCH_STOP", argv[i + 1]);
        else if (std::strcmp(argv[i], "--test-env") == 0)
        {
            // NAME=VALUE of one UTPP_TEST_* switch of the matcher, set for this process only (one side of a before / after comparison)
            const std::string kv = argv[i + 1];
            const size_t eq = kv.find('=');
            if (eq == std::string::npos || kv.rfind("UTPP_TEST_", 0) != 0)
            {
                std::fprintf(stderr, "--test-env needs UTPP_TEST_<name>=<value>, got %s\n", kv.c_str());
                return 2;
            }
            _putenv_s(kv.substr(0, eq).c_str(), kv.substr(eq + 1).c_str());
        }
        else if (std::strcmp(argv[i], "--aim-rotation") == 0)
            aimRotation = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--aim-root-accumulate") == 0)
            aimRootAccumulate = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--aim-pivot-deg") == 0)
            aimPivotDeg = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--aim-pivot-gate") == 0)
            aimPivotGateS = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--aim-pivot-regate") == 0)
            aimPivotRegateDeg = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--strafe-pivot-tail") == 0)
            strafePivotTailS = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--strafe-pivot-entry") == 0)
            strafePivotEntry = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--strafe-pivot-blend") == 0)
            strafePivotBlendS = std::stof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--aim-tip-settle") == 0)
        {
            const std::string v = argv[i + 1];
            const size_t c = v.find(',');
            aimTipSettleS = std::stof(v.substr(0, c));
            aimTipSettleContact = c == std::string::npos ? -1.0f : std::stof(v.substr(c + 1));
        }
        else if (std::strcmp(argv[i], "--force-aim") == 0)
            forceAim = std::atoi(argv[i + 1]) != 0;
        else if (std::strcmp(argv[i], "--stair-steps") == 0)
            stairSteps = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--stair-min-scale") == 0)
            stairMinScale = float(std::atof(argv[i + 1]));
        else if (std::strcmp(argv[i], "--stair-speed") == 0)
            stairSpeed = float(std::atof(argv[i + 1]));
        else if (std::strcmp(argv[i], "--ground-feet") == 0)
            groundFeet = std::atoi(argv[i + 1]) != 0 ? 1 : 0;
        else if (std::strcmp(argv[i], "--terrain") == 0)
        {
            terrain.kind = Terrain::Parse(argv[i + 1]);
            if (terrain.kind == Terrain::None)
            {
                std::fprintf(stderr, "--terrain %s unknown\n", argv[i + 1]);
                return 2;
            }
        }
        else if (std::strcmp(argv[i], "--terrain-dir") == 0)
            terrainSide = std::strcmp(argv[i + 1], "side") == 0;
        else if (std::strcmp(argv[i], "--terrain-offset") == 0)
            terrain.offset = std::atof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--step-rise") == 0)
            terrain.rise = std::atof(argv[i + 1]);
        else if (std::strcmp(argv[i], "--step-run") == 0)
            terrain.run = std::max(0.05, std::atof(argv[i + 1]));
        else if (std::strcmp(argv[i], "--slope-deg") == 0)
            terrain.slopeDeg = std::atof(argv[i + 1]);
    }
    const bool aimOptions = neutralAim >= 0 || aimWorldSmoothHz >= 0.0f || shooterMode >= 0;
    Rig rig;
    std::unique_ptr<mm::motion::MotionDatabase> db;
    const auto womanPaths = DataPaths(data, "woman");
    if (!RigFromDb(DataPaths(data, man ? "man" : "woman").files.db, rig, &db))
        return 3;
    if (feedPath == "--clips")
    {
        // clip mode: <out prefix>.bin = the stored frames of every clip (one record per frame, same layout; both pose blocks = the frame,
        // meta: t = frame time in the clip, clip = clip index, dt = 1 / fps), for the content check of a recorded step
        const uint32_t nbc = db->NumBones();
        const float fps = db->Header().fps > 0.0f ? db->Header().fps : 30.0f;
        std::ofstream cbin(out + ".bin", std::ios::binary);
        std::vector<float> rec(kMetaFloats + size_t(nbc) * 14, 0.0f);
        size_t frames = 0;
        const std::string filter = argc > 5 ? argv[5] : "";
        for (uint32_t c = 0; c < db->NumClips(); ++c)
        {
            if (!filter.empty() && db->ClipName(c).find(filter) == std::string_view::npos)
                continue;
            const auto& clip = db->Clip(c);
            for (uint32_t k = 0; k < clip.numFrames; ++k)
            {
                std::fill(rec.begin(), rec.end(), 0.0f);
                rec[0] = float(k) / fps, rec[1] = 1.0f / fps, rec[5] = float(c);
                const auto* pose = db->Pose(clip.firstFrame + k);
                for (uint32_t b = 0; b < nbc; ++b)
                {
                    const float v[7] = {pose[b].px, pose[b].py, pose[b].pz, pose[b].qx, pose[b].qy, pose[b].qz, pose[b].qw};
                    std::copy(v, v + 7, rec.begin() + kMetaFloats + size_t(b) * 7);
                    std::copy(v, v + 7, rec.begin() + kMetaFloats + size_t(nbc + b) * 7);
                }
                cbin.write(reinterpret_cast<const char*>(rec.data()), std::streamsize(rec.size() * sizeof(float)));
                ++frames;
            }
        }
        std::ofstream ctxt(out + ".txt");
        ctxt << "UTPP_POSE_STAGES 1\nbones " << nbc << "\nmeta " << kMetaFloats;
        for (const char* m : kMeta)
            ctxt << ' ' << m;
        ctxt << "\nrecords " << frames << "\nfps " << fps << "\n";
        for (uint32_t b = 0; b < nbc; ++b)
            ctxt << "bone " << b << ' ' << db->BoneName(b) << ' ' << db->BoneParent(b) << '\n';
        for (uint32_t c = 0; c < db->NumClips(); ++c)
            ctxt << "clip " << c << ' ' << db->ClipName(c) << '\n';
        std::printf("clips=%u frames=%zu fps=%g\n", db->NumClips(), frames, double(fps));
        return 0;
    }
    CapsuleStatReplay capsuleStatReplay;
    std::vector<motionhost::FeedInput> inputs;
    std::vector<Frame> rows;
    {
        std::ifstream fin(feedPath);
        std::string line;
        while (std::getline(fin, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream stream(line);
            std::vector<std::string> v;
            std::string token;
            while (stream >> token)
                v.push_back(token);
            if (v.size() < 17)
                return 6;
            Frame fr;
            fr.t = std::stof(v[0]);
            fr.dt = std::stof(v[1]);
            fr.vx = std::stof(v[2]);
            fr.vy = std::stof(v[3]);
            fr.vz = std::stof(v[4]);
            fr.mvx = std::stof(v[5]);
            fr.mvy = std::stof(v[6]);
            fr.yawDeg = std::stof(v[7]);
            fr.camDeg = std::stof(v[8]);
            fr.loco = std::stoi(v[9]);
            fr.psm = int(std::stoul(v[10]));
            auto in = ToInput(fr);
            if (v.size() >= 31)
            {
                in.haveTarget = std::stoi(v[17]) != 0;
                in.targetYawDeg = std::stof(v[18]);
                in.haveExtra = true;
                for (int j = 0; j < 3; ++j)
                    in.capsulePos[j] = std::stof(v[19 + j]);
                fr.cap[0] = in.capsulePos[0];
                fr.cap[1] = in.capsulePos[1];
                in.haveAir = true;
                in.onGround = std::stoi(v[27]) != 0;
                in.distToGround = std::stof(v[28]);
                in.psmFall = std::stoi(v[29]);
                in.walkToggled = std::stoi(v[30]) != 0;
            }
            if (forceDrawn)
                in.psmBlock |= integ::kPsmWeaponKnown | integ::kPsmWeaponDrawn;
            rows.push_back(fr);
            inputs.push_back(in);
        }
    }
    if (inputs.empty())
        return 6;
    // --force-aim: PSM upper body Aim and a drawn weapon on every feed (the upper body field holds the state + 1)
    if (forceAim)
        for (auto& in : inputs)
            in.psmBlock = (in.psmBlock & ~integ::kPsmUpperFieldMask) | (uint32_t(integ::kPsmUpperBodyAim + 1) << integ::kPsmUpperShift) |
                          integ::kPsmWeaponKnown | integ::kPsmWeaponDrawn;
    // --ahead recorded: the body turn of the coming tick is the next feed's yaw minus this one (what the game applied after the feed);
    // without it the host derives it from its own body yaw command, which an open-loop replay never issues (0).
    if (aheadRecorded && !closedYaw)
        for (size_t i = 0; i + 1 < inputs.size(); ++i)
            inputs[i].yawAheadDeg = std::remainder(rows[i + 1].yawDeg - rows[i].yawDeg, 360.0f);
    motionhost::MotionHooks hooks{&WStep, &WApply, &motiondriver::OnArmed, &motiondriver::OnDisarmed, &CaptureTail,
                                  &motiondriver::OwnsTraversal};
    hooks.published = &motiondriver::RecordPublishedPose;
    g_baseDb = Wide(argv[2]);
    {
        auto woman = womanPaths, manPaths = DataPaths(data, "man");
        if (leanPack > 0)
        {
            woman.lean = data + "\\utpp_lean_woman.bin";
            manPaths.lean = data + "\\utpp_lean_man.bin";
        }
        motiondriver::SetPathsOverride(0, woman);
        motiondriver::SetPathsOverride(1, manPaths);
    }
    motiondriver::SetRigBody(man ? 1 : 0);
    motiondriver::SetOverlayInputs(0, 0, false, false);
    motionhost::SetMotionHooks(&hooks);
    if (!ResetBase(rig))
        return 4;
    int applied = 0, unknown = 0;
    if (!settingsLog.empty())
    {
        ApplyLogBaseline();
        ApplyLoggedSettings(settingsLog, applied, unknown);
        if (const float cm = g_loggedHeightCm[man ? 1 : 0]; cm != 0.0f)
            std::printf("NOTE: the session was recorded with a body %+.1f cm against the game's height; the replay keeps the game's height and stride\n", cm);
    }
    if (capsuleStats && !settingsLog.empty())
        capsuleStatReplay.ReadLog(settingsLog);
    if (neutralAim >= 0)
        motiondriver::SetNeutralAimOffset(neutralAim != 0);
    if (aimWorldSmoothHz >= 0.0f)
        motiondriver::SetAimWorldSmoothing(true, aimWorldSmoothHz); // 0 Hz = on without smoothing, as the script sends it
    if (shooterMode >= 0)
        motiondriver::SetShooterMode(shooterMode != 0);
    if (strideWarp >= 0)
        motiondriver::SetStrideWarp(strideWarp != 0);
    if (overlayInertialSwitch >= 0)
        motiondriver::SetOverlayInertialSwitch(overlayInertialSwitch != 0);
    if (stickSpeed >= 0)
        motiondriver::SetStickSpeedMode(stickSpeed);
    if (firmFeet >= 0)
        motionhost::SetFirmFeet(firmFeet != 0);
    if (fastTurnExit >= 0)
        motionhost::SetFastTurnExit(fastTurnExit != 0);
    if (steadyAir >= 0)
        motiondriver::SetSteadyAirPicks(steadyAir != 0);
    if (footLock >= 0)
        motionhost::SetFootLock(footLock != 0);
    if (footYawLock >= 0)
        motionhost::SetFootYawLock(footYawLock != 0);
    if (upright >= 0)
        motiondriver::SetUprightPosture(upright != 0);
    if (kneeOverFoot >= 0)
        motionhost::SetKneeOverFoot(kneeOverFoot != 0);
    if (kneeGuard >= 0)
        motionhost::SetKneeGuard(kneeGuard != 0);
    if ((kneeAfterDeg >= 0.0f || kneeRateDeg >= 0.0f) && !motionhost::SetKneeGuardParams(kneeAfterDeg, kneeRateDeg))
        return 2;
    if (turnFootPin >= 0)
        motionhost::SetTurnFootPin(turnFootPin != 0);
    if ((footYawTwist >= 0.0f || footYawCorr >= 0.0f || footYawUnplant >= 0.0f) &&
        !motionhost::SetFootYawLockParams(footYawTwist, footYawCorr, footYawUnplant >= 0.0f ? footYawUnplant * 0.017453293f : -1.0f))
        return 2;
    if (firmLimit >= 0.0f || firmHandBack >= 0.0f || firmKnee >= 0.0f || firmRelease >= 0.0f || firmLatch >= 0.0f || firmTurnKnee >= 0.0f ||
        firmStrafeLatch >= 0.0f || firmStrafeLimit >= 0.0f)
    {
        // a value not passed keeps the build default (negative)
        if (!motionhost::SetFirmFeetParams(firmLimit, firmHandBack, firmKnee, firmRelease, firmLatch, firmTurnKnee, firmStrafeLatch,
                                           firmStrafeLimit))
            return 2;
    }
    if (turnRate >= 0)
        motionhost::SetTurnRate(turnRate != 0);
    if (turnRateMax >= 0.0f && !motionhost::SetTurnRateParams(0.9f, turnRateMax))
    {
        std::fprintf(stderr, "--turn-rate-max %g rejected\n", static_cast<double>(turnRateMax));
        return 2;
    }
    int32_t lastAimCameraPose = -1, lastAimCameraState = -1;
    if (aimCameraPose >= 0)
        motiondriver::SetAimGameUpper(false); // the script setting mm.aimGameUpper (default false, the DLL default too)
    if (aimGameUpper >= 0)
        motiondriver::SetAimGameUpper(aimGameUpper != 0);
    if (swivelPole >= 0 && !motionhost::SetStancePoleMode(swivelPole))
        return 2;
    if (leanScaleBody >= 0.0f && !motiondriver::SetLeanParams(leanScaleBody, leanScaleHead))
    {
        std::fprintf(stderr, "--lean-scale rejected by the driver\n");
        return 2;
    }
    if (leanCoverage >= 0 && !motiondriver::SetLeanCoverage(leanCoverage))
    {
        std::fprintf(stderr, "--lean-coverage %d rejected by the driver\n", leanCoverage);
        return 2;
    }
    if ((idleBreaks >= 0 && !motiondriver::SetIdleBreaks(idleBreaks)) ||
        (idleBreaksWeapon >= 0 && !motiondriver::SetIdleBreaksWeapon(idleBreaksWeapon)))
    {
        std::fprintf(stderr, "--idle-breaks %d / --idle-breaks-weapon %d rejected by the driver\n", idleBreaks, idleBreaksWeapon);
        return 2;
    }
    if (idleBreakSeed >= 0)
        motiondriver::SetIdleBreakSeed(static_cast<uint64_t>(idleBreakSeed));
    else if (uint64_t logSeed = 0; !settingsLog.empty() && FirstLoggedIdleBreakSeed(settingsLog, logSeed))
    {
        motiondriver::SetIdleBreakSeed(logSeed);
        std::printf("idle breaks: seed %llu from the settings log\n", static_cast<unsigned long long>(logSeed));
    }
    motiondriver::SetEnabled(true);
    motiondriver::SetLivePoseHistory(liveHistory);
    if (turnFootPhase >= 0)
        motiondriver::SetTurnFootPhase(turnFootPhase != 0);
    if (stopFootPhase >= 0)
        motiondriver::SetStopFootPhase(stopFootPhase != 0);
    motiondriver::TestSetMapOverrides(capsuleQuery, velocityPredicates, tipDeg);
    if (stepDownReach >= 0)
    {
        // the mm.stepDownReach setting: chooser mapping and runtime air state together, as the native switches them
        motiondriver::SetStepDownReach(stepDownReach != 0);
        motiondriver::TestSetMapStepDownReach(stepDownReach);
        motionhost::SetAirStepDownReach(stepDownReach != 0);
    }
    motiondriver::TestSetMapCapsuleRate(capsuleRate, capsuleRateScope);
    motiondriver::TestSetMapCapsuleRateGuards(capsuleRateGuards, capsuleRateBlendS);
    motiondriver::TestSetMapSpeedConverter(speedConverter, speedConverterFriction, speedConverterMaxTurnDeg);
    if (capsuleForecast >= 0)
        motiondriver::SetCapsuleForecast(capsuleForecast != 0);
    if (aimRotation >= 0)
        motiondriver::SetAimRotation(aimRotation != 0);
    if (aimRootAccumulate >= 0)
        motiondriver::SetAimRootAccumulate(aimRootAccumulate != 0);
    if (std::isfinite(aimPivotDeg) || std::isfinite(aimPivotGateS))
        motiondriver::TestSetMapAimPivot(aimPivotDeg, aimPivotGateS);
    if (std::isfinite(aimPivotRegateDeg))
        motiondriver::TestSetMapAimPivotRegate(aimPivotRegateDeg);
    if (strafePivotTailS >= 0.0f)
        motiondriver::TestSetStrafePivotTail(strafePivotTailS);
    if (strafePivotEntry >= 0)
        motiondriver::TestSetStrafePivotEntry(strafePivotEntry);
    if (strafePivotBlendS >= 0.0f)
        motiondriver::TestSetStrafePivotBlend(strafePivotBlendS);
    if (aimTipSettleS >= 0.0f)
        motiondriver::TestSetAimTipSettle(aimTipSettleS, aimTipSettleContact);
    FILE* forecastOut = nullptr;
    FILE* selOut = nullptr;
    if (selDump && out != "-")
    {
        selOut = std::fopen((out + ".sel.txt").c_str(), "w");
        if (!selOut)
            return 7;
        std::fprintf(selOut, "# t clip db pivoting starting turnDeg searched jumped turnHold interrupt cost contCost speed gait state\n");
    }
    FILE* aimOut = nullptr;
    if (aimDump && out != "-")
    {
        aimOut = std::fopen((out + ".aim.txt").c_str(), "w");
        if (!aimOut)
            return 7;
        std::fprintf(aimOut, "# t aimFacing movingGround visualYawDeg cameraYawDeg measured active excluded yawErrDeg pitchErrDeg\n");
    }
    if (forecastDump && out != "-")
    {
        forecastOut = std::fopen((out + ".forecast.txt").c_str(), "w");
        if (!forecastOut)
            return 7;
        std::fprintf(forecastOut, "# t valid posX posY posZ d35X d35Y d35Z d70X d70Y d70Z accel\n");
    }
    motionhost::TestSetPelvisPlacement(pelvis);
    if (bodyHeight >= 0)
        motionhost::SetBodyHeightSmooth(bodyHeight != 0);
    // body height stage (the game's animation-thread step, here once per feed on the published pose): tracker + counters
    mm::bodyheight::Filter bodyHeightFilter;
    uint32_t bodyHeightSerial = ~0u;
    uint64_t bodyHeightRows = 0, bodyHeightApplied = 0, bodyHeightAllowed = 0;
    double bodyHeightAbsMax = 0.0;
    std::vector<double> bodyHeightAbs;
    if (groundFeet >= 0)
        motionhost::SetGroundFeet(groundFeet != 0);
    if (stairSteps >= 0)
        mm::stairsteps::rt::SetEnabled(stairSteps != 0);
    if (stairMinScale > 0.0f)
        mm::stairsteps::rt::g_tracker.SetMinScale(stairMinScale);
    // --terrain: anchor at the first written feed, the drawn capsule height per feed (the ground under the capsule; a jump of the
    // ground is taken over about 0.4 s: the gap decays with tau 0.1 s, a slope is followed at once)
    std::vector<float> drawnZ;
    std::vector<double> drawnGap; // the jump smoothing part of drawnZ (kept when the stair slowdown shifts a position)
    if (terrain.kind != Terrain::None)
    {
        size_t a = 0;
        while (a + 1 < rows.size() && rows[a].t < from)
            ++a;
        size_t b = a;
        for (size_t k = a; k < rows.size() && rows[k].t <= to; ++k)
            b = k;
        if (!inputs[a].haveExtra)
        {
            std::fprintf(stderr, "--terrain needs a feed dump with capsule positions\n");
            return 2;
        }
        terrain.ax = inputs[a].capsulePos[0], terrain.ay = inputs[a].capsulePos[1], terrain.az = inputs[a].capsulePos[2];
        const double yaw = double(rows[a].yawDeg) * 3.14159265358979 / 180.0;
        double dx = inputs[b].capsulePos[0] - terrain.ax, dy = inputs[b].capsulePos[1] - terrain.ay;
        const double d = std::hypot(dx, dy);
        if (terrainSide)
            dx = std::cos(yaw), dy = std::sin(yaw); // right of the facing (-sin, cos)
        else if (d < 0.5)
            dx = -std::sin(yaw), dy = std::cos(yaw); // standing: along the facing
        else
            dx /= d, dy /= d;
        terrain.ux = dx, terrain.uy = dy;
        drawnZ.resize(inputs.size());
        // the capsule base follows the ground continuously (the sphere rolls over step noses); only a snap (more than 3 cm in one feed)
        // is smoothed out on the drawn height (0.1 s)
        double gPrev = 0.0, gap = 0.0;
        for (size_t k = 0; k < inputs.size(); ++k)
        {
            const double g = terrain.CapsuleBase(inputs[k].capsulePos[0], inputs[k].capsulePos[1], 0.3);
            if (k)
            {
                gap *= std::exp(-double(rows[k].dt) / 0.1);
                if (std::fabs(g - gPrev) > 0.03)
                    gap = std::clamp(gap - (g - gPrev), -0.3, 0.3);
            }
            gPrev = g;
            drawnZ[k] = float(g + gap);
            drawnGap.push_back(gap);
        }
        std::printf("TERRAIN kind=%d anchor=%.3f,%.3f,%.3f dir=%.3f,%.3f rise=%.3f run=%.3f slopeDeg=%.1f offset=%.3f\n", int(terrain.kind),
                    terrain.ax, terrain.ay, terrain.az, terrain.ux, terrain.uy, terrain.rise, terrain.run, terrain.slopeDeg, terrain.offset);
    }
    const auto capZAt = [&](size_t aRow) {
        return drawnZ.empty() ? (inputs[aRow].haveExtra ? inputs[aRow].capsulePos[2] : std::nanf("")) : drawnZ[aRow];
    };
    // ground feet summary: planted ball error against the ground (cm: shown ball height above the ground minus the animation's own
    // ball height above its floor; < 0 = into the ground), applied lift and pelvis (cm)
    std::vector<double> gfSoleErr, gfLift, gfPelvis;
    double gfSoleMin = 0.0;
    uint64_t gfRows = 0, gfApplied = 0, gfTraced = 0, gfHits = 0;
    // stage counters are global: the GROUNDFEET line reports them over the scene window (first row in it to the first row past it)
    bool gfWin = false;
    uint64_t gfKnee0 = 0, gfClamp0 = 0, gfIdentity0 = 0, gfNoSamples0 = 0, gfSudden0 = 0, gfRejected0 = 0, gfStairSwings0 = 0, gfStairLands0 = 0, gfLandClamps0 = 0;
    bool gfWinEnd = false; // the counters at the first row past the window
    uint64_t gfEnd[9] = {};
    float gfLandClampMaxEnd = 0.0f;
    const auto gfNow = [&](int k) {
        namespace gf = mm::groundfeet::rt;
        const std::atomic<uint64_t>* c[9] = {&gf::g_kneeLimits, &gf::g_clamps, &gf::g_identity, &gf::g_noSamples, &gf::g_sudden,
                                             &gf::g_rejected, &gf::g_stairSwings, &gf::g_stairLands, &gf::g_landClamps};
        return gfWinEnd ? gfEnd[k] : c[k]->load();
    };
    FILE* groundOut = nullptr;
    if (terrain.kind != Terrain::None && out != "-")
    {
        groundOut = std::fopen((out + ".ground.txt").c_str(), "w");
        if (!groundOut)
            return 7;
        std::fprintf(groundOut, "# terrain kind=%d anchor=%.4f %.4f %.4f dir=%.5f %.5f rise=%.4f run=%.4f slopeDeg=%.3f offset=%.4f\n",
                     int(terrain.kind), terrain.ax, terrain.ay, terrain.az, terrain.ux, terrain.uy, terrain.rise, terrain.run,
                     terrain.slopeDeg, terrain.offset);
        std::fprintf(groundOut, "# t drawnCapZ applied liftL liftR pelvis soleErrL soleErrR plantedL plantedR planWL planWR planLiftL planLiftR\n");
    }
    FILE* stairsOut = nullptr; // --stair-steps with --terrain: per written feed tread, weight, cadence, treads per step
    uint64_t stairRows = 0, stairOnRows = 0;
    double stairCadenceSum = 0.0, stairCadenceMax = 1.0;
    uint64_t stairTreadsHist[8] = {};
    uint64_t stairLandN = 0; // landings with a phase error and the sum of |error| (m)
    double stairLandAbs = 0.0;
    if (terrain.kind != Terrain::None && out != "-" && mm::stairsteps::rt::Enabled())
    {
        stairsOut = std::fopen((out + ".stairs.txt").c_str(), "w");
        if (!stairsOut)
            return 7;
        std::fprintf(stairsOut, "# t tread weight cadence treads landErr (m, nan = no landing) fail (Estimate::fail of the last fit) speedMul\n");
    }
    // --qpc-feed: feed time t -> QueryPerformanceCounter ticks (offset by 1 s so the first stamp is not 0, which the host reads as unset)
    LARGE_INTEGER qpcHz{};
    QueryPerformanceFrequency(&qpcHz);
    const auto feedTicks = [&](size_t aRow) {
        return int64_t((double(rows[aRow].t) - double(rows.front().t) + 1.0) * double(qpcHz.QuadPart));
    };
    if (qpcFeed)
        motionhost::TestSetQpcTicks(feedTicks(0));
    if (motionLog && out != "-")
    {
        g_motionLog = std::fopen((out + ".motion.log").c_str(), "w");
        if (!g_motionLog)
            return 7;
        g_motionLogT = rows.front().t;
        motiondriver::SetLogger(&MotionLogLine);
        motiondriver::SetTrace(true);
    }
    motiondriver::Step(inputs.front(), 1, inputs.front().dt);
    motiondriver::WaitLoader();
    const uint32_t nb = db->NumBones();
    const bool files = out != "-";
    std::ofstream bin;
    if (files)
        bin.open(out + ".bin", std::ios::binary);
    std::vector<float> rec(kMetaFloats + size_t(nb) * 14);
    // summary accumulators (see the header)
    std::vector<double> feedUs, corrCm;
    double ikCorrMax = 0, procSum = 0, capSum = 0, turnProc = 0, turnYaw = 0, turnTime = 0, procTurnsSum = 0;
    int lastPickClip = -2, lastShownClip = -2;
    uint32_t clipChanges = 0, shownClipChanges = 0, turns = 0;
    feedUs.reserve(inputs.size());
    // stop / start picks: first-frame foot offset (cm, Root space, the picked clip frame vs the shown feet of the previous feed) and the
    // planted toe drift in the world during the first 0.3 s after the pick (cm, max over both feet while the tail contact >= 0.5)
    const auto boneIndex = [&](const char* aName) {
        for (uint32_t b = 0; b < nb; ++b)
            if (db->BoneName(b) == aName)
                return int32_t(b);
        return int32_t(-1);
    };
    const int32_t footBones[2] = {boneIndex("LeftFoot"), boneIndex("RightFoot")};
    const int32_t toeBones[2] = {boneIndex("LeftToeBase"), boneIndex("RightToeBase")};
    std::vector<double> pickOffsets[2], drifts[2], plantedOffsets[2], plantedOffsetsDrv[2], plantedOffsetsHip[2];
    math::Vec3 driverFeet[2], driverHips;
    const int32_t hipsBone = boneIndex("Hips");
    bool haveDriverFeet = false;
    // steering probe: yaw the steering nodes applied to the head layer per feed (deg) against the procedural yaw readout (deg)
    const auto& steerProbe = mm::motionstack::g_testSteeringProbe;
    double steerPrevAbs = 0, steerSum = 0, procSumAll = 0, sxy = 0, sxx = 0, syy = 0, sx = 0, sy = 0, steerTurnSum = 0, steerTurn = 0, lastSteerDeg = 0;
    uint64_t steerFeeds = 0;
    std::vector<float> recordedYaw;
    for (const auto& row : rows)
        recordedYaw.push_back(row.yawDeg);
    float closedYawDeg = recordedYaw.empty() ? 0.0f : recordedYaw.front();
    float prevContact[2] = {0.0f, 0.0f};
    math::Vec3 shownFeet[2];
    bool haveShownFeet = false, driftAnchor[2] = {false, false};
    double driftLeft = 0, driftMax = 0, driftAt[2][2] = {};
    int driftCls = 0;
    auto closeTurn = [&] {
        if (turnTime >= 0.1 && turnYaw >= 20.0)
        {
            ++turns;
            procTurnsSum += turnProc;
        }
        turnProc = turnYaw = turnTime = 0;
    };
    std::map<int, std::string> clipsSeen;
    size_t written = 0, missing = 0;
    // stair slowdown emulation (--terrain with --stair-steps): the recorded positions, the lag behind them (m, world x / y) and the
    // multiplier in effect
    const bool speedEmu = terrain.kind != Terrain::None && mm::stairsteps::rt::Enabled();
    std::vector<std::array<float, 2>> recPos;
    if (speedEmu)
        for (const auto& in : inputs)
            recPos.push_back({in.capsulePos[0], in.capsulePos[1]});
    double lagX = 0.0, lagY = 0.0, speedMul = 1.0, speedMulSum = 0.0, lagMax = 0.0;
    uint64_t speedRows = 0, speedSlowRows = 0;
    const auto shiftRow = [&](size_t k, double aLagX, double aLagY) {
        inputs[k].capsulePos[0] = float(recPos[k][0] - aLagX);
        inputs[k].capsulePos[1] = float(recPos[k][1] - aLagY);
        rows[k].cap[0] = inputs[k].capsulePos[0];
        rows[k].cap[1] = inputs[k].capsulePos[1];
        drawnZ[k] = float(terrain.CapsuleBase(inputs[k].capsulePos[0], inputs[k].capsulePos[1], 0.3) + drawnGap[k]);
    };
    for (size_t i = 0; i < inputs.size(); ++i)
    {
        if (closedYaw)
            inputs[i].playerYawDeg = rows[i].yawDeg = closedYawDeg;
        if (speedEmu)
        {
            // the multiplier the script applied after the previous feed (MaxSpeed): this feed's velocity is scaled by it and V covers
            // that share of the recorded step; the next feed's capsule (it draws this pose) is shifted by the same lag ahead of time
            double want = 1.0;
            if (stairSpeed > 0.0f)
            {
                const bool fitted = mm::stairsteps::rt::g_treads.load() > 0 && mm::stairsteps::rt::g_weight.load() > 0.0f;
                const double target = fitted ? std::clamp(double(stairSpeed), 0.1, 1.0) : 1.0;
                want = speedMul + (target - speedMul) * (1.0 - std::exp(-double(rows[i].dt) / 0.2));
                if (target == 1.0 && std::fabs(want - 1.0) < 1.0e-3)
                    want = 1.0;
            }
            else
                want = double(mm::stairsteps::rt::SpeedMul());
            speedMul = want;
            if (i > 0)
            {
                lagX += (1.0 - speedMul) * (double(recPos[i][0]) - double(recPos[i - 1][0]));
                lagY += (1.0 - speedMul) * (double(recPos[i][1]) - double(recPos[i - 1][1]));
            }
            if (lagX != 0.0 || lagY != 0.0)
            {
                shiftRow(i, lagX, lagY);
                if (i + 1 < inputs.size())
                    shiftRow(i + 1, lagX + (1.0 - speedMul) * (double(recPos[i + 1][0]) - double(recPos[i][0])),
                             lagY + (1.0 - speedMul) * (double(recPos[i + 1][1]) - double(recPos[i][1])));
            }
            inputs[i].velWorld[0] *= float(speedMul);
            inputs[i].velWorld[1] *= float(speedMul);
            if (rows[i].t >= from && rows[i].t <= to)
            {
                ++speedRows;
                speedSlowRows += speedMul < 0.999 ? 1 : 0;
                speedMulSum += speedMul;
                lagMax = std::max(lagMax, std::hypot(lagX, lagY));
            }
        }
        g_log = {};
        g_tailValid = false;
        if (qpcFeed)
            motionhost::TestSetQpcTicks(feedTicks(i));
        if (airFeed)
        {
            motiondriver::FeedAirFromInput(inputs[i]);
            ++airFeeds;
            airFeedRows += inputs[i].haveAir ? 1 : 0;
        }
        if (aimCameraPose >= 0)
        {
            // the camera / aim target the script feeds every frame: a level point 60 m along the recorded camera yaw (actor axes)
            const bool drawn = (inputs[i].psmBlock & integ::kPsmWeaponDrawn) != 0;
            const bool aim = integ::PsmUpperBodyOf(inputs[i].psmBlock) == integ::kPsmUpperBodyAim;
            const bool alt = drawn && aimCameraAlt >= 0 && (aimCameraDrawnFeeds / 90) % 2 == 1;
            aimCameraDrawnFeeds += drawn ? 1 : 0;
            const int32_t pose = drawn ? (alt ? aimCameraAlt : aimCameraPose) : 0, state = aim ? 2 : (drawn ? 1 : 0);
            if (pose != lastAimCameraPose || state != lastAimCameraState)
            {
                motiondriver::SetOverlayInputs(pose, state, false, false);
                lastAimCameraPose = pose;
                lastAimCameraState = state;
            }
            const float rel = std::remainder(inputs[i].cameraYawDeg - inputs[i].playerYawDeg, 360.0f) * 0.017453292519943f;
            const float point[3] = {-std::sin(rel) * 60.0f, std::cos(rel) * 60.0f, 1.4f};
            const bool finite = std::isfinite(point[0]) && std::isfinite(point[1]);
            motiondriver::SetCameraTarget(true, finite, point);
            motiondriver::SetAimTarget(aim, aim && finite, point);
            ++aimCameraFeeds;
            aimCameraAimFeeds += aim ? 1 : 0;
        }
        if (terrain.kind != Terrain::None && mm::groundfeet::rt::Enabled() && mm::groundfeet::rt::g_probe.valid &&
            mm::groundfeet::rt::GateOpen())
        {
            // the script's traces of this frame (scripts/utpp.reds UTPPFeedGroundFromLocomotion, right before the feed): one per foot
            // under the point the DLL hands out (the previous published pose), 0.6 m above to 0.6 m below the capsule height
            namespace gf = mm::groundfeet::rt;
            const float yaw = rows[i].yawDeg * 0.0174532925f;
            const float cx = inputs[i].capsulePos[0], cy = inputs[i].capsulePos[1], cz = capZAt(i);
            bool hit[2] = {false, false}, heelHit[2] = {false, false};
            float pos[2][3] = {}, nrm[2][3] = {{0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, 1.0f}}, heelPos[2][3] = {};
            for (int s = 0; s < 2; ++s)
            {
                float px = 0.0f, py = 0.0f;
                if (!gf::ProbePoint(s, cx, cy, yaw, px, py))
                    continue;
                float hx = 0.0f, hy = 0.0f;
                if (gf::HeelPoint(s, hx, hy))
                {
                    const double gh = terrain.Ground(hx, hy);
                    if (std::fabs(gh - double(cz)) <= 0.6)
                    {
                        heelHit[s] = true;
                        heelPos[s][0] = hx, heelPos[s][1] = hy, heelPos[s][2] = float(gh);
                    }
                }
                const double g = terrain.Ground(px, py);
                if (std::fabs(g - double(cz)) > 0.6)
                    continue;
                hit[s] = true;
                pos[s][0] = px, pos[s][1] = py, pos[s][2] = float(g);
                terrain.Normal(px, py, nrm[s]);
            }
            gf::SetHeelSamples(heelHit, heelPos);
            gf::PublishSamples(hit, pos, nrm, cx, cy, cz, yaw, feedTicks(i));
            ++gfTraced;
            gfHits += uint64_t(hit[0]) + uint64_t(hit[1]);
        }
        g_motionLogT = rows[i].t;
        if (!shootWindows.empty())
        {
            const bool now = std::any_of(shootWindows.begin(), shootWindows.end(),
                                         [&](const auto& w) { return rows[i].t >= w.first && rows[i].t < w.second; });
            if (now != shooting)
                motiondriver::SetWeaponAction(now ? 8 : 0);
            shooting = now;
        }
        if (std::isfinite(budgetTripAt))
        {
            const bool slow = rows[i].t >= budgetTripAt && budgetSlowFeeds > 0;
            budgetSlowFeeds -= slow ? 1 : 0;
            motiondriver::TestSetFeedTimesUs(slow ? 800.0f : 100.0f, slow ? 800.0f : 100.0f);
        }
        if (i > 0 && integ::PsmDetailOf(inputs[i - 1].psmBlock) == 9 && integ::PsmDetailOf(inputs[i].psmBlock) != 9)
        {
            const std::string* seq = nullptr;
            for (const auto& h : travHandback)
                if (rows[i].t >= h.first && rows[i].t < h.first + 2.0)
                    seq = &h.second;
            if (seq && *seq != "-")
            {
                motiondriver::TestForceTravHandback(seq->c_str());
                ++travHandbacksForced;
                std::printf("TRAVBACK t=%.3f %s\n", rows[i].t, seq->c_str());
            }
        }
        const auto feed0 = std::chrono::steady_clock::now();
        motionhost::Feed(inputs[i]);
        feedUs.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - feed0).count());
        if (capsuleStats)
            capsuleStatReplay.AfterFeed(rows[i].loco, i + 1 < rows.size() ? double(rows[i + 1].t) : 1e30);
        if (aimJogQuery)
        {
            // the script's query right after the feed: the next feed's mapping sees the answer (Main.cpp Native_MMAimJogTarget)
            const float jog = motionhost::AimJogTarget(rows[i].mvx, rows[i].mvy);
            motiondriver::SetAimJogOff(!(jog > 0.0f));
            ++aimJogQueries;
            aimJogOnFeeds += jog > 0.0f ? 1 : 0;
        }
        const bool published = ReadPublished();
        if (closedYaw && i + 1 < inputs.size())
        {
            const float base = std::remainder(closedYawDeg + std::remainder(recordedYaw[i + 1] - recordedYaw[i], 360.0f), 360.0f);
            closedYawDeg = motionhost::BodyYawCommand(closedYawDeg, base);
        }
        const size_t zi = drawZNext ? std::min(i + 1, inputs.size() - 1) : i; // the feed whose capsule draws this pose
        // ground feet sole error: the animation's own ball heights above its floor (published pose, before the stages)
        math::Vec3 toePre[2];
        const bool haveToePre = terrain.kind != Terrain::None && published && g_read.numBones == nb &&
                                FeetAt(*db, toeBones, 0, [&](uint32_t b, math::Vec3& p, math::Quat& q) {
                                    const float* v = g_read.pose + size_t(b) * 7;
                                    p = math::Vec3{v[0], v[1], v[2]};
                                    q = math::Quat{v[3], v[4], v[5], v[6]};
                                    return true;
                                }, toePre);
        // the animation-thread stages in the game's order (FkHook ApplyBodyHeight): the body height offset, then the ground feet solve
        // with it; an unapplied ground plan leaves the body height offset alone
        float bodyOff = 0.0f;
        const bool bodyOn = mm::bodyheight::rt::Enabled();
        if (bodyOn)
        {
            const uint32_t gate = mm::bodyheight::rt::g_gate.load(std::memory_order_acquire);
            if ((gate >> 8) != bodyHeightSerial)
            {
                bodyHeightSerial = gate >> 8;
                bodyHeightFilter.Reset();
            }
            const float z = capZAt(zi);
            const bool haveZ = inputs[zi].haveExtra && std::isfinite(z);
            if (haveZ)
                bodyOff = bodyHeightFilter.Step(bodyHeightRows ? rows[i].dt : 0.0f, z, (gate & 1u) != 0, (gate & 2u) != 0);
            else
                bodyHeightFilter.Reset();
            ++bodyHeightRows;
            bodyHeightAllowed += (gate & 1u) != 0 ? 1 : 0;
        }
        // knee guard, animation-thread part (FkHook ApplyBodyHeight): the knee rotation the body height / ground feet stages add
        mm::kneeguard::LegKnee kneeBefore[2];
        mm::bodyheight::LegRig kneeRig;
        const bool kneeStage = published && mm::kneeguard::Enabled() && (bodyOn || mm::groundfeet::rt::Enabled()) &&
                               mm::bodyheight::rt::g_rig.Read(kneeRig) && kneeRig.Valid() && kneeRig.numBones == g_read.numBones;
        if (kneeStage)
            mm::kneeguard::Measure(kneeRig, g_read.pose, kneeBefore);
        bool groundApplied = false;
        if (published && mm::groundfeet::rt::Enabled())
        {
            const float drawn[3] = {inputs[zi].capsulePos[0], inputs[zi].capsulePos[1], capZAt(zi)};
            const bool haveZ = inputs[zi].haveExtra && std::isfinite(drawn[2]);
            groundApplied = mm::groundfeet::rt::StepAndApply(g_read, feedTicks(i), qpcHz.QuadPart, haveZ, haveZ, drawn, bodyOff);
        }
        if (bodyOn && published && (groundApplied || mm::bodyheight::rt::ApplyToSnapshot(g_read, bodyOff)))
        {
            ++bodyHeightApplied;
            bodyHeightAbs.push_back(std::fabs(double(bodyOff)) * 100.0);
            bodyHeightAbsMax = std::max(bodyHeightAbsMax, std::fabs(double(bodyOff)) * 100.0);
        }
        if (kneeStage)
            mm::kneeguard::ClampStage(kneeRig, kneeBefore, g_read.pose, mm::kneeguard::g_stageMax.load());
        if (terrain.kind != Terrain::None && gfWin && !gfWinEnd && rows[i].t > to)
        {
            for (int k = 0; k < 9; ++k)
                gfEnd[k] = gfNow(k);
            gfLandClampMaxEnd = mm::groundfeet::rt::g_landClampMax.load();
            gfWinEnd = true;
        }
        if (terrain.kind != Terrain::None && rows[i].t >= from && rows[i].t <= to)
        {
            namespace gf = mm::groundfeet::rt;
            if (!gfWin)
            {
                gfWin = true;
                gfKnee0 = gf::g_kneeLimits.load();
                gfClamp0 = gf::g_clamps.load();
                gfIdentity0 = gf::g_identity.load();
                gfNoSamples0 = gf::g_noSamples.load();
                gfSudden0 = gf::g_sudden.load();
                gfRejected0 = gf::g_rejected.load();
                gfStairSwings0 = gf::g_stairSwings.load();
                gfStairLands0 = gf::g_stairLands.load();
                gfLandClamps0 = gf::g_landClamps.load();
                gf::g_landClampMax.store(0.0f);
            }
            math::Vec3 toePost[2];
            const bool okPost = haveToePre && FeetAt(*db, toeBones, 0, [&](uint32_t b, math::Vec3& p, math::Quat& q) {
                const float* v = g_read.pose + size_t(b) * 7;
                p = math::Vec3{v[0], v[1], v[2]};
                q = math::Quat{v[3], v[4], v[5], v[6]};
                return true;
            }, toePost);
            const double yw = double(rows[zi].yawDeg) * 3.14159265358979 / 180.0;
            double err[2] = {std::nan(""), std::nan("")};
            bool planted[2] = {false, false};
            for (int s = 0; s < 2 && okPost; ++s)
            {
                planted[s] = g_tailValid && g_tail.contact[s] >= 0.5f;
                const double wx = std::cos(yw) * toePost[s].x - std::sin(yw) * toePost[s].y + inputs[zi].capsulePos[0];
                const double wy = std::sin(yw) * toePost[s].x + std::cos(yw) * toePost[s].y + inputs[zi].capsulePos[1];
                const double wz = double(capZAt(zi)) + toePost[s].z;
                err[s] = (wz - terrain.Ground(wx, wy) - toePre[s].z) * 100.0;
                if (planted[s])
                {
                    gfSoleErr.push_back(std::fabs(err[s]));
                    gfSoleMin = std::min(gfSoleMin, err[s]);
                }
            }
            gfRows += okPost ? 1 : 0;
            float lift[2] = {0.0f, 0.0f}, pelvisOff = 0.0f;
            if (groundApplied)
            {
                ++gfApplied;
                for (int s = 0; s < 2; ++s)
                {
                    lift[s] = gf::g_lift[s].load();
                    gfLift.push_back(std::fabs(double(lift[s])) * 100.0);
                }
                pelvisOff = gf::g_pelvis.load();
                gfPelvis.push_back(std::fabs(double(pelvisOff)) * 100.0);
            }
            if (stairsOut)
            {
                namespace ss = mm::stairsteps::rt;
                const float cad = ss::g_cadence.load(), wgt = ss::g_weight.load();
                const int32_t tr = ss::g_treads.load();
                const float landErr = ss::g_landErr.load();
                std::fprintf(stairsOut, "%.6f %.4f %.3f %.4f %d %.4f %d %.4f\n", double(rows[i].t), double(ss::g_tread.load()), double(wgt), double(cad), tr,
                             double(landErr), ss::g_tracker.LastFail(), speedMul);
                if (std::isfinite(landErr))
                {
                    ++stairLandN;
                    stairLandAbs += std::fabs(double(landErr));
                }
                ++stairRows;
                if (cad != 1.0f)
                {
                    ++stairOnRows;
                    stairCadenceSum += cad;
                    stairCadenceMax = std::max(stairCadenceMax, double(cad));
                    ++stairTreadsHist[std::clamp(tr, 0, 7)];
                }
            }
            if (groundOut)
            {
                // the plan of this frame's stage update: the planned swing over a stair flight (weight, ground height at the ball)
                mm::groundfeet::Plan gp;
                if (!gf::g_plan.Read(gp))
                    gp = mm::groundfeet::Plan{};
                std::fprintf(groundOut, "%.6f %.5f %d %.5f %.5f %.5f %.3f %.3f %d %d %.3f %.3f %.5f %.5f\n", double(rows[i].t),
                             double(capZAt(zi)), groundApplied ? 1 : 0, double(lift[0]), double(lift[1]), double(pelvisOff), err[0], err[1],
                             planted[0] ? 1 : 0, planted[1] ? 1 : 0, double(gp.foot[0].planW), double(gp.foot[1].planW),
                             double(gp.foot[0].planLift), double(gp.foot[1].planLift));
            }
        }
        if (forecastOut)
        {
            const auto fp = motiondriver::TestForecastProbe();
            std::fprintf(forecastOut, "%.6f %d %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %.3f\n", double(rows[i].t), fp.valid ? 1 : 0,
                         double(fp.pos[0]), double(fp.pos[1]), double(fp.pos[2]), double(fp.d35[0]), double(fp.d35[1]), double(fp.d35[2]),
                         double(fp.d70[0]), double(fp.d70[1]), double(fp.d70[2]), double(fp.accel));
        }
        if (rows[i].t < from || rows[i].t > to)
            continue;
        {
            constexpr double kRadToDeg = 57.29577951308232;
            const std::string sst = motiondriver::Status(), hst = motionhost::Status();
            const std::string pk = StatusField(sst, "pick=clip:");
            const int pc = pk.empty() ? -1 : std::atoi(pk.c_str());
            if (pc >= 0 && lastPickClip >= 0 && pc != lastPickClip)
            {
                ++clipChanges;
                // a pick into a stop / start clip: first-frame foot offset against the shown feet of the previous feed
                const std::string cname = uint32_t(pc) < db->NumClips() ? std::string(db->ClipName(uint32_t(pc))) : std::string();
                const int cls = StopStartClass(cname);
                if (cls >= 0)
                {
                    if (driftLeft > 0.0) // a new stop / start pick closes the running window
                        drifts[driftCls].push_back(driftMax);
                    const auto at = pk.find('@');
                    const float ct = at == std::string::npos ? 0.f : float(std::atof(pk.c_str() + at + 1));
                    const auto& clip = db->Clip(uint32_t(pc));
                    const float fps = db->Header().fps > 0.0f ? db->Header().fps : 30.0f;
                    const uint32_t k = std::min<uint32_t>(clip.numFrames ? clip.numFrames - 1 : 0, uint32_t(std::max(0.0f, ct * fps + 0.5f)));
                    const auto* cpose = db->Pose(clip.firstFrame + k);
                    math::Vec3 clipFeet[2];
                    const bool okClip = FeetAt(*db, footBones, 2,
                                               [&](uint32_t b, math::Vec3& p, math::Quat& q) {
                                                   p = math::Vec3{cpose[b].px, cpose[b].py, cpose[b].pz};
                                                   q = math::Quat{cpose[b].qx, cpose[b].qy, cpose[b].qz, cpose[b].qw};
                                                   return true;
                                               },
                                               clipFeet);
                    if (okClip && haveShownFeet)
                    {
                        double off = 0;
                        for (int s = 0; s < 2; ++s)
                            off = std::max(off, 100.0 * std::hypot(double(clipFeet[s].x - shownFeet[s].x), double(clipFeet[s].y - shownFeet[s].y)));
                        pickOffsets[cls].push_back(off);
                        // the foot planted in the shown pose (tail contact of the previous feed): does the new clip keep it?
                        double planted = -1.0;
                        for (int s = 0; s < 2; ++s)
                            if (prevContact[s] >= 0.5f)
                                planted = std::max(planted, 100.0 * std::hypot(double(clipFeet[s].x - shownFeet[s].x), double(clipFeet[s].y - shownFeet[s].y)));
                        if (planted >= 0.0)
                            plantedOffsets[cls].push_back(planted);
                        // the same against the driver pose of the previous feed (no foot locker correction in it)
                        double plantedDrv = -1.0, offDrv[2] = {-1.0, -1.0};
                        if (haveDriverFeet)
                            for (int s = 0; s < 2; ++s)
                            {
                                offDrv[s] = 100.0 * std::hypot(double(clipFeet[s].x - driverFeet[s].x), double(clipFeet[s].y - driverFeet[s].y));
                                if (prevContact[s] >= 0.5f)
                                    plantedDrv = std::max(plantedDrv, offDrv[s]);
                            }
                        if (plantedDrv >= 0.0)
                            plantedOffsetsDrv[cls].push_back(plantedDrv);
                        // the same relative to the Hips (horizontal): the runtime pose carries the visual root offset (the body up to the
                        // offset radius behind its Root), the stored clip frame does not; Hips-relative feet compare the two poses alone
                        double plantedHip = -1.0;
                        if (haveDriverFeet && hipsBone >= 0 && db->BoneParent(uint32_t(hipsBone)) < 2)
                        {
                            const float hx = cpose[hipsBone].px, hy = cpose[hipsBone].py;
                            for (int s = 0; s < 2; ++s)
                                if (prevContact[s] >= 0.5f)
                                    plantedHip = std::max(plantedHip, 100.0 * std::hypot(double((clipFeet[s].x - hx) - (driverFeet[s].x - driverHips.x)),
                                                                                        double((clipFeet[s].y - hy) - (driverFeet[s].y - driverHips.y))));
                        }
                        if (plantedHip >= 0.0)
                            plantedOffsetsHip[cls].push_back(plantedHip);
                        if (pickDump)
                            std::printf("PICKDUMP t=%.3f cls=%s clip=%s ct=%.3f contactL=%.2f contactR=%.2f shownOffL=%.2f shownOffR=%.2f "
                                        "drvOffL=%.2f drvOffR=%.2f clipL=%.3f,%.3f clipR=%.3f,%.3f shownL=%.3f,%.3f shownR=%.3f,%.3f "
                                        "drvL=%.3f,%.3f drvR=%.3f,%.3f\n",
                                        double(rows[i].t), cls ? "start" : "stop", cname.c_str(), double(ct), double(prevContact[0]),
                                        double(prevContact[1]),
                                        100.0 * std::hypot(double(clipFeet[0].x - shownFeet[0].x), double(clipFeet[0].y - shownFeet[0].y)),
                                        100.0 * std::hypot(double(clipFeet[1].x - shownFeet[1].x), double(clipFeet[1].y - shownFeet[1].y)),
                                        offDrv[0], offDrv[1], double(clipFeet[0].x), double(clipFeet[0].y), double(clipFeet[1].x),
                                        double(clipFeet[1].y), double(shownFeet[0].x), double(shownFeet[0].y), double(shownFeet[1].x),
                                        double(shownFeet[1].y), double(driverFeet[0].x), double(driverFeet[0].y), double(driverFeet[1].x),
                                        double(driverFeet[1].y));
                    }
                    driftCls = cls;
                    driftLeft = 0.3;
                    driftMax = 0;
                    driftAnchor[0] = driftAnchor[1] = false;
                }
            }
            if (pc >= 0)
                lastPickClip = pc;
            {
                // the clip the evaluator played: an idle break / the idle-break loop over the pick, else the pick
                const auto ibp = motiondriver::TestIdleBreakProbe();
                const int shown = ibp.forced ? ibp.evalClip : pc;
                if (shown >= 0 && lastShownClip >= 0 && shown != lastShownClip)
                    ++shownClipChanges;
                if (shown >= 0)
                    lastShownClip = shown;
            }
            haveDriverFeet = g_tailValid && g_driverPose.size() == size_t(nb) * 7 &&
                             FeetAt(*db, footBones, 2, [&](uint32_t b, math::Vec3& p, math::Quat& q) {
                                 const float* v = g_driverPose.data() + size_t(b) * 7;
                                 p = math::Vec3{v[0], v[1], v[2]};
                                 q = math::Quat{v[3], v[4], v[5], v[6]};
                                 return true;
                             }, driverFeet);
            if (haveDriverFeet && hipsBone >= 0)
                driverHips = math::Vec3{g_driverPose[size_t(hipsBone) * 7], g_driverPose[size_t(hipsBone) * 7 + 1], g_driverPose[size_t(hipsBone) * 7 + 2]};
            prevContact[0] = g_tailValid ? g_tail.contact[0] : 0.0f;
            prevContact[1] = g_tailValid ? g_tail.contact[1] : 0.0f;
            // shown feet of this feed (Root space, for the next pick) and the planted drift window after a stop / start pick
            haveShownFeet = published && g_read.numBones == nb &&
                            FeetAt(*db, footBones, 2, [&](uint32_t b, math::Vec3& p, math::Quat& q) {
                                const float* v = g_read.pose + size_t(b) * 7;
                                p = math::Vec3{v[0], v[1], v[2]};
                                q = math::Quat{v[3], v[4], v[5], v[6]};
                                return true;
                            }, shownFeet);
            if (haveShownFeet) // the published pose carries the visual root offset on the root's children: back to the animation Root space
            {
                const float ox = Num(hst, "offX=") / 100.0f, oy = Num(hst, "offY=") / 100.0f;
                const float oyaw = Num(hst, "offYaw=") * 3.14159265f / 180.0f;
                if (std::isfinite(ox) && std::isfinite(oy) && std::isfinite(oyaw))
                    for (math::Vec3& f : shownFeet)
                    {
                        const float x = f.x - ox, y = f.y - oy, c = std::cos(-oyaw), s = std::sin(-oyaw);
                        f = math::Vec3{c * x - s * y, s * x + c * y, f.z};
                    }
            }
            if (driftLeft > 0.0)
            {
                math::Vec3 toes[2];
                const bool okToes = published && g_read.numBones == nb && g_tailValid &&
                                    FeetAt(*db, toeBones, 0, [&](uint32_t b, math::Vec3& p, math::Quat& q) {
                                        const float* v = g_read.pose + size_t(b) * 7;
                                        p = math::Vec3{v[0], v[1], v[2]};
                                        q = math::Quat{v[3], v[4], v[5], v[6]};
                                        return true;
                                    }, toes);
                // world: the drawn capsule of the next feed (the frame the pose is shown in)
                const Frame& nx = rows[std::min(i + 1, rows.size() - 1)];
                const double yw = double(nx.yawDeg) * 3.14159265358979 / 180.0;
                for (int s = 0; s < 2 && okToes; ++s)
                {
                    const double wx = std::cos(yw) * toes[s].x - std::sin(yw) * toes[s].y + nx.cap[0];
                    const double wy = std::sin(yw) * toes[s].x + std::cos(yw) * toes[s].y + nx.cap[1];
                    if (g_tail.contact[s] < 0.5f)
                    {
                        driftAnchor[s] = false;
                        continue;
                    }
                    if (!driftAnchor[s])
                    {
                        driftAnchor[s] = true;
                        driftAt[s][0] = wx, driftAt[s][1] = wy;
                    }
                    driftMax = std::max(driftMax, 100.0 * std::hypot(wx - driftAt[s][0], wy - driftAt[s][1]));
                }
                driftLeft -= std::max(1e-4, double(rows[i].dt));
                if (driftLeft <= 0.0)
                    drifts[driftCls].push_back(driftMax);
            }
            for (const char* key : {"corrL=", "corrR="})
            {
                const float c = Num(hst, key);
                if (std::isfinite(c) && c > 0.0f)
                {
                    corrCm.push_back(c);
                    ikCorrMax = std::max(ikCorrMax, double(c));
                }
            }
            const motiondriver::RootProbe pr = motiondriver::TestRootProbe();
            double proc = 0;
            if (pr.prepared)
            {
                proc = std::remainder(double(pr.capsuleYawDelta) + double(pr.after[2]) - double(pr.before[2]) - double(pr.animYawDelta),
                                      2.0 * 3.14159265358979) * kRadToDeg;
                procSum += std::fabs(proc);
                capSum += std::fabs(double(pr.capsuleYawDelta)) * kRadToDeg;
            }
            {
                const double steerDeg = (steerProbe.appliedAbsRad - steerPrevAbs) * kRadToDeg;
                steerPrevAbs = steerProbe.appliedAbsRad;
                if (pr.prepared)
                {
                    const double y = std::fabs(proc);
                    ++steerFeeds;
                    steerSum += steerDeg, procSumAll += y;
                    sx += steerDeg, sy += y, sxx += steerDeg * steerDeg, syy += y * y, sxy += steerDeg * y;
                }
                lastSteerDeg = steerDeg;
            }
            const double yawStep = i > 0 ? std::fabs(std::remainder(double(rows[i].yawDeg) - double(rows[i - 1].yawDeg), 360.0)) : 0.0;
            const double fdt = std::max(1e-4, double(rows[i].dt));
            if (yawStep / fdt > 30.0)
            {
                turnTime += fdt;
                turnYaw += yawStep;
                turnProc += std::fabs(proc);
                steerTurn += lastSteerDeg;
            }
            else
            {
                if (turnTime >= 0.1 && turnYaw >= 20.0)
                    steerTurnSum += steerTurn;
                steerTurn = 0;
                closeTurn();
            }
        }
        if (!files)
        {
            ++written;
            continue;
        }
        if (!published)
            ++missing;
        const std::string st = motiondriver::Status();
        if (leanPack >= 0)
            leanLoaded = std::max(leanLoaded, LeanPackLoaded(st));
        const std::string pick = StatusField(st, "pick=clip:");
        const auto at = pick.find('@'), slash = pick.find("/db");
        const int clip = pick.empty() ? -1 : std::atoi(pick.c_str());
        const float ct = at == std::string::npos ? 0.f : float(std::atof(pick.substr(at + 1, slash - at - 1).c_str()));
        const int dbi = slash == std::string::npos ? -1 : std::atoi(pick.c_str() + slash + 3);
        if (clip >= 0 && uint32_t(clip) < db->NumClips())
            clipsSeen.emplace(clip, std::string(db->ClipName(uint32_t(clip))));
        const std::string hs = motionhost::Status();
        const motiondriver::RootProbe rp = motiondriver::TestRootProbe();
        if (footYawLock >= 0)
        {
            uint64_t now[4] = {};
            motionhost::FootYawLockStats(&now[0], &now[1], &now[2], &now[3]);
            for (int k = 0; k < 4; ++k)
            {
                yawTotal[k] += now[k] >= yawLast[k] ? now[k] - yawLast[k] : now[k];
                yawLast[k] = now[k];
            }
        }
        if (firmFeet >= 0)
        {
            uint64_t now[4] = {};
            motionhost::FirmFeetStats(&now[0], &now[1], &now[2], &now[3]);
            for (int k = 0; k < 4; ++k)
            {
                firmTotal[k] += now[k] >= firmLast[k] ? now[k] - firmLast[k] : now[k];
                firmLast[k] = now[k];
            }
        }
        float aod[15];
        motiondriver::TestAoDiag(aod);
        if (aimOut && rp.prepared)
        {
            const motiondriver::BarrelProbe bp = motiondriver::TestBarrelProbe();
            std::fprintf(aimOut, "%.4f %d %d %.3f %.3f %d %d %u %.3f %.3f\n", static_cast<double>(rows[i].t), rp.aimFacing ? 1 : 0,
                         rp.movingGround ? 1 : 0, static_cast<double>(rp.visualWorldYaw) * 57.29577951308232, static_cast<double>(rp.cameraYawDeg),
                         bp.measured ? 1 : 0, bp.active ? 1 : 0, static_cast<unsigned>(bp.excluded), static_cast<double>(bp.yawErrDeg),
                         static_cast<double>(bp.errAfterDeg));
        }
        // barrel exclusion bits of the last evaluation (-1 = no evaluation / not measured) and the barrel error around the lean layer
        const motiondriver::BarrelProbe bpr = motiondriver::TestBarrelProbe();
        const float lbBarrelEx = bpr.evaluated && bpr.measured ? float(bpr.excluded) : -1.0f;
        const motiondriver::LeanBarrelProbe lb = motiondriver::TestLeanBarrelProbe();
        if (selOut)
        {
            const motiondriver::SelectionDiag sd = motiondriver::SelectionDiagnostics();
            std::fprintf(selOut, "%.4f %d %d %d %d %.2f %d %d %d %d %.4f %.4f %.1f %d %d\n", static_cast<double>(rows[i].t), clip, dbi,
                         sd.isPivoting ? 1 : 0, sd.isStarting ? 1 : 0, static_cast<double>(sd.turnAngleDeg), sd.searched ? 1 : 0,
                         sd.jumped ? 1 : 0, sd.turnHold ? 1 : 0, sd.interrupt, static_cast<double>(sd.cost),
                         static_cast<double>(sd.continuingCost), static_cast<double>(sd.speedCmS), sd.gait, sd.movementState);
        }
        const float meta[kMetaFloats] = {rows[i].t, rows[i].dt, g_log.stepResult ? 1.f : 0.f, published ? 1.f : 0.f, g_tailValid ? 1.f : 0.f,
                                         float(clip), ct, float(dbi), g_tail.contact[0], g_tail.contact[1], g_tail.rootVel[0],
                                         g_tail.rootVel[1], g_tail.rootYawRate, g_tail.providedRoot ? 1.f : 0.f, g_tail.rootOffsetX,
                                         g_tail.rootOffsetY, g_tail.rootOffsetYaw, Num(hs, "offX="), Num(hs, "offY="), Num(hs, "offYaw="),
                                         Num(hs, "offClamps="), Num(hs, "offResets="), Num(hs, "offTeleports="), Num(hs, "lockL="),
                                         Num(hs, "wL="), Num(hs, "corrL="), Num(hs, "lockR="), Num(hs, "wR="), Num(hs, "corrR="),
                                         Num(st, "rate="), rows[i].cap[0], rows[i].cap[1], rows[i].yawDeg, rows[i].mvx, rows[i].mvy,
                                         float(rows[i].loco), rp.prepared ? 1.f : 0.f, rp.capsuleDelta[0], rp.capsuleDelta[1],
                                         rp.capsuleYawDelta, rp.animDelta[0], rp.animDelta[1], rp.animYawDelta, rp.movingGround ? 1.f : 0.f,
                                         rp.montage ? 1.f : 0.f, rp.before[0], rp.before[1], rp.before[2], rp.after[0], rp.after[1], rp.after[2],
                                         rp.yawAhead, motiondriver::TestAoGridShare(), aod[0], aod[1], aod[2], aod[3], aod[4], aod[5],
                                         aod[6], aod[7], aod[8], aod[9], aod[10], aod[11], aod[12], aod[13], aod[14],
                                         lbBarrelEx, lb.measured ? lb.beforeDeg : std::nanf(""), lb.measured ? lb.afterDeg : std::nanf(""),
                                         lb.applied ? 1.f : 0.f};
        std::copy(meta, meta + kMetaFloats, rec.begin());
        std::fill(rec.begin() + kMetaFloats, rec.end(), std::nanf(""));
        if (g_tailValid && g_driverPose.size() == size_t(nb) * 7)
            std::copy(g_driverPose.begin(), g_driverPose.end(), rec.begin() + kMetaFloats);
        if (published && g_read.numBones == nb)
            std::copy(g_read.pose, g_read.pose + size_t(nb) * 7, rec.begin() + kMetaFloats + size_t(nb) * 7);
        bin.write(reinterpret_cast<const char*>(rec.data()), std::streamsize(rec.size() * sizeof(float)));
        ++written;
    }
    if (turnTime >= 0.1 && turnYaw >= 20.0)
        steerTurnSum += steerTurn;
    closeTurn();
    if (driftLeft > 0.0)
        drifts[driftCls].push_back(driftMax);
    const uint64_t liveHistorySearches = motiondriver::TestLiveHistorySearches();
    if (bodyHeightRows)
    {
        std::sort(bodyHeightAbs.begin(), bodyHeightAbs.end());
        const double p99 = bodyHeightAbs.empty() ? 0.0 : bodyHeightAbs[std::min(bodyHeightAbs.size() - 1, size_t(0.99 * double(bodyHeightAbs.size())))];
        const auto& fd = bodyHeightFilter.Diagnostics();
        std::printf("BODYHEIGHT draw=%s rows=%llu allowed=%llu applied=%llu offAbsP99Cm=%.2f offAbsMaxCm=%.2f resets=%llu hitches=%llu "
                    "clamps=%llu legSolves=%llu legClamps=%llu ankleErrMaxMm=%.2f\n",
                    drawZNext ? "next" : "same", static_cast<unsigned long long>(bodyHeightRows),
                    static_cast<unsigned long long>(bodyHeightAllowed), static_cast<unsigned long long>(bodyHeightApplied), p99,
                    bodyHeightAbsMax, static_cast<unsigned long long>(fd.resets), static_cast<unsigned long long>(fd.hitches),
                    static_cast<unsigned long long>(fd.clamps), static_cast<unsigned long long>(mm::bodyheight::rt::g_legSolves.load()),
                    static_cast<unsigned long long>(mm::bodyheight::rt::g_legClamps.load()),
                    double(mm::bodyheight::rt::g_maxAnkleError.load()) * 1000.0);
    }
    if (forecastOut)
        std::fclose(forecastOut);
    if (selOut)
        std::fclose(selOut);
    if (aimOut)
        std::fclose(aimOut);
    if (groundOut)
        std::fclose(groundOut);
    if (terrain.kind != Terrain::None || groundFeet >= 0)
    {
        // GROUNDFEET: rows = written feeds with both balls measured; soleErr = |planted ball height above the ground - the animation's
        // own ball height above its floor| (cm, p50 / p95 / max) and the deepest planted ball into the ground (cm, <= 0); lift = applied
        // ground height at the balls (vertical correction, cm, p95 / max of |lift|), pelvis = ground pelvis offset (cm)
        const auto q = [](std::vector<double> v, double p) {
            if (v.empty())
                return 0.0;
            std::sort(v.begin(), v.end());
            return v[std::min(v.size() - 1, size_t(p * double(v.size())))];
        };
        namespace gf = mm::groundfeet::rt;
        std::printf("GROUNDFEET on=%d terrain=%d rows=%llu applied=%llu traced=%llu hits=%llu plantedN=%zu soleErrP50Cm=%.2f "
                    "soleErrP95Cm=%.2f soleErrMaxCm=%.2f soleMinCm=%.2f liftP95Cm=%.2f liftMaxCm=%.2f pelvisP95Cm=%.2f pelvisMaxCm=%.2f "
                    "kneeLimits=%llu clamps=%llu identity=%llu noSamples=%llu sudden=%llu rejected=%llu stairSwings=%llu stairLands=%llu "
                    "landClamps=%llu landClampMaxCm=%.1f\n",
                    gf::Enabled() ? 1 : 0, int(terrain.kind), static_cast<unsigned long long>(gfRows),
                    static_cast<unsigned long long>(gfApplied), static_cast<unsigned long long>(gfTraced),
                    static_cast<unsigned long long>(gfHits), gfSoleErr.size(), q(gfSoleErr, 0.5), q(gfSoleErr, 0.95), q(gfSoleErr, 1.0),
                    gfSoleMin, q(gfLift, 0.95), q(gfLift, 1.0), q(gfPelvis, 0.95), q(gfPelvis, 1.0),
                    static_cast<unsigned long long>(gfNow(0) - gfKnee0), static_cast<unsigned long long>(gfNow(1) - gfClamp0),
                    static_cast<unsigned long long>(gfNow(2) - gfIdentity0), static_cast<unsigned long long>(gfNow(3) - gfNoSamples0),
                    static_cast<unsigned long long>(gfNow(4) - gfSudden0), static_cast<unsigned long long>(gfNow(5) - gfRejected0),
                    static_cast<unsigned long long>(gfNow(6) - gfStairSwings0), static_cast<unsigned long long>(gfNow(7) - gfStairLands0),
                    static_cast<unsigned long long>(gfNow(8) - gfLandClamps0),
                    (gfWinEnd ? gfLandClampMaxEnd : gf::g_landClampMax.load()) * 100.0);
    }
    if (speedEmu)
        std::printf("STAIRSPEED rows=%llu slowRows=%llu mulMean=%.3f lagMaxM=%.3f\n", static_cast<unsigned long long>(speedRows),
                    static_cast<unsigned long long>(speedSlowRows), speedRows ? speedMulSum / double(speedRows) : 1.0, lagMax);
    if (stairsOut)
    {
        std::fclose(stairsOut);
        const auto& tk = mm::stairsteps::rt::g_tracker;
        std::printf("STAIRSTEPS rows=%llu cadenceRows=%llu cadenceMean=%.3f cadenceMax=%.3f treads1=%llu treads2=%llu treads3=%llu treads4=%llu treads5+=%llu fits=%llu validFits=%llu landings=%llu landErrMeanCm=%.2f\n",
                    static_cast<unsigned long long>(stairRows), static_cast<unsigned long long>(stairOnRows),
                    stairOnRows ? stairCadenceSum / double(stairOnRows) : 1.0, stairCadenceMax,
                    static_cast<unsigned long long>(stairTreadsHist[1]), static_cast<unsigned long long>(stairTreadsHist[2]),
                    static_cast<unsigned long long>(stairTreadsHist[3]), static_cast<unsigned long long>(stairTreadsHist[4]),
                    static_cast<unsigned long long>(stairTreadsHist[5] + stairTreadsHist[6] + stairTreadsHist[7]),
                    static_cast<unsigned long long>(tk.Fits()), static_cast<unsigned long long>(tk.ValidFits()),
                    static_cast<unsigned long long>(stairLandN), stairLandN ? 100.0 * stairLandAbs / double(stairLandN) : 0.0);
    }
    motionhost::SetMotionHooks(nullptr);
    motionhost::TestSetQpcTicks(-1);
    if (g_motionLog)
    {
        motiondriver::SetTrace(false);
        motiondriver::SetLogger(nullptr);
        std::fclose(g_motionLog);
        g_motionLog = nullptr;
    }
    motiondriver::Shutdown();
    motionhost::Shutdown();
    {
        auto pct = [](std::vector<double> v, double q) {
            if (v.empty())
                return 0.0;
            std::sort(v.begin(), v.end());
            return v[std::min(v.size() - 1, size_t(q * double(v.size())))];
        };
        double secs = 0;
        for (const Frame& r : rows)
            if (r.t >= from && r.t <= to)
                secs += r.dt;
        std::string name = std::filesystem::path(feedPath).filename().string();
        const std::filesystem::path logs = std::filesystem::path(feedPath).parent_path();
        if (logs.filename() == "logs" && !logs.parent_path().filename().empty())
            name = logs.parent_path().filename().string();
        std::printf("RUNTIME run=%s secs=%.1f clipChangesPerS=%.3f ikCorrMaxCm=%.2f ikCorrP95Cm=%.2f turns=%u procYawPerTurnDeg=%.2f "
                    "procYawShare=%.4f feedUsP50=%.1f feedUsP95=%.1f historySearches=%llu shownClipChangesPerS=%.3f\n",
                    name.c_str(), secs, clipChanges / std::max(1e-6, secs), ikCorrMax, pct(corrCm, 0.95), turns,
                    turns ? procTurnsSum / turns : 0.0, capSum > 0 ? procSum / capSum : 0.0, pct(feedUs, 0.5), pct(feedUs, 0.95),
                    static_cast<unsigned long long>(liveHistorySearches), shownClipChanges / std::max(1e-6, secs));
        std::printf("TURNFOOT run=%s searches=%llu\n", name.c_str(), static_cast<unsigned long long>(motiondriver::TestTurnFootPhaseSearches()));
        if (stopFootPhase >= 0)
        {
            const motiondriver::StopFootOutcome so = motiondriver::TestStopFootPhaseOutcome();
            std::printf("STOPFOOT run=%s on=%d searches=%llu kept=%llu changed=%llu\n", name.c_str(), stopFootPhase != 0 ? 1 : 0,
                        static_cast<unsigned long long>(so.searches), static_cast<unsigned long long>(so.kept),
                        static_cast<unsigned long long>(so.changed));
        }
        if (capsuleStats)
            std::printf("CAPSTAT run=%s loggedSamples=%llu logSegments=%llu accelQueries=%llu accelModifierChanges=%llu decelQueries=%llu decelModifierChanges=%llu\n",
                        name.c_str(), static_cast<unsigned long long>(capsuleStatReplay.logged),
                        static_cast<unsigned long long>(capsuleStatReplay.segments),
                        static_cast<unsigned long long>(capsuleStatReplay.accelQueries),
                        static_cast<unsigned long long>(capsuleStatReplay.accelKept),
                        static_cast<unsigned long long>(capsuleStatReplay.decelQueries),
                        static_cast<unsigned long long>(capsuleStatReplay.decelKept));
        if (aimCameraPose >= 0)
            std::printf("AIMCAM run=%s pose=%d feeds=%llu aimFeeds=%llu\n", name.c_str(), aimCameraPose,
                        static_cast<unsigned long long>(aimCameraFeeds), static_cast<unsigned long long>(aimCameraAimFeeds));
        if (aimGameUpper >= 0)
            std::printf("AIMGAMEUPPER run=%s on=%d handback=%s\n", name.c_str(), aimGameUpper,
                        StatusField(motiondriver::Status(), " handback=").c_str());
        if (aimOptions)
        {
            uint64_t neutralFeeds = 0, smoothFeeds = 0;
            motiondriver::TestAimOptionFeeds(neutralFeeds, smoothFeeds);
            std::printf("AIMOPT run=%s neutralAim=%d aimWorldSmoothHz=%.2f shooterMode=%d neutralAoFeeds=%llu aimSmoothFeeds=%llu\n", name.c_str(),
                        neutralAim, aimWorldSmoothHz, shooterMode, static_cast<unsigned long long>(neutralFeeds),
                        static_cast<unsigned long long>(smoothFeeds));
        }
        if (firmFeet >= 0)
            std::printf("FIRMFEET run=%s on=%d latches=%llu heldUpdates=%llu legBoundUpdates=%llu handBacks=%llu\n", name.c_str(), firmFeet,
                        static_cast<unsigned long long>(firmTotal[0]), static_cast<unsigned long long>(firmTotal[1]),
                        static_cast<unsigned long long>(firmTotal[2]), static_cast<unsigned long long>(firmTotal[3]));
        if (fastTurnExit >= 0)
            std::printf("TURNEXIT run=%s on=%d exits=%llu\n", name.c_str(), fastTurnExit,
                        static_cast<unsigned long long>(motionhost::TurnExitCount()));
        if (footYawLock >= 0)
            std::printf("YAWLOCK run=%s on=%d updates=%llu unplants=%llu replants=%llu bounds=%llu\n", name.c_str(), footYawLock,
                        static_cast<unsigned long long>(yawTotal[0]), static_cast<unsigned long long>(yawTotal[1]),
                        static_cast<unsigned long long>(yawTotal[2]), static_cast<unsigned long long>(yawTotal[3]));
        if (kneeOverFoot >= 0 || kneeGuard >= 0)
        {
            uint64_t ka = 0, kr = 0, ks = 0;
            float km = 0.0f;
            motionhost::KneeGuardStats(&ka, &kr, &ks, &km);
            std::printf("KNEEGUARD run=%s overFoot=%d guard=%d afterClamps=%llu rateClamps=%llu stageClamps=%llu maxCorrDeg=%.1f\n", name.c_str(),
                        kneeOverFoot, kneeGuard, static_cast<unsigned long long>(ka), static_cast<unsigned long long>(kr),
                        static_cast<unsigned long long>(ks), static_cast<double>(km));
        }
        if (turnRate >= 0 || turnRateMax >= 0.0f) // turn clip rate state of the legacy matcher (raised feeds, turns, cap)
            std::printf("TURNRATE run=%s %s\n", name.c_str(), motionhost::TurnRateStatus().c_str());
        if (leanPack >= 0) // loaded: the pack state of the installed bundle (1 / 0), -1 = no bundle seen
            std::printf("LEANPACK run=%s requested=%d loaded=%d\n", name.c_str(), leanPack, leanLoaded);
        if (aimJogQuery)
            std::printf("AIMJOG run=%s queries=%llu jogFeeds=%llu\n", name.c_str(), static_cast<unsigned long long>(aimJogQueries),
                        static_cast<unsigned long long>(aimJogOnFeeds));
        if (airFeed) // only with the option: the scripts refuse a tool that was asked for it and printed no AIRFEED line
            std::printf("AIRFEED run=%s forwarded=%llu withAirFields=%llu\n", name.c_str(), static_cast<unsigned long long>(airFeeds),
                        static_cast<unsigned long long>(airFeedRows));
        // PICKS line: per class (stop, start) picks, wrong-foot picks (first-frame foot offset > 10 cm), offset p50 / p95 (cm), planted
        // drift in the first 0.3 s mean / p95 (cm)
        const auto mean = [](const std::vector<double>& v) {
            double a = 0;
            for (double x : v)
                a += x;
            return v.empty() ? 0.0 : a / double(v.size());
        };
        std::printf("PICKS run=%s", name.c_str());
        const char* cn[2] = {"stop", "start"};
        for (int c = 0; c < 2; ++c)
        {
            size_t wrong = 0;
            for (double o : pickOffsets[c])
                wrong += o > 10.0;
            size_t keep = 0, keepDrv = 0, keepHip = 0;
            for (double o : plantedOffsetsHip[c])
                keepHip += o <= 10.0;
            for (double o : plantedOffsets[c])
                keep += o <= 10.0;
            for (double o : plantedOffsetsDrv[c])
                keepDrv += o <= 10.0;
            std::printf(" %sPicks=%zu %sWrongFoot=%zu %sOffP50Cm=%.2f %sOffP95Cm=%.2f %sDriftN=%zu %sDriftMeanCm=%.2f %sDriftP95Cm=%.2f"
                        " %sPlantedN=%zu %sPlantedKept=%zu %sPlantedOffP50Cm=%.2f",
                        cn[c], pickOffsets[c].size(), cn[c], wrong, cn[c], pct(pickOffsets[c], 0.5), cn[c], pct(pickOffsets[c], 0.95), cn[c],
                        drifts[c].size(), cn[c], mean(drifts[c]), cn[c], pct(drifts[c], 0.95), cn[c], plantedOffsets[c].size(), cn[c], keep,
                        cn[c], pct(plantedOffsets[c], 0.5));
            std::printf(" %sPlantedDrvN=%zu %sPlantedDrvKept=%zu %sPlantedDrvOffP50Cm=%.2f", cn[c], plantedOffsetsDrv[c].size(), cn[c],
                        keepDrv, cn[c], pct(plantedOffsetsDrv[c], 0.5));
            std::printf(" %sPlantedHipN=%zu %sPlantedHipKept=%zu %sPlantedHipOffP50Cm=%.2f", cn[c], plantedOffsetsHip[c].size(), cn[c],
                        keepHip, cn[c], pct(plantedOffsetsHip[c], 0.5));
        }
        std::printf("\n");
        // STEER line: the yaw the steering nodes applied to the head layer (blend stack probe) against the procedural yaw readout, over
        // the feeds with a prepared root frame: sums (deg), per-turn sum of the probe and the Pearson correlation per feed
        const double n = double(steerFeeds);
        const double den = std::sqrt(std::max(0.0, n * sxx - sx * sx) * std::max(0.0, n * syy - sy * sy));
        std::printf("STEER run=%s feeds=%llu calls=%llu steerAbsDeg=%.1f procAbsDeg=%.1f ratio=%.3f corr=%.3f steerPerTurnDeg=%.2f\n",
                    name.c_str(), static_cast<unsigned long long>(steerFeeds), static_cast<unsigned long long>(steerProbe.calls), steerSum,
                    procSumAll, procSumAll > 0 ? steerSum / procSumAll : 0.0, den > 0 ? (n * sxy - sx * sy) / den : 0.0,
                    turns ? steerTurnSum / turns : 0.0);
    }
    if (!files)
    {
        std::printf("feeds=%zu written=%zu unpublished=%zu settingsApplied=%d settingsUnknown=%d\n", inputs.size(), written, missing,
                    applied, unknown);
        return 0;
    }
    std::ofstream txt(out + ".txt");
    txt << "UTPP_POSE_STAGES 1\nbones " << nb << "\nmeta " << kMetaFloats;
    for (const char* m : kMeta)
        txt << ' ' << m;
    txt << "\nrecords " << written << "\n";
    for (uint32_t b = 0; b < nb; ++b)
        txt << "bone " << b << ' ' << db->BoneName(b) << ' ' << db->BoneParent(b) << '\n';
    for (const auto& [id, name] : clipsSeen)
        txt << "clip " << id << ' ' << name << '\n';
    std::printf("feeds=%zu written=%zu unpublished=%zu settingsApplied=%d settingsUnknown=%d\n", inputs.size(), written, missing, applied,
                unknown);
    return 0;
}

#ifndef UTPP_REPLAY_POSE_STAGES_NO_MAIN
int main(int argc, char** argv)
{
    return ReplayPoseStagesMain(argc, argv);
}
#endif

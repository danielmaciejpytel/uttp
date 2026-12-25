-- (new CET module, the motion set-port): switch and debug line for the motion motion matching driver.
--
-- Settings (registered through GetMod("utpp_core").Register, the same public API as utpp_bodyturn;
-- motion owns mm.aimGameUpper so core must not register that key a second time):
--   mm.motionDriver          bool, default true - motion on / off. Off and never switched on in this process: this module makes no
--                  game call at all, so the base path is untouched (the DLL starts with motion off); on:
--                  UTPPMotionGlue:SetEnabled(true) (scripts\utpp_motion.reds), which calls the native UTPPSetMotionEnabled and
--                  pushes body + overlay inputs; switched off again: SetEnabled(false) once.
--   mm.pistolAuto bool, default true - model-tag and Ready/Aim policy in Glue.
--   mm.pistol1h bool, default true - fallback for unknown/conflicting models, or manual pose when auto is off.
--   mm.debug    bool, default false - always draw the status window (it is also drawn while the CET overlay is open).
--   mm.aimGameUpper bool, default false (DLL default false too; the value is sent once after start-up, then on every change) - the
--                  motion set-motionfix item 2: while aiming with a weapon overlay the upper body comes from the game + the aim
--                  offset (native UTPPSetMotionAimGameUpper).
--   mm.slide    bool, default true - slide feed (sprint -> crouch slide, PSM LocomotionDetailed 5): the slide
--                  databases play instead of the held pose. Native UTPPSetMotionSlide (DLL default on; the value is sent once after
--                  start-up, then on every change). It only takes effect with a bundle that carries the chooser.json "slide" section
--                  (the status line shows slideBundle=1); with any other bundle it is a harmless no-op.
--   mm.orientWarp bool, default true - orientation warp of the run circles: pelvis and torso are turned onto the path of motion
--                  instead of the outside of the turn (native UTPPSetMotionOrientWarp; DLL default on; the value is sent once after
--                  start-up, then on every change). Loop clips on the ground only; aim / weapon / air / crouch / slide / traversal and straight
--                  running are untouched. Shown in Mods > UTPP > Animation.
--   mm.lean     bool, default true - Lean: V leans into the turn from the lateral acceleration while running / walking on the
--                  ground (native UTPPSetMotionLean; DLL default on; the value is sent once after start-up, then on every change). It needs the
--                  pack motion\utpp_lean_<body>.bin next to the database (status: lean=<on>/<pack 1 = loaded>/...); without it nothing happens.
--   mm.leanHead bool, default true - the head layer replaces the head lead while the lean is on (native UTPPSetMotionLeanHead;
--                  DLL default on, sent like mm.lean).
--   mm.pelvisYawTrim float -10 .. 10, default 2 (against the ~5 deg right hip bias of the run clips; DLL default 2) - run pelvis yaw trim in degrees (+ = left): turns the
--                  pelvis while V walks / runs / sprints forward (the forward loops carry it ~5 deg to the right; +5 squares it),
--                  chest, head and feet keep their direction; not while aiming / weapon drawn (native UTPPSetMotionPelvisYawTrim).
--   mm.bodyHeightSmooth bool, default true (DLL default on) - the drawn pelvis height follows a smoothed ground height on
--                  rough ground (offset -4 .. +0.5 cm, ground locomotion only); both legs are solved back to their ankles, so the feet
--                  stay where they are (native UTPPSetMMBodyHeightSmooth).
--   mm.groundFeet bool, default true (DLL default on) - the feet stand on the traced ground (slopes, steps, stairs): one
--                  downward trace per foot from the scripts, a planting plane per foot and one leg solve; the pelvis comes
--                  down only when a foot needs it (native UTPPSetMMGroundFeet).
--   mm.stairSteps bool, default false (DLL default off) - on stairs the walk / run loops take shorter, quicker steps fitted to a
--                  whole number of treads at the same speed, the landing foot steered towards the tread centre; needs mm.groundFeet
--                  (its traces find the treads) and mm.strideWarp (native UTPPSetMMStairSteps).
--   mm.capsuleForecast bool, default false (DLL default off) - the predicted path of the movement also ramps at the game's own
--                  acceleration when V starts away from the facing, with a partly tilted stick or while the camera turns (the
--                  straight full-stick start already does); developer option (native UTPPSetMMCapsuleForecast).
--   mm.aimRotation bool, default true (DLL default on) - while aiming and moving, a change of the movement direction may pick a
--                  pivot animation from 10 deg (the strafe threshold is 30 deg), but not within 0.5 s of a pivot or start pick;
--                  developer option (native UTPPSetMMAimRotation).
--   mm.aimRootAccumulate bool, default true ("Natural body turn while aiming on the move"; DLL default off) - while V aims and moves,
--                  she first turns to the aim as before, then the lower body keeps its own heading and turns with the steps of the
--                  animations instead of being turned with the camera at once; the upper body still aims at the crosshair, the hips
--                  never turn further from the aimed direction than the upper body can twist (52 deg) (native UTPPSetMMAimRootAccumulate).
--   mm.strideWarp bool, default true ("Stride matching"; DLL default on, the value is sent with the other M.OPTIONS) - the steps of
--                  the walk / run / crouch loops on the ground are shortened to the movement speed, so the feet slide less (with the
--                  knee limit of the DLL; starts, stops, turns, air, slide and traversal are untouched). Switching it fades in / out
--                  without a pose jump (native UTPPSetMMStrideWarp).
--   mm.firmFeet bool, default true ("Firm feet in turns and stops"; DLL default on, the value is sent with the other M.OPTIONS) - a
--                  planted foot stays fixed on the ground through turns, pivots, turns in place and stops instead of slipping after the
--                  animation (at walking pace and below); the leg correction may grow up to 30 cm, limited by the leg reach and knee
--                  bend (native UTPPSetMMFirmFeet).
--   mm.fastTurnExit bool, default true ("Quick straighten after turns"; DLL default off, the value is sent with the other
--                  M.OPTIONS) - when a mouse or stick turn ends while V runs, the body finishes the turn at once and runs straight
--                  (the query stops curving, the lean settles quickly); entering and holding a turn are unchanged (native
--                  UTPPSetMMFastTurnExit).
--   traversal.jumpStartGround bool, default true ("Climbing straight after a jump"; DLL default on, sent with the other
--                  M.OPTIONS) - a climb or vault that starts just after a jump uses the mod's ground traversal animations
--                  (native UTPPSetMMTraversalJumpStartGround).
--   traversal.rejectedFallback bool, default true ("Try other climb animations"; DLL default on, sent with the other
--                  M.OPTIONS) - when the chosen traversal animation does not fit the obstacle, other ones are tried before the
--                  game's own animation plays (native UTPPSetMMTraversalRejectedFallback).
--   traversal.finishClip bool, default true ("Finish vault and climb animations"; DLL default on, sent with the other
--                  M.OPTIONS) - a vault or climb animation the game ends early plays on until V has landed
--                  (native UTPPSetMMTraversalFinishClip).
--   traversal.obstacleContact bool, default true ("Hands and body stay on obstacles") - the supporting hand of a vault or
--                  climb rests on the obstacle's edge, legs and body are kept outside it (native UTPPSetMMTraversalObstacleContact).
--   traversal.trueDepthVault bool, default true ("Vault low blocks the game measures as wide"; DLL default on, sent with the
--                  other M.OPTIONS) - a vault over a block that is shallow along V's facing but that the game reports as wide plays
--                  the mod's hurdle animation instead of the game's slide (native UTPPSetMMTraversalTrueDepthVault).
--   traversal.dropVaultFinish bool, default true ("Finish the vault before a drop"; DLL default on, sent with the other
--                  M.OPTIONS) - a vault into a drop plays on until V has cleared the obstacle and the fall follows from the same
--                  pose, also when the game ends its vault early; needs traversal.finishClip (native
--                  UTPPSetMMTraversalDropVaultFinish).
--   traversal.keepFacing bool, default true ("Keep facing direction during vaults"; DLL default on, sent with the other
--                  M.OPTIONS) - while the game's own vault or climb runs in third person, the game's look is held along V instead
--                  of the camera direction, so the game does not turn V toward the camera during the move; the movement target
--                  stays the held stick direction through it (native UTPPSetMMTraversalKeepFacing; game look hook and
--                  scripts/utpp.reds UTPPOwnMoveTarget).
--   traversal.exitKeepPace bool, default true ("Keep running pace after climbs"; DLL default on, sent with the other
--                  M.OPTIONS) - right after the game's climb or vault hands V back with the stick held, the capsule keeps the
--                  game's own acceleration until V runs again (at most 0.4 s) instead of starting from standing
--                  (native UTPPSetMMTraversalExitKeepPace).
--   traversal.noClipVault bool, default true ("Climb instead of passing through"; DLL default on, sent with the other
--                  M.OPTIONS) - a vault the game would play with its own slide animation (no mod animation fits it, not a
--                  vehicle) is refused, so V climbs onto the obstacle instead of passing through it (native
--                  UTPPSetMMTraversalNoClipVault; the check is scripts/utpp_traversal.reds UTPPNoClipVaultRefuses).
--   traversal.hoodSlide bool, default true ("Hood slide by UTPP"; DLL default on, sent with the other M.OPTIONS) - a vault
--                  over a car is decided by the mod: its own hood slide with the legs toward the car's front from either side,
--                  a hurdle, or (when neither fits) the game's climb onto the car; the game's own slide over the car no longer
--                  plays (native UTPPSetMMTraversalHoodSlide; the car data is scripts/utpp_traversal.reds UTPPTraversalSendHood).
--   traversal.slideSide choice, default "auto" ("Vault slide side"; DLL default auto) - "auto": the slide of a vault the game plays itself is shown
--                  mirrored when its legs would swing into a wall beside the obstacle or toward a car's rear (native
--                  UTPPSetMMTraversalSlideSide, 0 game / 1 auto).
--   traversal.obstacleReach bool, default true ("Vault and climb from farther away") - a jump press just short of a low obstacle
--                  waits up to 0.4 s so the game's own vault or climb check can pass (script Game.UTPPSetObstacleReach).
--   traversal.dropVault bool, default true ("Vault into a drop") - without a floor behind a low obstacle V vaults over it into
--                  a fall (script Game.UTPPSetDropVault). Both are M.OPTIONS entries held by the game scripts
--                  (utpp_traversal.reds): refused before a game session exists (sent again), off again on every load (sent to
--                  every new session) and switched off with the motion driver.
--   mm.steadyAirPicks bool, default true ("Steadier jump and landing animations"; DLL default off, sent with the other
--                  M.OPTIONS) - steadier animation picks in jumps, landings and after a vault or climb (native
--                  UTPPSetMMSteadyAirPicks).
--   mm.keepStanceOnDraw bool, default true ("Keep leg stance when drawing a gun"; DLL default off, sent with the other M.OPTIONS) -
--                  while standing still with a handgun or a long gun (drawn, raised to the hip, aimed, lowered, holstered) the legs
--                  and pelvis keep the unarmed stance (native UTPPSetMMKeepStanceOnDraw).
--   body.ownProportions bool, default true ("Natural body proportions" in Mod Settings > General; DLL default off) - the shoulders of both
--                  bodies sit where V's own body has them, the female V's bones get the lengths of her body and both bodies get the slimmer
--                  base figure of the DLL; off = the longer arms, wider shoulders and the game's figure of earlier versions (native
--                  UTPPSetOwnProportions).
--   The rows of "Body: female V" and "Body: male V" (Mod Settings): float, step 0.5, default 0, per body (...Female / ...Male). Motion off:
--                  0 is sent, V has the game's body.
--     body.stature      -10 .. 10 cm, the whole body larger or smaller about the floor point; 0 = 7.5 cm (female) / 10 cm (male) above the
--                       game's height (M.HEIGHT_ZERO_CM); in vehicles and during a ragdoll the game's height (native UTPPSetBodyHeight)
--     body.length       -3 .. 3 % taller or shorter without getting wider  (body.length, width, depth and waist: native UTPPSetBodyGirth)
--     body.width        -4 .. 12 % seen from the front; 0 = the slimmer base figure of the DLL, 6 = the game's width (natural proportions
--                       off: 0 = the game's figure, width, depth and waist end at 6)
--     body.depth        -6 .. 12 % seen from the side; 6 = the game's depth
--     body.waist        -4 .. 14 % only the waist; 8 = the game's waist
--     body.shoulderWidth female -3 .. 5, male -4 .. 2 cm, both shoulders together (body.shoulderWidth, armDistance: native
--                       UTPPSetBodyFigure). For the female V it also drives the older shoulder narrowing, which acts only while the
--                       natural proportions are off, in cm per side: narrow = 2.5 - width / 2 (0 -> 2.5 = the DLL default, so no call is
--                       made; 5 -> 0 = no narrowing; hands and weapon stay where the animation put them, native
--                       UTPPSetMotionShoulderNarrow). Replaces mm.shoulderWidth and mm.shoulderNarrow (utpp_core converts a stored
--                       value on load). Console (per side, 0 .. 5): GetMod("utpp_motion").SetShoulderNarrow(cm).
--     body.armDistance  female -1 .. 7, male -2 .. 5 degrees, the free arms hang further away
--     body.reset        bool, default false: switched on it puts the rows of its body back to 0 and turns itself off
--   mm.feminineFigure bool, default true ("Female V: feminine figure"; DLL default on) - female V, only while the natural proportions are
--                  off: sloping shoulders, arms close to the body (native UTPPSetMotionFeminineFigure).
--   mm.uprightPosture bool, default true ("Straighter posture with a gun"; DLL default off, sent with the other M.OPTIONS) - with a
--                  two-handed pistol or a long gun ready or aimed, standing or moving, V's back and neck are straighter (native
--                  UTPPSetMMUprightPosture). Moving with any gun, the hips and legs are those of the locomotion clip (with
---                  mm.keepStanceOnDraw on, as standing), and in Ready the lean of the clip and of the weapon pose do not add up.
--   mm.naturalStance bool, default true ("Natural standing posture"; DLL default off, sent with the other M.OPTIONS) - standing still,
--                  unarmed or with a gun, V's pelvis and back are straight, the shoulders set back and the knees straighter; feet, look
--                  and aim stay (native UTPPSetMMNaturalStance).
--   body.rigLengthGuard bool, default true ("Keep V's body proportions"; DLL default on, sent by its own apply, not with
--                  M.OPTIONS: it acts on every pose owner) - the local bone lengths of the spine, neck, head, legs, feet, forearms and
--                  hands are not lengthened beyond V's own length band when a game animation pulls the joints apart; shortening
--                  (an authored squash) is left alone (native UTPPSetRigLengthGuard).
--   mm.loadPose bool, default true ("Keep V posed while loading"; DLL default on, sent by its own apply, not with M.OPTIONS) -
--                  after every arm (save load) the DLL shows a standing idle until the first locomotion feed while the camera
--                  writes the third-person view and reports V on foot (utpp_camera's UTPPSetBootPose heartbeat), and a re-arm to
--                  a rig that only grew keeps the published weight (native UTPPSetMMLoadPose).
--   mm.kneeOverFoot bool, default true ("Knees over planted feet"; DLL default on, sent by its own apply) - the knee swivel keeps
--                  the animation's knee direction on a planted leg (blended by contact and a level foot) and, in stop clips only
--                  (not idle), a planted foot's held yaw is bounded to 6 deg / 2 cm extra ankle drag (native UTPPSetMMKneeOverFoot).
--   body.kneeGuard bool, default true ("Keep V's knees natural"; DLL default on, sent by its own apply) - last leg stage: the knee
--                  rotation the leg layers add after the knee swivel and its rate are bounded; the ankles and feet stay where the
--                  layers put them (native UTPPSetKneeGuard).
--   mm.footYawLock bool, default true ("Planted feet keep their direction"; DLL default on, the value is sent with the other
--                  M.OPTIONS) - a planted foot keeps the direction it points in while the body turns over it (turned about its toe)
--                  instead of twisting on the ground with the animation; after a large turn it follows the animation through a spring
--                  and plants again (native UTPPSetMMFootYawLock).
--   mm.turnFootPin bool, default true ("Firm pivot foot in turns on the spot"; DLL default off, the value is sent with the other
--                  M.OPTIONS) - with the firm feet on, the foot V pivots on while she turns on the spot stays fixed on the ground
--                  instead of sliding with the animation; the knee may bend up to 10 deg more (native UTPPSetMMTurnFootPin).
--   mm.idleBreaks choice off / neutral / relaxed, default neutral ("Idle animations"; DLL default off, the value is sent with the
--                  other M.OPTIONS) - after 3 s of standing or crouching idle V plays a random idle animation (neutral: the neutral
--                  set over the standing idle; relaxed: the relaxed standing idle and its set, neutral crouch set) (native
--                  UTPPSetMMIdleBreaks 0 / 1 / 2).
--   mm.idleBreaksWeapon choice always / unarmed / holster, default always ("Idle animations with a weapon"; DLL default unarmed,
--                  sent with the other M.OPTIONS) - always = also with a weapon or fists drawn, unarmed = only with empty hands,
--                  holster = after 3 s standing still with a weapon or fists drawn V puts them away, then the idle animations play
--                  (native UTPPSetMMIdleBreaksWeapon 0 / 1 / 2; OnUpdate takes the DLL's request, UTPPTakeMMIdleHolster, every 3 s
--                  of standing with the weapon out, and queues the game's own unequip request outside combat, vehicles and scenes; never re-equips).
--   mm.aimAtCrosshair bool, default true (DLL default on; in game: muzzle slot +Y = weapon entity +Y, barrel vs shot
--                  pitch error median 4.8 deg / p90 10.9 off -> 0.2-0.6 / p90 1.3 on, Kyubi + pistol) - "Weapon aims at crosshair point":
--                  the DLL barrel
--                  pitch loop of the motion aim offset (native UTPPSetMotionBarrelLoop) together with utpp_camera's crosshair point feed
--                  (SetAimPoint: the native aim / camera targets = the hit point P of the camera ray). P is switched on only while motion is on,
--                  the setting is on and the DLL acknowledged the loop (never P alone: open loop from the chest at a near P); re-checked
--                  every Sync (camera module loaded later, motion off -> P off, an older DLL without the native -> P off).
--   mm.walkToggleSpeed float 0 .. 3.5, default 1.9 (m/s; the game walk point the motion speed map puts on the motion set Walk cap, DLL default 1.9; 0 = off) - capsule speed at the full stick while
--                  the game walk toggle (G) is on (native UTPPSetMotionWalkSpeed; reds UTPPUpdateWalkSpeed holds the capsule there with one
--                  MaxSpeed multiplier = walkSpeed / 2.72, the speed the unmodified toggle gives in game 2.5; the motion driver maps it onto the
--                  motion set Walk cap). 0 = vanilla toggle speed. Third person, on the ground, motion driving only; sprint, aim walk, crouch, air: untouched.
--   mm.minAnalogWalkSpeed float 0 .. 1.6, default 0.82 (m/s at the stand run curve, the |mv| 0.455 point; DLL default 0.82; 0 = off) - minimum capsule speed of
--                  a small stick tilt (native UTPPSetMotionMinAnalogWalk; reds UTPPUpdateAnalogFloor lifts the capsule with one MaxSpeed multiplier
--                  1 .. 4 = the fraction of the full-stick speed raised to this one, the motion driver gives the prediction the lifted cap). 0 = the
--                  game's own slow speeds. Third person, on the ground, stand / crouch, motion driving only; sprint, aim walk, air: untouched.
--   mm.stickSpeed choice "fixed" (default) / "analog" - stick speed model (script Game.UTPPSetStickSpeedMode 1 / 0; reds
--                  UTPPUpdateStickSpeed). fixed: walk speed below the stick 0.7, run speed from 0.7, the full crouch speed in a crouch,
--                  the minimum walk speed off while it applies; analog: the game speed follows the stick (the previous behaviour).
--                  The motion driver gets the same mode (native UTPPSetMotionStickSpeedMode 1 / 0, DLL default 1) for its prediction;
--                  both are sent for every fresh session.
--                  Third person, on the ground, stand / crouch, motion driving only; sprint, aim walk, walk toggle, Tier2 Slow, air: untouched.
--   mm.walkByDefault bool, default true - keyboard, third person, on foot: V walks at mm.walkToggleSpeed, the sprint key held = run,
--                  pressed twice (0.25 s) and held = sprint, the walk toggle key flips walk / run (native UTPPSetDefaultPace 1 / 0; reds
--                  utpp_default_pace.reds). Aiming without the key keeps the game's aim walk. Off = the game's keys. Gamepad: untouched.
--   mm.leanScale float 0 .. 1, default 0.2 (DLL default 0.2) - amount of the lean on the torso (1 = full strength; first argument of native UTPPSetMotionLeanParams(scale, headScale)).
--   mm.leanHeadScale float 0 .. 1, default 0.2 (DLL default 0.2) - amount of the head lean (head layer only; second argument of UTPPSetMotionLeanParams; independent of leanScale).
--   mm.selectionGuards bool, default true (developer option; DLL default on, so no call is made at the default) - clip selection guards of the
--                  motion matcher as a group (native UTPPSetMotionSelectionGuards); off = every guard off, for A/B tests.
-- Debug line: UTPPMotionGlue:Status() = glue state + " | " + Game.UTPPGetMotionStatus() (enabled, body, db loaded, fallback
-- reason, last pick, feed p95 us), refreshed every STATUS_PERIOD s while shown.
-- Console: print(GetMod("utpp_motion").Status())   GetMod("utpp_motion").SetEnabled(true|false)
--
-- Game calls go through the scriptable system (Game.GetScriptableSystemsContainer():Get("UTPPMotionGlue"), the pattern of
-- utpp_body / utpp_bodyturn) with the script global Game.UTPPMotionGlueSetEnabled as fallback; every call is pcall-guarded.
-- The wanted state is re-applied when a new game session starts (the glue system of a fresh session starts disabled).

local M = { VERSION = "0.1.0" }

M.SYNC_PERIOD = 1.0    -- s between checks that the glue matches the settings (cheap; no per-frame game call) [P]
M.STATUS_PERIOD = 0.5  -- s between status reads while the debug window is shown [P]

-- wanted state (settings) and what the glue reported last; slide / orientWarp / lean / leanHead / stickSpeed / strideWarp start at the DLL defaults
M.want = { enabled = false, pistol1h = false, pistolAuto = true, debug = false, aimGameUpper = false, slide = true, orientWarp = true,
  lean = true, leanHead = true, leanScale = 0.2, leanHeadScale = 0.2, pelvisYawTrim = 2, shoulderNarrow = 2.5, heightFemale = 0, heightMale = 0,
  ownProportions = true, body = {}, feminineFigure = true, barrelLoop = true, walkSpeed = 1.9, minAnalogWalk = 0.82, stickSpeed = "fixed", walkByDefault = true, selectionGuards = true,
  aimWorldSmooth = true, neutralAim = true, pelvisPlacement = false, bodyHeightSmooth = true, groundFeet = true, stairSteps = false, handBackBlend = false, stepDownReach = false, farJumpGravity = false, capsuleForecast = false, aimRotation = true, leanCoverage = "standard", idleBreaks = "neutral", idleBreaksWeapon = "always",
  strideWarp = true, overlayInertialSwitch = true, firmFeet = true, footYawLock = true, turnFootPin = true,
  aimRootAccumulate = true, fastTurnExit = true, travJumpStartGround = true, travRejectedFallback = true,
  travFinishClip = true, travObstacleContact = true, travObstacleReach = true, travDropVault = true, steadyAirPicks = true,
  keepStanceOnDraw = true, uprightPosture = true, naturalStance = true, travTrueDepthVault = true, travDropVaultFinish = true, travKeepFacing = true,
  travExitKeepPace = true, travSlideSide = "auto", travNoClipVault = true, travHoodSlide = true }
-- aimGameUpper / slide / orientWarp / lean / leanHead / lean amounts / pelvis trim / barrel loop / walk speeds /
-- stickSpeed start unknown (nil): the first apply sends the wanted value whatever the DLL holds
M.rt = { sinceSync = 0, sinceStatus = 0, overlayOpen = false, status = "not read yet", applied = nil,
  nativeOnly = false, aimApplied = nil, slideApplied = nil, orientWarpApplied = nil,
  leanApplied = nil, leanHeadApplied = nil, leanScaleApplied = nil, leanHeadScaleApplied = nil, pelvisYawTrimApplied = nil, shoulderNarrowApplied = 2.5, heightFemaleApplied = 0, heightMaleApplied = 0,
  ownProportionsApplied = nil, bodyApplied = {}, feminineFigureApplied = true, barrelLoopApplied = nil, walkSpeedApplied = nil, minAnalogWalkApplied = nil, stickSpeedApplied = nil, walkByDefaultApplied = nil, aimPointApplied = nil,
  pistolAutoApplied = nil, selectionGuardsApplied = true, optionsApplied = {}, errors = 0 }

-- no file system paths in the log: a Lua error text names the script file with its full path (user name included); a path in
-- the CET mods folder is cut to "mods\...", the game folder prefix is dropped, a user profile path becomes "~" (same rules as
-- utpp_core M.ScrubPaths)
local function scrubPaths(s)
  s = tostring(s)
  if not string.find(s, "%a:[\\/]") then return s end
  s = string.gsub(s, "%a:[\\/][^\r\n\"']-([Mm]ods[\\/])", "%1")
  s = string.gsub(s, "%a:[\\/][^\r\n\"']-Cyberpunk 2077[\\/]", "")
  s = string.gsub(s, "%a:[\\/][Uu]sers[\\/][^\\/%s\"']+", "~")
  return (string.gsub(s, "%a:[\\/][^%s\"']*", "<path>"))
end

local function log(msg)
  local line = "[utpp_motion] " .. tostring(msg)
  if M.sink then M.sink(line) return end
  print(line)
  if Game ~= nil then pcall(function() Game.UTPPLogLine(scrubPaths(line)) end) end
end
M.log = log

-- api = { glue() -> object|nil, setEnabledGlobal(on) -> bool, nativeStatus() -> string|nil, havePlayer() -> bool }
-- (offline tests pass a mock)
local function defaultApi()
  local api = {}
  api.glue = function()
    local ok, s = pcall(function() return Game.GetScriptableSystemsContainer():Get("UTPPMotionGlue") end)
    if ok then return s end
    return nil
  end
  api.setEnabledGlobal = function(on)
    -- true = the call went through (the glue or, without it, the native was switched)
    local ok, accepted = pcall(function() return Game.UTPPMotionGlueSetEnabled(on) end)
    -- REDscript returns false when Glue is missing, even though it called the native.
    -- A false return therefore does not acknowledge an enabled Glue session.
    return ok and accepted == true
  end
  api.nativeStatus = function()
    local ok, s = pcall(function() return Game.UTPPGetMotionStatus() end)
    if ok and s ~= nil then return tostring(s) end
    return nil
  end
  api.havePlayer = function()
    local ok, p = pcall(Game.GetPlayer)
    return ok and p ~= nil
  end
  -- mm.idleBreaksWeapon "holster": the DLL's request (every 3 s of standing with the weapon out), the script-side gates and the game's
  -- own unequip request (as the quick slot "hide weapon" command); errors raise into the caller's pcall
  api.takeIdleHolster = function() return Game.UTPPTakeMMIdleHolster() == true end
  api.idleHolsterBlocked = function()
    local p = Game.GetPlayer()
    if p == nil or p:IsInCombat() or Game.GetMountedVehicle(p) ~= nil then return true end
    local ws = Game.GetWorkspotSystem()
    return ws ~= nil and ws:IsActorInWorkspot(p) == true
  end
  api.queueHolster = function()
    local p = Game.GetPlayer()
    local req = EquipmentSystemWeaponManipulationRequest.new()
    req.requestType = Enum.new("EquipmentManipulationAction", "UnequipWeapon")
    req.owner = p
    Game.GetScriptableSystemsContainer():Get("EquipmentSystem"):QueueRequest(req)
    return true
  end
  -- session diagnostics re-armed while the diagnostic logs are on (utpp_core core.diagnosticLogs); errors raise into the caller's pcall
  api.setVehicleVaultLog = function(on) return Game.UTPPSetVehicleVaultLog(on) end
  api.setFeetDiag = function(on) return Game.UTPPSetMMFeetDiag(on) end
  api.setJumpProbeLog = function(on) return Game.UTPPSetJumpProbeLog(on) end
  return api
end
M.api = nil
M.weaponOverrides = {}
M.overrideApplied = {}

local function callGlue(api, method, ...)
  local g = api.glue and api.glue() or nil
  if g == nil then return false, nil end
  local args = { ... }
  local unpackf = table.unpack or unpack -- CET = LuaJIT (5.1 unpack); 5.2+ table.unpack
  local ok, r = pcall(function() return g[method](g, unpackf(args)) end)
  if not ok or (method ~= "IsEnabled" and r == false) then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log(method .. " failed: " .. tostring(r)) end
    return false, nil
  end
  return true, r
end

-- Brings the glue in line with M.want. Returns a short result string (for the log / tests).
-- M.rt.applied = what this module last told the DLL (process lifetime: the DLL flag survives a session change).
-- Off and never switched on in this process: no game call at all (base untouched).
function M.Sync(api)
  api = api or M.api or defaultApi()
  M.api = api
  if not M.want.enabled then
    if M.rt.aimPointApplied == true then M.ApplyAimPoint(api, false) end -- the crosshair point never without the motion barrel loop
    M.StopScriptOptions(api)
    M.StopWalkByDefault(api)
    M.ApplyBodySettings(api) -- the game's height and body
    if M.rt.applied ~= true then return "off" end
    -- switch off: through the glue when it exists, else the script global (which falls back to the native)
    local ok = callGlue(api, "SetEnabled", false)
    if not ok and api.setEnabledGlobal then
      local okG, accepted = pcall(api.setEnabledGlobal, false)
      ok = okG and accepted == true
    end
    if not ok then return "disable-failed" end
    M.rt.applied = false
    M.rt.nativeOnly = false
    log("mm.motionDriver -> off")
    return "disabled"
  end
  if not (api.havePlayer and api.havePlayer()) then return "noplayer" end
  local okE, isOn = callGlue(api, "IsEnabled")
  if not okE then
    -- The global can switch a native without Glue, but it cannot supply overlay inputs.
    -- Never record this as an acknowledged, fully enabled motion session.
    if api.setEnabledGlobal then
      local okG, accepted = pcall(api.setEnabledGlobal, true)
      if okG and accepted == true then
        -- The global confirmed a native switch, but a Glue session is still unavailable.
        M.rt.nativeOnly = true
        return "enabled-global"
      end
    end
    return "noglue"
  end
  if isOn ~= true then -- off, or a fresh session's glue (starts disabled)
    callGlue(api, "SetPistolOneHand", M.want.pistol1h)
    M.rt.pistolAutoApplied = nil -- fresh Glue has its own policy state
    M.overrideApplied = {}
    M.ApplyPistolAuto(api)
    M.ApplyWeaponOverrides(api)
    -- A new session sends the aim flag again: forget the old acknowledgement before the settings
    -- are pushed. The settings go to the DLL BEFORE the glue enables it (these natives need only M.want.enabled, not an
    -- enabled glue), so its first enabled frame already runs with the wanted values and not with its own defaults. A failed
    -- enable returns below and the next Sync takes this whole branch again.
    M.rt.aimApplied = nil
    M.ApplyAimGameUpper(api)
    M.ApplySlide(api)
    M.ApplyOrientWarp(api)
    M.ApplySelectionGuards(api)
    M.ApplyPelvisYawTrim(api)
    M.ApplyShoulderNarrow(api)
    M.ApplyFeminineFigure(api)
    M.ApplyBodySettings(api)
    M.ApplyWalkSpeed(api)
    M.ApplyMinAnalogWalk(api)
    M.rt.stickSpeedApplied = nil -- a fresh session: the script system starts in its own mode, the mode is sent to it and to the DLL
    M.ApplyStickSpeed(api)
    M.rt.walkByDefaultApplied = nil -- sent for every session: it also resets the key state and the base pace
    M.ApplyWalkByDefault(api)
    M.ApplyBarrelLoop(api)
    M.ApplyLean(api)
    M.rt.optionsApplied = {}
    M.ApplyOptions(api)
    local ok = callGlue(api, "SetEnabled", true)
    if not ok then return "enable-failed" end
    M.rt.applied = true
    M.rt.nativeOnly = false
    -- a new player entity (load / respawn) creates a fresh glue whose reload diagnostic starts off; with the motion
    -- matching trace on, the RELOAD episode lines must keep coming (a session change silently dropped them)
    local okT, traceOn = pcall(function() return M.core and M.core.Effective and M.core.Effective("mm.trace") end)
    -- the diagnostic logs ("On for 5 minutes" / "On until switched off", core.diagnosticLogs) also re-arm the other session
    -- diagnostics (vehicle vault log, feet diagnostic, jump probe log) of the new session; each call in pcall, an api without the field
    -- (offline harness) skips it
    local okA, mode = pcall(function() return M.core and M.core.Effective and M.core.Effective("core.diagnosticLogs") end)
    local allOn = okA and (mode == "timed" or mode == "until")
    if ((okT and traceOn == true) or allOn) and callGlue(api, "SetReloadDiag", true) then
      log("reload diagnostic re-armed (" .. (allOn and "diagnostic logs on" or "mm.trace is on") .. ")")
    end
    if allOn then
      local function arm(fn)
        if type(fn) ~= "function" then return false end
        local ok, r = pcall(fn, true)
        return ok and r ~= false -- the script switches return false while their system is missing; FeetDiag returns nothing
      end
      local okV, okF, okJ = arm(api.setVehicleVaultLog), arm(api.setFeetDiag), arm(api.setJumpProbeLog)
      log(string.format("diagnostic logs: vehicle vault log %s, feet diagnostic %s, jump probe log %s",
        okV and "re-armed" or "unavailable", okF and "re-armed" or "unavailable", okJ and "re-armed" or "unavailable"))
    end
    log("mm.motionDriver -> on")
    return "enabled"
  end
  M.rt.applied = true
  M.rt.nativeOnly = false
  M.ApplyPistolAuto(api)
  M.ApplyWeaponOverrides(api)
  M.ApplyAimGameUpper(api)
  M.ApplySlide(api)
  M.ApplyOrientWarp(api)
  M.ApplySelectionGuards(api)
  M.ApplyPelvisYawTrim(api)
  M.ApplyShoulderNarrow(api)
  M.ApplyFeminineFigure(api)
  M.ApplyBodySettings(api)
  M.ApplyWalkSpeed(api)
  M.ApplyMinAnalogWalk(api)
  M.ApplyStickSpeed(api)
  M.ApplyWalkByDefault(api)
  M.ApplyBarrelLoop(api)
  M.ApplyLean(api)
  M.ApplyOptions(api)
  return "same"
end

function M.SetEnabled(on)
  M.want.enabled = on == true
  M.rt.sinceSync = M.SYNC_PERIOD -- check on the next frame
  return M.want.enabled
end

function M.SetPistolOneHand(on)
  M.want.pistol1h = on == true
  if M.want.enabled then
    local api = M.api or defaultApi()
    if api.havePlayer and api.havePlayer() then callGlue(api, "SetPistolOneHand", M.want.pistol1h) end
  end
  return M.want.pistol1h
end

function M.ApplyPistolAuto(api)
  if not M.want.enabled then return false end
  if M.rt.pistolAutoApplied == M.want.pistolAuto then return true end
  api = api or M.api or defaultApi()
  local ok = callGlue(api, "SetPistolAuto", M.want.pistolAuto)
  if not ok then return false end
  M.rt.pistolAutoApplied = M.want.pistolAuto
  return true
end
function M.SetPistolAuto(on, api)
  M.want.pistolAuto = on == true
  M.ApplyPistolAuto(api)
  return M.want.pistolAuto
end

local poseCodes = { auto = 0, ["1h"] = 2, ["2h"] = 3 }
function M.ApplyWeaponOverrides(api)
  if not M.want.enabled then return false end
  api = api or M.api or defaultApi()
  local all = true
  local records = {}
  for record in pairs(M.weaponOverrides) do records[#records + 1] = record end
  table.sort(records, function(a, b)
    local pa, pb = M.weaponOverrides[a], M.weaponOverrides[b]
    local clearA, clearB = pa.ready == "auto" and pa.aim == "auto", pb.ready == "auto" and pb.aim == "auto"
    if clearA ~= clearB then return clearA end -- release native slots before pending additions
    return a < b
  end)
  for _, record in ipairs(records) do
    local poses = M.weaponOverrides[record]
    local signature = poses.ready .. "/" .. poses.aim
    if M.overrideApplied[record] ~= signature then
      local ok, accepted
      if api.setWeaponPoseOverride then
        ok, accepted = pcall(api.setWeaponPoseOverride, record, poseCodes[poses.ready], poseCodes[poses.aim])
      else
        local valid, id = pcall(function() return TweakDBID.new(record) end)
        if valid then ok, accepted = callGlue(api, "SetWeaponPoseOverride", id, poseCodes[poses.ready], poseCodes[poses.aim]) end
      end
      if ok and accepted == true then M.overrideApplied[record] = signature else all = false end
    end
  end
  return all
end

function M.RegisterWeaponOverride(core, record)
  if type(record) ~= "string" or #record > 128 or not record:match("^[%w_.]+$") then return false end
  if M.weaponOverrides[record] then return true end
  local count = 0
  for _, poses in pairs(M.weaponOverrides) do
    if poses.ready ~= "auto" or poses.aim ~= "auto" then count = count + 1 end
  end
  if count >= 64 then return false end
  M.weaponOverrides[record] = { ready = "auto", aim = "auto" }
  for _, state in ipairs({ "ready", "aim" }) do
    local stateKey = state
    core.Register({ key = "mm.weapon." .. record .. "." .. stateKey, section = "motion", type = "choice", default = "auto",
      label = record .. " / " .. stateKey, choices = {{"auto", "Automatic"}, {"1h", "Pistol 1H"}, {"2h", "Pistol 2H"}},
      apply = function(v) M.weaponOverrides[record][stateKey] = v; M.ApplyWeaponOverrides() end })
  end
  return true
end
function M.SetWeaponPoseOverride(record, ready, aim)
  if poseCodes[ready] == nil or poseCodes[aim] == nil or not M.core then return false end
  if ready ~= "auto" or aim ~= "auto" then
    local count = 0
    for id, poses in pairs(M.weaponOverrides) do
      if id ~= record and (poses.ready ~= "auto" or poses.aim ~= "auto") then count = count + 1 end
    end
    if count >= 64 then return false end
  end
  if not M.RegisterWeaponOverride(M.core, record) then return false end
  M.core.Set("mm.weapon." .. record .. ".ready", ready)
  M.core.Set("mm.weapon." .. record .. ".aim", aim)
  return true
end

-- The native defaults to false. The acknowledgement cache is independent of the stored preference.
function M.ApplyAimGameUpper(api)
  if not M.want.enabled then return false end
  local v = M.want.aimGameUpper
  if M.rt.aimApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setAimGameUpper then
    ok, accepted = pcall(api.setAimGameUpper, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetMotionAimGameUpper(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.aimGameUpper: native call failed") end
    return false
  end
  M.rt.aimApplied = v
  log("mm.aimGameUpper -> " .. tostring(v) .. " (native call accepted)")
  return true
end
function M.SetAimGameUpper(on, api)
  local v = on == true
  M.want.aimGameUpper = v
  M.ApplyAimGameUpper(api)
  return M.want.aimGameUpper
end

-- The native is a process-lifetime DLL flag (default on): sent once while unknown, then only when the wanted value changes.
function M.ApplySlide(api)
  if not M.want.enabled then return false end
  local v = M.want.slide
  if M.rt.slideApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setSlide then
    ok, accepted = pcall(api.setSlide, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetMotionSlide(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.slide: native call failed") end
    return false
  end
  M.rt.slideApplied = v
  log("mm.slide -> " .. tostring(v) .. " (native call accepted)")
  return true
end
function M.SetSlide(on, api)
  local v = on == true
  M.want.slide = v
  M.ApplySlide(api)
  return M.want.slide
end

-- Same contract as the slide: a process-lifetime DLL flag (default on), sent once while unknown and then only when the wanted value changes.
function M.ApplyOrientWarp(api)
  if not M.want.enabled then return false end
  local v = M.want.orientWarp
  if M.rt.orientWarpApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setOrientWarp then
    ok, accepted = pcall(api.setOrientWarp, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetMotionOrientWarp(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.orientWarp: native call failed") end
    return false
  end
  M.rt.orientWarpApplied = v
  log("mm.orientWarp -> " .. tostring(v) .. " (native call accepted)")
  return true
end
function M.SetOrientWarp(on, api)
  local v = on == true
  M.want.orientWarp = v
  M.ApplyOrientWarp(api)
  return M.want.orientWarp
end

-- Selection churn guards as a group (developer option, A/B tests): a process-lifetime DLL flag that defaults to ON, so nothing is called
-- while the wanted value is on (the default).
function M.ApplySelectionGuards(api)
  if not M.want.enabled then return false end
  local v = M.want.selectionGuards
  if M.rt.selectionGuardsApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setSelectionGuards then
    ok, accepted = pcall(api.setSelectionGuards, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetMotionSelectionGuards(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.selectionGuards: native call failed") end
    return false
  end
  M.rt.selectionGuardsApplied = v
  log("mm.selectionGuards -> " .. tostring(v) .. " (native call accepted)")
  return true
end
function M.SetSelectionGuards(on, api)
  M.want.selectionGuards = on ~= false
  M.ApplySelectionGuards(api)
  return M.want.selectionGuards
end

-- Run pelvis yaw trim: a process-lifetime DLL value (default 2), same contract as the orientation warp: nothing is called while the
-- wanted value equals what the DLL holds. nil / non-numeric / NaN -> 0; otherwise clamped to -10 .. 10 (the native rejects more).
local function trimDeg(v)
  local x = tonumber(v)
  if x == nil or x ~= x then return 0 end
  if x < -10 then return -10 end
  if x > 10 then return 10 end
  return x
end
function M.ApplyPelvisYawTrim(api)
  if not M.want.enabled then return false end
  local v = M.want.pelvisYawTrim
  if M.rt.pelvisYawTrimApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setPelvisYawTrim then
    ok, accepted = pcall(api.setPelvisYawTrim, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetMotionPelvisYawTrim(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.pelvisYawTrim: native call failed") end
    return false
  end
  M.rt.pelvisYawTrimApplied = v
  log("mm.pelvisYawTrim -> " .. tostring(v) .. " (native call accepted)")
  return true
end
function M.SetPelvisYawTrim(v, api)
  M.want.pelvisYawTrim = trimDeg(v)
  M.ApplyPelvisYawTrim(api)
  return M.want.pelvisYawTrim
end

-- Female shoulder narrowing (cm per side): a process-lifetime DLL value (default 2.5 = MotionPose.hpp kFeminineShoulderAmount), same contract
-- as the pelvis trim: nothing is called while the wanted value equals what the DLL holds. nil / non-numeric / NaN -> 2.5; otherwise
-- clamped to 0 .. 5 (the setting body.shoulderWidthFemale maps onto it; the native rejects more).
M.SHOULDER_DEFAULT_CM = 2.5 -- cm per side at shoulderWidth 0 (= MotionPose.hpp kFeminineShoulderAmount, the DLL default)
M.SHOULDER_MAX_CM = 5       -- cm per side, the largest value of the native and of the console call (the setting reaches 4)
local function shoulderCm(v)
  local x = tonumber(v)
  if x == nil or x ~= x then return M.SHOULDER_DEFAULT_CM end
  if x < 0 then return 0 end
  if x > M.SHOULDER_MAX_CM then return M.SHOULDER_MAX_CM end
  return x
end
-- Shoulder width setting (cm, both shoulders together, - = narrower) -> narrowing in cm per side. nil / non-numeric / NaN -> 0
-- (the current look); clamped to -5 .. 5 and snapped to 0.001 cm, so a slider value a float step away from 0 still sends nothing
-- (exactly 2.5 = the DLL default: the pose stays byte-identical).
local function shoulderWidthCm(v)
  local x = tonumber(v)
  if x == nil or x ~= x then return 0 end
  if x < -5 then x = -5 elseif x > 5 then x = 5 end
  x = math.floor(x * 1000 + 0.5) / 1000
  if x == 0 then x = 0 end -- -0 -> 0
  return x
end
function M.ShoulderNarrowFromWidth(width)
  return M.SHOULDER_DEFAULT_CM - shoulderWidthCm(width) / 2
end
function M.ApplyShoulderNarrow(api)
  if not M.want.enabled then return false end
  local v = M.want.shoulderNarrow
  if M.rt.shoulderNarrowApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setShoulderNarrow then
    ok, accepted = pcall(api.setShoulderNarrow, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetMotionShoulderNarrow(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("body.shoulderWidthFemale: shoulder narrowing native call failed") end
    return false
  end
  M.rt.shoulderNarrowApplied = v
  log("body.shoulderWidthFemale: shoulder narrowing -> " .. tostring(v) .. " cm per side (native call accepted)")
  return true
end
function M.SetShoulderNarrow(v, api)
  M.want.shoulderNarrow = shoulderCm(v)
  M.ApplyShoulderNarrow(api)
  return M.want.shoulderNarrow
end
-- Body height (body.statureFemale / body.statureMale): both bodies in one call (the DLL knows which one V is). The sliders count from
-- M.HEIGHT_ZERO_CM, the DLL gets centimetres against the game's height. A process-lifetime DLL value, 0 / 0 at the start: nothing is called
-- while it holds the wanted pair. With motion off the game's height is sent, 0 / 0.
-- nil / non-numeric / NaN -> 0; the slider value is clamped to -10 .. 10 and snapped to 0.001 cm.
M.HEIGHT_MAX_CM = 10
M.HEIGHT_ZERO_CM = { female = 7.5, male = 10 } -- the height at 0 of the sliders, cm against the game's height
local function heightCm(v)
  local x = tonumber(v)
  if x == nil or x ~= x then return 0 end
  if x < -M.HEIGHT_MAX_CM then x = -M.HEIGHT_MAX_CM elseif x > M.HEIGHT_MAX_CM then x = M.HEIGHT_MAX_CM end
  x = math.floor(x * 1000 + 0.5) / 1000
  if x == 0 then x = 0 end -- -0 -> 0
  return x
end
function M.ApplyBodyHeight(api)
  local on = M.want.enabled == true
  local f = on and M.HEIGHT_ZERO_CM.female + M.want.heightFemale or 0
  local m = on and M.HEIGHT_ZERO_CM.male + M.want.heightMale or 0
  if M.rt.heightFemaleApplied == f and M.rt.heightMaleApplied == m then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setBodyHeight then
    ok, accepted = pcall(api.setBodyHeight, f, m)
  else
    ok, accepted = pcall(function() return Game.UTPPSetBodyHeight(f, m) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("body height: native call failed") end
    return false
  end
  M.rt.heightFemaleApplied, M.rt.heightMaleApplied = f, m
  log("body height against the game's: female " .. tostring(f) .. " cm, male " .. tostring(m) .. " cm ("
    .. (on and "sliders " .. tostring(M.want.heightFemale) .. " / " .. tostring(M.want.heightMale) or "motion matching off")
    .. ", native call accepted)")
  return true
end
function M.SetBodyHeight(body, v, api)
  local key = body == "male" and "heightMale" or "heightFemale"
  M.want[key] = heightCm(v)
  M.ApplyBodyHeight(api)
  return M.want[key]
end
-- Feminine figure (mm.feminineFigure, default on = the DLL default: nothing is called while the wanted value is what the DLL has).
function M.ApplyFeminineFigure(api)
  if not M.want.enabled then return false end
  local v = M.want.feminineFigure
  if M.rt.feminineFigureApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setFeminineFigure then
    ok, accepted = pcall(api.setFeminineFigure, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetMotionFeminineFigure(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.feminineFigure: native call failed") end
    return false
  end
  M.rt.feminineFigureApplied = v
  log("mm.feminineFigure: feminine figure -> " .. tostring(v) .. " (native call accepted)")
  return true
end
function M.SetFeminineFigure(v, api)
  M.want.feminineFigure = v ~= false
  M.ApplyFeminineFigure(api)
  return M.want.feminineFigure
end
-- Body shape and body figure (the other rows of the body pages): one native call per group with all its values, female and male. The same
-- contract as the height: process-lifetime DLL values, nothing is called while the DLL holds the wanted ones, 0 with motion off, a refused
-- call is not recorded and is sent again at the next sync. What the DLL holds is not known until the first accepted call (the scripts may
-- have been loaded again), so with motion on every group is sent once, also at 0; motion that was never on makes no call.
-- nil / non-numeric / NaN / beyond any range -> 0; the DLL limits the range.
M.BODY_GROUPS = {
  { name = "body shape", api = "setBodyGirth", fields = { "widthFemale", "depthFemale", "waistFemale", "lengthFemale", "widthMale", "depthMale", "waistMale", "lengthMale" },
    send = function(wf, df, sf, lf, wm, dm, sm, lm) return Game.UTPPSetBodyGirth(wf, df, sf, lf, wm, dm, sm, lm) end },
  { name = "body figure", api = "setBodyFigure", fields = { "shoulderWidthFemale", "shoulderWidthMale", "armDistanceFemale", "armDistanceMale" },
    send = function(sf, sm, af, am) return Game.UTPPSetBodyFigure(sf, sm, af, am) end },
}
for _, g in ipairs(M.BODY_GROUPS) do
  for _, field in ipairs(g.fields) do M.want.body[field] = 0 end
end
function M.ApplyBodyGroup(g, api)
  if M.want.enabled ~= true and M.rt.bodyApplied[g.fields[1]] == nil then return true end
  local values, same = {}, true
  for i, field in ipairs(g.fields) do
    values[i] = M.want.enabled == true and M.want.body[field] or 0
    same = same and values[i] == M.rt.bodyApplied[field]
  end
  if same then return true end
  api = api or M.api
  local ok, accepted = pcall(api and api[g.api] or g.send, (table.unpack or unpack)(values))
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log(g.name .. ": native call failed") end
    return false
  end
  local text = {}
  for i, field in ipairs(g.fields) do
    M.rt.bodyApplied[field] = values[i]
    if values[i] ~= 0 then text[#text + 1] = field .. " " .. tostring(values[i]) end
  end
  log(g.name .. " -> " .. (#text > 0 and table.concat(text, ", ") or "default") .. " (native call accepted)")
  return true
end
-- Natural body proportions (body.ownProportions, default on; the DLL starts with off): off with motion off, sent once like the groups.
function M.ApplyOwnProportions(api)
  if M.want.enabled ~= true and M.rt.ownProportionsApplied == nil then return true end
  local v = M.want.enabled == true and M.want.ownProportions
  if M.rt.ownProportionsApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setOwnProportions then
    ok, accepted = pcall(api.setOwnProportions, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetOwnProportions(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("body.ownProportions: native call failed") end
    return false
  end
  M.rt.ownProportionsApplied = v
  log("body.ownProportions -> " .. tostring(v) .. " (native call accepted)")
  return true
end
function M.SetOwnProportions(v, api)
  M.want.ownProportions = v ~= false
  M.ApplyOwnProportions(api)
  return M.want.ownProportions
end
-- Everything of the body pages that also acts with motion off (0 / off then): every branch of Sync calls this one.
function M.ApplyBodySettings(api)
  M.ApplyBodyHeight(api)
  M.ApplyOwnProportions(api)
  for _, g in ipairs(M.BODY_GROUPS) do M.ApplyBodyGroup(g, api) end
end
-- One slider of the body shape or the body figure (field = "widthFemale", "armDistanceMale", ...); returns the wanted value.
function M.SetBodyValue(field, v, api)
  for _, g in ipairs(M.BODY_GROUPS) do
    for _, f in ipairs(g.fields) do
      if f == field then
        local x = tonumber(v)
        if x == nil or x ~= x or math.abs(x) > 1000 then x = 0 end
        x = math.floor(x * 1000 + 0.5) / 1000
        if x == 0 then x = 0 end -- -0 -> 0
        M.want.body[field] = x
        M.ApplyBodyGroup(g, api)
        if field == "shoulderWidthFemale" then M.SetShoulderNarrow(M.ShoulderNarrowFromWidth(x), api) end
        return x
      end
    end
  end
  return nil
end
-- "Reset body" of one body ("Female" / "Male"): its sliders go back to 0 and the switch turns itself off. The call that switched it on
-- writes the settings file once, afterwards.
M.BODY_SLIDERS = { "stature", "length", "shoulderWidth", "width", "depth", "waist", "armDistance" }
function M.ResetBody(core, body)
  for _, name in ipairs(M.BODY_SLIDERS) do core.Set("body." .. name .. body, 0, { noSave = true }) end
  core.Set("body.reset" .. body, false, { noSave = true })
end

-- Walk toggle speed (mm.walkToggleSpeed): the same contract as the trims (process-lifetime DLL value, default 1.9, 0 = off, nothing called while
-- the wanted value equals what the DLL holds, only while motion is on). nil / non-numeric / NaN -> 0; otherwise clamped to 0 .. 3.5 (the native
-- rejects more).
local function walkSpeedMs(v)
  local x = tonumber(v)
  if x == nil or x ~= x then return 0 end
  if x < 0 then return 0 end
  if x > 3.5 then return 3.5 end
  return x
end
function M.ApplyWalkSpeed(api)
  if not M.want.enabled then return false end
  local v = M.want.walkSpeed
  if M.rt.walkSpeedApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setWalkSpeed then
    ok, accepted = pcall(api.setWalkSpeed, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetMotionWalkSpeed(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.walkToggleSpeed: native call failed") end
    return false
  end
  M.rt.walkSpeedApplied = v
  log("mm.walkToggleSpeed -> " .. tostring(v) .. " (native call accepted)")
  return true
end
function M.SetWalkSpeed(v, api)
  M.want.walkSpeed = walkSpeedMs(v)
  M.ApplyWalkSpeed(api)
  return M.want.walkSpeed
end

-- Minimum analog walk speed (mm.minAnalogWalkSpeed): the same contract as the walk speed (process-lifetime DLL value, default 0.82, 0 = off,
-- nothing called while the wanted value equals what the DLL holds, only while motion is on). nil / non-numeric / NaN -> 0; otherwise clamped
-- to 0 .. 1.6 (the native rejects more).
local function minAnalogWalkMs(v)
  local x = tonumber(v)
  if x == nil or x ~= x then return 0 end
  if x < 0 then return 0 end
  if x > 1.6 then return 1.6 end
  return x
end
function M.ApplyMinAnalogWalk(api)
  if not M.want.enabled then return false end
  local v = M.want.minAnalogWalk
  if M.rt.minAnalogWalkApplied == v then return true end
  api = api or M.api
  local ok, accepted
  if api and api.setMinAnalogWalk then
    ok, accepted = pcall(api.setMinAnalogWalk, v)
  else
    ok, accepted = pcall(function() return Game.UTPPSetMotionMinAnalogWalk(v) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.minAnalogWalkSpeed: native call failed") end
    return false
  end
  M.rt.minAnalogWalkApplied = v
  log("mm.minAnalogWalkSpeed -> " .. tostring(v) .. " (native call accepted)")
  return true
end
function M.SetMinAnalogWalk(v, api)
  M.want.minAnalogWalk = minAnalogWalkMs(v)
  M.ApplyMinAnalogWalk(api)
  return M.want.minAnalogWalk
end

-- Stick speed model (mm.stickSpeed): "fixed" = walk speed below the stick 0.7, run speed from 0.7, the crouch speed in a crouch
-- (script UTPPUpdateStickSpeed, one MaxSpeed multiplier); "analog" = the game speed follows the stick (with the minimum walk speed).
-- The mode lives in a script system of the game session (UTPPStickSpeedState, analog in a fresh session): Sync re-sends it when a
-- new session's glue starts, otherwise only when the wanted mode differs from what was acknowledged. Only while motion is on.
M.STICK_SPEED_MODES = { analog = 0, fixed = 1 }
local function stickSpeedMode(v)
  if v == "analog" then return "analog" end
  return "fixed"
end
function M.ApplyStickSpeed(api)
  if not M.want.enabled then return false end
  local v = M.want.stickSpeed
  if M.rt.stickSpeedApplied == v then return true end
  api = api or M.api
  local mode = M.STICK_SPEED_MODES[v]
  local ok, accepted
  if api and api.setStickSpeed then
    ok, accepted = pcall(api.setStickSpeed, mode)
  else
    ok, accepted = pcall(function() return Game.UTPPSetStickSpeedMode(mode) end)
  end
  if not ok or accepted ~= true then
    -- no game session yet (the script answers false): retried on the next Sync, not counted as an error
    if not ok then
      M.rt.errors = M.rt.errors + 1
      if M.rt.errors <= 3 then log("mm.stickSpeed: script call failed") end
    end
    return false
  end
  -- the motion driver's prediction follows the same model (native UTPPSetMotionStickSpeedMode); a missing native (older DLL) keeps
  -- the script mode, logged once per change
  local okN, acceptedN
  if api and api.setMotionStickSpeed then
    okN, acceptedN = pcall(api.setMotionStickSpeed, mode)
  else
    okN, acceptedN = pcall(function() return Game.UTPPSetMotionStickSpeedMode(mode) end)
  end
  if not okN or acceptedN ~= true then log("mm.stickSpeed: motion driver call failed") end
  M.rt.stickSpeedApplied = v
  log("mm.stickSpeed -> " .. v)
  return true
end
function M.SetStickSpeed(v, api)
  M.want.stickSpeed = stickSpeedMode(v)
  M.ApplyStickSpeed(api)
  return M.want.stickSpeed
end

-- Walk by default (mm.walkByDefault): on the keyboard V walks, the sprint key held = run, pressed twice and held = sprint (native
-- UTPPSetDefaultPace 1 / 0, script utpp_default_pace.reds). The DLL keeps the key state and the base pace the walk toggle key flips; a fresh
-- session sends the value again, which resets both. Only while motion is on (the script rules apply only then).
function M.ApplyWalkByDefault(api)
  if not M.want.enabled then return false end
  local v = M.want.walkByDefault
  if M.rt.walkByDefaultApplied == v then return true end
  api = api or M.api
  local mode = v and 1 or 0
  local ok, accepted
  if api and api.setDefaultPace then
    ok, accepted = pcall(api.setDefaultPace, mode)
  else
    ok, accepted = pcall(function() return Game.UTPPSetDefaultPace(mode) end)
  end
  if not ok or accepted ~= true then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.walkByDefault: native call failed") end
    return false
  end
  M.rt.walkByDefaultApplied = v
  log("mm.walkByDefault -> " .. (v and "on" or "off"))
  return true
end
-- motion off: the script rules only follow the third-person body, so the value is taken back (Sync sends it again when motion comes on)
function M.StopWalkByDefault(api)
  if M.rt.walkByDefaultApplied ~= true then return end
  local ok, accepted
  if api and api.setDefaultPace then
    ok, accepted = pcall(api.setDefaultPace, 0)
  else
    ok, accepted = pcall(function() return Game.UTPPSetDefaultPace(0) end)
  end
  if ok and accepted == true then M.rt.walkByDefaultApplied = nil end
end
function M.SetWalkByDefault(v, api)
  M.want.walkByDefault = v == true
  M.ApplyWalkByDefault(api)
  return M.want.walkByDefault
end

-- Barrel pitch loop + crosshair point (mm.aimAtCrosshair). The DLL loop: the same contract as the trims (DLL default on, called only
-- while motion is on and the wanted value differs from what the DLL holds). The crosshair point of utpp_camera (CM.AIM_POINT, shipped
-- off) follows the ACKNOWLEDGED loop: on only with motion on + setting on + native accepted, off otherwise; recomputed on every call.
-- api.cameraModule() (offline tests) or GetMod("utpp_camera"); a missing / older camera module keeps P off and is retried next Sync.
local function cameraModule(api)
  if api and api.cameraModule then return api.cameraModule() end
  if type(GetMod) ~= "function" then return nil end
  local ok, m = pcall(GetMod, "utpp_camera")
  if ok and type(m) == "table" then return m end
  return nil
end
function M.ApplyAimPoint(api, on)
  on = on == true
  if M.rt.aimPointApplied == on then return true end
  local cam = cameraModule(api or M.api)
  if cam == nil or type(cam.SetAimPoint) ~= "function" then return false end
  local ok, r = pcall(cam.SetAimPoint, on)
  if not ok or r ~= on then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.aimAtCrosshair: utpp_camera SetAimPoint failed: " .. tostring(r)) end
    return false
  end
  M.rt.aimPointApplied = on
  log("mm.aimAtCrosshair: crosshair aim point (utpp_camera) -> " .. (on and "on" or "off"))
  return true
end
function M.ApplyBarrelLoop(api)
  api = api or M.api
  local nativeOk = true
  if M.want.enabled and M.rt.barrelLoopApplied ~= M.want.barrelLoop then
    local v = M.want.barrelLoop
    local ok, accepted
    if api and api.setBarrelLoop then
      ok, accepted = pcall(api.setBarrelLoop, v)
    else
      ok, accepted = pcall(function() return Game.UTPPSetMotionBarrelLoop(v) end)
    end
    if not ok or accepted ~= true then
      nativeOk = false
      M.rt.errors = M.rt.errors + 1
      if M.rt.errors <= 3 then log("mm.aimAtCrosshair: native call failed") end
    else
      M.rt.barrelLoopApplied = v
      log("mm.aimAtCrosshair -> " .. tostring(v) .. " (native call accepted)")
    end
  end
  M.ApplyAimPoint(api, M.want.enabled and M.want.barrelLoop and nativeOk and M.rt.barrelLoopApplied == true)
  return nativeOk
end
function M.SetBarrelLoop(v, api)
  M.want.barrelLoop = v == true
  M.ApplyBarrelLoop(api)
  return M.want.barrelLoop
end

-- Lean: three process-lifetime DLL values (defaults on / on / scales 0.2, 0.2); lean, head lean and the scales are sent once while
-- unknown; afterwards each only when the wanted value changes.
local unpackArgs = table.unpack or unpack
local function leanCall(api, field, native, ...)
  local ok, accepted
  local args = { ... }
  if api and api[field] then
    ok, accepted = pcall(api[field], unpackArgs(args))
  else
    ok, accepted = pcall(function() return Game[native](unpackArgs(args)) end)
  end
  if not ok or accepted == false then
    M.rt.errors = M.rt.errors + 1
    if M.rt.errors <= 3 then log("mm.lean: native call " .. native .. " failed") end
    return false
  end
  return true
end
function M.ApplyLean(api)
  if not M.want.enabled then return false end
  api = api or M.api
  local all = true
  if M.rt.leanApplied ~= M.want.lean then
    if leanCall(api, "setLean", "UTPPSetMotionLean", M.want.lean) then
      M.rt.leanApplied = M.want.lean
      log("mm.lean -> " .. tostring(M.want.lean) .. " (native call accepted)")
    else all = false end
  end
  if M.rt.leanHeadApplied ~= M.want.leanHead then
    if leanCall(api, "setLeanHead", "UTPPSetMotionLeanHead", M.want.leanHead) then
      M.rt.leanHeadApplied = M.want.leanHead
      log("mm.leanHead -> " .. tostring(M.want.leanHead) .. " (native call accepted)")
    else all = false end
  end
  if M.rt.leanScaleApplied ~= M.want.leanScale or M.rt.leanHeadScaleApplied ~= M.want.leanHeadScale then
    -- one native call carries both amounts: (torso scale, head scale)
    if leanCall(api, "setLeanParams", "UTPPSetMotionLeanParams", M.want.leanScale, M.want.leanHeadScale) then
      M.rt.leanScaleApplied = M.want.leanScale
      M.rt.leanHeadScaleApplied = M.want.leanHeadScale
      log("mm.leanScale -> " .. tostring(M.want.leanScale) .. ", leanHeadScale -> " .. tostring(M.want.leanHeadScale) .. " (native call accepted)")
    else all = false end
  end
  return all
end
function M.SetLean(on, api)
  M.want.lean = on == true
  M.ApplyLean(api)
  return M.want.lean
end
function M.SetLeanHead(on, api)
  M.want.leanHead = on == true
  M.ApplyLean(api)
  return M.want.leanHead
end
-- nil / non-numeric / NaN -> 1.0 (the default); otherwise clamped to 0 .. 2 (the native rejects values outside that range)
local function leanAmount(v)
  local x = tonumber(v)
  if x == nil or x ~= x then return 1.0 end
  if x < 0 then return 0.0 end
  if x > 2 then return 2.0 end
  return x
end
function M.SetLeanScale(v, api)
  M.want.leanScale = leanAmount(v)
  M.ApplyLean(api)
  return M.want.leanScale
end
function M.SetLeanHeadScale(v, api)
  M.want.leanHeadScale = leanAmount(v)
  M.ApplyLean(api)
  return M.want.leanHeadScale
end

-- Optional motion behaviours, DLL defaults = the setting defaults: setting key -> want field, native, argument conversion. Sent again whenever the
-- wanted value differs from the last accepted one (a fresh session sends all of them before the glue is enabled).
M.OPTIONS = {
  { want = "aimWorldSmooth", field = "setAimWorldSmoothing", native = "UTPPSetMMAimWorldSmoothing", hz = 12 },
  { want = "neutralAim", field = "setNeutralAimOffset", native = "UTPPSetMMNeutralAimOffset" },
  { want = "pelvisPlacement", field = "setPelvisPlacement", native = "UTPPSetMMPelvisPlacement" },
  { want = "bodyHeightSmooth", field = "setBodyHeightSmooth", native = "UTPPSetMMBodyHeightSmooth" },
  { want = "groundFeet", field = "setGroundFeet", native = "UTPPSetMMGroundFeet" },
  { want = "stairSteps", field = "setStairSteps", native = "UTPPSetMMStairSteps" },
  { want = "handBackBlend", field = "setHandBackBlend", native = "UTPPSetMMHandBackBlend" },
  { want = "stepDownReach", field = "setStepDownReach", native = "UTPPSetMMStepDownReach" },
  { want = "farJumpGravity", field = "setFarJumpGravity", native = "UTPPSetMMFarJumpGravity" },
  { want = "capsuleForecast", field = "setCapsuleForecast", native = "UTPPSetMMCapsuleForecast" },
  { want = "aimRotation", field = "setAimRotation", native = "UTPPSetMMAimRotation" },
  { want = "leanCoverage", field = "setLeanCoverage", native = "UTPPSetMotionLeanCoverage",
    arg = function(v) return v == "wide" and 1 or 0 end },
  { want = "idleBreaks", field = "setIdleBreaks", native = "UTPPSetMMIdleBreaks",
    arg = function(v) return v == "relaxed" and 2 or (v == "neutral" and 1 or 0) end },
  { want = "idleBreaksWeapon", field = "setIdleBreaksWeapon", native = "UTPPSetMMIdleBreaksWeapon",
    arg = function(v) return v == "always" and 0 or (v == "holster" and 2 or 1) end },
  { want = "strideWarp", field = "setStrideWarp", native = "UTPPSetMMStrideWarp" },
  { want = "firmFeet", field = "setFirmFeet", native = "UTPPSetMMFirmFeet" },
  { want = "footYawLock", field = "setFootYawLock", native = "UTPPSetMMFootYawLock" },
  { want = "turnFootPin", field = "setTurnFootPin", native = "UTPPSetMMTurnFootPin" },
  { want = "aimRootAccumulate", field = "setAimRootAccumulate", native = "UTPPSetMMAimRootAccumulate" },
  { want = "overlayInertialSwitch", field = "setOverlayInertialSwitch", native = "UTPPSetMMOverlayInertialSwitch" },
  { want = "fastTurnExit", field = "setFastTurnExit", native = "UTPPSetMMFastTurnExit" },
  { want = "travJumpStartGround", field = "setTravJumpStartGround", native = "UTPPSetMMTraversalJumpStartGround" },
  { want = "travRejectedFallback", field = "setTravRejectedFallback", native = "UTPPSetMMTraversalRejectedFallback" },
  { want = "travFinishClip", field = "setTravFinishClip", native = "UTPPSetMMTraversalFinishClip" },
  { want = "travObstacleContact", field = "setTravObstacleContact", native = "UTPPSetMMTraversalObstacleContact" },
  { want = "travTrueDepthVault", field = "setTravTrueDepthVault", native = "UTPPSetMMTraversalTrueDepthVault" },
  { want = "travDropVaultFinish", field = "setTravDropVaultFinish", native = "UTPPSetMMTraversalDropVaultFinish" },
  { want = "travKeepFacing", field = "setTravKeepFacing", native = "UTPPSetMMTraversalKeepFacing" },
  { want = "travExitKeepPace", field = "setTravExitKeepPace", native = "UTPPSetMMTraversalExitKeepPace" },
  { want = "travSlideSide", field = "setTravSlideSide", native = "UTPPSetMMTraversalSlideSide",
    arg = function(v) return v == "auto" and 1 or 0 end },
  { want = "travNoClipVault", field = "setTravNoClipVault", native = "UTPPSetMMTraversalNoClipVault" },
  { want = "travHoodSlide", field = "setTravHoodSlide", native = "UTPPSetMMTraversalHoodSlide" },
  -- script = held by the game scripts, not by the DLL: they act without the motion driver, so they are switched off with it
  { want = "travObstacleReach", field = "setTravObstacleReach", native = "UTPPSetObstacleReach", script = true },
  { want = "travDropVault", field = "setTravDropVault", native = "UTPPSetDropVault", script = true },
  { want = "steadyAirPicks", field = "setSteadyAirPicks", native = "UTPPSetMMSteadyAirPicks" },
  { want = "keepStanceOnDraw", field = "setKeepStanceOnDraw", native = "UTPPSetMMKeepStanceOnDraw" },
  { want = "uprightPosture", field = "setUprightPosture", native = "UTPPSetMMUprightPosture" },
  { want = "naturalStance", field = "setNaturalStance", native = "UTPPSetMMNaturalStance" },
}
-- one option call; returns ok (no error), accepted (false = refused: a missing system or a refusing native)
local function sendOption(api, o, v)
  local a = o.arg and o.arg(v) or (v == true)
  if api and api[o.field] then return pcall(api[o.field], a, o.hz) end
  if Game == nil then return false, nil end -- offline harness without the native: nothing to send
  return pcall(function() if o.hz then return Game[o.native](a, o.hz) end return Game[o.native](a) end)
end
-- The script-side options that this module switched on are switched off (a refused call is tried again on the next sync).
function M.StopScriptOptions(api)
  for _, o in ipairs(M.OPTIONS) do
    if o.script and M.rt.optionsApplied[o.want] == true then
      local ok, accepted = sendOption(api, o, false)
      if ok and accepted ~= false then
        M.rt.optionsApplied[o.want] = nil
        log("mm." .. o.want .. " -> false (motion driver off)")
      end
    end
  end
end
function M.ApplyOptions(api)
  if not M.want.enabled then return false end
  api = api or M.api
  local all = true
  for _, o in ipairs(M.OPTIONS) do
    local v = M.want[o.want]
    if M.rt.optionsApplied[o.want] ~= v then
      local ok, accepted = sendOption(api, o, v)
      if ok and accepted ~= false then
        M.rt.optionsApplied[o.want] = v
        log("mm." .. o.want .. " -> " .. tostring(v))
      else
        all = false
      end
    end
  end
  return all
end
function M.SetOption(name, v, api)
  M.want[name] = v
  M.ApplyOptions(api)
  return M.want[name]
end

function M.Status(api)
  api = api or M.api or defaultApi()
  local ok, s = callGlue(api, "Status")
  if ok and s ~= nil then return tostring(s) end
  local n = api.nativeStatus and api.nativeStatus() or nil
  return "glue unavailable | " .. tostring(n or "native status unavailable")
end

-- Registers the UTPP-tab settings (utpp_core public API, as utpp_bodyturn.RegisterSettings). Offline tests pass a mock.
function M.RegisterSettings(core)
  M.core = core
  core.RegisterSection("motion", "Motion set (advanced)")
  core.Register({ key = "mm.motionDriver", section = "motion", type = "bool", default = true,
    label = "Player motion driver",
    desc = "Experimental motion driver with overlays (Rifle / Pistol / Injured) and the female / male V database. Off = the current motion matching (base) unchanged.",
    apply = function(v) M.SetEnabled(v == true) end })
  core.Register({ key = "mm.pistol1h", section = "motion", type = "bool", default = true,
    label = "motion: fallback / manual one-handed pistol pose",
    desc = "Used for unknown or conflicting model tags, or when automatic pistol poses are off.",
    apply = function(v) M.SetPistolOneHand(v == true) end })
  core.Register({ key = "mm.pistolAuto", section = "motion", type = "bool", default = true,
    label = "motion: automatic pistol poses",
    desc = "Recognizes weapon model tags and selects separate Ready/Aim poses; unknown models use the fallback.",
    apply = function(v) M.SetPistolAuto(v == true) end })
  core.Register({ key = "mm.aimGameUpper", section = "motion", type = "bool", default = false,
    label = "motion: game upper body while aiming",
    desc = "While aiming a gun, the upper body comes from the game with the aim correction. Off (default) = the motion aim pose and the motion aim offset.",
    apply = function(v) M.SetAimGameUpper(v == true) end })
  core.Register({ key = "mm.slide", section = "motion", type = "bool", default = true,
    label = "motion: sprint slide (experimental)",
    desc = "Plays the slide animations when V slides from a sprint. Needs a motion database with slide data (status: slideBundle=1); otherwise it does nothing.",
    apply = function(v) M.SetSlide(v == true) end })
  core.Register({ key = "mm.orientWarp", section = "animation", type = "bool", default = true,
    label = "motion: orientation warp (run circles, experimental)",
    desc = "While V runs a circle, turns the pelvis and torso onto the path of motion instead of the outside of the turn (orientation warping). Only running loops on the ground; aiming, weapons, air, crouch, slide and straight running are untouched.",
    apply = function(v) M.SetOrientWarp(v == true) end })
  -- the body pages (utpp_core LAYOUT): the sliders of a body are registered before its reset switch, so a slider that was changed
  -- together with the switch goes back to 0 as well
  core.Register({ key = "body.ownProportions", section = "animation", type = "bool", default = true,
    label = "Natural body proportions",
    desc = "Female V gets the bone lengths of her own body, both bodies get their shoulders in the right place and a "
      .. "slimmer figure. On (default); off = earlier versions: longer arms, wider shoulders and the game's body "
      .. "width.",
    apply = function(v) M.SetOwnProportions(v) end })
  core.Register({ key = "body.statureFemale", section = "animation", type = "float", default = 0, min = -10, max = 10, step = 0.5,
    label = "Female V: height (cm)",
    desc = "Height in third person. 0 = about 186.5 cm (default), -7.5 = about 179 cm, the game's height, always used "
      .. "in vehicles. Taller also means wider; for taller only, use body length. Shows when you are back in the game.",
    apply = function(v) M.SetBodyHeight("female", v) end })
  core.Register({ key = "body.lengthFemale", section = "animation", type = "float", default = 0, min = -3, max = 3, step = 0.5,
    label = "Female V: body length (%)",
    desc = "Makes female V taller or shorter without getting wider or slimmer. 1 % is about 1.8 cm. 0 = default, also "
      .. "used in vehicles.",
    apply = function(v) M.SetBodyValue("lengthFemale", v) end })
  core.Register({ key = "body.shoulderWidthFemale", section = "animation", type = "float", default = 0, min = -3, max = 5, step = 0.5,
    label = "Female V: shoulder width (cm)",
    desc = "Moves both shoulders in or out. Below 0 = narrower, 0 = default, above 0 = wider. The hands stay on the "
      .. "weapon. Not in vehicles.",
    apply = function(v) M.SetBodyValue("shoulderWidthFemale", v) end })
  core.Register({ key = "body.widthFemale", section = "animation", type = "float", default = 0, min = -4, max = 12, step = 0.5,
    label = "Female V: body width (%)",
    desc = "Slimmer or wider, seen from the front: chest, hips, arms and legs. 0 = default, 6 = the game's width; with "
      .. "Natural body proportions off, 0 is the game's width and above 6 changes nothing. Not in vehicles.",
    apply = function(v) M.SetBodyValue("widthFemale", v) end })
  core.Register({ key = "body.depthFemale", section = "animation", type = "float", default = 0, min = -6, max = 12, step = 0.5,
    label = "Female V: body depth (%)",
    desc = "Thinner or thicker, seen from the side. 0 = default, 6 = the game's depth; with Natural body proportions "
      .. "off, 0 is the game's depth and above 6 changes nothing. Head, hands and feet do not change. Not in vehicles.",
    apply = function(v) M.SetBodyValue("depthFemale", v) end })
  core.Register({ key = "body.waistFemale", section = "animation", type = "float", default = 0, min = -4, max = 14, step = 0.5,
    label = "Female V: waist (%)",
    desc = "Only the waist, narrower or wider. 0 = default, 8 = the game's waist if width and depth are at 6; with "
      .. "Natural body proportions off, 0 is the game's waist and above 6 changes nothing. Not in vehicles.",
    apply = function(v) M.SetBodyValue("waistFemale", v) end })
  core.Register({ key = "body.armDistanceFemale", section = "animation", type = "float", default = 0, min = -1, max = 7, step = 0.5,
    label = "Female V: arm distance (degrees)",
    desc = "How far the arms hang away from the body while the hands are free. Below 0 = closer, 0 = default, above 0 = "
      .. "further away. 1 degree moves each hand by about 1 cm. Works only with Natural body proportions on.",
    apply = function(v) M.SetBodyValue("armDistanceFemale", v) end })
  core.Register({ key = "mm.feminineFigure", section = "animation", type = "bool", default = true,
    label = "Female V: feminine figure",
    desc = "Used only while Natural body proportions is off: sloping shoulders and arms close to the body for the wider "
      .. "figure of earlier versions. On (default); off = level shoulders and arms a little further out.",
    apply = function(v) M.SetFeminineFigure(v) end })
  core.Register({ key = "body.resetFemale", section = "animation", type = "bool", default = false,
    label = "Female V: reset body",
    desc = "Switch this on and go back to the game: all female V sliders above return to 0 and this switch turns itself "
      .. "off. The other V and all other settings stay as they are.",
    apply = function(v) if v == true then M.ResetBody(core, "Female") end end })
  core.Register({ key = "body.statureMale", section = "animation", type = "float", default = 0, min = -10, max = 10, step = 0.5,
    label = "Male V: height (cm)",
    desc = "Height in third person. 0 = about 190 cm (default), -10 = about 180 cm, the game's height, always used in "
      .. "vehicles. Taller also means wider; for taller only, use body length. Shows when you are back in the game.",
    apply = function(v) M.SetBodyHeight("male", v) end })
  core.Register({ key = "body.lengthMale", section = "animation", type = "float", default = 0, min = -3, max = 3, step = 0.5,
    label = "Male V: body length (%)",
    desc = "Makes male V taller or shorter without getting wider or slimmer. 1 % is about 1.8 cm. 0 = default, also used "
      .. "in vehicles.",
    apply = function(v) M.SetBodyValue("lengthMale", v) end })
  core.Register({ key = "body.shoulderWidthMale", section = "animation", type = "float", default = 0, min = -4, max = 2, step = 0.5,
    label = "Male V: shoulder width (cm)",
    desc = "Moves both shoulders in or out. Below 0 = narrower, 0 = default, above 0 = wider. The hands stay on the "
      .. "weapon. Not in vehicles.",
    apply = function(v) M.SetBodyValue("shoulderWidthMale", v) end })
  core.Register({ key = "body.widthMale", section = "animation", type = "float", default = 0, min = -4, max = 12, step = 0.5,
    label = "Male V: body width (%)",
    desc = "Slimmer or wider, seen from the front: chest, hips, arms and legs. 0 = default, 6 = the game's width; with "
      .. "Natural body proportions off, 0 is the game's width and above 6 changes nothing. Not in vehicles.",
    apply = function(v) M.SetBodyValue("widthMale", v) end })
  core.Register({ key = "body.depthMale", section = "animation", type = "float", default = 0, min = -6, max = 12, step = 0.5,
    label = "Male V: body depth (%)",
    desc = "Thinner or thicker, seen from the side. 0 = default, 6 = the game's depth; with Natural body proportions "
      .. "off, 0 is the game's depth and above 6 changes nothing. Head, hands and feet do not change. Not in vehicles.",
    apply = function(v) M.SetBodyValue("depthMale", v) end })
  core.Register({ key = "body.waistMale", section = "animation", type = "float", default = 0, min = -4, max = 14, step = 0.5,
    label = "Male V: waist (%)",
    desc = "Only the waist, narrower or wider. 0 = default, 8 = the game's waist if width and depth are at 6; with "
      .. "Natural body proportions off, 0 is the game's waist and above 6 changes nothing. Not in vehicles.",
    apply = function(v) M.SetBodyValue("waistMale", v) end })
  core.Register({ key = "body.armDistanceMale", section = "animation", type = "float", default = 0, min = -2, max = 5, step = 0.5,
    label = "Male V: arm distance (degrees)",
    desc = "How far the arms hang away from the body while the hands are free. Below 0 = closer, 0 = default, above 0 = "
      .. "further away. 1 degree moves each hand by about 1 cm. Works only with Natural body proportions on.",
    apply = function(v) M.SetBodyValue("armDistanceMale", v) end })
  core.Register({ key = "body.resetMale", section = "animation", type = "bool", default = false,
    label = "Male V: reset body",
    desc = "Switch this on and go back to the game: all male V sliders above return to 0 and this switch turns itself "
      .. "off. The other V and all other settings stay as they are.",
    apply = function(v) if v == true then M.ResetBody(core, "Male") end end })
  core.Register({ key = "body.rigLengthGuard", section = "animation", type = "bool", default = true,
    label = "Keep V's body proportions",
    desc = "If a game animation, such as its own slide or vault, pulls V's joints apart, her waist, neck, legs and arms "
      .. "keep their length instead of stretching. On (default); off = the animation as it is.",
    -- not an M.OPTIONS entry: the guard acts on every pose owner, so it is sent whether or not the motion driver is on
    apply = function(v) pcall(function() return Game.UTPPSetRigLengthGuard(v ~= false) end) end })
  core.Register({ key = "mm.loadPose", section = "animation", type = "bool", default = true,
    label = "Keep V posed while loading",
    desc = "Right after a save loads, V stands relaxed, not with spread arms, until the game moves her; her pose also "
      .. "does not drop briefly as body parts load in. On (default); off = as before.",
    -- not an M.OPTIONS entry: the load pose is v1 host state (it also covers the time before the motion driver runs)
    apply = function(v) pcall(function() return Game.UTPPSetMMLoadPose(v ~= false) end) end })
  core.Register({ key = "mm.kneeOverFoot", section = "animation", type = "bool", default = true,
    label = "Knees over planted feet",
    desc = "Keeps V's knee over a planted foot, so knees do not wobble when she stops or stands. A foot turned by a "
      .. "stop animation follows it (to within 6 degrees) without dragging the ankle. On (default); off = as before.",
    apply = function(v) pcall(function() return Game.UTPPSetMMKneeOverFoot(v ~= false) end) end })
  core.Register({ key = "body.kneeGuard", section = "animation", type = "bool", default = true,
    label = "Keep V's knees natural",
    desc = "A safeguard: whatever the mod's foot and ground adjustments do, V's knees turn only a little past the "
      .. "animation and never jump between frames. Feet stay put. On (default); off = no safeguard.",
    apply = function(v) pcall(function() return Game.UTPPSetKneeGuard(v ~= false) end) end })
  core.Register({ key = "mm.pelvisYawTrim", section = "animation", type = "float", default = 2, min = -10, max = 10, step = 0.5,
    label = "Run pelvis yaw trim (deg)",
    desc = "Turns V's hips around the vertical axis while she walks, runs or sprints forward (+ = to the left, - = to the right); her "
      .. "chest, head and feet keep their direction. The running animations carry the hips about 5 degrees to the right: about +5 "
      .. "squares them with the direction of travel (default 2). 0 = the animations as authored. Not while aiming or with a weapon drawn.",
    apply = function(v) M.SetPelvisYawTrim(v) end })
  core.Register({ key = "mm.walkByDefault", section = "animation", type = "bool", default = true,
    label = "Walk by default (keyboard)",
    desc = "V walks; hold the sprint key to run, press it twice and hold to sprint. The walk key (G) swaps walk and run. "
      .. "Third person on foot, also aiming; not on a gamepad. On (default); off = the game's keys.",
    apply = function(v) M.SetWalkByDefault(v ~= false) end })
  core.Register({ key = "mm.walkToggleSpeed", section = "animation", type = "float", default = 1.9, min = 0, max = 3.5, step = 0.1,
    label = "Walk speed (m/s)",
    desc = "Walk speed with the walk key (G) or Walk by default, stick fully pushed (default 1.9; the game's is about "
      .. "2.7 m/s; 0 = the game's). Third person on foot; not sprinting, aiming, crouching or jumping.",
    apply = function(v) M.SetWalkSpeed(v) end })
  core.Register({ key = "mm.minAnalogWalkSpeed", section = "animation", type = "float", default = 0.82, min = 0, max = 1.6, step = 0.01,
    label = "Minimum walk speed (m/s)",
    desc = "Lowest speed of V's walk when the stick is only slightly tilted. The game moves her slower than any walking animation "
      .. "there, so her feet glided over the ground; 0.82 (default) is the speed of a half-tilted stick. 0 = the game's own speed. "
      .. "Only on foot in third person, standing or crouching; sprinting, aiming and jumping are unchanged.",
    apply = function(v) M.SetMinAnalogWalk(v) end })
  core.Register({ key = "mm.strideWarp", section = "animation", type = "bool", default = true,
    label = "Stride matching",
    desc = "Shortens V's steps to match her speed when walking, running or moving crouched, so her feet slide less. "
      .. "Starts, stops, turns, jumps and slides are unchanged. Off = the steps as animated.",
    apply = function(v) M.SetOption("strideWarp", v == true) end })
  core.Register({ key = "mm.firmFeet", section = "animation", type = "bool", default = true,
    label = "Firm feet in turns and stops",
    desc = "Holds V's planted feet in walking turns, turns on the spot and stops, so they slide less; her legs stretch "
      .. "or bend a bit more, within reach. On (default); off = feet may slip a little with the animation.",
    apply = function(v) M.SetOption("firmFeet", v == true) end })
  core.Register({ key = "mm.footYawLock", section = "animation", type = "bool", default = true,
    label = "Planted feet keep their direction",
    desc = "A planted foot keeps its direction while V turns over it, so it does not twist on the ground; after a large "
      .. "turn it plants anew. On (default); off = planted feet turn with the animations.",
    apply = function(v) M.SetOption("footYawLock", v == true) end })
  core.Register({ key = "mm.turnFootPin", section = "animation", type = "bool", default = true,
    label = "Firm pivot foot in turns on the spot",
    desc = "When V turns on the spot, her pivot foot stays fixed instead of sliding; the knee may bend a bit more. "
      .. "Needs Firm feet in turns and stops. On (default); off = it may slide a few centimetres.",
    apply = function(v) M.SetOption("turnFootPin", v == true) end })
  core.Register({ key = "mm.aimRootAccumulate", section = "animation", type = "bool", default = true,
    label = "Natural body turn while aiming on the move",
    desc = "Aiming on the move, V's legs and hips turn with her steps, not at once with the camera; her upper body and "
      .. "weapon follow the crosshair. After very fast turns the hips catch up. On (default); off = turns at once.",
    apply = function(v) M.SetOption("aimRootAccumulate", v == true) end })
  core.Register({ key = "mm.stickSpeed", section = "animation", type = "choice", default = "fixed",
    choices = { { "fixed", "Walk or run" }, { "analog", "Follows the stick" } },
    label = "Gamepad stick speed",
    desc = "Walk or run (default): under about two thirds of the stick V walks steadily, beyond it runs; crouch is "
      .. "always full speed. Follows the stick: speed varies as in the game. Third person on foot, not sprint, aim or "
      .. "walk toggle.",
    apply = function(v) M.SetStickSpeed(v) end })
  core.Register({ key = "mm.aimAtCrosshair", section = "animation", type = "bool", default = true,
    label = "Weapon aims at crosshair point",
    desc = "While aiming or shooting from the hip, V's weapon barrel is steered onto the point under the crosshair (also at close "
      .. "range). Off = the earlier aim pose, which can point a few degrees above or below the crosshair.",
    apply = function(v) M.SetBarrelLoop(v == true) end })
  core.Register({ key = "mm.lean", section = "motion", type = "bool", default = true,
    label = "motion: lean layer (experimental)",
    desc = "Lean: V leans into the turn from the lateral acceleration while running or walking on the ground. Needs the lean pack next to the motion database (status: lean=on/1/...). Aiming, weapons, air, crouch, slide and straight running are untouched.",
    apply = function(v) M.SetLean(v == true) end })
  core.Register({ key = "mm.leanHead", section = "motion", type = "bool", default = true,
    label = "motion: lean layer head turn",
    desc = "The head lean replaces the head lead while the lean layer is on (they are never combined).",
    apply = function(v) M.SetLeanHead(v == true) end })
  core.Register({ key = "mm.leanScale", section = "motion", type = "float", default = 0.2, min = 0, max = 1, step = 0.05,
    label = "Body lean",
    desc = "How much V's body leans into turns while running or walking (0 = no lean, 1 = full strength, 0.2 = default, a light "
      .. "lean). The head has its own amount (Head lean).",
    apply = function(v) M.SetLeanScale(v) end })
  core.Register({ key = "mm.leanHeadScale", section = "motion", type = "float", default = 0.2, min = 0, max = 1, step = 0.05,
    label = "Head lean",
    desc = "How much V's head tilts into turns while running or walking (0 = no tilt, 1 = full strength, 0.2 = default). "
      .. "Independent of Body lean.",
    apply = function(v) M.SetLeanHeadScale(v) end })
  core.Register({ key = "mm.fastTurnExit", section = "animation", type = "bool", default = true,
    label = "Quick straighten after turns",
    desc = "When you stop turning the mouse or stick as V runs, she finishes the turn at once and runs straight instead "
      .. "of easing out. Going into a turn is unchanged. On (default); off = she eases out.",
    apply = function(v) M.SetOption("fastTurnExit", v ~= false) end })
  core.Register({ key = "mm.steadyAirPicks", section = "animation", type = "bool", default = true,
    label = "Steadier jump and landing animations",
    desc = "Fewer jump and landing changes: brushing a ledge plays no landing, a fall starts no new jump, each landing "
      .. "plays once, vaults and climbs are not cut short. On (default); off = as before.",
    apply = function(v) M.SetOption("steadyAirPicks", v ~= false) end })
  core.Register({ key = "mm.keepStanceOnDraw", section = "animation", type = "bool", default = true,
    label = "Keep leg stance when drawing a gun",
    desc = "While V stands still, the legs and feet stay where they were when V draws, raises, aims, lowers or holsters a "
      .. "handgun, rifle, shotgun, SMG or other gun (default). Off = V steps into the weapon's own leg stance.",
    apply = function(v) M.SetOption("keepStanceOnDraw", v ~= false) end })
  core.Register({ key = "mm.uprightPosture", section = "animation", type = "bool", default = true,
    label = "Straighter posture with a gun",
    desc = "Straighter back and neck with a two-handed gun ready or aimed, and as V starts running. With Keep leg "
      .. "stance when drawing a gun on, moving feet stay down. Not crouched or reloading. Off = V leans into the "
      .. "gun.",
    apply = function(v) M.SetOption("uprightPosture", v ~= false) end })
  core.Register({ key = "mm.naturalStance", section = "animation", type = "bool", default = true,
    label = "Natural standing posture",
    desc = "V stands up straight, with or without a gun: back not bent, shoulders set back, arms resting at her sides. "
      .. "Feet, look and aim stay as they are. On by default; off = V's old posture.",
    apply = function(v) M.SetOption("naturalStance", v ~= false) end })
  core.Register({ key = "traversal.jumpStartGround", section = "animation", type = "bool", default = true,
    label = "Climbing straight after a jump",
    desc = "A climb or vault just after a jump uses the same animations as one from the ground. On (default); off = "
      .. "only the air animations, so the game's own climb may show more often.",
    apply = function(v) M.SetOption("travJumpStartGround", v ~= false) end })
  core.Register({ key = "traversal.rejectedFallback", section = "animation", type = "bool", default = true,
    label = "Try other climb animations",
    desc = "When the chosen climb or vault animation does not fit an obstacle, other ones are tried before the game's own "
      .. "animation plays (default). Off = the game's own animation plays at once.",
    apply = function(v) M.SetOption("travRejectedFallback", v ~= false) end })
  core.Register({ key = "traversal.finishClip", section = "animation", type = "bool", default = true,
    label = "Finish vault and climb animations",
    desc = "Vaults and climbs play until V lands, even if the game ends them early; jumping, turning away or using a "
      .. "weapon still stops them. A climb after a jump starts at V's height. On (default); off = ends with the game.",
    apply = function(v) M.SetOption("travFinishClip", v ~= false) end })
  core.Register({ key = "traversal.obstacleContact", section = "animation", type = "bool", default = true,
    label = "Hands and body stay on obstacles",
    desc = "While V vaults or climbs, the supporting hand rests on the obstacle's edge and V's legs and body are kept out "
      .. "of the obstacle (default). Off = the vault or climb animation plays without these corrections.",
    apply = function(v) M.SetOption("travObstacleContact", v ~= false) end })
  core.Register({ key = "traversal.keepFacing", section = "animation", type = "bool", default = true,
    label = "Keep facing direction during vaults",
    desc = "While vaulting or climbing, V keeps facing the way she ran instead of turning to the camera, for example "
      .. "when running toward it. On (default); off = the game may turn her during the move.",
    apply = function(v) M.SetOption("travKeepFacing", v ~= false) end })
  core.Register({ key = "traversal.exitKeepPace", section = "animation", type = "bool", default = true,
    label = "Keep running pace after climbs",
    desc = "When a climb or vault ends while you keep moving, V quickly speeds up to her running pace instead of starting "
      .. "again from standing on top of the obstacle (default). Off = she starts running as from a standstill.",
    apply = function(v) M.SetOption("travExitKeepPace", v ~= false) end })
  core.Register({ key = "traversal.slideSide", section = "animation", type = "choice", default = "auto",
    choices = { { "game", "Game" }, { "auto", "Auto" } },
    label = "Vault slide side",
    desc = "Auto (default): the game's vault slide is mirrored if V's legs would hit a wall beside it; over a car hood "
      .. "they swing toward the car's front. With an item in hand, the game's side stays. Game = unchanged.",
    apply = function(v) M.SetOption("travSlideSide", v == "game" and "game" or "auto") end })
  core.Register({ key = "traversal.noClipVault", section = "animation", type = "bool", default = true,
    label = "Climb instead of passing through",
    desc = "If no smooth vault or slide fits (say, a block too deep), V climbs onto it, not using the game's vault that "
      .. "passes through it. Cars: see Hood slide by UTPP (off = the game's slide). On by default.",
    apply = function(v) M.SetOption("travNoClipVault", v ~= false) end })
  core.Register({ key = "traversal.hoodSlide", section = "animation", type = "bool", default = true,
    label = "Hood slide by UTPP",
    desc = "Over a parked car the mod picks its hood slide (legs to the front, never the windshield), a hurdle if low "
      .. "and narrow, or a climb. Male V or paused mod: the game's slide. Off = the game's slide. On by default.",
    apply = function(v) M.SetOption("travHoodSlide", v ~= false) end })
  core.Register({ key = "traversal.obstacleReach", section = "animation", type = "bool", default = true,
    label = "Vault and climb from farther away",
    desc = "If you press jump while running at a low obstacle that is still a little too far, the jump waits up to 0.4 s so "
      .. "the game can vault or climb it. Otherwise you jump as usual. On by default.",
    apply = function(v) M.SetOption("travObstacleReach", v ~= false) end })
  core.Register({ key = "traversal.dropVault", section = "animation", type = "bool", default = true,
    label = "Vault into a drop",
    desc = "When there is no floor behind a low obstacle, V vaults over it into a fall. On by default.",
    apply = function(v) M.SetOption("travDropVault", v ~= false) end })
  core.Register({ key = "traversal.trueDepthVault", section = "animation", type = "bool", default = true,
    label = "Vault low blocks the game measures as wide",
    desc = "If a block is short along V's run but the game reports it as wide (say, run at an angle), the mod's hurdle "
      .. "plays, legs straight over it. On (default); off = the game's sideways slide.",
    apply = function(v) M.SetOption("travTrueDepthVault", v ~= false) end })
  core.Register({ key = "traversal.dropVaultFinish", section = "animation", type = "bool", default = true,
    label = "Finish the vault before a drop",
    desc = "Vaulting a low obstacle into a drop, the animation plays until V's legs clear it, then she falls from that "
      .. "pose. Needs Finish vault and climb animations. On (default); off = ends with the game's vault.",
    apply = function(v) M.SetOption("travDropVaultFinish", v ~= false) end })
  core.Register({ key = "mm.aimWorldSmooth", section = "motion", type = "bool", default = true,
    label = "motion: steady aim while turning",
    desc = "Aims the upper body at the camera target instead of along the body, so the spine stays on target while the body turns and short camera jerks do not jolt the body (nor the head with Head follows the camera). On (default, 12 Hz); off = the earlier aim.",
    apply = function(v) M.SetOption("aimWorldSmooth", v == true) end })
  core.Register({ key = "mm.neutralAim", section = "motion", type = "bool", default = true,
    label = "Head follows the camera",
    desc = "In Shooter mode and when strafing without aiming, V's head and neck follow where the camera looks (up to 45 "
      .. "degrees sideways); further round, the upper body turns too. Off = the head stays with the body.",
    apply = function(v) M.SetOption("neutralAim", v == true) end })
  core.Register({ key = "mm.pelvisPlacement", section = "motion", type = "bool", default = false,
    label = "motion: pelvis follows the feet (experimental)",
    desc = "Lowers or shifts V's hips a little so that both feet can reach the ground on steps and slopes. Off (default) = the feet are placed without moving the hips.",
    apply = function(v) M.SetOption("pelvisPlacement", v == true) end })
  core.Register({ key = "mm.bodyHeightSmooth", section = "motion", type = "bool", default = true,
    label = "motion: smooth body height on uneven ground",
    desc = "Softens the small hops of the body when V runs over bumpy ground; the feet stay where they are. On (default) = smoothed. Off = the body follows the ground height exactly.",
    apply = function(v) M.SetOption("bodyHeightSmooth", v == true) end })
  core.Register({ key = "mm.groundFeet", section = "motion", type = "bool", default = true,
    label = "Feet on uneven ground",
    desc = "Puts V's feet on slopes, stairs and curbs, bending her legs and lowering her hips to match; a foot in the "
      .. "air lifts over the step ahead. On (default); off = the feet move as on flat ground.",
    apply = function(v) M.SetOption("groundFeet", v == true) end })
  core.Register({ key = "mm.stairSteps", section = "motion", type = "bool", default = false,
    label = "Fit steps to stairs",
    desc = "On stairs V takes shorter steps so her feet miss the edges; speed stays the same. Walking or running, a "
      .. "step spans two to four stairs. Needs Feet on uneven ground and Stride matching. Off (default) = flat steps.",
    apply = function(v) M.SetOption("stairSteps", v == true) end })
  core.Register({ key = "mm.handBackBlend", section = "motion", type = "bool", default = false,
    label = "motion: smooth hand-back (experimental)",
    desc = "When an animation of the game (a climb, a vault, a scene) hands V back to the motion animations, the body carries its last motion into the blend instead of starting from a still pose. Off (default) = the earlier blend.",
    apply = function(v) M.SetOption("handBackBlend", v == true) end })
  core.Register({ key = "mm.stepDownReach", section = "motion", type = "bool", default = false,
    label = "motion: walk down deeper steps (experimental)",
    desc = "V walks or runs down steps and small ledges up to about knee height without a fall and landing animation. Off (default) = only low steps; deeper ones play a short fall.",
    apply = function(v) M.SetOption("stepDownReach", v == true) end })
  core.Register({ key = "mm.farJumpGravity", section = "motion", type = "bool", default = false,
    label = "motion: jump timing for the game gravity (experimental)",
    desc = "Picks the jump and fall animations by the time left until landing as if under the gravity the animations were made for, so landings start on time. Off (default) = the earlier timing.",
    apply = function(v) M.SetOption("farJumpGravity", v == true) end })
  core.Register({ key = "mm.overlayInertialSwitch", section = "motion", type = "bool", default = true,
    label = "motion: smooth weapon pose switch (experimental)",
    desc = "When V draws, holsters or changes the weapon type, the weapon pose changes at once and the body blends into it without overshooting: the arms and hands in about 0.2 s, the legs and hips in about 0.4 s (default on). Off = the earlier crossfade.",
    apply = function(v) M.SetOption("overlayInertialSwitch", v == true) end })
  core.Register({ key = "mm.capsuleForecast", section = "motion", type = "bool", default = false,
    label = "motion: predicted path for turning starts (experimental)",
    desc = "The animation choice predicts the path of a start at the game's own acceleration also when V starts away from the facing, or with a partly tilted stick. Off (default) = only straight full-stick starts use it.",
    apply = function(v) M.SetOption("capsuleForecast", v == true) end })
  core.Register({ key = "mm.aimRotation", section = "motion", type = "bool", default = true,
    label = "motion: aim rotation mode",
    desc = "While aiming and moving, a change of the movement direction may pick a pivot animation from a smaller angle, but not within half a second of the last pivot or start (default). Off = the strafe pivot angle.",
    apply = function(v) M.SetOption("aimRotation", v == true) end })
  core.Register({ key = "mm.leanCoverage", section = "motion", type = "choice", default = "standard",
    choices = { { "standard", "Standard" }, { "wide", "Wide" } },
    label = "motion: lean coverage",
    desc = "Wide = V leans into turns also with a weapon drawn, while aiming (the body only, the head stays on the aim) and when moving crouched. Standard (default) = only when walking or running unarmed and upright.",
    apply = function(v) M.SetOption("leanCoverage", v == "wide" and "wide" or "standard") end })
  core.Register({ key = "mm.idleBreaks", section = "animation", type = "choice", default = "neutral",
    choices = { { "off", "Off" }, { "neutral", "Neutral" }, { "relaxed", "Relaxed" } },
    label = "Idle animations",
    desc = "After 3 seconds standing or crouching still, V plays a random idle animation, such as looking around. "
      .. "Neutral (default) = over the usual standing pose. Relaxed = a looser pose with its own set. Off = none.",
    apply = function(v) M.SetOption("idleBreaks", (v == "relaxed" or v == "off") and v or "neutral") end })
  core.Register({ key = "mm.idleBreaksWeapon", section = "animation", type = "choice", default = "always",
    choices = { { "unarmed", "Only with empty hands" }, { "always", "Also with a weapon drawn" }, { "holster", "Put the weapon away first" } },
    label = "Idle animations with a weapon",
    desc = "Only with empty hands: no weapon or fists out. Also with a weapon drawn (default): armed too. Put the "
      .. "weapon away first: after 3 seconds still, V holsters it (not in combat, vehicles or scenes) and never "
      .. "redraws.",
    apply = function(v) M.SetOption("idleBreaksWeapon", (v == "always" or v == "holster") and v or "unarmed") end })
  core.Register({ key = "mm.selectionGuards", section = "motion", type = "bool", default = true,
    label = "motion: clip selection guards",
    desc = "Keeps the motion matcher from switching animation clips back and forth on tiny differences (loops, young starts, dodges, short stick dips). Off = every such guard off, for comparison tests.",
    apply = function(v) M.SetSelectionGuards(v ~= false) end })
  core.Register({ key = "mm.debug", section = "motion", type = "bool", default = false,
    label = "motion: debug status line",
    desc = "Shows the motion status line (body, database, fallback, last pick, feed time) on screen.",
    apply = function(v) M.want.debug = v == true end })
  -- Restore only well-formed persisted record choices; Core owns validation and storage.
  for key in pairs(core.settings and core.settings.stored or {}) do
    local record, state = key:match("^mm%.weapon%.([%w_.]+)%.(%a+)$")
    if record and (state == "ready" or state == "aim") then M.RegisterWeaponOverride(core, record) end
  end
end

-- Debug window / status polling: mm.debug, or the CET overlay once motion was switched on in this process.
-- Off and never switched on: no window and no game call even with the overlay open.
function M.ShowDebug()
  return M.want.debug or (M.rt.overlayOpen and (M.want.enabled or M.rt.applied ~= nil))
end

-- mm.idleBreaksWeapon "holster": takes the DLL's request (it comes again every 3 s while V stands with the weapon out) and holsters
-- through the game, unless V is in combat, in a vehicle or in a scene. A refused or unanswered request is logged once, not at every
-- repeat. Returns true when the unequip request was queued.
function M.IdleHolster(api)
  if not (api and api.takeIdleHolster and api.takeIdleHolster()) then return false end
  local queued, line = false, "idle holster skipped (combat, vehicle or scene)"
  if not (api.idleHolsterBlocked and api.idleHolsterBlocked()) then
    queued = api.queueHolster and api.queueHolster() == true
    line = "idle holster " .. (queued and "requested" or "not queued")
  end
  if M.rt.holsterLog ~= line then
    M.rt.holsterLog = line
    log(line)
  end
  return queued
end

function M.OnUpdate(dt, api)
  local rt = M.rt
  if M.want.enabled and M.want.idleBreaks ~= "off" and M.want.idleBreaksWeapon == "holster" then
    local okH, errH = pcall(M.IdleHolster, api or M.api)
    if not okH then
      rt.errors = rt.errors + 1
      if rt.errors <= 3 then log("idle holster error: " .. tostring(errH)) end
    end
  end
  rt.sinceSync = rt.sinceSync + (dt or 0)
  if rt.sinceSync >= M.SYNC_PERIOD then
    rt.sinceSync = 0
    M.Sync(api)
  end
  if M.ShowDebug() then
    rt.sinceStatus = rt.sinceStatus + (dt or 0)
    if rt.sinceStatus >= M.STATUS_PERIOD then
      rt.sinceStatus = 0
      local ok, s = pcall(M.Status, api)
      rt.status = ok and s or ("status error: " .. tostring(s))
    end
  end
end

function M.Draw()
  if not M.ShowDebug() or ImGui == nil then return end
  if ImGui.Begin("UTPP motion", ImGuiWindowFlags and ImGuiWindowFlags.AlwaysAutoResize or 0) then
    ImGui.Text("mm.motionDriver " .. (M.want.enabled and "on" or "off") .. (M.want.pistol1h and "  pistol1h" or ""))
    ImGui.Text(tostring(M.rt.status))
  end
  ImGui.End()
end

if type(registerForEvent) == "function" then
  -- while utpp_core says the native part of the mod is off (no UTPP.dll, an unsupported game build, scripts not added) nothing
  -- here calls a native or a script function of the mod; one log line when it starts and one when it ends
  local idleLogged, findWait = nil, 0
  local function nativeIdle()
    local off, why = false, nil
    if type(GetMod) == "function" and findWait <= 0 then
      local okM, core = pcall(GetMod, "utpp_core")
      if okM and type(core) == "table" and type(core.NativeOff) == "function" then
        local okO, o, w = pcall(core.NativeOff)
        off, why = okO and o == true, w
      else
        findWait = 300 -- no utpp_core: looked for again after 300 calls
      end
    elseif findWait > 0 then
      findWait = findWait - 1
    end
    if off ~= idleLogged then
      if off then log("native part of the mod is off (" .. tostring(why) .. ") - idle")
      elseif idleLogged ~= nil then log("native part of the mod is back - working") end
      idleLogged = off
    end
    return off
  end
  registerForEvent("onInit", function()
    local okC, core = false, nil
    if type(GetMod) == "function" then okC, core = pcall(GetMod, "utpp_core") end
    if okC and type(core) == "table" and type(core.Register) == "function" then
      local okR, err = pcall(M.RegisterSettings, core)
      if not okR then log("settings registration FAILED: " .. tostring(err)) end
    else
      log("utpp_core not found - mm.motionDriver stays off (console: GetMod(\"utpp_motion\").SetEnabled(true))")
    end
  end)
  registerForEvent("onUpdate", function(dt)
    if nativeIdle() then return end
    local ok, err = pcall(M.OnUpdate, dt)
    if not ok then
      M.rt.errors = M.rt.errors + 1
      if M.rt.errors <= 3 then log("onUpdate error: " .. tostring(err)) end
    end
  end)
  registerForEvent("onOverlayOpen", function() M.rt.overlayOpen = true; M.rt.sinceStatus = M.STATUS_PERIOD end)
  registerForEvent("onOverlayClose", function() M.rt.overlayOpen = false end)
  registerForEvent("onDraw", function()
    if nativeIdle() then return end
    pcall(M.Draw)
  end)
end

return M

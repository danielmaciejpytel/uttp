// ---- Obstacle reach, drop vault input and jump press diagnostics (climb / vault of the game) ----
//
// The game checks a vault once per jump press and only within minDetectionRange + (detectionRange - minDetectionRange) *
// speed / maxSpeedNormalizer of the front edge (tweaks 0.6 / 2.0 m / 8.5 m/s: 1.26 m at 3.7 m/s); its climb probe reaches about
// climb.detectionRange (1.0 m). A press farther out wins a plain jump and nothing else is tried again.
//  - Obstacle reach (menu option, default off): on a jump press with an obstacle ahead that the probe below finds, the jump is
//    held for at most UTPPObstacleMaxHoldS while V keeps running at it, so the game's OWN climb or vault checks (their native
//    obstacle data, their collision tests, their capsule movement) get evaluated closer to the edge. Nothing is ever forced:
//    when neither check passes, the held jump is released as a normal jump (time out, at the edge, input released, turned
//    away, stopped, obstacle lost). The probe only decides whether holding is worth it.
//    A held press also reaches the game's climb check, whose probe sees a 1 m block farther out than the vault reach at walking
//    speed: during a hold for a thin obstacle (a hurdle) that the game reports as vaultable, the climb waits until V has been
//    inside the vault reach for one frame, so the vault gets its check first (a deep block or a failed vault still climbs).
//  - Drop vault (menu option, default off): the game hands over its vault with the landing clamped to the feet height, so a
//    drop behind the obstacle cannot be read from it. A downward ray behind the obstacle measures the real floor and sends it
//    to the DLL (UTPPFeedTraversalBackFloor), which then selects the vault-and-fall clip when the option is on.
//  - Jump probe log: one "[utpp_jump_probe]" pair of lines per plain jump (what the game's probe reported, what this probe
//    found, why nothing fired) plus one line per hold start / release and per game climb / vault. On with
//    Game.UTPPSetJumpProbeLog(true) or while the ground recorder (diagnostic logs) runs.
//  - Climb instead of passing through (menu option traversal.noClipVault, default on; held by the DLL): on the frame the game's
//    vault check passes, the DLL plans that vault exactly as the vault start would (UTPPMMTraversalVaultPlayable). When the mod
//    would hand it to the game's own vault animation (no motion montage; a vehicle is answered only with traversal.hoodSlide on), the
//    vault is refused: the game's slide moves the capsule through the obstacle with its collision off and the body passes through
//    it. The press then goes on to the game's climb onto the obstacle (played by the mod's mantle), or, when the game allows no
//    climb there, to a plain jump (from which the game can still climb) or nothing: V never passes through. The verdict is kept
//    for the same obstacle for a moment, and the climb no longer waits for a vault of a refused obstacle. Third person only.
// Console: Game.UTPPSetObstacleReach(bool), Game.UTPPSetDropVault(bool), Game.UTPPSetJumpProbeLog(bool),
// Game.UTPPObstacleStatus(). Menu: CET settings traversal.obstacleReach / traversal.dropVault (utpp_motion sends them to every
// new game session); the jump probe log is part of "Diagnostic logs".

// DLL: measured floor behind the vaulted obstacle of the NEXT UTPPFeedTraversal call, metres below the obstacle top at two
// points past the back edge (99 = nothing within the ray, < 0 = not measured; the shallower one counts), and the drop vault
// option.
public native func UTPPFeedTraversalBackFloor(nearM: Float, farM: Float, dropVault: Bool) -> Void
// DLL: vault slide side of the NEXT UTPPFeedTraversal call (sent only while traversal.slideSide is Auto): the vaulted vehicle's forward
// axis, and whether the space beside the obstacle top is blocked on V's left / right. UTPPMMTraversalSlideSide: the option (0 Game, 1 Auto).
public native func UTPPFeedTraversalSlideSide(vehicleForward: Vector4, haveVehicle: Bool, probed: Bool, blockedLeft: Bool,
                                              blockedRight: Bool) -> Void
public native func UTPPMMTraversalSlideSide() -> Int32
// DLL: the vehicle under a vault for the NEXT UTPPFeedTraversal or UTPPMMTraversalVaultPlayable call (sent only for a vault over a
// vehicle while traversal.hoodSlide is on, UTPPTraversalSendHood): the vehicle's forward axis, what V holds (0 nothing, 1 fists, 2 a
// ranged weapon, 3 another melee weapon) and the vehicle surface per station s0..s4 across the vault (X = V's left lane, Y = centre,
// Z = V's right lane; height above the front edge top, 99 = no vehicle surface there).
public native func UTPPFeedTraversalHood(vehicleForward: Vector4, hands: Int32, s0: Vector4, s1: Vector4, s2: Vector4, s3: Vector4,
                                         s4: Vector4) -> Void
// DLL: verdict on the game vault of this frame, planned with the values UTPPFeedTraversal (+ obstacle kind and back floor) would send
// for it: 1 the mod's montage plays, 2 a vehicle (the game's hood slide), 0 the game's own vault animation would play (also while the
// mod cannot plan at the moment, for example a released body), -1 no verdict (option traversal.noClipVault off, motion off, no
// traversal data): keep the game's vault. The DLL does not look at the view, the caller asks in third person only. With traversal.hoodSlide on a
// vehicle is answered like any other obstacle (1 the mod's hood slide / hurdle, 0 refused: the game climbs), also with noClipVault off.
public native func UTPPMMTraversalVaultPlayable(topPoint: Vector4, collisionNormal: Vector4, topExtent: Float, behindPoint: Vector4,
  obstacleEnd: Vector4, inputDirection: Vector4, playerPos: Vector4, ownerForward: Vector4, speed: Float, airborne: Bool,
  forwardStep: Float, kind: Int32, floorNearM: Float, floorFarM: Float, dropVault: Bool) -> Int32

// longest time a jump press is held for the game's climb / vault check
public func UTPPObstacleMaxHoldS() -> Float { return 0.40; }
// front face this close (capsule centre, capsule radius 0.4 m): no more waiting; farther when fast, so the jump still has room
public func UTPPObstacleReleaseDistM(speed: Float) -> Float { return MaxF(0.55, 0.12 * speed); }
// obstacle top above the feet the hold is worth for (higher walls: the jump itself reaches them, the game climbs from the air)
public func UTPPObstacleMinTopM() -> Float { return 0.45; }
public func UTPPObstacleMaxTopM() -> Float { return 1.45; }
// slowest run / walk that is held
public func UTPPObstacleMinSpeed() -> Float { return 1.00; }

// Reach by horizontal speed: 0.75 m standing to 3.0 m at 3.75 m/s, never more than the game's reach plus the held run.
public func UTPPObstacleReachM(speed: Float) -> Float {
  let byRef: Float = LerpF(ClampF(speed / 3.75, 0.0, 1.0), 0.75, 3.0);
  return MinF(byRef, 1.0 + speed * UTPPObstacleMaxHoldS());
}

// The game's vault reach (VaultDecisions.ObstacleLengthCheck with the tweaks above): front edge distance along the input
// direction below which the vault passes its length check.
public func UTPPGameVaultReachM(speed: Float) -> Float {
  return 0.6 + 1.4 * MinF(1.0, speed / 8.5) + 0.05;
}

// probe depth below which the obstacle is a hurdle rather than a mantle (UTPPObstacleKindName)
public func UTPPObstacleThinDepthM() -> Float { return 0.59; }

public class UTPPTraversalState extends ScriptableSystem {
  private let m_reach: Bool;
  private let m_dropVault: Bool;
  private let m_log: Bool;
  private let m_holding: Bool;
  private let m_holdStart: Float;
  private let m_releasedAt: Float;
  private let m_released: Bool;
  private let m_releaseWhy: String;
  private let m_holds: Int32;
  private let m_climbAfterHold: Int32;
  private let m_vaultAfterHold: Int32;
  private let m_jumpAfterHold: Int32;
  private let m_holdThin: Bool;        // the held obstacle is thin enough for a hurdle
  private let m_inVaultReachAt: Float; // sim time of the first climb check inside the vault reach during this hold, < 0 none
  private let m_climbWaits: Int32;
  private let m_climbWaitsThisHold: Int32;
  // vault verdict of UTPPMMTraversalVaultPlayable for one obstacle (dash vaults ask on every frame): time <= 0 = none
  private let m_verdictAt: Float;
  private let m_verdictTop: Vector4;
  private let m_verdictFeet: Vector4;
  private let m_verdictSpeed: Float;
  private let m_verdictHands: Int32; // what V held (UTPPTraversalHandsKind): the hood slide verdict depends on it
  private let m_verdictAirborne: Bool;
  private let m_verdict: Int32;
  private let m_refusedAt: Float; // last refused game vault, <= 0 = none
  private let m_refusedTop: Vector4;
  private let m_refusals: Int32;

  public func SetReach(on: Bool) -> Void {
    this.m_reach = on;
    if !on {
      this.m_holding = false;
      this.m_released = false;
    }
  }
  public func SetDropVault(on: Bool) -> Void { this.m_dropVault = on; }
  public func SetLog(on: Bool) -> Void { this.m_log = on; }
  public func ReachOn() -> Bool { return this.m_reach; }
  public func DropVaultOn() -> Bool { return this.m_dropVault; }
  public func LogOn() -> Bool { return this.m_log || UTPPGroundRecorderOn(); }
  public func Holding() -> Bool { return this.m_holding; }
  public func HoldElapsed(now: Float) -> Float { return now - this.m_holdStart; }
  public func StartHold(now: Float, thin: Bool) -> Void {
    this.m_holding = true;
    this.m_released = false;
    this.m_holdStart = now;
    this.m_holdThin = thin;
    this.m_inVaultReachAt = -1.0;
    this.m_climbWaitsThisHold = 0;
    this.m_holds += 1;
  }
  public func HoldThin() -> Bool { return this.m_holdThin; }
  // True = the climb check of this frame waits for the vault: outside the vault reach, or the first frame inside it.
  public func ClimbWaitsForVault(now: Float, inReach: Bool) -> Bool {
    if inReach {
      if this.m_inVaultReachAt < 0.0 {
        this.m_inVaultReachAt = now;
      }
      if now > this.m_inVaultReachAt {
        return false;
      }
    }
    this.m_climbWaits += 1;
    this.m_climbWaitsThisHold += 1;
    return true;
  }
  public func ClimbWaitsThisHold() -> Int32 { return this.m_climbWaitsThisHold; }
  // The kept verdict for this obstacle and this approach, -2 = none (another obstacle, too old, never asked, or V moved, changed
  // speed, what she holds, or left / reached the ground since: the plan depends on the distance, the speed, the hands and the
  // airborne row).
  public func KeptVaultVerdict(now: Float, top: Vector4, feet: Vector4, speed: Float, airborne: Bool, hands: Int32) -> Int32 {
    if this.m_verdictAt <= 0.0 || now < this.m_verdictAt || now - this.m_verdictAt > UTPPVaultVerdictKeepS() || hands != this.m_verdictHands
        || !UTPPSameVaultObstacle(this.m_verdictTop, top) || (airborne && !this.m_verdictAirborne)
        || (!airborne && this.m_verdictAirborne) || AbsF(speed - this.m_verdictSpeed) > UTPPVaultVerdictSpeedTolerance() {
      return -2;
    }
    let dx: Float = feet.X - this.m_verdictFeet.X;
    let dy: Float = feet.Y - this.m_verdictFeet.Y;
    let dz: Float = feet.Z - this.m_verdictFeet.Z;
    let tol: Float = UTPPVaultVerdictMoveTolerance();
    if dx * dx + dy * dy + dz * dz > tol * tol {
      return -2;
    }
    return this.m_verdict;
  }
  // Only a real verdict is kept: -1 (no verdict, e.g. motion briefly released) is asked again on the next frame.
  public func KeepVaultVerdict(now: Float, top: Vector4, feet: Vector4, speed: Float, airborne: Bool, hands: Int32,
                               verdict: Int32) -> Void {
    if verdict < 0 {
      this.m_verdictAt = 0.0;
      return;
    }
    this.m_verdictAt = now;
    this.m_verdictTop = top;
    this.m_verdictFeet = feet;
    this.m_verdictSpeed = speed;
    this.m_verdictAirborne = airborne;
    this.m_verdictHands = hands;
    this.m_verdict = verdict;
  }
  // True = a new refusal (not the same obstacle as the last one within the keep time): the one to log.
  public func RefuseVault(now: Float, top: Vector4) -> Bool {
    let same: Bool = this.RefusedRecently(now, top);
    this.m_refusedAt = now;
    this.m_refusedTop = top;
    if !same {
      this.m_refusals += 1;
    }
    return !same;
  }
  // True = the game vault of this obstacle (top point) was refused within the keep time.
  public func RefusedRecently(now: Float, top: Vector4) -> Bool {
    return this.m_refusedAt > 0.0 && now >= this.m_refusedAt && now - this.m_refusedAt <= UTPPVaultVerdictKeepS()
      && UTPPSameVaultObstacle(this.m_refusedTop, top);
  }
  public func Release(now: Float, why: String) -> Void {
    this.m_holding = false;
    this.m_released = true;
    this.m_releasedAt = now;
    this.m_releaseWhy = why;
  }
  // Ends a hold or a release that the starting state belongs to: "held 0.18 s" / "released (...)", "" = no hold before it.
  // outcome 0 plain jump, 1 climb, 2 vault.
  public func Take(now: Float, outcome: Int32) -> String {
    let text: String = "";
    if this.m_holding {
      text = "after a hold of " + FloatToStringPrec(now - this.m_holdStart, 2) + " s";
    } else {
      if this.m_released && now - this.m_releasedAt < 0.25 {
        text = "after a released hold (" + this.m_releaseWhy + ", held "
          + FloatToStringPrec(this.m_releasedAt - this.m_holdStart, 2) + " s)";
      }
    }
    if NotEquals(text, "") {
      if outcome == 1 {
        this.m_climbAfterHold += 1;
      } else {
        if outcome == 2 {
          this.m_vaultAfterHold += 1;
        } else {
          this.m_jumpAfterHold += 1;
        }
      }
    }
    this.m_holding = false;
    this.m_released = false;
    return text;
  }
  public func Cancel() -> Void {
    this.m_holding = false;
    this.m_released = false;
  }
  public func Status() -> String {
    return "obstacleReach=" + (this.m_reach ? "1" : "0") + " dropVault=" + (this.m_dropVault ? "1" : "0") + " log="
      + (this.LogOn() ? "1" : "0") + " holds=" + IntToString(this.m_holds) + " climbAfterHold=" + IntToString(this.m_climbAfterHold)
      + " vaultAfterHold=" + IntToString(this.m_vaultAfterHold) + " jumpAfterHold=" + IntToString(this.m_jumpAfterHold)
      + " climbWaits=" + IntToString(this.m_climbWaits) + " vaultRefusals=" + IntToString(this.m_refusals);
  }
}

public func UTPPTraversalStateOf(game: GameInstance) -> ref<UTPPTraversalState> {
  let container: ref<ScriptableSystemsContainer> = GameInstance.GetScriptableSystemsContainer(game);
  if !IsDefined(container) {
    return null;
  }
  return container.Get(n"UTPPTraversalState") as UTPPTraversalState;
}

// Game-callable. False = the system is not available yet (no game session).
public func UTPPSetObstacleReach(on: Bool) -> Bool {
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(GetGameInstance());
  if !IsDefined(state) {
    return false;
  }
  state.SetReach(on);
  UTPPLogLine("UTPPSetObstacleReach(" + (on ? "1" : "0") + ")");
  return true;
}

public func UTPPSetDropVault(on: Bool) -> Bool {
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(GetGameInstance());
  if !IsDefined(state) {
    return false;
  }
  state.SetDropVault(on);
  UTPPLogLine("UTPPSetDropVault(" + (on ? "1" : "0") + ")");
  return true;
}

public func UTPPSetJumpProbeLog(on: Bool) -> Bool {
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(GetGameInstance());
  if !IsDefined(state) {
    return false;
  }
  state.SetLog(on);
  UTPPLogLine("UTPPSetJumpProbeLog(" + (on ? "1" : "0") + ")");
  return true;
}

public func UTPPObstacleStatus() -> String {
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(GetGameInstance());
  if !IsDefined(state) {
    return "UTPPTraversalState missing";
  }
  return state.Status();
}

// ---- the probe (static, terrain and dynamic collision only; vehicles stay with the game) ----

public func UTPPObstacleRay(sqs: ref<SpatialQueriesSystem>, from: Vector4, to: Vector4, out hit: TraceResult) -> Bool {
  let filter: QueryFilter;
  QueryFilter.AddGroup(filter, n"Static");
  QueryFilter.AddGroup(filter, n"Terrain");
  QueryFilter.AddGroup(filter, n"Dynamic");
  return sqs.SyncRaycastByQueryFilter(from, to, filter, hit) && TraceResult.IsValid(hit);
}

public func UTPPObstacleFlat(v: Vector4) -> Vector4 {
  let flat: Vector4 = Vector4(v.X, v.Y, 0.0, 0.0);
  if Vector4.Length(flat) < 0.001 {
    return flat;
  }
  return Vector4.Normalize(flat);
}

// Floor under one point past the back edge of an obstacle: metres below the top of the first floor, 99 = nothing within 6 m.
public func UTPPBackFloorSample(sqs: ref<SpatialQueriesSystem>, topZ: Float, backEdge: Vector4, facing: Vector4,
                                ahead: Float) -> Float {
  let hit: TraceResult;
  let x: Float = backEdge.X + facing.X * ahead;
  let y: Float = backEdge.Y + facing.Y * ahead;
  if UTPPObstacleRay(sqs, Vector4(x, y, topZ + 0.1, 1.0), Vector4(x, y, topZ - 6.0, 1.0), hit) {
    return MaxF(topZ - hit.position.Z, 0.0);
  }
  return 99.0;
}

// distances of the two floor samples past the back edge, m (the first one as the reference's back floor trace: radius + 2 cm)
public func UTPPBackFloorNearM() -> Float { return 0.32; }
public func UTPPBackFloorFarM() -> Float { return 0.60; }

// The two floor samples behind a vaulted obstacle (X = near, Y = far; -1 = not measured). Read by the vault feed and the vault check.
public func UTPPTraversalBackFloorDepths(const scriptInterface: ref<StateGameScriptInterface>, info: ref<PlayerClimbInfo>) -> Vector4 {
  let depths: Vector4 = Vector4(-1.0, -1.0, 0.0, 0.0);
  let facing: Vector4 = UTPPObstacleFlat(Vector4(-info.descResult.collisionNormal.X, -info.descResult.collisionNormal.Y, 0.0, 0.0));
  if Vector4.Length(facing) > 0.5 {
    let sqs: ref<SpatialQueriesSystem> = scriptInterface.GetSpatialQueriesSystem();
    depths.X = UTPPBackFloorSample(sqs, info.descResult.topPoint.Z, info.obstacleEnd, facing, UTPPBackFloorNearM());
    depths.Y = UTPPBackFloorSample(sqs, info.descResult.topPoint.Z, info.obstacleEnd, facing, UTPPBackFloorFarM());
  }
  return depths;
}

// Called by the vault feed (utpp_motion.reds) right before UTPPFeedTraversal.
public func UTPPTraversalSendBackFloor(scriptInterface: ref<StateGameScriptInterface>, info: ref<PlayerClimbInfo>) -> Void {
  let depths: Vector4 = UTPPTraversalBackFloorDepths(scriptInterface, info);
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(scriptInterface.owner.GetGame());
  UTPPFeedTraversalBackFloor(depths.X, depths.Y, IsDefined(state) && state.DropVaultOn());
}

// ---- climb instead of passing through (traversal.noClipVault) ----

// how long a vault verdict / refusal holds for the same obstacle, s
public func UTPPVaultVerdictKeepS() -> Float { return 1.0; }
// a kept verdict is asked again once V moved this far (m) or the speed changed this much (m/s)
public func UTPPVaultVerdictMoveTolerance() -> Float { return 0.20; }
public func UTPPVaultVerdictSpeedTolerance() -> Float { return 0.50; }

// The same obstacle edge: the game's top point slides along the front edge while V runs at it obliquely.
public func UTPPSameVaultObstacle(a: Vector4, b: Vector4) -> Bool {
  let dx: Float = a.X - b.X;
  let dy: Float = a.Y - b.Y;
  return dx * dx + dy * dy <= 0.75 * 0.75 && AbsF(a.Z - b.Z) <= 0.30;
}

// Called by the VaultDecisions.EnterCondition wrap (utpp_vehicle_anim.reds) on a frame the game's vault check passed. True = refuse
// this vault: the mod would hand it to the game's own vault animation (UTPPMMTraversalVaultPlayable 0). First person, motion off, the
// option off or no verdict: false (the game's vault as before).
public func UTPPNoClipVaultRefuses(const scriptInterface: ref<StateGameScriptInterface>, airborne: Bool, forwardStep: Float) -> Bool {
  if !IsDefined(scriptInterface) || !IsDefined(scriptInterface.owner) {
    return false;
  }
  let owner: ref<GameObject> = scriptInterface.owner;
  let game: GameInstance = owner.GetGame();
  if !UTPPIsTppActive(game) {
    return false; // first person: no visible body passes through the obstacle, the game's vault stays
  }
  let glue: ref<UTPPMotionGlue> = UTPPMotionGetGlue(game);
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(game);
  if !IsDefined(glue) || !glue.IsEnabled() || !IsDefined(state) {
    return false;
  }
  let info: ref<PlayerClimbInfo> = scriptInterface.GetSpatialQueriesSystem().GetPlayerObstacleSystem().GetCurrentClimbInfo(owner);
  if !IsDefined(info) || !IsDefined(info.descResult) {
    return false;
  }
  let d: ref<GeometryDescriptionResult> = info.descResult;
  let now: Float = UTPPObstacleNow(scriptInterface);
  let feetNow: Vector4 = DefaultTransition.GetPlayerPosition(scriptInterface);
  let speedNow: Float = UTPPMotionTraversalSpeed(scriptInterface);
  let handsNow: Int32 = UTPPTraversalHandsKind(owner);
  let verdict: Int32 = state.KeptVaultVerdict(now, d.topPoint, feetNow, speedNow, airborne, handsNow);
  if verdict == -2 {
    UTPPTraversalSendHood(scriptInterface, info); // a vehicle with traversal.hoodSlide on: its axis and surface for this verdict
    let depths: Vector4 = UTPPTraversalBackFloorDepths(scriptInterface, info);
    verdict = UTPPMMTraversalVaultPlayable(d.topPoint, d.collisionNormal, d.topExtent, d.behindPoint, info.obstacleEnd,
      info.inputDirection, feetNow, scriptInterface.GetOwnerForward(), speedNow, airborne, forwardStep,
      UTPPMotionTraversalObstacleKind(d), depths.X, depths.Y, state.DropVaultOn());
    state.KeepVaultVerdict(now, d.topPoint, feetNow, speedNow, airborne, handsNow, verdict);
  }
  if verdict != 0 {
    return false;
  }
  if state.RefuseVault(now, d.topPoint) && state.LogOn() {
    let feet: Vector4 = DefaultTransition.GetPlayerPosition(scriptInterface);
    UTPPLogLine("[utpp_trav] game vault refused -> climb (the game's own vault animation would pass through): top="
      + FloatToStringPrec(d.topPoint.Z - feet.Z, 2) + " ext=" + FloatToStringPrec(d.topExtent, 2) + " v="
      + FloatToStringPrec(UTPPMotionTraversalSpeed(scriptInterface), 1) + " climb=" + (info.climbValid ? "1" : "0")
      + (state.Holding() ? " held" : ""));
  }
  return true;
}

// ---- hood slide (traversal.hoodSlide): the vehicle under a vault ----

// height above the front edge top the downward rays start at (above a car roof) and how far below it they reach, m
public func UTPPHoodProbeAboveM() -> Float { return 1.60; }
public func UTPPHoodProbeBelowM() -> Float { return 0.60; }
// lateral offset of the two side lanes (half the shoulder width, MotionTraversal kHoodLaneM), m
public func UTPPHoodProbeLaneM() -> Float { return 0.35; }
// obstacle depth along the facing the stations spread over, m
public func UTPPHoodProbeMinDepthM() -> Float { return 0.50; }
public func UTPPHoodProbeMaxDepthM() -> Float { return 2.50; }

// What V holds for the hood slide (MotionTraversal kHands*): 0 nothing, 1 fists or gorilla arms, 2 a ranged weapon, 3 another melee
// weapon.
public func UTPPTraversalHandsKind(owner: ref<GameObject>) -> Int32 {
  if !IsDefined(owner) {
    return 0;
  }
  let ts: ref<TransactionSystem> = GameInstance.GetTransactionSystem(owner.GetGame());
  if !IsDefined(ts) {
    return 0;
  }
  let weapon: ref<WeaponObject> = ts.GetItemInSlot(owner, t"AttachmentSlots.WeaponRight") as WeaponObject;
  if !IsDefined(weapon) {
    return 0;
  }
  let kind: gamedataItemType = WeaponObject.GetWeaponType(weapon.GetItemID());
  if Equals(kind, gamedataItemType.Wea_Fists) || Equals(kind, gamedataItemType.Cyb_StrongArms) {
    return 1;
  }
  if weapon.IsRanged() {
    return 2;
  }
  return 3;
}

// Vehicle surface height above topZ under one point (downward ray against the Vehicle group only), 99 = none.
public func UTPPHoodSurfaceRise(sqs: ref<SpatialQueriesSystem>, x: Float, y: Float, topZ: Float) -> Float {
  let filter: QueryFilter;
  QueryFilter.AddGroup(filter, n"Vehicle");
  let from: Vector4 = Vector4(x, y, topZ + UTPPHoodProbeAboveM(), 1.0);
  let to: Vector4 = Vector4(x, y, topZ - UTPPHoodProbeBelowM(), 1.0);
  let hit: TraceResult;
  if sqs.SyncRaycastByQueryFilter(from, to, filter, hit) && TraceResult.IsValid(hit) {
    return hit.position.Z - topZ;
  }
  return 99.0;
}

// One station of the profile: X = V's left lane, Y = centre, Z = V's right lane.
public func UTPPHoodStation(sqs: ref<SpatialQueriesSystem>, top: Vector4, facing: Vector4, dist: Float) -> Vector4 {
  let cx: Float = top.X + facing.X * dist;
  let cy: Float = top.Y + facing.Y * dist;
  let lx: Float = -facing.Y * UTPPHoodProbeLaneM();
  let ly: Float = facing.X * UTPPHoodProbeLaneM();
  return Vector4(UTPPHoodSurfaceRise(sqs, cx + lx, cy + ly, top.Z), UTPPHoodSurfaceRise(sqs, cx, cy, top.Z),
    UTPPHoodSurfaceRise(sqs, cx - lx, cy - ly, top.Z), 0.0);
}

// Called right before UTPPMMTraversalVaultPlayable (UTPPNoClipVaultRefuses) and UTPPFeedTraversal of a vault (utpp_motion.reds). Sends
// nothing unless the vault is over a vehicle and traversal.hoodSlide is on: 15 downward rays (5 stations across the obstacle depth along
// the facing, 3 lanes), the vehicle's forward axis and what V holds.
public func UTPPTraversalSendHood(const scriptInterface: ref<StateGameScriptInterface>, info: ref<PlayerClimbInfo>) -> Void {
  if !IsDefined(scriptInterface) || !IsDefined(info) || !IsDefined(info.descResult) || !UTPPMMTraversalHoodSlide() {
    return;
  }
  let veh: ref<VehicleObject> = info.descResult.climbedEntity as VehicleObject;
  if !IsDefined(veh) {
    return;
  }
  let top: Vector4 = info.descResult.topPoint;
  let normal: Vector4 = info.descResult.collisionNormal;
  let facing: Vector4 = UTPPObstacleFlat(Vector4(-normal.X, -normal.Y, 0.0, 0.0));
  let depth: Float = 1.0;
  if Vector4.Length(facing) > 0.5 {
    depth = ClampF(Vector4.Dot(info.obstacleEnd - top, facing), UTPPHoodProbeMinDepthM(), UTPPHoodProbeMaxDepthM());
  }
  let sqs: ref<SpatialQueriesSystem> = scriptInterface.GetSpatialQueriesSystem();
  let owner: ref<GameObject> = scriptInterface.owner;
  // station fractions of the depth: MotionTraversal kHoodStationFrac
  UTPPFeedTraversalHood(veh.GetWorldForward(), UTPPTraversalHandsKind(owner),
    UTPPHoodStation(sqs, top, facing, depth * 0.1), UTPPHoodStation(sqs, top, facing, depth * 0.3),
    UTPPHoodStation(sqs, top, facing, depth * 0.5), UTPPHoodStation(sqs, top, facing, depth * 0.7),
    UTPPHoodStation(sqs, top, facing, depth * 0.9));
}

// ---- vault slide side: the space beside the obstacle top where the legs swing out ----

// height above the obstacle top and sideways reach of the two probes, m
public func UTPPSlideSideProbeUpM() -> Float { return 0.30; }
public func UTPPSlideSideProbeReachM() -> Float { return 0.90; }

// Called by the vault feed (utpp_motion.reds) right before UTPPFeedTraversal while traversal.slideSide is Auto.
public func UTPPTraversalSendSlideSide(scriptInterface: ref<StateGameScriptInterface>, info: ref<PlayerClimbInfo>,
                                       veh: ref<VehicleObject>) -> Void {
  let fwd: Vector4 = Vector4(0.0, 0.0, 0.0, 0.0);
  let haveVehicle: Bool = IsDefined(veh);
  if haveVehicle {
    fwd = veh.GetWorldForward();
  }
  let probed: Bool = false;
  let blockedLeft: Bool = false;
  let blockedRight: Bool = false;
  // V's facing: the slide is mirrored across V's own sagittal plane, so left / right are V's
  let facing: Vector4 = UTPPObstacleFlat(scriptInterface.GetOwnerForward());
  if !haveVehicle && Vector4.Length(facing) > 0.5 {
    let sqs: ref<SpatialQueriesSystem> = scriptInterface.GetSpatialQueriesSystem();
    let top: Vector4 = info.descResult.topPoint;
    let end: Vector4 = info.obstacleEnd;
    // middle of the top along the vault, above the surface where the legs pass
    let from: Vector4 = Vector4((top.X + end.X) * 0.5, (top.Y + end.Y) * 0.5, top.Z + UTPPSlideSideProbeUpM(), 1.0);
    let left: Vector4 = Vector4(-facing.Y, facing.X, 0.0, 0.0);
    let reach: Float = UTPPSlideSideProbeReachM();
    let hit: TraceResult;
    blockedLeft = UTPPObstacleRay(sqs, from, Vector4(from.X + left.X * reach, from.Y + left.Y * reach, from.Z, 1.0), hit);
    blockedRight = UTPPObstacleRay(sqs, from, Vector4(from.X - left.X * reach, from.Y - left.Y * reach, from.Z, 1.0), hit);
    probed = true;
  }
  UTPPFeedTraversalSlideSide(fwd, haveVehicle, probed, blockedLeft, blockedRight);
}

public class UTPPObstacleHit {
  public let found: Bool;      // an obstacle of a height worth holding for, with room on top of its front edge
  public let dist: Float;      // capsule centre -> front face, m
  public let height: Float;    // top above the feet, m
  public let depth: Float;     // along the probe direction, m (2.2 = at least)
  public let floorDepth: Float; // floor behind, below the top, m (99 none, -1 not measured: deep obstacle)
  public let why: String;      // why found is false ("" when found)
}

public func UTPPProbeObstacle(const scriptInterface: ref<StateGameScriptInterface>, feet: Vector4, dir: Vector4,
                              reach: Float) -> ref<UTPPObstacleHit> {
  let result: ref<UTPPObstacleHit> = new UTPPObstacleHit();
  result.floorDepth = -1.0;
  let sqs: ref<SpatialQueriesSystem> = scriptInterface.GetSpatialQueriesSystem();
  let hit: TraceResult;
  let from: Vector4 = Vector4(feet.X, feet.Y, feet.Z + UTPPObstacleMinTopM(), 1.0);
  let to: Vector4 = Vector4(feet.X + dir.X * reach, feet.Y + dir.Y * reach, from.Z, 1.0);
  if !UTPPObstacleRay(sqs, from, to, hit) {
    result.why = "nothing ahead";
    return result;
  }
  let dx: Float = hit.position.X - feet.X;
  let dy: Float = hit.position.Y - feet.Y;
  result.dist = SqrtF(dx * dx + dy * dy);
  from = Vector4(feet.X, feet.Y, feet.Z + UTPPObstacleMaxTopM() + 0.05, 1.0);
  let reachHigh: Float = result.dist + 0.15;
  to = Vector4(feet.X + dir.X * reachHigh, feet.Y + dir.Y * reachHigh, from.Z, 1.0);
  if UTPPObstacleRay(sqs, from, to, hit) {
    result.why = "too high";
    return result;
  }
  let s: Float = result.dist + 0.08;
  let x: Float = feet.X + dir.X * s;
  let y: Float = feet.Y + dir.Y * s;
  if !UTPPObstacleRay(sqs, Vector4(x, y, feet.Z + UTPPObstacleMaxTopM() + 0.1, 1.0), Vector4(x, y, feet.Z + 0.3, 1.0), hit) {
    result.why = "no top surface";
    return result;
  }
  let topZ: Float = hit.position.Z;
  result.height = topZ - feet.Z;
  if result.height < UTPPObstacleMinTopM() || result.height > UTPPObstacleMaxTopM() {
    result.why = "top height out of range";
    return result;
  }
  // top surface: step along it until it ends (a drop or a rise of more than 0.2 m)
  result.depth = 2.2;
  let k: Int32 = 1;
  while k <= 14 {
    let at: Float = result.dist + 0.08 + 0.15 * Cast<Float>(k);
    x = feet.X + dir.X * at;
    y = feet.Y + dir.Y * at;
    if !UTPPObstacleRay(sqs, Vector4(x, y, topZ + 0.2, 1.0), Vector4(x, y, topZ - 0.2, 1.0), hit) {
      result.depth = at - 0.075 - result.dist;
      k = 15;
    }
    k += 1;
  }
  if result.depth < 2.2 {
    let edge: Float = result.dist + result.depth;
    let backEdge: Vector4 = Vector4(feet.X + dir.X * edge, feet.Y + dir.Y * edge, topZ, 1.0);
    result.floorDepth = MinF(UTPPBackFloorSample(sqs, topZ, backEdge, dir, UTPPBackFloorNearM()),
      UTPPBackFloorSample(sqs, topZ, backEdge, dir, UTPPBackFloorFarM()));
  }
  // the game's own room test above the front edge (ClimbDecisions.OverlapFitTest: capsule radius at the top + radius + 0.15)
  let capsule: Vector4;
  capsule.X = 0.40;
  capsule.Y = -1.0;
  capsule.Z = -1.0;
  let rotation: EulerAngles;
  let overlap: TraceResult;
  let above: Vector4 = Vector4(feet.X + dir.X * (result.dist + 0.05), feet.Y + dir.Y * (result.dist + 0.05), topZ + 0.55, 1.0);
  if scriptInterface.LocomotionOverlapTest(capsule, above, rotation, overlap) {
    result.why = "no room on top";
    return result;
  }
  result.found = true;
  return result;
}

// What the reference rules make of the obstacle (log only).
public func UTPPObstacleKindName(o: ref<UTPPObstacleHit>) -> String {
  if o.depth >= UTPPObstacleThinDepthM() {
    return "mantle";
  }
  return o.floorDepth > 1.40 ? "dropVault" : "hurdle";
}

public func UTPPObstacleText(o: ref<UTPPObstacleHit>) -> String {
  return "found=" + (o.found ? "1" : "0") + " dist=" + FloatToStringPrec(o.dist, 2) + " h=" + FloatToStringPrec(o.height, 2)
    + " depth=" + FloatToStringPrec(o.depth, 2) + " floor=" + FloatToStringPrec(o.floorDepth, 2)
    + (o.found ? " kind=" + UTPPObstacleKindName(o) : " why=" + o.why);
}

// Probe direction: the horizontal velocity while moving, else the facing.
public func UTPPObstacleDirection(const scriptInterface: ref<StateGameScriptInterface>) -> Vector4 {
  let velocity: Vector4 = DefaultTransition.GetLinearVelocity(scriptInterface);
  if SqrtF(velocity.X * velocity.X + velocity.Y * velocity.Y) > 0.7 {
    return UTPPObstacleFlat(velocity);
  }
  return UTPPObstacleFlat(scriptInterface.GetOwnerForward());
}

public func UTPPObstacleSpeed(const scriptInterface: ref<StateGameScriptInterface>) -> Float {
  let velocity: Vector4 = DefaultTransition.GetLinearVelocity(scriptInterface);
  return SqrtF(velocity.X * velocity.X + velocity.Y * velocity.Y);
}

public func UTPPObstacleNow(const scriptInterface: ref<StateGameScriptInterface>) -> Float {
  return EngineTime.ToFloat(GameInstance.GetSimTime(scriptInterface.owner.GetGame()));
}

// While a jump press is held, letting the button go (a tap) must not switch the game's vault check off.
@wrapMethod(VaultDecisions)
protected cb func OnAction(action: ListenerAction, consumer: ListenerActionConsumer) -> Bool {
  let result: Bool = wrappedMethod(action, consumer);
  if ListenerAction.IsButtonJustReleased(action) {
    let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(GetGameInstance());
    if IsDefined(state) && state.ReachOn() && state.Holding() {
      this.m_shouldDisableEnterCondition = false;
    }
  }
  return result;
}

// True = keep the game's vault decision evaluating next frame: a hold is running, or this is the press frame of one that may
// start (the order of the two decisions within a frame is not known).
public func UTPPObstacleKeepVaultCheck(const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  if !IsDefined(scriptInterface) || !IsDefined(scriptInterface.owner) {
    return false;
  }
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(scriptInterface.owner.GetGame());
  return IsDefined(state) && state.ReachOn() && (state.Holding() || scriptInterface.IsActionJustPressed(n"Jump"));
}

// Why a running hold ends in a normal jump this frame ("" = keep holding).
public func UTPPObstacleReleaseReason(const scriptInterface: ref<StateGameScriptInterface>, grounded: Bool, elapsed: Float,
                                      pressedAgain: Bool) -> String {
  if pressedAgain && elapsed > 0.05 { // not the press frame itself
    return "pressed again";
  }
  if elapsed >= UTPPObstacleMaxHoldS() {
    return "time out";
  }
  if !grounded {
    return "left the ground";
  }
  if !scriptInterface.IsMoveInputConsiderable() {
    return "move input released";
  }
  if AbsF(scriptInterface.GetInputHeading()) > 45.0 {
    return "turned away";
  }
  let speed: Float = UTPPObstacleSpeed(scriptInterface);
  if speed < 0.7 {
    return "stopped";
  }
  let ahead: ref<UTPPObstacleHit> = UTPPProbeObstacle(scriptInterface, DefaultTransition.GetPlayerPosition(scriptInterface),
    UTPPObstacleDirection(scriptInterface), UTPPObstacleReachM(speed));
  if !ahead.found {
    return "obstacle lost: " + ahead.why;
  }
  return ahead.dist <= UTPPObstacleReleaseDistM(speed) ? "at the obstacle" : "";
}

@wrapMethod(JumpDecisions)
protected const func EnterCondition(const stateContext: ref<StateContext>, const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  let jump: Bool = wrappedMethod(stateContext, scriptInterface);
  if NotEquals(this.GetClassName(), n"JumpDecisions") || !IsDefined(scriptInterface) || !IsDefined(scriptInterface.owner) {
    return jump;
  }
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(scriptInterface.owner.GetGame());
  if !IsDefined(state) || !state.ReachOn() {
    return jump;
  }
  let now: Float = UTPPObstacleNow(scriptInterface);
  let pressed: Bool = scriptInterface.IsActionJustPressed(n"Jump");
  if state.Holding() {
    let elapsed: Float = state.HoldElapsed(now);
    if elapsed > UTPPObstacleMaxHoldS() + 0.2 || elapsed < 0.0 {
      // not evaluated for a while (another state took over): that press is gone; a new one is handled below
      state.Cancel();
      if !pressed {
        stateContext.SetConditionBoolParameter(n"JumpPressed", false, true);
        return false;
      }
    } else {
      if !jump {
        // the game does not allow a jump this frame (or a state change cleared the buffered press): ask again until time out
        if elapsed >= UTPPObstacleMaxHoldS() {
          state.Cancel();
          stateContext.SetConditionBoolParameter(n"JumpPressed", false, true);
          if state.LogOn() {
            UTPPLogLine("[utpp_jump_probe] hold dropped after " + FloatToStringPrec(elapsed, 2) + " s: the game allows no jump");
          }
        } else {
          stateContext.SetConditionBoolParameter(n"JumpPressed", true, true);
          this.EnableOnEnterCondition(true);
        }
        return false;
      }
      let why: String = UTPPObstacleReleaseReason(scriptInterface, this.IsTouchingGround(scriptInterface), elapsed, pressed);
      if NotEquals(why, "") {
        state.Release(now, why);
        if state.LogOn() {
          UTPPLogLine("[utpp_jump_probe] hold released after " + FloatToStringPrec(elapsed, 2) + " s: " + why);
        }
        return true;
      }
      // keeps this decision enabled and the game's climb check asking (it reads JumpPressed)
      stateContext.SetConditionBoolParameter(n"JumpPressed", true, true);
      this.EnableOnEnterCondition(true);
      return false;
    }
  }
  if !jump || !pressed {
    return jump;
  }
  if !this.IsTouchingGround(scriptInterface) || scriptInterface.HasStatFlag(gamedataStatType.HasChargeJump)
      || scriptInterface.HasStatFlag(gamedataStatType.HasAirHover) || this.IsVaultingClimbingRestricted(scriptInterface)
      || !MeleeTransition.MeleeUseExplorationCondition(stateContext, scriptInterface)
      || !scriptInterface.IsMoveInputConsiderable() || AbsF(scriptInterface.GetInputHeading()) > 30.0 {
    return jump;
  }
  let v: Float = UTPPObstacleSpeed(scriptInterface);
  if v < UTPPObstacleMinSpeed() {
    return jump;
  }
  let found: ref<UTPPObstacleHit> = UTPPProbeObstacle(scriptInterface, DefaultTransition.GetPlayerPosition(scriptInterface),
    UTPPObstacleDirection(scriptInterface), UTPPObstacleReachM(v));
  if !found.found || found.dist <= UTPPObstacleReleaseDistM(v) {
    return jump;
  }
  state.StartHold(now, found.depth < UTPPObstacleThinDepthM());
  stateContext.SetConditionBoolParameter(n"JumpPressed", true, true);
  if state.LogOn() {
    UTPPLogLine("[utpp_jump_probe] hold start v=" + FloatToStringPrec(v, 1) + " reach=" + FloatToStringPrec(UTPPObstacleReachM(v), 2)
      + " " + UTPPObstacleText(found));
  }
  return false;
}

// Why the plain jump won: the first of the game's checks that the logged values fail (script order; the native probe's own
// decision and the collision tests are not visible to script).
public func UTPPJumpProbeReason(stateContext: ref<StateContext>, scriptInterface: ref<StateGameScriptInterface>,
                                info: ref<PlayerClimbInfo>, top: Float, reachNow: Float, behind: Float, extent: Float,
                                speed: Float, pitch: Float) -> String {
  if !IsDefined(info) || (!info.vaultValid && !info.climbValid) {
    return "the game reports no climb and no vault here";
  }
  let heading: Float = AbsF(scriptInterface.GetInputHeading());
  if info.climbValid {
    if heading > 30.0 {
      return "climb data: input more than 30 deg off";
    }
    if pitch < -70.0 {
      return "climb data: camera pitch below -70";
    }
    return "climb data: a game collision / angle test or the check order";
  }
  if behind > 0.40 {
    return "vault data: ground behind more than 0.40 m above the feet";
  }
  if extent >= 2.10 {
    return "vault data: deeper than 2.1 m";
  }
  let vanillaReach: Float = UTPPGameVaultReachM(speed);
  if reachNow >= vanillaReach {
    return "vault data: pressed " + FloatToStringPrec(reachNow, 2) + " m out, reach " + FloatToStringPrec(vanillaReach, 2);
  }
  return "vault data: sweep over the top / blocker / input / restriction";
}

@wrapMethod(JumpEvents)
protected func OnEnter(stateContext: ref<StateContext>, scriptInterface: ref<StateGameScriptInterface>) -> Void {
  wrappedMethod(stateContext, scriptInterface);
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(scriptInterface.owner.GetGame());
  if !IsDefined(state) {
    return;
  }
  let hold: String = state.Take(UTPPObstacleNow(scriptInterface), 0);
  if NotEquals(hold, "") {
    stateContext.SetConditionBoolParameter(n"JumpPressed", false, true); // a held press must not become a double jump
  }
  if !state.LogOn() {
    return;
  }
  let info: ref<PlayerClimbInfo> = scriptInterface.GetSpatialQueriesSystem().GetPlayerObstacleSystem().GetCurrentClimbInfo(scriptInterface.owner);
  let feet: Vector4 = DefaultTransition.GetPlayerPosition(scriptInterface);
  let speed: Float = UTPPObstacleSpeed(scriptInterface);
  let camera: Transform = scriptInterface.GetCameraWorldTransform();
  let angles: EulerAngles = Transform.ToEulerAngles(camera);
  let pitch: Float = angles.Pitch;
  let top: Float = 0.0;
  let reachNow: Float = 0.0;
  let behind: Float = 0.0;
  let extent: Float = 0.0;
  let flags: String = "info=0";
  if IsDefined(info) {
    flags = "vault=" + (info.vaultValid ? "1" : "0") + " climb=" + (info.climbValid ? "1" : "0");
    if IsDefined(info.descResult) {
      let offset: Vector4 = info.descResult.topPoint - feet;
      top = offset.Z;
      reachNow = AbsF(Vector4.Dot(UTPPObstacleFlat(info.inputDirection), offset));
      behind = info.descResult.behindPoint.Z - feet.Z;
      extent = info.descResult.topExtent;
    }
  }
  UTPPLogLine("[utpp_jump_probe] plain jump " + hold + ": game " + flags + " top=" + FloatToStringPrec(top, 2) + " reach="
    + FloatToStringPrec(reachNow, 2) + " ext=" + FloatToStringPrec(extent, 2) + " behind=" + FloatToStringPrec(behind, 2)
    + " v=" + FloatToStringPrec(speed, 1) + " head=" + FloatToStringPrec(scriptInterface.GetInputHeading(), 0) + " pitch="
    + FloatToStringPrec(pitch, 0) + " feetZ=" + FloatToStringPrec(feet.Z, 2));
  let ahead: ref<UTPPObstacleHit> = UTPPProbeObstacle(scriptInterface, feet, UTPPObstacleDirection(scriptInterface),
    MaxF(UTPPObstacleReachM(speed), 2.0));
  UTPPLogLine("[utpp_jump_probe]   probe " + UTPPObstacleText(ahead) + " | reason: "
    + UTPPJumpProbeReason(stateContext, scriptInterface, info, top, reachNow, behind, extent, speed, pitch));
}

// The game's climb / vault took the press: end the hold and clear the buffered press.
public func UTPPObstacleGameTraversal(stateContext: ref<StateContext>, scriptInterface: ref<StateGameScriptInterface>,
                                      outcome: Int32) -> Void {
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(scriptInterface.owner.GetGame());
  if !IsDefined(state) {
    return;
  }
  let hold: String = state.Take(UTPPObstacleNow(scriptInterface), outcome);
  if NotEquals(hold, "") {
    stateContext.SetConditionBoolParameter(n"JumpPressed", false, true);
  }
  if state.LogOn() {
    UTPPLogLine("[utpp_jump_probe] game " + (outcome == 1 ? "climb " : "vault ") + hold);
  }
}

// True = a running hold for a thin obstacle keeps the game's climb back this frame so its vault check comes first. Only while
// the game reports a vault whose data passes the script-visible parts of its fit test (behind floor, extent); the sweep over the
// top is not visible here: when it fails, the climb is allowed one frame after V enters the vault reach.
public func UTPPObstacleClimbWaitsForVault(const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  let owner: ref<GameObject> = scriptInterface.owner;
  let state: ref<UTPPTraversalState> = UTPPTraversalStateOf(owner.GetGame());
  if !IsDefined(state) || !state.ReachOn() || !state.Holding() || !state.HoldThin() {
    return false;
  }
  let info: ref<PlayerClimbInfo> = scriptInterface.GetSpatialQueriesSystem().GetPlayerObstacleSystem().GetCurrentClimbInfo(owner);
  if !IsDefined(info) || !info.vaultValid || !IsDefined(info.descResult) {
    return false;
  }
  // a refused game vault of this obstacle (traversal.noClipVault) will not come: the climb goes on at once
  if state.RefusedRecently(UTPPObstacleNow(scriptInterface), info.descResult.topPoint) {
    return false;
  }
  let feet: Vector4 = DefaultTransition.GetPlayerPosition(scriptInterface);
  if info.descResult.topExtent >= 2.10 || info.descResult.behindPoint.Z - feet.Z > 0.40 {
    return false;
  }
  // as VaultDecisions.ObstacleLengthCheck: the front edge offset along the input direction, the full velocity
  let along: Float = AbsF(Vector4.Dot(info.inputDirection, info.descResult.topPoint - feet)) * Vector4.Length(info.inputDirection);
  let speed: Float = Vector4.Length(DefaultTransition.GetLinearVelocity(scriptInterface));
  let reach: Float = UTPPGameVaultReachM(speed);
  let now: Float = UTPPObstacleNow(scriptInterface);
  // the vault reach cannot come before the hold times out (slow walk, far press): the climb goes on as without the wait
  if along >= reach && along - reach > speed * (UTPPObstacleMaxHoldS() - state.HoldElapsed(now)) {
    return false;
  }
  if !state.ClimbWaitsForVault(now, along < reach) {
    return false;
  }
  if state.LogOn() && state.ClimbWaitsThisHold() == 1 {
    UTPPLogLine("[utpp_jump_probe] climb waits for the vault: edge " + FloatToStringPrec(along, 2) + " m, vault reach "
      + FloatToStringPrec(reach, 2) + " m, v=" + FloatToStringPrec(speed, 1));
  }
  return true;
}

@wrapMethod(ClimbDecisions)
protected const func EnterCondition(const stateContext: ref<StateContext>, const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  let climb: Bool = wrappedMethod(stateContext, scriptInterface);
  if !climb || NotEquals(this.GetClassName(), n"ClimbDecisions") || !IsDefined(scriptInterface) || !IsDefined(scriptInterface.owner) {
    return climb;
  }
  return !UTPPObstacleClimbWaitsForVault(scriptInterface);
}

@wrapMethod(ClimbEvents)
public func OnEnter(stateContext: ref<StateContext>, scriptInterface: ref<StateGameScriptInterface>) -> Void {
  wrappedMethod(stateContext, scriptInterface);
  UTPPObstacleGameTraversal(stateContext, scriptInterface, 1);
}

@wrapMethod(VaultEvents)
public func OnEnter(stateContext: ref<StateContext>, scriptInterface: ref<StateGameScriptInterface>) -> Void {
  wrappedMethod(stateContext, scriptInterface);
  UTPPObstacleGameTraversal(stateContext, scriptInterface, 2);
}

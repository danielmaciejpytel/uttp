// Walk by default (CET mm.walkByDefault -> UTPPSetDefaultPace): on the keyboard V walks, the sprint key held = run, pressed twice and
// held = sprint. The walk toggle key flips the base pace (walk / run) until the next load. Third person on foot only; the gamepad, first
// person, vehicles, swimming, carrying, slowed scenes and an encumbered V keep the game's keys.
//
// The pace comes from the DLL (src/input/PaceCore.hpp, steady clock: slowed time and a pause do not stretch the double press). The walk is
// UTPP's own flag, not the game's WalkToggled (that one is cleared by sprint, combat, scenes and death, and selects the crouch speed
// group): the motion feed and the speed updates of utpp.reds get it next to WalkToggled (UTPPPaceWalks).
//
// The sprint: the game latches it on one press of the toggle key (SprintToggled) and never ends it on the release. The wraps below let it
// start only while the second press is held and end it whenever it is not, whichever way it began (stand, crouch, after a ladder or a swim).
// Crouched: a new press stands up and runs; with the crouch sprint perk the held key is the crouch sprint and its release ends it. The key
// held since a run does neither: crouch always crouches. Only a held sprint goes on as the crouch sprint of the perk (after the slide).

// Option value: 0 = the game's keys, 1 = walk by default on the keyboard. Resets the key state and the base
// pace. False = unknown value (nothing changed). UTPPDefaultPaceMode: the stored value, 0 while V walks to a vehicle by herself (that walk
// holds its own stick speed). Keep the natives in sync with src/Main.cpp.
public native func UTPPSetDefaultPace(mode: Int32) -> Bool
public native func UTPPDefaultPaceMode() -> Int32
// Tests only: true = the option also applies to the gamepad (its left stick click is the same game action as the sprint key).
public native func UTPPSetPaceAnyDevice(on: Bool) -> Void
public native func UTPPPaceAnyDevice() -> Bool
// One sample of the sprint key: the pace now, 1 walk, 2 run, 3 sprint.
public native func UTPPPaceStep(held: Bool) -> Int32
// Seconds the sprint key has been held at the last sample (0 = not held).
public native func UTPPPaceHeldSeconds() -> Float
public native func UTPPPaceFlipBase() -> Void
// Walk speed of the default pace (m/s): mm.walkToggleSpeed, or the game's own walk 2.72 while that setting is 0.
public native func UTPPPaceWalkSpeed() -> Float
public native func UTPPPaceStatus() -> String

@addField(PlayerPuppet)
public let utppPaceLogged: Int32;
// the sprint key is still held since V last stood or ran
@addField(PlayerPuppet)
public let utppPaceHeldIntoCrouch: Bool;

// The option rules V's pace now.
public func UTPPPaceApplies(player: ref<PlayerPuppet>) -> Bool {
  if UTPPDefaultPaceMode() == 0 || !IsDefined(player) || !UTPPMMWantsFeed() || !UTPPIsTppActive(player.GetGame()) {
    return false;
  }
  if !player.PlayerLastUsedKBM() && !UTPPPaceAnyDevice() {
    return false;
  }
  let bb: ref<IBlackboard> = player.GetPlayerStateMachineBlackboard();
  if !IsDefined(bb) {
    return false;
  }
  let psm: ref<PlayerStateMachineDef> = GetAllBlackboardDefs().PlayerStateMachine;
  // gamePSMHighLevel: Default 0, SceneTier1 1, SceneTier2 2 (the rest: scenes without free movement, swimming)
  let high: Int32 = bb.GetInt(psm.HighLevel);
  if high < 0 || high > 2 || bb.GetInt(psm.Vehicle) != 0 || bb.GetBool(psm.MountedToVehicle) || bb.GetInt(psm.Swimming) != 0
     || bb.GetInt(psm.BodyCarrying) != 0 || bb.GetBool(psm.Carrying) {
    return false;
  }
  if high == 2 && StatusEffectSystem.ObjectHasStatusEffect(player, t"GameplayRestriction.Tier2LocomotionSlow") {
    return false;
  }
  return !StatusEffectSystem.ObjectHasStatusEffect(player, t"BaseStatusEffect.Encumbered");
}

// 0 = the option does not apply, otherwise the pace (1 walk, 2 run, 3 sprint) with the sprint key sampled now.
public func UTPPPaceRead(const scriptInterface: ref<StateGameScriptInterface>) -> Int32 {
  if UTPPDefaultPaceMode() == 0 {
    return 0;
  }
  // sampled also while the option does not apply (first person, water), so a press made there is not mistaken for an older one
  let pace: Int32 = UTPPPaceStep(UTPPPaceKeyHeld(scriptInterface));
  if !UTPPPaceApplies(scriptInterface.executionOwner as PlayerPuppet) {
    return 0;
  }
  return pace;
}

public func UTPPPaceKeyHeld(const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  return scriptInterface.GetActionValue(n"ToggleSprint") > 0.0 || scriptInterface.GetActionValue(n"Sprint") > 0.0;
}

// The held second press may resume the sprint: not over the scanner (the sprint would close it) or a reload the sprint would cancel.
public func UTPPPaceMayResume(scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  let bb: ref<IBlackboard> = scriptInterface.localBlackboard;
  if !IsDefined(bb) {
    return false;
  }
  let psm: ref<PlayerStateMachineDef> = GetAllBlackboardDefs().PlayerStateMachine;
  // gamePSMVision.Focus 1
  if bb.GetInt(psm.Vision) == 1 {
    return false;
  }
  // gamePSMRangedWeaponStates.Reload 2
  return scriptInterface.HasStatFlag(gamedataStatType.CanWeaponReloadWhileSprinting)
    || (bb.GetInt(psm.RightWeapon) != 2 && bb.GetInt(psm.LeftWeapon) != 2);
}

// Every locomotion update, before the motion feed: true = V walks by the default pace in this state.
public func UTPPPaceWalks(stateName: CName, stateContext: ref<StateContext>, scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  let pace: Int32 = UTPPPaceRead(scriptInterface);
  UTPPPaceTrackCrouch(scriptInterface.executionOwner as PlayerPuppet, stateName, UTPPPaceKeyHeld(scriptInterface));
  UTPPPaceTrace(scriptInterface.executionOwner as PlayerPuppet, pace, stateName);
  if pace == 0 {
    return false;
  }
  // the game's own walk toggle, left on from before the option applied: it would refuse every sprint (SprintDecisions.ToStand)
  if stateContext.GetBoolParameter(n"WalkToggled", true) {
    stateContext.SetPermanentBoolParameter(n"ForceDisableToggleWalk", true, true);
  }
  // the sprint locks the held key until its release; the held second press resumes the sprint after a jump, a shot or an aim. The lock stays
  // during the sprint itself, so whatever interrupts it (a reload, the scanner) is not undone on the next frame
  if pace == 3 && NotEquals(stateName, n"sprint") && stateContext.GetBoolParameter(n"sprintInputLock", true) && UTPPPaceMayResume(scriptInterface) {
    stateContext.RemovePermanentBoolParameter(n"sprintInputLock");
  }
  if pace != 1 {
    return false;
  }
  switch stateName {
    case n"crouch":
    case n"crouchSprint":
    case n"sprint":
    case n"forceWalk":
    case n"ForceWalk":
      return false;
    default:
      return true;
  }
}

// Only the upright states take a held key over. The others (crouch, slide, and the dodge, vault or fall out of a crouch) keep what it was,
// so a press made in the crouch still counts as one after them.
public func UTPPPaceTrackCrouch(player: ref<PlayerPuppet>, stateName: CName, held: Bool) -> Void {
  if !IsDefined(player) {
    return;
  }
  switch stateName {
    case n"stand":
    case n"sprint":
    case n"aimWalk":
      player.utppPaceHeldIntoCrouch = held;
      break;
    default:
      player.utppPaceHeldIntoCrouch = player.utppPaceHeldIntoCrouch && held;
  }
}

// The option applies and no crouch sprint is allowed: the key is up, or still held since a run (a held second press may go on).
public func UTPPPaceRefusesCrouchSprint(const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  let pace: Int32 = UTPPPaceRead(scriptInterface);
  if pace == 0 {
    return false;
  }
  if !UTPPPaceKeyHeld(scriptInterface) {
    return true;
  }
  let player: ref<PlayerPuppet> = scriptInterface.executionOwner as PlayerPuppet;
  return pace != 3 && IsDefined(player) && player.utppPaceHeldIntoCrouch;
}

// One log line per change of the pace, only while mm.trace is on.
public func UTPPPaceTrace(player: ref<PlayerPuppet>, pace: Int32, stateName: CName) -> Void {
  if !IsDefined(player) || player.utppPaceLogged == pace {
    return;
  }
  player.utppPaceLogged = pace;
  if UTPPGroundRecorderOn() {
    UTPPLogLine("[utpp_pace] pace=" + IntToString(pace) + " state=" + NameToString(stateName));
  }
}

// A sprint is not allowed now: the option applies and the second press is not held. A charged body slam keeps the sprint it runs in.
public func UTPPPaceRefusesSprint(const stateContext: ref<StateContext>, const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  let pace: Int32 = UTPPPaceRead(scriptInterface);
  return (pace == 1 || pace == 2) && !stateContext.IsStateActive(n"Melee", n"meleeBodySlamAttack");
}

@wrapMethod(SprintDecisions)
protected const func EnterCondition(const stateContext: ref<StateContext>, const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  if UTPPPaceRefusesSprint(stateContext, scriptInterface) {
    stateContext.SetConditionBoolParameter(n"SprintToggled", false, true);
    stateContext.SetConditionBoolParameter(n"SprintHoldCanStartWithoutNewInput", false, true);
    if this.m_sprintPressed || this.m_toggleSprintPressed {
      return false;
    }
  }
  return wrappedMethod(stateContext, scriptInterface);
}

@wrapMethod(SprintDecisions)
protected const func ToStand(stateContext: ref<StateContext>, const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  if wrappedMethod(stateContext, scriptInterface) {
    return true;
  }
  if !UTPPPaceRefusesSprint(stateContext, scriptInterface) {
    return false;
  }
  stateContext.SetConditionBoolParameter(n"SprintToggled", false, true);
  stateContext.SetConditionBoolParameter(n"SprintHoldCanStartWithoutNewInput", false, true);
  return true;
}

// Crouched, the game stands up and sprints while the key is held or after its release. Only a press made in this crouch counts: the key held
// since a run or a sprint would end every crouch at once. A single press then runs (SprintDecisions.ToStand above).
@wrapMethod(CrouchDecisions)
protected const func ToSprint(const stateContext: ref<StateContext>, const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  if UTPPPaceRead(scriptInterface) != 0 && (!UTPPPaceKeyHeld(scriptInterface) || UTPPPaceHeldSeconds() >= this.GetInStateTime()) {
    stateContext.SetConditionBoolParameter(n"SprintToggled", false, true);
    stateContext.SetConditionBoolParameter(n"SprintHoldCanStartWithoutNewInput", false, true);
    return false;
  }
  return wrappedMethod(stateContext, scriptInterface);
}

// Crouch sprint (perk): only while the key is held, and not by the key held since a run.
@wrapMethod(CrouchDecisions)
protected const func ToCrouchSprint(const stateContext: ref<StateContext>, const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  if UTPPPaceRefusesCrouchSprint(scriptInterface) {
    stateContext.SetConditionBoolParameter(n"SprintToggled", false, true);
    stateContext.SetConditionBoolParameter(n"SprintHoldCanStartWithoutNewInput", false, true);
    return false;
  }
  return wrappedMethod(stateContext, scriptInterface);
}

@wrapMethod(CrouchSprintDecisions)
protected const func ToCrouch(const stateContext: ref<StateContext>, const scriptInterface: ref<StateGameScriptInterface>) -> Bool {
  if wrappedMethod(stateContext, scriptInterface) {
    return true;
  }
  if !UTPPPaceRefusesCrouchSprint(scriptInterface) {
    return false;
  }
  stateContext.SetConditionBoolParameter(n"SprintToggled", false, true);
  stateContext.SetConditionBoolParameter(n"SprintHoldCanStartWithoutNewInput", false, true);
  return true;
}

@wrapMethod(PlayerPuppet)
private final func ProcessToggleWalkInput() -> Void {
  if UTPPPaceApplies(this) {
    UTPPPaceFlipBase();
    return;
  }
  wrappedMethod();
}

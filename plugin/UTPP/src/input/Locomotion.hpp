// UTPP Locomotion (Phase 5N step 4a): native 360-degree movement input for the player state machine.
// Hook: atomic swap of the member-native handler table slots (table = address-library entry 0x5A7D28A9 itself) of
//   gamestateMachineGameScriptInterface.GetActionValue(CName) -> Float   (MoveX / MoveY only)
//   gamestateMachineGameScriptInterface.GetInputHeading() -> Float
// resolved from RTTI (function -> register index -> CBaseFunction handler table) with fail-closed proof on the first
// Running frame (after the script runtime has bound the natives' signatures).
// Logic: input/LocomotionCore.hpp. Natives: UTPPLocomotion* (scripts/utpp_locomotion.reds).

#pragma once

#include <RED4ext/RED4ext.hpp>

namespace utpp::locomotion
{
// Main.cpp OnLoad (first thing): stores the SDK, checks the kill file.
void Init(const RED4ext::v1::Sdk* aSdk, RED4ext::v1::PluginHandle aHandle);
// Main.cpp PostRegisterTypes (end): registers the UTPPLocomotion* natives, runs the cheap checks (kill file,
// validation) and logs a pre-script RTTI snapshot. aGameValidated = UTPP's own 2.31 validation passed (!g_inert).
void OnPostRegister(bool aGameValidated);
// Main.cpp Running state (enter + update; idempotent, runs once): RTTI signature/handler proof and attach. Deferred
// because native class functions get their return/param types only when the script runtime loads.
void OnRunning();
// Main.cpp OnUnload: detaches the hook.
void Shutdown();
// True when the game-side part is ready on this game build: both handler slots swapped (the places and the code of the handler
// table, its counter and the dispatcher passed) and the native input reader hooked (its places and code passed; the approach walk
// needs it). The anim variable rewrite and the obstacle record mirror are optional parts and do not change the answer; their
// state is in the status text. False before the first Running frame and after Shutdown. Thread-safe (atomics).
bool Installed();
// True when the native input reader hook is attached (part of Installed()). With Installed() false and this true nothing is
// wrong; with the handler slots swapped but this false the module is partly active (the two handler detours run, the approach
// walk is refused): a status text can report that as "partial" instead of "off". Thread-safe (atomic).
bool ReaderHooked();
// True while the approach walk moves V to a vehicle (script UTPPApproachActive); false 0.5 s after its last step. Thread-safe (atomic).
bool ApproachActive();
// Read only (no behaviour): the LocomotionCore::Reasons bits (freemove::Reason) of this moment. The v2 driver uses them to tell why the native
// body turn is off (H2 safeguard, MotionDriver SetLocomotionReasonsProbe). Thread-safe (atomics in the core).
uint32_t CurrentReasons();
// Read only (diagnostics): the last heading served to the game's dodge decision (UTPPLocomotionDodgeHeading). aCalls = decisions so far,
// aServed = the DodgeDirection the game stored, aEngine = the engine's own GetInputHeading value before the rewrite, aRewritten = the
// served value is the camera-relative stick angle, aAgeS = seconds since the decision. False = none yet. Thread-safe (atomics in the core).
bool LastDodgeHeading(uint64_t& aCalls, float& aServed, float& aEngine, bool& aRewritten, double& aAgeS);
} // namespace utpp::locomotion

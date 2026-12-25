#pragma once
// Melee full pose runtime (mm/MeleePose.cpp): the clip's lower body while standing melee strikes run. Core: mm/MeleePose.hpp.
// The age of everything the layer keeps from call to call runs on the hook clock (HookClock.hpp), which the FK detour drives.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace utpp::meleepose
{
// Plugin init: loads <aDataDir>utpp_melee_pose_female.bin / _male.bin (aDataDir ends with a separator; the plugin passes
// <dll dir>\data\). Fail closed per body: a missing or invalid file leaves that body on the chest correction alone. Game thread,
// before any FK call.
void Load(const std::wstring& aDataDir);
// Game thread, arm time: resolves the key and lower-body bones by name (fail closed) and resets the layer.
void OnArmed(void* aRig, const std::vector<uint64_t>& aHashes, const std::vector<int16_t>& aParents);
void OnDisarmed();
// Script: the anim variable (CName hash) of the drawn melee weapon; 0 = none / unknown (the fists section is used).
void SetWeapon(uint64_t aVariableHash);
// Feed: the PSM melee weapon state (-1 = not reported) and the planar capsule speed (m/s). Held states (hold, charged hold, block,
// targeting, deflect) stand the clip clock while the upper body is still; a moving capsule holds no foot.
void SetMeleeState(int32_t aState, float aPlanarSpeed);
// Game thread, about once per second while diagnostic logs are on: 'UTPP MELEEPOSE key=value ...' with the cumulative counters of the
// layer, its borders and the reference pose guard. False = nothing ran since the last line (no line).
bool FormatLogLine(char* aBuf, size_t aLen);
// User setting melee.fullPose (default on): off = the chest correction alone, as before.
void SetEnabled(bool aOn);
// Developer setting melee.switchBlend (default off): at a clip switch the arms and the spine above the layer blend from the pose of
// the previous call into the new clip over 0.1 s instead of the game's hard cut. Off: the upper body is left as the game plays it.
void SetSwitchBlend(bool aOn);
// Feed: the full-body gate holds the legs for the standing guard (melee.guardFullBody on, the guard wanted, PSM melee weapon Idle).
// While it does (and the full-body fade is open) the borders hold and step the feet into and out of the guard stance as they do for a
// strike (no sliding blend). False: the borders run only with the layer's own writes, as before.
void SetGuardLegs(bool aOn);
std::string Status();

// FK detour, right after the MM blend (before the gun aim offset and the chest correction). aLowerScale = PoseSnapshot::lowerScale
// (1 - the melee full-body fade: the standing gate and its fades). aMMWeight = PoseSnapshot::weight: below 1 (the game takes the body
// over, or gives it back) the lower body returns to the incoming records by the rest, so the layer comes and goes with the MM pose.
// Writes Hips / Spine / legs of the matched clip; tells the chest correction of the same call its share (MeleeBaseRuntime.hpp
// SetFullPoseShare; that layer scales by the weight itself). No allocation, no locks, no logging.
void Apply(uint8_t* aBones, uint32_t aCount, void* aRig, float aLowerScale, float aMMWeight, int64_t aNowTicks);

// FK detour, FIRST melee step of the call (before the lower-body keep, the key capture and the MM blend read the engine pose): the
// reference pose guard (mm/MeleePoseGuard.hpp). aMeleeWeight = PoseSnapshot::meleeAimWeight (0 = melee mask reason off: nothing is
// stored or written). A frame on the skeleton's reference pose gets the last good engine pose of the Spine subtree back (at most two
// calls). Then the first-person girdle hold (GirdleStep): in an attack state of a weapon with a section in the pose tables, a frame whose
// clavicles carry a first-person clip's translation gets the last frame without it back (at most kGirdleHoldSeconds old).
// No allocation, no locks, no logging.
void GuardEngine(uint8_t* aBones, uint32_t aCount, void* aRig, float aMeleeWeight);

struct Counters
{
    uint64_t calls = 0, written = 0, held = 0, relocks = 0, noTable = 0, noWeapon = 0, busy = 0;
    uint64_t guardCalls = 0, guardHeld = 0, guardPassed = 0, guardBusy = 0;
    uint64_t frozen = 0, toBase = 0, borderCalls = 0, tailCalls = 0, planted = 0, steps = 0, hipsLimited = 0;
    uint64_t kneeHinge = 0; // border calls that solved a leg with the knee hinge (meleepose::BorderInfo::hingeLegs > 0)
    uint64_t kneeClamps = 0, kneeRate = 0; // border calls whose knee guard limited a knee (meleepose::BorderKneeGuard: limit / rate)
    uint64_t girdleHeld = 0, girdlePassed = 0; // first-person girdle hold (MeleePoseGuard.hpp GirdleStep): replaced / passed frames
    double meanMicros = 0.0, maxMicros = 0.0;
};
Counters GetCounters();
struct LastStep // the last Apply that ran the layer (tests / the offline replay)
{
    int32_t body = -1, clip = -1; // clip: global clip index of the body's table
    float clockRow = 0.0f, weight = 0.0f, rmsDeg = 0.0f;
    float hipsOffset = 0.0f; // borders: Hips height shown minus the layer's written height (m)
    float clipShare = 1.0f;  // share of the locked clip in the written pose (below 1 during a relock cross-fade)
    bool matched = false, held = false;
};
LastStep GetLastStep();
} // namespace utpp::meleepose

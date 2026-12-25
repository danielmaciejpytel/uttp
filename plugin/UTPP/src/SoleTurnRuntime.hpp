#pragma once
// Soles of the drawn body on the ground in the running game (mm/SoleTurn.hpp): the guarded call on the pose thread, once per kinematics call
// of the player, on the finished pose of whoever owns it (motion pose, game animation, ragdoll, seat) and before the skin helpers are
// computed and the pose is recorded.
//
// The script says how far the toes of the shoes of the moment go down (SetAngle, one angle per body, 0 = nothing to turn). The stage writes
// only where the third-person body is drawn: with the camera's permission or in a vehicle with the third-person body. The ground is the one
// the ground feet stage has traced under the feet, while it is fresh, by its age alone; without it the level of the capsule stands in.
// The body is the one the motion pose reports; while nothing reports one, the body of the last angle.
// With nothing to do the pose thread does one relaxed load. An exception switches only this stage off, for the session.

#include "mm/SoleTurn.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace utpp::soleturnruntime
{
enum class OffReason : uint32_t
{
    None,
    NotArmed,
    Skeleton, // a bone is missing, there twice or hangs on another one
    Exception,
    Count
};
inline constexpr const char* kStageNames[static_cast<uint32_t>(OffReason::Count)] = {"ready", "not-armed", "other-skeleton", "off-after-exception"};

inline std::atomic<OffReason> g_off{OffReason::NotArmed};
inline OffReason Off() noexcept { return g_off.load(std::memory_order_acquire); }

// ---- game thread
bool OnArmed(uint64_t aRig, std::span<const uint64_t> aNameHashes, std::span<const int16_t> aParents);
void OnDisarmed();
enum class Set : uint32_t { Refused, Same, Changed };
Set SetAngle(int32_t aBody, float aDegrees); // 0 woman, 1 man; clamped to 0..kMaxAngleDeg; another body or no number: refused, nothing changes
float Angle(int32_t aBody);
bool SetOn(bool aOn); // true = the state changed; on by default, not saved
bool On();
// One line: switch, angles, turn, pitch, height of the balls over the ground and (ground=) whether that was traced, of the last call.
void Describe(char* aOut, size_t aSize);

// ---- pose thread: the player's pose before the skin helper recompute
void Stage(void* aDesc, void* aRig, int64_t aNow) noexcept;
} // namespace utpp::soleturnruntime

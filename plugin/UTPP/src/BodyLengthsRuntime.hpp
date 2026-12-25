#pragma once
// Bone lengths of the drawn body in the running game (mm/BodyLengths.hpp): the guarded call on the pose thread, once per kinematics call
// of the player, on the finished pose of whoever owns it.
//
// The shares and the slider come from the locomotion feed (mm/BodyFigure.hpp g_shares). The stage itself decides three things:
//   - the helper gate: her lengths are drawn only as far as the skin helpers are computed for them (BodyHelperRuntime.hpp
//     QueryDrawnLengths). The first pose of a view has them at once: the call is marked, so its helpers are computed from this very pose;
//     helpers that do not come for 0.1 s take the lengths back, on foot and in a seat;
//   - what the hands hold: the published motion pose says it for its share of the arms, its last weapon for the rest, eased from pose to
//     pose and gone in a vehicle;
//   - whether the armed skeleton is the expected one: names at arming, forearm and hand lengths on the first poses.
// Every call of the female body with an arm share is marked, also when no length changes (seat clips): the helpers follow the same program
// on foot and in the seat. With nothing to do the pose thread does one relaxed load. An exception, a skeleton that does not fit or poses
// that never do switch only this stage off; the female figure then stays on the older narrowing (Off(), read by the motion host).

#include "mm/BodyLengths.hpp"

#include <atomic>
#include <cstdint>
#include <span>

namespace utpp::bodylengthsruntime
{
enum class OffReason : uint32_t
{
    None,
    Skeleton,  // a bone is missing or hangs on another one
    Lengths,   // forearms and hands of the first poses are not those of this body
    Exception,
    Count
};
inline constexpr const char* kOffNames[static_cast<uint32_t>(OffReason::Count)] = {"on", "off: other skeleton", "off: other bone lengths",
                                                                                   "off after an exception"};
inline constexpr uint32_t kFitCalls = 120; // poses that may fail the length check before the stage stays off

inline std::atomic<OffReason> g_off{OffReason::None};
inline OffReason Off() noexcept { return g_off.load(std::memory_order_acquire); }

// ---- arm / disarm (game thread) and the pose thread
bool OnArmed(uint64_t aRig, std::span<const uint64_t> aNameHashes, std::span<const int16_t> aParents);
void OnDisarmed();
// The player's pose before the skin helper recompute. Marks the writer bit of the call; true = the records changed.
bool Stage(void* aDesc, void* aRig, int64_t aNow) noexcept;
// One line: shares, gate, hands, give-way and joint distance of the last call.
void Describe(char* aOut, size_t aSize);
} // namespace utpp::bodylengthsruntime

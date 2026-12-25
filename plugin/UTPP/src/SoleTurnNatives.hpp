#pragma once
// Script side of the soles on the ground (SoleTurnRuntime.hpp):
//   UTPPSetSoleAngle(body: Int32, angleDeg: Float, flatDeg: Float, tipCm: Float) -> Bool   0 woman / 1 man, the shoes of the moment: how far
//                                          the toes go down (0..20), how far with the foot flat, how high the tip of the sole is without it
//   UTPPSetSoleTurn(on: Bool) -> Bool      the whole stage, for a before / after look; not saved; returns the state
//   UTPPSoleTurnStatus() -> String         one line
namespace utpp::soleturnnatives
{
void RegisterNatives(); // with the other natives, at the script registration
} // namespace utpp::soleturnnatives

#pragma once
// Script side of the soles on the ground (SoleTurnRuntime.hpp):
//   UTPPSetSoleAngle(body: Int32, angleDeg: Float) -> Bool   0 woman / 1 man, how far the toes of the shoes of the moment go down (0..20)
//   UTPPSetSoleTurn(on: Bool) -> Bool                        the whole stage, for a before / after look; not saved; returns the state
//   UTPPSoleTurnStatus() -> String                           one line
namespace utpp::soleturnnatives
{
void RegisterNatives(); // with the other natives, at the script registration
} // namespace utpp::soleturnnatives

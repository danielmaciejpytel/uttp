// The height sliders (body.statureFemale / body.statureMale) as the DLL gets them: centimetres against the game's height.
// tools/lua-tests/test_utpp_motion.lua compares these numbers with what utpp_motion sends.
#pragma once

#include "../src/mm/BodyScale.hpp"

namespace utpp::heightsliders
{
// female / male, slider at -10, 0 and 10
inline constexpr float kSentCm[2][3] = {{-2.5f, 7.5f, 17.5f}, {0.0f, 10.0f, 20.0f}};
static_assert(kSentCm[0][2] <= mm::bodyscale::kMaxCm && kSentCm[1][2] <= mm::bodyscale::kMaxCm, "the DLL cuts nothing off");
} // namespace utpp::heightsliders

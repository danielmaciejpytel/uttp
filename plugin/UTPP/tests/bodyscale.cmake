# ---- Body height (src/mm/BodyScale.hpp): the Root write around the game's kinematics, the centimetres, the ways to the game's size and the
# ground feet at both ends of the range. No data files.
utpp_test_exe(utpp_body_scale_test tests/BodyScaleTest.cpp src/mm/BodyScale.hpp)
add_test(NAME utpp_body_scale_test COMMAND utpp_body_scale_test)

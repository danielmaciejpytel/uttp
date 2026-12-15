# ---- Body scale (src/mm/BodyScale.hpp): the Root write around the game's kinematics and the rate of the factor. No data files.
utpp_test_exe(utpp_body_scale_test tests/BodyScaleTest.cpp src/mm/BodyScale.hpp)
add_test(NAME utpp_body_scale_test COMMAND utpp_body_scale_test)

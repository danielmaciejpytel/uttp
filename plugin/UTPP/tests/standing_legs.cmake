# ---- Straighter standing legs (src/mm/StandingLegs.hpp, a part of mm.naturalStance): the raise of the hips over planted feet on the poses of
# the real evaluator (tests/StandingLegsTest.cpp) and as the last feed-side leg stage of the real host (tests/StandingLegsHostTest.cpp).
# Mutations: 1 = the feet ride along, 2 = the offset turns with the character, 3 = no limit of the legs, 4 = turns in place aim at the whole
# goal, 5 = a step over uneven ground keeps the offset, 6 = the bend taken from the knees is not handed on; each must report a [FAIL] line.
utpp_test_exe(utpp_body_standing_legs_test tests/StandingLegsTest.cpp src/mm/StandingLegs.hpp src/mm/MotionPose.hpp)
add_test(NAME utpp_body_standing_legs_test COMMAND utpp_body_standing_legs_test ${UTPP_POSEV2_TEST_ARGS})
foreach(_m 1 2 3 4 5 6)
  utpp_test_exe(utpp_body_standing_legs_mut${_m} tests/StandingLegsTest.cpp src/mm/StandingLegs.hpp src/mm/MotionPose.hpp DEFS UTPP_STANDING_LEGS_MUTATION=${_m})
  add_test(NAME utpp_body_standing_legs_mut${_m} COMMAND utpp_body_standing_legs_mut${_m} ${UTPP_POSEV2_TEST_ARGS})
  set_tests_properties(utpp_body_standing_legs_mut${_m} PROPERTIES PASS_REGULAR_EXPRESSION "\\[FAIL\\]")
endforeach()
utpp_test_exe(utpp_body_standing_legs_host_test tests/StandingLegsHostTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
foreach(_body woman man)
  add_test(NAME utpp_body_standing_legs_host_${_body} COMMAND utpp_body_standing_legs_host_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}" ${_body})
endforeach()

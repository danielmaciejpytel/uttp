# ---- Clavicle angle of both bodies (src/mm/ClavicleAngle.hpp, tests/ClavicleAngleTest.cpp) on the poses of the standing posture test.
# Mutants: 1 = the turn never gives way to the arms of a held gun, 2 = it gives way by just as much as is missing, 3 = no average, 4 = the
# turn stays over a traversal clip; each MUST report at least one [FAIL].
utpp_test_exe(utpp_clavicle_angle_test tests/ClavicleAngleTest.cpp src/mm/ClavicleAngle.hpp src/mm/MotionPose.hpp)
add_test(NAME utpp_clavicle_angle_test COMMAND utpp_clavicle_angle_test ${UTPP_POSEV2_TEST_ARGS})
foreach(_m 1 2 3 4)
  utpp_test_exe(utpp_clavicle_angle_mut${_m} tests/ClavicleAngleTest.cpp DEFS UTPP_CLAVANGLE_MUTATION=${_m})
  add_test(NAME utpp_clavicle_angle_mut${_m} COMMAND utpp_clavicle_angle_mut${_m} ${UTPP_POSEV2_TEST_ARGS})
  set_tests_properties(utpp_clavicle_angle_mut${_m} PROPERTIES PASS_REGULAR_EXPRESSION "\\[FAIL\\]")
endforeach()
# The shares, the poses that take them back and what the hands hold in the snapshot, on the real host and driver; with the dodge clips of the
# body, when they are there, a ground dodge too.
utpp_test_exe(utpp_clavicle_angle_host_test tests/ClavicleAngleTest.cpp ${UTPP_MOTION_TRAV_OBJS}
  DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
foreach(_body woman man)
  set(_dodge "${CMAKE_CURRENT_SOURCE_DIR}/../../../Data/dodge/utpp_dodge_${_body}.utpptrav")
  if(EXISTS "${_dodge}")
    file(TO_NATIVE_PATH "${_dodge}" _dodge)
  else()
    set(_dodge)
  endif()
  add_test(NAME utpp_clavicle_angle_host_${_body} COMMAND utpp_clavicle_angle_host_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}" ${_body} ${_dodge})
endforeach()
# ---- Held guns on the pose that is drawn, after every stage of the body (tests/HeldGunTest.cpp). The last argument takes one rule away;
# each of those runs MUST report at least one [FAIL].
utpp_test_exe(utpp_supportgrip_drawn_test tests/HeldGunTest.cpp src/mm/ClavicleAngle.hpp src/mm/BodyLengths.hpp src/mm/SupportGrip.hpp)
add_test(NAME utpp_supportgrip_drawn_test COMMAND utpp_supportgrip_drawn_test ${UTPP_POSEV2_TEST_ARGS})
foreach(_m RANGE 1 19)
  add_test(NAME utpp_supportgrip_drawn_mut${_m} COMMAND utpp_supportgrip_drawn_test ${UTPP_POSEV2_TEST_ARGS} ${_m})
  set_tests_properties(utpp_supportgrip_drawn_mut${_m} PROPERTIES PASS_REGULAR_EXPRESSION "\\[FAIL\\]")
endforeach()

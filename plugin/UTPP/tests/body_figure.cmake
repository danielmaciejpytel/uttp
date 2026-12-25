# ---- Body figure (src/mm/BodyFigure.hpp): the shares of the figure repair and its sliders. The stages that read them add their own files:
# the late bone lengths (tests/body_lengths.cmake) and the clavicle angle of the motion pose (tests/clavicle_angle.cmake).
utpp_test_exe(utpp_body_figure_test tests/BodyFigureTest.cpp src/mm/BodyFigure.hpp src/mm/CoreWriteRecord.hpp src/mm/GameIntegration.hpp)
add_test(NAME utpp_body_figure_test COMMAND utpp_body_figure_test)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/src/BodyLengthsRuntime.cpp")
  target_sources(UTPP PRIVATE src/BodyLengthsRuntime.cpp src/BodyLengthsRuntime.hpp src/mm/BodyLengths.hpp)
endif()
include(${CMAKE_CURRENT_SOURCE_DIR}/tests/body_lengths.cmake OPTIONAL)
include(${CMAKE_CURRENT_SOURCE_DIR}/tests/clavicle_angle.cmake OPTIONAL)
include(${CMAKE_CURRENT_SOURCE_DIR}/tests/standing_legs.cmake OPTIONAL)
# ---- The arms when something else takes them over (tests/ArmHandOverTest.cpp): the elbow under a long gun during a reload, in the real evaluator,
# and the weight of a hand on an obstacle at a hand-over to the other driver, on the real host and driver.
utpp_test_exe(utpp_body_arm_hand_over_test tests/ArmHandOverTest.cpp src/mm/ClavicleAngle.hpp src/mm/MotionPose.hpp)
add_test(NAME utpp_body_arm_hand_over_test COMMAND utpp_body_arm_hand_over_test ${UTPP_POSEV2_TEST_ARGS})
utpp_test_exe(utpp_body_arm_hand_over_host_test tests/ArmHandOverTest.cpp ${UTPP_MOTION_TRAV_OBJS}
  DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
foreach(_body woman man)
  add_test(NAME utpp_body_arm_hand_over_host_${_body} COMMAND utpp_body_arm_hand_over_host_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}" ${_body})
endforeach()

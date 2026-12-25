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

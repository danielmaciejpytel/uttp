# ---- Body height (src/mm/BodyScale.hpp): the Root write around the game's kinematics, the centimetres, the ways to the game's size and the
# ground feet at both ends of the range. No data files.
utpp_test_exe(utpp_body_scale_test tests/BodyScaleTest.cpp src/mm/BodyScale.hpp)
add_test(NAME utpp_body_scale_test COMMAND utpp_body_scale_test)
# ---- Body shape (src/mm/BodyShape.hpp, src/BodyShapeRuntime.hpp): width, depth, waist and body length on the recorded merged rigs of both
# bodies (frames outside Git, under Build/test-data; the test exists only where they do).
set(_utpp_shape_fixtures "${CMAKE_CURRENT_SOURCE_DIR}/../../../Build/test-data")
if(EXISTS "${_utpp_shape_fixtures}/body_helper_woman/frames.txt" AND EXISTS "${_utpp_shape_fixtures}/body_helper_man/frames.txt")
  utpp_test_exe(utpp_body_shape_test tests/BodyShapeTest.cpp src/BodyShapeRuntime.hpp src/mm/BodyShape.hpp src/mm/BodyShapeHelpers.hpp src/mm/BodyScale.hpp)
  add_test(NAME utpp_body_shape_test COMMAND utpp_body_shape_test "${_utpp_shape_fixtures}/body_helper_woman" "${_utpp_shape_fixtures}/body_helper_man")
endif()

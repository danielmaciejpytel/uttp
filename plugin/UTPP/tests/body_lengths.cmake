# ---- Late bone lengths of the drawn body (src/mm/BodyLengths.hpp) on recorded and synthetic poses of both bodies (frames outside Git, under
# Build/test-data; the tests exist only where they do). Each mutation takes one rule away and has to be reported.
set(_utpp_lengths_fixtures "${CMAKE_CURRENT_SOURCE_DIR}/../../../Build/test-data")
if(EXISTS "${_utpp_lengths_fixtures}/body_helper_woman/frames.txt" AND EXISTS "${_utpp_lengths_fixtures}/body_helper_man/frames.txt")
  utpp_test_exe(utpp_body_lengths_test tests/BodyLengthsTest.cpp src/mm/BodyLengths.hpp src/mm/BodyFigure.hpp)
  add_test(NAME utpp_body_lengths_test COMMAND utpp_body_lengths_test "${_utpp_lengths_fixtures}/body_helper_woman" "${_utpp_lengths_fixtures}/body_helper_man")
  foreach(_mut 1 2 3 4) # difference instead of the band, no gun line, no width floor, no helper gate
    utpp_test_exe(utpp_body_lengths_test_mut${_mut} tests/BodyLengthsTest.cpp DEFS UTPP_BODY_LENGTHS_MUTATION=${_mut})
    add_test(NAME utpp_body_lengths_test_mut${_mut} COMMAND utpp_body_lengths_test_mut${_mut} "${_utpp_lengths_fixtures}/body_helper_woman" "${_utpp_lengths_fixtures}/body_helper_man")
    set_tests_properties(utpp_body_lengths_test_mut${_mut} PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
  endforeach()
endif()

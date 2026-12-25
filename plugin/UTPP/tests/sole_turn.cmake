# ---- Soles of the drawn body on the ground (src/mm/SoleTurn.hpp, src/SoleTurnRuntime.cpp): the toes go down by the angle of the shoes while the
# foot lies on the ground. Each mutation takes one rule of the law away and has to be reported.
utpp_test_exe(utpp_body_sole_turn_test tests/SoleTurnTest.cpp src/mm/SoleTurn.hpp)
add_test(NAME utpp_body_sole_turn_test COMMAND utpp_body_sole_turn_test)
# 1 no pitch part, 2 no height part, 3 no roll part, 4 no opening limit, 5 other sign, 6 lost ground stays as it was, 7 a raised toe pays for
# nothing, 8 the turn opens in the air as on the ground, 9 the level of the capsule counts like traced ground, 10 no edge, 11 a standing foot
# counts like one that lands, 12 a standing foot gives its turn back at once, 13 ground far over the ball counts like any other, 14 the
# closing has no limit, 15 a deeper ball always takes back more at the same rate, 16 the ground of a seat counts for every foot, 17 the ground
# of a seat fades like any other that is lost, 18 a ball that leaves the ground for a moment has never stood, 19 the tips of all shoes count as
# equally high, 20 no angle for a flat foot, 21 every foot on the ground gets the angle of a flat one
foreach(_mut 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21)
  utpp_test_exe(utpp_body_sole_turn_test_mut${_mut} tests/SoleTurnTest.cpp DEFS UTPP_SOLE_TURN_MUTATION=${_mut})
  add_test(NAME utpp_body_sole_turn_test_mut${_mut} COMMAND utpp_body_sole_turn_test_mut${_mut})
  set_tests_properties(utpp_body_sole_turn_test_mut${_mut} PROPERTIES PASS_REGULAR_EXPRESSION "\\[FAIL\\]")
endforeach()
# Whole frames through the real hooks under both pose owners, on the recorded poses of both bodies (outside Git, under Build/test-data; the
# tests exist only where they do).
set(_utpp_sole_fixtures "${CMAKE_CURRENT_SOURCE_DIR}/../../../Build/test-data")
if(EXISTS "${_utpp_sole_fixtures}/body_helper_woman/frames.txt" AND EXISTS "${_utpp_sole_fixtures}/body_helper_man/frames.txt")
  utpp_test_exe(utpp_body_sole_turn_frame_test tests/SoleTurnFrameTest.cpp src/FkHook.cpp src/PoseHook.cpp src/EarlyPoseRuntime.cpp
    src/BodyHelperRuntime.cpp src/BodyLengthsRuntime.cpp src/SoleTurnRuntime.cpp src/BodyShapeRuntime.cpp src/mm/AimOffset.cpp src/mm/MeleeAim.cpp
    src/mm/MeleeBase.cpp src/mm/MeleeBaseData.cpp src/mm/MeleePose.cpp src/mm/HeadLook.cpp
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE LIBS utpp_red4ext_sdk bcrypt)
  add_test(NAME utpp_body_sole_turn_frame_test COMMAND utpp_body_sole_turn_frame_test "${_utpp_sole_fixtures}/body_helper_woman" woman)
  add_test(NAME utpp_body_sole_turn_frame_man COMMAND utpp_body_sole_turn_frame_test "${_utpp_sole_fixtures}/body_helper_man" man)
endif()
# The table of the angles the scripts send is the one its list gives (made from shoe_sole_angles.csv, never written by hand).
add_test(NAME utpp_body_sole_table COMMAND "${UTPP_PYTHON}" -I -B "${CMAKE_CURRENT_SOURCE_DIR}/../../tools/bodyparts/gen_shoe_soles.py" --check)
# Prints the turns of recorded toes; no test, built by name only.
utpp_test_exe(utpp_body_sole_turn_replay EXCLUDE_FROM_ALL tests/SoleTurnReplay.cpp src/mm/SoleTurn.hpp)

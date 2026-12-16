# ---- Walk by default (src/input/PaceCore.hpp, CET mm.walkByDefault): key hold / double press at 30, 60 and 144 fps and the sprint rules of
# scripts/utpp_default_pace.reds against a model of the game's sprint latch (stand, crouch, jump). No data files.
utpp_test_exe(utpp_default_pace_test tests/PaceCoreTest.cpp src/input/PaceCore.hpp)
add_test(NAME utpp_default_pace_test COMMAND utpp_default_pace_test)
# Mutations (UTPP_PACE_MUTATION=N), each must fail its own check: 1 = the sprint is ended only when nothing is held (a single press from a
# crouch sprints for the whole hold); 2 = the sprint lock of the held key stays (the second press does not resume after a jump);
# 3 = the key held since a run starts the crouch sprint of the perk
foreach(_pace_mut 1 2 3)
    utpp_test_exe(utpp_default_pace_mut${_pace_mut} tests/PaceCoreTest.cpp src/input/PaceCore.hpp DEFS UTPP_PACE_MUTATION=${_pace_mut})
    add_test(NAME utpp_default_pace_mut${_pace_mut} COMMAND utpp_default_pace_mut${_pace_mut})
endforeach()
set_tests_properties(utpp_default_pace_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL crouch, one press held")
set_tests_properties(utpp_default_pace_mut2 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL jump out of a held sprint")
set_tests_properties(utpp_default_pace_mut3 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL perk, crouch out of a held run")

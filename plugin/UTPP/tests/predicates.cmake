# ---- port report 3.3 / 3.4: motion trajectory + ABP predicates (src/mm/MotionTrajectory.hpp). No data files.
# Included from plugin/UTPP/CMakeLists.txt (include(tests/predicates.cmake OPTIONAL)); expects UTPP_WARNINGS.
utpp_test_exe(utpp_mm_predicates_test tests/PredicatesTest.cpp src/mm/MotionTrajectory.hpp)
add_test(NAME utpp_mm_predicates_test COMMAND utpp_mm_predicates_test)
# J1 mutation (UTPP_TRAJV2_HEAVY_MUTATION=1: the heavy-landing threshold stays 700 at every gravity): the gravity-scaled cases
# must print FAIL.
utpp_test_exe(utpp_mm_predicates_heavy_mut1 tests/PredicatesTest.cpp src/mm/MotionTrajectory.hpp DEFS UTPP_TRAJV2_HEAVY_MUTATION=1)
add_test(NAME utpp_mm_predicates_heavy_mut1 COMMAND utpp_mm_predicates_heavy_mut1)
set_tests_properties(utpp_mm_predicates_heavy_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")

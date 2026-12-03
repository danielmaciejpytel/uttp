# ---- port report 7 stage 10.1 p.4: offline replay of recorded game feeds through the v2 stack (MotionAdapter draft).
# Included from plugin/UTPP/CMakeLists.txt (include(tests/replay.cmake OPTIONAL)); expects UTPP_WARNINGS.
# Data (outside git): woman v2 .utppmm (+ .chooser.json) and Build/test-data/replay/*.feed from tools/replay/extract_feeds.py.
# Run by the worktree build script (no ctest entry: the feed list lives in the build script).
add_executable(utpp_motion_replay EXCLUDE_FROM_ALL tests/FeedReplayMotion.cpp src/mm/MotionAdapter.hpp src/mm/ChooserMatcher.hpp src/mm/Inertializer.hpp
               src/mm/MotionDatabase.hpp src/mm/Chooser.hpp src/mm/MMMath.hpp src/mm/MotionPose.hpp src/mm/Overlay.hpp
               src/mm/OverlayFile.hpp src/mm/GripIK.hpp src/mm/IdleBreaks.hpp)
target_compile_options(utpp_motion_replay PRIVATE ${UTPP_WARNINGS} /EHsc)
target_compile_features(utpp_motion_replay PRIVATE cxx_std_20)

# Stage replay of a recorded game feed dump through the real driver and leg tail (tools/analysis/replay_pose_stages.cpp): the local pose
# of every database bone per feed, before and after the leg tail. A tool, no ctest entry; used by tools/analysis/pose_stage_pops.py.
add_executable(utpp_replay_pose_stages EXCLUDE_FROM_ALL ../../tools/analysis/replay_pose_stages.cpp src/MotionHost.cpp src/MotionDriver.cpp)
target_link_libraries(utpp_replay_pose_stages PRIVATE bcrypt)
target_compile_options(utpp_replay_pose_stages PRIVATE ${UTPP_WARNINGS} /EHsc)
# TEST_FAULTS: the feed time seam used by --budget-trip-at (a forced cost budget trip in a replay)
target_compile_definitions(utpp_replay_pose_stages PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV
                           UTPP_MOTION_DRIVER_TEST_FAULTS)
target_compile_features(utpp_replay_pose_stages PRIVATE cxx_std_20)
# Knee track on a recorded session (tests/KneeTrackReplayTest.cpp: the stage replay above, then the right knee against the driver pose;
# fixtures derived from a local recording, not shipped, live in Build/test-data/knee_track; the tests exist only where they do). The
# _mut_off entry replays with the knee over the planted foot and the knee guard off (the earlier leg tail) and must FAIL.
set(UTPP_KNEE_TRACK_FIXTURE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../Build/test-data/knee_track" CACHE PATH "Knee track feed + settings log")
set(_utpp_knee_track_data "${CMAKE_CURRENT_SOURCE_DIR}/../../../Data")
if(EXISTS "${UTPP_KNEE_TRACK_FIXTURE_DIR}/knee_track_feed_woman.txt" AND EXISTS "${_utpp_knee_track_data}/utpp_base.utppmm")
  add_executable(utpp_mm_loco_knee_track_test tests/KneeTrackReplayTest.cpp src/MotionHost.cpp src/MotionDriver.cpp)
  target_link_libraries(utpp_mm_loco_knee_track_test PRIVATE bcrypt)
  target_compile_options(utpp_mm_loco_knee_track_test PRIVATE ${UTPP_WARNINGS} /EHsc)
  target_compile_definitions(utpp_mm_loco_knee_track_test PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV
                             UTPP_MOTION_DRIVER_TEST_FAULTS)
  target_compile_features(utpp_mm_loco_knee_track_test PRIVATE cxx_std_20)
  file(TO_NATIVE_PATH "${_utpp_knee_track_data}" _utpp_kt_data)
  file(TO_NATIVE_PATH "${_utpp_knee_track_data}/utpp_base.utppmm" _utpp_kt_db)
  file(TO_NATIVE_PATH "${UTPP_KNEE_TRACK_FIXTURE_DIR}/knee_track_feed_woman.txt" _utpp_kt_feed)
  file(TO_NATIVE_PATH "${UTPP_KNEE_TRACK_FIXTURE_DIR}/knee_track_settings.log" _utpp_kt_log)
  file(TO_NATIVE_PATH "${CMAKE_CURRENT_BINARY_DIR}" _utpp_kt_out)
  add_test(NAME utpp_mm_loco_knee_track_test COMMAND utpp_mm_loco_knee_track_test "${_utpp_kt_data}" "${_utpp_kt_db}" "${_utpp_kt_feed}"
           "${_utpp_kt_log}" "${_utpp_kt_out}" woman on)
  add_test(NAME utpp_mm_loco_knee_track_man_test COMMAND utpp_mm_loco_knee_track_test "${_utpp_kt_data}" "${_utpp_kt_db}" "${_utpp_kt_feed}"
           "${_utpp_kt_log}" "${_utpp_kt_out}" man on)
  add_test(NAME utpp_mm_loco_knee_track_crouch_test COMMAND utpp_mm_loco_knee_track_test "${_utpp_kt_data}" "${_utpp_kt_db}" "${_utpp_kt_feed}"
           "${_utpp_kt_log}" "${_utpp_kt_out}" woman crouch)
  add_test(NAME utpp_mm_loco_knee_track_mut_off COMMAND utpp_mm_loco_knee_track_test "${_utpp_kt_data}" "${_utpp_kt_db}" "${_utpp_kt_feed}"
           "${_utpp_kt_log}" "${_utpp_kt_out}" woman off)
  set_tests_properties(utpp_mm_loco_knee_track_mut_off PROPERTIES PASS_REGULAR_EXPRESSION "KNEETRACK FAIL right knee stopClip: added rotation")
endif()
# Run stop foot phase on a recorded session (tests/RunStopFootReplayTest.cpp: the stage replay above with the stop foot-phase re-rank on,
# then the legs around a stop picked on a database switch; fixture derived from a local recording, not shipped, in
# Build/test-data/run_stop_foot; the tests exist only where it does). The _mut_off entry replays with the re-rank off and must FAIL.
set(UTPP_RUN_STOP_FOOT_FIXTURE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../../Build/test-data/run_stop_foot" CACHE PATH "Run stop feed + settings log")
if(EXISTS "${UTPP_RUN_STOP_FOOT_FIXTURE_DIR}/run_stop_feed_woman.txt" AND EXISTS "${_utpp_knee_track_data}/utpp_base.utppmm")
  add_executable(utpp_mm_loco_run_stop_foot_test tests/RunStopFootReplayTest.cpp src/MotionHost.cpp src/MotionDriver.cpp)
  target_link_libraries(utpp_mm_loco_run_stop_foot_test PRIVATE bcrypt)
  target_compile_options(utpp_mm_loco_run_stop_foot_test PRIVATE ${UTPP_WARNINGS} /EHsc)
  target_compile_definitions(utpp_mm_loco_run_stop_foot_test PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV
                             UTPP_MOTION_DRIVER_TEST_FAULTS)
  target_compile_features(utpp_mm_loco_run_stop_foot_test PRIVATE cxx_std_20)
  file(TO_NATIVE_PATH "${_utpp_knee_track_data}" _utpp_rs_data)
  file(TO_NATIVE_PATH "${_utpp_knee_track_data}/utpp_base.utppmm" _utpp_rs_db)
  file(TO_NATIVE_PATH "${UTPP_RUN_STOP_FOOT_FIXTURE_DIR}/run_stop_feed_woman.txt" _utpp_rs_feed)
  file(TO_NATIVE_PATH "${UTPP_RUN_STOP_FOOT_FIXTURE_DIR}/run_stop_settings.log" _utpp_rs_log)
  file(TO_NATIVE_PATH "${CMAKE_CURRENT_BINARY_DIR}" _utpp_rs_out)
  add_test(NAME utpp_mm_loco_run_stop_foot_test COMMAND utpp_mm_loco_run_stop_foot_test "${_utpp_rs_data}" "${_utpp_rs_db}" "${_utpp_rs_feed}"
           "${_utpp_rs_log}" "${_utpp_rs_out}" on)
  add_test(NAME utpp_mm_loco_run_stop_foot_mut_off COMMAND utpp_mm_loco_run_stop_foot_test "${_utpp_rs_data}" "${_utpp_rs_db}" "${_utpp_rs_feed}"
           "${_utpp_rs_log}" "${_utpp_rs_out}" off)
  set_tests_properties(utpp_mm_loco_run_stop_foot_mut_off PROPERTIES PASS_REGULAR_EXPRESSION "RUNSTOP FAIL foot moved backwards")
endif()
# Reload contact stage of the pose hook replayed on recorded text pose recordings (tools/analysis/replay_reload_contacts.cpp; scored by
# tools/analysis/reload_contacts_proof.py). Tool only, no ctest entry.
add_executable(utpp_replay_reload_contacts EXCLUDE_FROM_ALL ../../tools/analysis/replay_reload_contacts.cpp)
target_compile_options(utpp_replay_reload_contacts PRIVATE /EHsc)
target_compile_definitions(utpp_replay_reload_contacts PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
target_compile_features(utpp_replay_reload_contacts PRIVATE cxx_std_20)

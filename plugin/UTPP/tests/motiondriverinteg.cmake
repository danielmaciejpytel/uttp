# ---- port: MotionDriver integration test through the real v1 MMDriver (src/MotionHost.cpp + src/MotionDriver.cpp, no RED4ext).
# Short grounded start prediction, cancellation, and bounded support preservation.
foreach(_start_stop_test CapsuleAcceleration CancelledStart StartStopSupport AimRotation)
    utpp_test_exe(utpp_${_start_stop_test}_test tests/${_start_stop_test}Test.cpp LIBS bcrypt)
endforeach()
add_test(NAME utpp_CapsuleAcceleration_test COMMAND utpp_CapsuleAcceleration_test)
add_test(NAME utpp_AimRotation_test COMMAND utpp_AimRotation_test)
add_test(NAME utpp_CancelledStart_test COMMAND utpp_CancelledStart_test
         "${_utpp_mdmotion_data}/utpp_motion_woman.utppmm")
# The test finds its three clips by name (their indices differ between the 710 / 726 / 800 clip bakes). --baseline runs the stack WITHOUT the
# cancelled-start fix (cancelledGroundStart off): that pre-fix behaviour MUST still fail the fix checks (the test keeps detecting a missing fix).
add_test(NAME utpp_CancelledStart_baseline_mut COMMAND utpp_CancelledStart_test
         "${_utpp_mdmotion_data}/utpp_motion_woman.utppmm" --baseline)
set_tests_properties(utpp_CancelledStart_baseline_mut PROPERTIES PASS_REGULAR_EXPRESSION
                     "FAIL cancelled start outgoing removed within 0.2 seconds.*FAIL hold reports previous displayed right support")
add_test(NAME utpp_StartStopSupport_test COMMAND utpp_StartStopSupport_test "${UTPP_MMDB_TEST_FILE}")

# Crouch stance-entry legality and contact-correction continuity regressions.
foreach(_crouch_test CrouchStanceAdmission CrouchFootContinuity)
    utpp_test_exe(utpp_${_crouch_test}_test tests/${_crouch_test}Test.cpp LIBS bcrypt)
endforeach()
add_test(NAME utpp_CrouchStanceAdmission_test COMMAND utpp_CrouchStanceAdmission_test
         "${_utpp_mdmotion_data}/utpp_motion_woman.utppmm"
         "${_utpp_mdmotion_data}/utpp_motion_woman.chooser.json")
add_test(NAME utpp_CrouchFootContinuity_test COMMAND utpp_CrouchFootContinuity_test "${UTPP_MMDB_TEST_FILE}")

# Included from tests/motiondriver.cmake (UTPP-MOTION SEAM line); expects UTPP_WARNINGS, UTPP_MMDB_TEST_FILE and _utpp_mdmotion_data_native.
# Arguments: <data dir> (v2 files, motion-derived, outside git) <v1 database> <feeds from <root>\Build\test-data\replay>. Missing files FAIL.
set(_utpp_mdmotioni_replay "${_utpp_mdmotion_data}/../Build/test-data/replay")
set(_utpp_mdmotioni_feeds)
foreach(_s slow_walk_half_stick run_arc_left flick_180_run crouch_walk_turns sprint_start_stop idle_then_start_sideways)
    file(TO_NATIVE_PATH "${_utpp_mdmotioni_replay}/20261007-175300_${_s}.feed" _f)
    list(APPEND _utpp_mdmotioni_feeds "${_f}")
endforeach()

# Current-frame root transaction, orientation retargeting and host application contracts.
foreach(_graph_test MotionRootFrame MotionOrientationPose MotionOrientationFeet PoseRootHook ProvidedRootFrame)
    utpp_test_exe(utpp_${_graph_test}_test tests/${_graph_test}Test.cpp LIBS bcrypt)
endforeach()
add_test(NAME utpp_MotionRootFrame_test COMMAND utpp_MotionRootFrame_test)
# Root frame relative to the drawn capsule (the coming tick's turn); the mutant ignores it and must FAIL.
utpp_test_exe(utpp_MotionRootFrameAhead_test tests/MotionRootFrameAheadTest.cpp)
add_test(NAME utpp_MotionRootFrameAhead_test COMMAND utpp_MotionRootFrameAhead_test)
utpp_test_exe(utpp_MotionRootFrameAhead_mut1 tests/MotionRootFrameAheadTest.cpp DEFS UTPP_ROOT_AHEAD_MUTATION=1)
add_test(NAME utpp_MotionRootFrameAhead_mut1 COMMAND utpp_MotionRootFrameAhead_mut1)
set_tests_properties(utpp_MotionRootFrameAhead_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
add_test(NAME utpp_MotionOrientationPose_test COMMAND utpp_MotionOrientationPose_test)
add_test(NAME utpp_MotionOrientationFeet_test COMMAND utpp_MotionOrientationFeet_test "${UTPP_MOTION_DB_TEST_FILE}")
add_test(NAME utpp_PoseRootHook_test COMMAND utpp_PoseRootHook_test
         "${_utpp_mdmotion_data}/utpp_motion_woman.utppmm"
         "${_utpp_mdmotion_data}/motion/utpp_overlays_woman.utppov")
add_test(NAME utpp_ProvidedRootFrame_test COMMAND utpp_ProvidedRootFrame_test "${UTPP_MMDB_PACK_TEST_FILE}")
utpp_test_exe(utpp_CameraTargetRoot_test tests/CameraTargetRootTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
add_test(NAME utpp_CameraTargetRoot_test COMMAND utpp_CameraTargetRoot_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}")
# Rest turn-in-place (MotionAdapter restTurn): the mutant never admits it and MUST fail the "rest TIP" checks of the real-host test.
utpp_test_exe(utpp_CameraTargetRoot_mut_resttip tests/CameraTargetRootTest.cpp src/MotionHost.cpp src/MotionDriver.cpp
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV UTPP_REST_TURN_MUTATION=1 LIBS bcrypt)
add_test(NAME utpp_CameraTargetRoot_mut_resttip COMMAND utpp_CameraTargetRoot_mut_resttip "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}")
set_tests_properties(utpp_CameraTargetRoot_mut_resttip PROPERTIES PASS_REGULAR_EXPRESSION "FAIL rest TIP")
# Rest TIP source / aim exclusions: UTPP_REST_OWNER_MUTATION=1 (every offset counts as owned) must fail the "foreign" cases,
# UTPP_REST_TURN_MUTATION=3 (aim intent does not exclude it) the "aim intent" cases, UTPP_REST_TURN_MUTATION=2 (the rest TIP
# counts as an aim start) the slide-exit hold checks.
foreach(_rm "OWNER_MUTATION=1;foreign" "OWNER_MUTATION=2;is played: the last lease step" "OWNER_MUTATION=3;(is played: the last lease step|fallback reaches the 40deg knee)" "TURN_MUTATION=3;aim intent" "TURN_MUTATION=2;does not release")
    list(GET _rm 0 _def)
    list(GET _rm 1 _what)
    string(REGEX REPLACE "[^A-Za-z0-9]" "" _tag "${_def}")
    utpp_test_exe(utpp_CameraTargetRoot_mut_${_tag} tests/CameraTargetRootTest.cpp src/MotionHost.cpp src/MotionDriver.cpp
        DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV UTPP_REST_${_def} LIBS bcrypt)
    add_test(NAME utpp_CameraTargetRoot_mut_${_tag} COMMAND utpp_CameraTargetRoot_mut_${_tag} "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}")
    set_tests_properties(utpp_CameraTargetRoot_mut_${_tag} PROPERTIES PASS_REGULAR_EXPRESSION "FAIL .*${_what}")
endforeach()
# Rest turn-in-place vs its footwork-less fallback on the recorded rest offsets, real host, both bodies (tests/RestFallbackShareTest.cpp).
# The mutant never admits the rest turn-in-place and MUST fail the share check.
foreach(_rs "share" "share_mut_resttip;UTPP_REST_TURN_MUTATION=1")
    list(GET _rs 0 _tag)
    list(LENGTH _rs _rs_n)
    if(_rs_n GREATER 1) # mutant: own objects
        set(_src ${UTPP_MOTION_SRCS})
    else()
        set(_src ${UTPP_MOTION_TRAV_OBJS})
    endif()
    utpp_test_exe(utpp_rest_offset_${_tag} tests/RestFallbackShareTest.cpp ${_src}
        DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV)
    if(_rs_n GREATER 1)
        list(GET _rs 1 _def)
        target_compile_definitions(utpp_rest_offset_${_tag} PRIVATE ${_def})
    endif()
    target_link_libraries(utpp_rest_offset_${_tag} PRIVATE bcrypt)
    foreach(_body woman man)
        add_test(NAME utpp_rest_offset_${_tag}_${_body} COMMAND utpp_rest_offset_${_tag} "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}" ${_body})
        if(_rs_n GREATER 1)
            set_tests_properties(utpp_rest_offset_${_tag}_${_body} PROPERTIES PASS_REGULAR_EXPRESSION "FAIL .*the fallback carries")
        endif()
    endforeach()
endforeach()
# The coming tick's body turn derived by the real host from its last body yaw command, in the game's order and with the command applied
# before the feed (tests/BodyTurnAheadHostTest.cpp).
utpp_test_exe(utpp_bodyturn_ahead_host_test tests/BodyTurnAheadHostTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
add_test(NAME utpp_bodyturn_ahead_host_test COMMAND utpp_bodyturn_ahead_host_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}")
# Mutants: YAW_AHEAD 1 = the tolerance-only match (an applied step below 0.5 deg is counted again), ROOT_AHEAD 1 = the root frame ignores
# the derived turn (heading dip at the long frame); each MUST print its FAIL line.
foreach(_m "YAW_AHEAD;applied first: the derived turn stays 0" "ROOT_AHEAD;game order: no heading dip at the long frame")
    list(GET _m 0 _def)
    list(GET _m 1 _what)
    string(TOLOWER "${_def}" _tag)
    utpp_test_exe(utpp_bodyturn_ahead_host_mut_${_tag} tests/BodyTurnAheadHostTest.cpp src/MotionHost.cpp src/MotionDriver.cpp
        DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV
             UTPP_${_def}_MUTATION=1 LIBS bcrypt)
    add_test(NAME utpp_bodyturn_ahead_host_mut_${_tag} COMMAND utpp_bodyturn_ahead_host_mut_${_tag} "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}")
    set_tests_properties(utpp_bodyturn_ahead_host_mut_${_tag} PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ${_what}")
endforeach()
# Body height at -10 / 0 / +10 cm and at the ends of its slider on the real host and driver (tests/BodyHeightHostTest.cpp): planted feet of a steady
# walk, jog and strafe, a height changed while walking, climbs and vaults.
utpp_test_exe(utpp_body_height_host_test tests/BodyHeightHostTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
foreach(_body woman man)
    add_test(NAME utpp_body_height_host_${_body} COMMAND utpp_body_height_host_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}" ${_body})
endforeach()
# The figure's shares from the real host (tests/BodyFigureHostTest.cpp): on foot, seat, get-up, first person, length stage off, disarm.
utpp_test_exe(utpp_body_figure_host_test tests/BodyFigureHostTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
foreach(_body woman man)
    add_test(NAME utpp_body_figure_host_${_body} COMMAND utpp_body_figure_host_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}" ${_body})
endforeach()
# Bone lengths of the host pose (tests/HostBodyLengthsTest.cpp) with the full host database: its subset already has the female lengths.
# Mutant 1 = the database's own skeleton is shown, 2 = its own step rate on the male body's shorter legs (the planted feet slide).
utpp_test_exe(utpp_host_body_lengths_test tests/HostBodyLengthsTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
foreach(_body woman man)
    add_test(NAME utpp_host_body_lengths_${_body} COMMAND utpp_host_body_lengths_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_FULL_TEST_FILE}" ${_body})
endforeach()
utpp_test_exe(utpp_host_body_lengths_mut1 tests/HostBodyLengthsTest.cpp src/MotionHost.cpp src/MotionDriver.cpp
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV UTPP_HOST_LENGTHS_MUTATION=1 LIBS bcrypt)
add_test(NAME utpp_host_body_lengths_mut1 COMMAND utpp_host_body_lengths_mut1 "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_FULL_TEST_FILE}" man)
set_tests_properties(utpp_host_body_lengths_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL standing, released and back: V keeps the bone lengths")
utpp_test_exe(utpp_host_body_lengths_mut2 tests/HostBodyLengthsTest.cpp src/MotionHost.cpp src/MotionDriver.cpp
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV UTPP_HOST_LENGTHS_MUTATION=2 LIBS bcrypt)
add_test(NAME utpp_host_body_lengths_mut2 COMMAND utpp_host_body_lengths_mut2 "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_FULL_TEST_FILE}" man)
set_tests_properties(utpp_host_body_lengths_mut2 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL planted feet of the host pose hold")
# Entry to third person (tests/ThirdPersonEntryHostTest.cpp): the whole pose on the first frame.
utpp_test_exe(utpp_third_person_entry_host_test tests/ThirdPersonEntryHostTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
add_test(NAME utpp_third_person_entry_host_test COMMAND utpp_third_person_entry_host_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_FULL_TEST_FILE}")
# Facing while a ground dodge clip plays (tests/DodgeFacingHostTest.cpp, real host + driver, the baked Female dodge clips): the body yaw
# commands hold under the clip, the turn resumes after the hand-back; test baseline and shipped option sets at 30 / 60 / 144 Hz.
# Mutant DODGE_FACING 1 = the body keeps turning, 2 = the orientation warp keeps running under the clip; each MUST print its FAIL line.
set(_utpp_dodge_facing_file "${CMAKE_CURRENT_SOURCE_DIR}/../../../Data/dodge/utpp_dodge_woman.utpptrav")
set(_utpp_dodge_facing_man "${CMAKE_CURRENT_SOURCE_DIR}/../../../Data/dodge/utpp_dodge_man.utpptrav")
if(EXISTS "${_utpp_dodge_facing_file}" AND EXISTS "${_utpp_dodge_facing_man}")
  file(TO_NATIVE_PATH "${_utpp_dodge_facing_file}" _utpp_dodge_facing_native)
  file(TO_NATIVE_PATH "${_utpp_dodge_facing_man}" _utpp_dodge_facing_man_native)
  foreach(_v "test;0" "mut1;1" "mut2;2")
    list(GET _v 0 _tag)
    list(GET _v 1 _mut)
    utpp_test_exe(utpp_loco_dodge_facing_host_${_tag} tests/DodgeFacingHostTest.cpp src/MotionHost.cpp src/MotionDriver.cpp
        DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV
             UTPP_DODGE_FACING_MUTATION=${_mut} LIBS bcrypt)
    add_test(NAME utpp_loco_dodge_facing_host_${_tag} COMMAND utpp_loco_dodge_facing_host_${_tag} "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}"
             "${_utpp_dodge_facing_native}" "${_utpp_dodge_facing_man_native}")
  endforeach()
  set_tests_properties(utpp_loco_dodge_facing_host_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL [^\n]*drawn heading holds")
  # mutant 2 runs without the dodge facing hold (JUMPPICK 46): with it the matcher keeps its clip after the fixture's dodge (stick 90 deg
  # off the held facing) and the warp has no new selection to run on under the clip
  target_compile_definitions(utpp_loco_dodge_facing_host_mut2 PRIVATE UTPP_JUMPPICK_MUTATION=46)
  set_tests_properties(utpp_loco_dodge_facing_host_mut2 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL [^\n]*shipped options 30 Hz: drawn heading holds")
endif()
# StanceGuard on a one-feed ground loss reported only by the physics probe: fade instead of a one-feed cut (tests/StanceGroundLossFadeTest.cpp).
# Mutant: STANCE_FADE 1 = the ground loss cuts the guard in one feed; it MUST print its FAIL line.
foreach(_v "test;0" "mut_stance_fade;1")
    list(GET _v 0 _tag)
    list(GET _v 1 _mut)
    utpp_test_exe(utpp_stance_ground_loss_${_tag} tests/StanceGroundLossFadeTest.cpp src/MotionHost.cpp src/MotionDriver.cpp
        DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV
             UTPP_STANCE_FADE_MUTATION=${_mut} LIBS bcrypt)
    add_test(NAME utpp_stance_ground_loss_${_tag} COMMAND utpp_stance_ground_loss_${_tag} "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}")
endforeach()
set_tests_properties(utpp_stance_ground_loss_mut_stance_fade PROPERTIES
                     PASS_REGULAR_EXPRESSION "FAIL ground loss: the guard fades out instead of dropping its correction in one feed")
utpp_test_exe(utpp_CapsuleBraking_test tests/CapsuleBrakingTest.cpp)
add_test(NAME utpp_CapsuleBraking_test COMMAND utpp_CapsuleBraking_test)
utpp_test_exe(utpp_CapsuleBrakingHost_test tests/CapsuleBrakingHostTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
# The v1 database must hold the Run/Crouch/Sprint _Stop_F clips: the legacy slowdown (motionhost::DecelTarget under v1) is their capsule stop profile.
# The dense subset (UTPP_MMDB_TEST_FILE, 2026-10-06) only has Walk_Stop_F, so the profile is 0 and the test cannot run meaningfully; the game's
# v1 bake (PREFERRED_DATABASE in cet/utpp_core/init.lua) is used, falling back to the subset only when it is absent (the test then fails with the cause).
set(_utpp_capbrake_v1db "${_utpp_mdmotion_data}/utpp_base.utppmm")
if(NOT EXISTS "${_utpp_capbrake_v1db}")
    set(_utpp_capbrake_v1db "${UTPP_MMDB_TEST_FILE}")
endif()
add_test(NAME utpp_CapsuleBrakingHost_test COMMAND utpp_CapsuleBrakingHost_test "${_utpp_mdmotion_data_native}" "${_utpp_capbrake_v1db}")
# Negative control: a v1 database without the *_Run_Stop_F profile (the dense subset) MUST be reported by the fixture check.
add_test(NAME utpp_CapsuleBrakingHost_wrongdb_mut COMMAND utpp_CapsuleBrakingHost_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}")
set_tests_properties(utpp_CapsuleBrakingHost_wrongdb_mut PROPERTIES PASS_REGULAR_EXPRESSION "FAIL fixture reproduces legacy slowdown under base ownership")

utpp_test_exe(utpp_RefaceStartPolicy_test tests/RefaceStartPolicyTest.cpp)
add_test(NAME utpp_RefaceStartPolicy_test COMMAND utpp_RefaceStartPolicy_test)

# Explicit recording/fixture arguments are required; recordings are not repository assets.
utpp_test_exe(utpp_RefaceStartDirection_test EXCLUDE_FROM_ALL tests/RefaceStartDirectionTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
utpp_test_exe(utpp_motion_driver_integ_test tests/MotionDriverIntegrationTest.cpp ${UTPP_HOST_TRAV_OBJ} src/MotionHost.hpp ${UTPP_DRIVER_TRAV_OBJ}
               src/MotionDriver.hpp src/State.hpp src/mm/MotionAdapter.hpp src/mm/MotionPose.hpp src/mm/GameIntegration.hpp LIBS bcrypt)
# UTPP_MOTION_DRIVER_TEST_TRAV: motiondriver::TestForceTraversal (check 8i, one montage through the real path; never in the DLL)
target_compile_definitions(utpp_motion_driver_integ_test PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV)
target_compile_features(utpp_motion_driver_integ_test PRIVATE cxx_std_20)
# The suite runs as three ctest entries (same executable, trailing "--shard <i>/<n>", see main() of tests/MotionDriverIntegrationTest.cpp):
# shard 0 (this name) = section 1, every in-process section (shared process-global state, so they stay together) and a third of the
# independent tail children; shards 1 / 2 = the other two thirds of the tail children (7e - 7i, pistol aim exits, weapon upper / grip cases).
# Together they run exactly the checks of the former single run. The names end in integ_test (quick-set exclusion) and carry "slow".
add_test(NAME utpp_motion_driver_integ_test COMMAND utpp_motion_driver_integ_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}"
         ${_utpp_mdmotioni_feeds} --shard 0/3)
foreach(_shard 1 2)
    add_test(NAME utpp_motion_driver_integ_s${_shard}_integ_test COMMAND utpp_motion_driver_integ_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}"
             ${_utpp_mdmotioni_feeds} --shard ${_shard}/3)
    set_tests_properties(utpp_motion_driver_integ_s${_shard}_integ_test PROPERTIES LABELS slow)
endforeach()
# removed 2026-11-05 (review R14), which cheaper test kills the same site: utpp_mm_vehexit_loco_mut4

# Focused gravity handoff through the same driver seam; no full integration suite is run.
utpp_test_exe(utpp_motion_driver_gravity_test tests/MotionDriverGravityTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
add_test(NAME utpp_motion_driver_gravity_test COMMAND utpp_motion_driver_gravity_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}")

utpp_test_exe(utpp_stance_calibration_test tests/StanceCalibrationTest.cpp DEFS WIN32_LEAN_AND_MEAN NOMINMAX)
add_test(NAME utpp_stance_calibration_test COMMAND utpp_stance_calibration_test)

utpp_test_exe(utpp_offset_root_frame_test tests/OffsetRootFrameTest.cpp)
add_test(NAME utpp_offset_root_frame_test COMMAND utpp_offset_root_frame_test "${UTPP_MMDB_TEST_FILE}")

# utpp_mm_steering_test, check "keyboard run 90: max lateral offset >= 3 cm below 0.3.6 and < 21 cm" (re-baselined 2026-10-22 after 4bfa6e8
# fixed the offset-root integration, see the comment in tests/MMSteeringTest.cpp). The mutant drops the 0.3.7 root warp + heading lean from the
# 0.3.9 feature set: the lateral offset returns to the 25 cm clamp and exactly that check MUST fail (the regex pins it, so another failure cannot count).
utpp_test_exe(utpp_mm_steering_mut_nowarplean tests/MMSteeringTest.cpp DEFS UTPP_STEER_LATERAL_MUTATION=1)
add_test(NAME utpp_mm_steering_mut_nowarplean COMMAND utpp_mm_steering_mut_nowarplean "${UTPP_MMDB_TEST_FILE}")
set_tests_properties(utpp_mm_steering_mut_nowarplean PROPERTIES PASS_REGULAR_EXPRESSION "FAIL\\] subset: keyboard run 90: max lateral offset")

# utpp_mm_chooser_matcher_test oracle (re-baselined 2026-10-22): ExpectedExcluded knows the stance-entry admission of f973894 (stand<->crouch entry clips
# are not selectable at dt 0). Mutation 5 (UTPP_MOTION_SNAP_MUTATION, entry clips always admitted) selects the transition start in the crouch/idle probes
# and MUST fail them; the regex pins the probe messages ("idle pose, crouch set ..."), which only the stance-entry rule of the oracle can produce here.
utpp_test_exe(utpp_mm_chooser_matcher_mut5 tests/ChooserMatcherTest.cpp DEFS UTPP_MOTION_SNAP_MUTATION=5)
add_test(NAME utpp_mm_chooser_matcher_mut5 COMMAND utpp_mm_chooser_matcher_mut5 "${UTPP_MOTION_DB_TEST_FILE}" "${UTPP_MOTION_DB_MAN_TEST_FILE}")
set_tests_properties(utpp_mm_chooser_matcher_mut5 PROPERTIES PASS_REGULAR_EXPRESSION "idle pose, crouch set")

# Narrow ordinary-MM playback checks; these do not run the full matcher suite.
foreach(_rate_test MotionPlayRate MotionMatcherPlayRateFocused)
    utpp_test_exe(utpp_${_rate_test}_test tests/${_rate_test}Test.cpp)
endforeach()
target_link_libraries(utpp_MotionPlayRate_test PRIVATE bcrypt)
add_test(NAME utpp_MotionPlayRate_test COMMAND utpp_MotionPlayRate_test
         "${_utpp_mdmotion_data}/utpp_motion_woman.utppmm")
add_test(NAME utpp_MotionMatcherPlayRateFocused_test COMMAND utpp_MotionMatcherPlayRateFocused_test
         "${_utpp_mdmotion_data}/utpp_motion_woman.utppmm"
         "${_utpp_mdmotion_data}/utpp_motion_woman.chooser.json")

# Preserve pose-query phase at excluded non-loop tails when caller history is absent.
utpp_test_exe(utpp_NonLoopReselection_test tests/NonLoopReselectionTest.cpp)
# Data base: the twistfix slide bundle installed in the game (the pass of 2026-10-17 was measured on it); falls back to the
# package pair (Data/utpp_motion_woman) if absent. Same pattern as jumppick.cmake.
set(_utpp_nlr_base "${_utpp_mdmotion_data}/utpp_motion_woman_knee_twistfix_slide")
if(NOT (EXISTS "${_utpp_nlr_base}.utppmm" AND EXISTS "${_utpp_nlr_base}.chooser.json"))
    set(_utpp_nlr_base "${_utpp_mdmotion_data}/utpp_motion_woman")
endif()
add_test(NAME utpp_NonLoopReselection_test COMMAND utpp_NonLoopReselection_test
         "${_utpp_nlr_base}.utppmm"
         "${_utpp_nlr_base}.chooser.json")
# Mutant = the behaviour before the fix (no last-pose fallback: an empty caller PoseHistory keeps every pose channel at the database mean);
# the phase repeats of the original defect MUST be reported (the regex pins the primary check).
utpp_test_exe(utpp_NonLoopReselection_mut_nolastpose tests/NonLoopReselectionTest.cpp DEFS UTPP_NLR_NO_LAST_POSE_MUTATION=1)
add_test(NAME utpp_NonLoopReselection_mut_nolastpose COMMAND utpp_NonLoopReselection_mut_nolastpose
         "${_utpp_nlr_base}.utppmm"
         "${_utpp_nlr_base}.chooser.json")
set_tests_properties(utpp_NonLoopReselection_mut_nolastpose PROPERTIES PASS_REGULAR_EXPRESSION "gait1 repeated non-loop phase")

# Vehicle-exit pose seed: the first v2 search after the re-entry reads the captured exit pose (PoseHistory) instead of the database mean.
# Same data base as the non-loop test (a bundle without the VX_* clips is enough: the test uses rows of PSD_Dense_Stand_Idles).
utpp_test_exe(utpp_mm_vehexit_seed_test tests/VehExitSeedTest.cpp)
add_test(NAME utpp_mm_vehexit_seed_test COMMAND utpp_mm_vehexit_seed_test
         "${_utpp_nlr_base}.utppmm"
         "${_utpp_nlr_base}.chooser.json")

# Actual-data live outgoing-clip blend and PoseEvaluator raw/montage bridge contracts.
foreach(_crossfade_test MotionBlendStack PoseLiveCrossfade)
    utpp_test_exe(utpp_${_crossfade_test}_test tests/${_crossfade_test}Test.cpp LIBS bcrypt)
endforeach()
add_test(NAME utpp_MotionBlendStack_test COMMAND utpp_MotionBlendStack_test
         "${_utpp_mdmotion_data}/utpp_motion_woman.utppmm")
# Mutations of the carried steering (UTPP_STEER_CARRY_MUTATION in src/mm/MotionBlendStack.hpp): 1 = nothing carried, 2 = a short-way
# residual beyond 135 deg carried too; each must fail its own check.
foreach(_utpp_carry_mut 1 2)
    utpp_test_exe(utpp_MotionBlendStack_carry_mut${_utpp_carry_mut} tests/MotionBlendStackTest.cpp DEFS UTPP_STEER_CARRY_MUTATION=${_utpp_carry_mut}
        LIBS bcrypt)
    add_test(NAME utpp_MotionBlendStack_carry_mut${_utpp_carry_mut} COMMAND utpp_MotionBlendStack_carry_mut${_utpp_carry_mut}
             "${_utpp_mdmotion_data}/utpp_motion_woman.utppmm")
endforeach()
set_tests_properties(utpp_MotionBlendStack_carry_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL carried steering [+-]60 deg")
set_tests_properties(utpp_MotionBlendStack_carry_mut2 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL carried steering short way")
add_test(NAME utpp_PoseLiveCrossfade_test COMMAND utpp_PoseLiveCrossfade_test
         "${_utpp_mdmotion_data}/utpp_motion_woman.utppmm"
         "${_utpp_mdmotion_data}/motion/utpp_overlays_woman.utppov")

# Planar native-root semantics are an offline candidate, not enabled in the game.
utpp_test_exe(utpp_MotionOffsetRoot_test tests/MotionOffsetRootTest.cpp)
add_test(NAME utpp_MotionOffsetRoot_test COMMAND utpp_MotionOffsetRoot_test)
utpp_test_exe(utpp_MotionOffsetRoot_release_mut1 tests/MotionOffsetRootTest.cpp DEFS UTPP_ROOT_RELEASE_MUTATION=1)
add_test(NAME utpp_MotionOffsetRoot_release_mut1 COMMAND utpp_MotionOffsetRoot_release_mut1)
set_tests_properties(utpp_MotionOffsetRoot_release_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")

# P4 (recording 2026-10-21 12:15): a reload on the spot carries the hidden root yaw offset instead of shedding it in 0.3 s.
# Replays the recorded windows through motionRoot::OffsetRoot; the mutant compiles the pre-fix policy (mm/RootMontage.hpp) and MUST fail.
utpp_test_exe(utpp_reload_root_hold_test tests/ReloadRootHoldTest.cpp src/mm/RootMontage.hpp src/mm/MotionOffsetRoot.hpp)
add_test(NAME utpp_reload_root_hold_test COMMAND utpp_reload_root_hold_test)
utpp_test_exe(utpp_reload_root_hold_mut1 tests/ReloadRootHoldTest.cpp src/mm/RootMontage.hpp src/mm/MotionOffsetRoot.hpp
    DEFS UTPP_ROOT_MONTAGE_MUTATION=1)
add_test(NAME utpp_reload_root_hold_mut1 COMMAND utpp_reload_root_hold_mut1)
set_tests_properties(utpp_reload_root_hold_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
utpp_test_exe(utpp_reload_root_hold_mut2 tests/ReloadRootHoldTest.cpp src/mm/RootMontage.hpp src/mm/MotionOffsetRoot.hpp
    DEFS UTPP_ROOT_MONTAGE_MUTATION=2)
add_test(NAME utpp_reload_root_hold_mut2 COMMAND utpp_reload_root_hold_mut2)
set_tests_properties(utpp_reload_root_hold_mut2 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")

# P4 follow-up: a hidden yaw offset beyond the turn-in-place angle is folded back at rest (MotionOffsetRoot rest recentering),
# replayed on the 20 recorded stationary reloads. The mutant never recentres (REST 1) and MUST fail.
utpp_test_exe(utpp_rest_offset_collapse_test tests/RestOffsetCollapseTest.cpp src/mm/RootMontage.hpp src/mm/MotionOffsetRoot.hpp)
add_test(NAME utpp_rest_offset_collapse_test COMMAND utpp_rest_offset_collapse_test)
utpp_test_exe(utpp_rest_offset_collapse_mut_REST tests/RestOffsetCollapseTest.cpp src/mm/RootMontage.hpp src/mm/MotionOffsetRoot.hpp
    DEFS UTPP_ROOT_REST_MUTATION=1)
add_test(NAME utpp_rest_offset_collapse_mut_REST COMMAND utpp_rest_offset_collapse_mut_REST)
set_tests_properties(utpp_rest_offset_collapse_mut_REST PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
utpp_test_exe(utpp_MotionOffsetRoot_rest_mut1 tests/MotionOffsetRootTest.cpp DEFS UTPP_ROOT_REST_MUTATION=1)
add_test(NAME utpp_MotionOffsetRoot_rest_mut1 COMMAND utpp_MotionOffsetRoot_rest_mut1)
set_tests_properties(utpp_MotionOffsetRoot_rest_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
# Translation continuity (MotionOffsetRoot Step::offsetAccel): the mutant ignores the bound and MUST fail.
utpp_test_exe(utpp_MotionOffsetRoot_continuity_mut1 tests/MotionOffsetRootTest.cpp DEFS UTPP_ROOT_CONTINUITY_MUTATION=1)
add_test(NAME utpp_MotionOffsetRoot_continuity_mut1 COMMAND utpp_MotionOffsetRoot_continuity_mut1)
set_tests_properties(utpp_MotionOffsetRoot_continuity_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
# Forward limit along travel (MotionOffsetRoot Step::forwardLimit): the mutant ignores the limit and MUST fail.
utpp_test_exe(utpp_MotionOffsetRoot_forward_mut1 tests/MotionOffsetRootTest.cpp DEFS UTPP_ROOT_FORWARD_MUTATION=1)
add_test(NAME utpp_MotionOffsetRoot_forward_mut1 COMMAND utpp_MotionOffsetRoot_forward_mut1)
set_tests_properties(utpp_MotionOffsetRoot_forward_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")

# P5 FIX C: the stationary shot-turn goal is dropped once the camera left the shot by > 45 deg (recording 2026-10-21 12:15).
# The mutant never abandons the goal and MUST fail.
utpp_test_exe(utpp_stationary_shot_turn_test tests/StationaryShotTurnTest.cpp src/mm/StationaryShotTurn.hpp)
add_test(NAME utpp_stationary_shot_turn_test COMMAND utpp_stationary_shot_turn_test)
utpp_test_exe(utpp_stationary_shot_turn_mut1 tests/StationaryShotTurnTest.cpp src/mm/StationaryShotTurn.hpp DEFS UTPP_SHOTTURN_MUTATION=1)
add_test(NAME utpp_stationary_shot_turn_mut1 COMMAND utpp_stationary_shot_turn_mut1)
set_tests_properties(utpp_stationary_shot_turn_mut1 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
utpp_test_exe(utpp_stationary_shot_turn_mut2 tests/StationaryShotTurnTest.cpp src/mm/StationaryShotTurn.hpp DEFS UTPP_SHOTTURN_MUTATION=2)
add_test(NAME utpp_stationary_shot_turn_mut2 COMMAND utpp_stationary_shot_turn_mut2)
set_tests_properties(utpp_stationary_shot_turn_mut2 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
# R3 (recording 2026-10-23 21:08): a new shot turn needs 50 deg, a passed goal ends it. Mutation 3 (pre-fix: > 5 deg, passed goal kept)
# MUST fail. The sustained hipfire pose: mutation 1 of UTPP_HIPFIRE_SUSTAIN_MUTATION (every shot isolated, 0.75 s) MUST fail.
utpp_test_exe(utpp_stationary_shot_turn_mut3 tests/StationaryShotTurnTest.cpp src/mm/StationaryShotTurn.hpp DEFS UTPP_SHOTTURN_MUTATION=3)
add_test(NAME utpp_stationary_shot_turn_mut3 COMMAND utpp_stationary_shot_turn_mut3)
set_tests_properties(utpp_stationary_shot_turn_mut3 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
# Review L1: mutation 4 (no 180 deg side hysteresis) MUST fail. Review M1 / L5: sustain mutations 2 (sprint keeps the 2 s hold) and
# 3 (the vehicle exit window counts as a shot) MUST fail.
utpp_test_exe(utpp_stationary_shot_turn_mut4 tests/StationaryShotTurnTest.cpp src/mm/StationaryShotTurn.hpp DEFS UTPP_SHOTTURN_MUTATION=4)
add_test(NAME utpp_stationary_shot_turn_mut4 COMMAND utpp_stationary_shot_turn_mut4)
set_tests_properties(utpp_stationary_shot_turn_mut4 PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
# Combat probe 2026-10-24: mutation 4 (the holds survive the air / landing) MUST fail. 2026-10-28: mutation 5 (the jump-out window holds the pose through the landing) MUST fail.
# r5 air: mutation 6 (the release is evaluated on the launch feed too) and 7 (the window holds the pose through the flight, pre-r5) MUST fail.
foreach(_m 0 1 2 3 4 5 6 7)
    if(_m EQUAL 0)
        set(_tgt utpp_hipfire_sustain_test)
    else()
        set(_tgt utpp_hipfire_sustain_mut${_m})
    endif()
    utpp_test_exe(${_tgt} tests/HipFireSustainTest.cpp src/mm/HipFirePose.hpp)
    add_test(NAME ${_tgt} COMMAND ${_tgt})
    if(NOT _m EQUAL 0)
        target_compile_definitions(${_tgt} PRIVATE UTPP_HIPFIRE_SUSTAIN_MUTATION=${_m})
        set_tests_properties(${_tgt} PROPERTIES PASS_REGULAR_EXPRESSION "FAIL ")
    endif()
endforeach()

# Offline graph prerequisites; these helpers do not enable a retail root policy.
utpp_test_exe(utpp_MotionSteering_test tests/MotionSteeringTest.cpp)
add_test(NAME utpp_MotionSteering_test COMMAND utpp_MotionSteering_test)

utpp_test_exe(utpp_MotionRootTrack_test tests/MotionRootTrackTest.cpp LIBS bcrypt)
add_test(NAME utpp_MotionRootTrack_test COMMAND utpp_MotionRootTrack_test "${UTPP_MOTION_DB_TEST_FILE}")

foreach(_root_test MotionOrientationWarp VisualRootFrame)
    utpp_test_exe(utpp_${_root_test}_test tests/${_root_test}Test.cpp)
    add_test(NAME utpp_${_root_test}_test COMMAND utpp_${_root_test}_test)
endforeach()

# Selection churn guard (2026-11-11): clip changes per second of the real driver on slices of the 2026-11-11 10:29 game feed dump (the harness windows that failed
# motion_transitions_per_s <= 3.0) and the release / stop latency check; src/mm/ChooserMatcher.hpp MatcherConfig "SELECTION CHURN GUARD", MotionAdapter.hpp
# MapConfig::gaitReturnHoldS. Run-time mutants (src/MutationSelect.hpp, family JUMPPICK): 24 no loop dwell, 25 no young event clip bias, 26 no dodge hold,
# 27 no gait return hold, 28 no start upshift hold (MatcherConfig::startUpshiftHoldS), 29 reface starts held 0.35 s (check C), 30 no start restart / stalled dwell (check D),
# 31 the gait return hold's rise test per feed instead of per second (check F, uneven frame times), 32 no turn commit (MatcherConfig::turnCommit, check G),
# 33 no heading catch-up (MatcherConfig::headingCatchUpS, check K: keyboard-like direction keys), 44 no blocked capsule idle (MapConfig::blockedIdleS,
# the Male wall window), 45 no loop dwell against a shuffle of the same database (MatcherConfig::loopDwellShuffle, the Female loop vs shuffle window, run with the dodge facing hold off),
# 46 no dodge facing hold (MatcherConfig::dodgeFacingHoldS), 47 no heading catch-up after the dodge facing hold,
# 36 no strafe pivot commit (MatcherConfig::strafePivotTailS, the aimed strafe taps windows), 50 no strafe pivot travel entry
# (MatcherConfig::strafePivotTravelEntry), 51 the ordinary fade into a committed strafe pivot (MatcherConfig::strafePivotBlendS);
# each must print a FAIL line of the churn checks. Arguments: <data dir> <v1 database> <slice dir>.
file(TO_NATIVE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/tests/data" _utpp_churn_slices)
utpp_test_exe(utpp_mm_loco_churn_rt tests/MMChurnTest.cpp src/MotionHost.cpp src/MotionDriver.cpp src/MutationSelect.hpp
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV UTPP_RUNTIME_MUTATION_JUMPPICK LIBS bcrypt)
add_test(NAME utpp_mm_loco_churn_test COMMAND utpp_mm_loco_churn_rt "${_utpp_mdmotion_data_native}" "${_utpp_capbrake_v1db}" "${_utpp_churn_slices}")
foreach(_m 24 25 26 27 28 29 30 31 32 33 36 44 45 46 47 50 51)
    add_test(NAME utpp_mm_loco_churn_mut${_m} COMMAND utpp_mm_loco_churn_rt "${_utpp_mdmotion_data_native}" "${_utpp_capbrake_v1db}" "${_utpp_churn_slices}")
    if(_m EQUAL 32)
        set(_utpp_churn_fail "FAIL turn played through")
    elseif(_m EQUAL 29)
        set(_utpp_churn_fail "FAIL reface swap not delayed")
    elseif(_m EQUAL 30)
        set(_utpp_churn_fail "FAIL start restart")
    elseif(_m EQUAL 33)
        set(_utpp_churn_fail "FAIL changes per heading step")
    elseif(_m EQUAL 50)
        set(_utpp_churn_fail "FAIL strafe pivot entry")
    elseif(_m EQUAL 51)
        set(_utpp_churn_fail "FAIL planted foot slide")
    elseif(_m EQUAL 27)
        # the heading rules now search a swing's short gait dip in the playing gait, so no churn window needs the hold any more;
        # the hold's own checks still catch the mutation
        set(_utpp_churn_fail "FAIL gait return hold keeps Run")
    elseif(_m EQUAL 31)
        set(_utpp_churn_fail "FAIL gait return hold (does not flicker|lasts as long) under uneven frame times")
    else()
        set(_utpp_churn_fail "FAIL churn")
    endif()
    set_tests_properties(utpp_mm_loco_churn_mut${_m} PROPERTIES PASS_REGULAR_EXPRESSION "${_utpp_churn_fail}" ENVIRONMENT "UTPP_MUTATION_JUMPPICK=${_m}")
endforeach()
# Idle breaks through the real host + driver (tests/IdleBreakDriverTest.cpp): the Female database with entry-less stand-in break clips
# (loader, bit-identical when off), the Neutral and Relaxed tables at 30 / 60 / 144 Hz, matcher hold, QuadraticInOut blends, hand-backs.
# UTPP_IDLEBREAKS_DB / UTPP_IDLEBREAKS_DB_MAN (optional) = the Female / Male database with the baked break clips: the same checks run on them.
set(UTPP_IDLEBREAKS_DB "" CACHE FILEPATH "Female .utppmm with the idle-break clips appended (utpp_mm_idlebreaks_driver_test, optional)")
set(UTPP_IDLEBREAKS_DB_MAN "" CACHE FILEPATH "Male .utppmm with the idle-break clips appended (utpp_mm_idlebreaks_driver_test, optional)")
utpp_test_exe(utpp_mm_idlebreaks_driver_test tests/IdleBreakDriverTest.cpp ${UTPP_MOTION_TRAV_OBJS}
    DEFS WIN32_LEAN_AND_MEAN NOMINMAX UNICODE _UNICODE UTPP_MOTION_DRIVER_TEST_TRAV LIBS bcrypt)
if(UTPP_IDLEBREAKS_DB)
  add_test(NAME utpp_mm_idlebreaks_driver_test COMMAND utpp_mm_idlebreaks_driver_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}"
           "${UTPP_IDLEBREAKS_DB}" "${UTPP_IDLEBREAKS_DB_MAN}")
else()
  add_test(NAME utpp_mm_idlebreaks_driver_test COMMAND utpp_mm_idlebreaks_driver_test "${_utpp_mdmotion_data_native}" "${UTPP_MMDB_TEST_FILE}")
endif()

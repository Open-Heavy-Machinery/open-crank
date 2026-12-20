# Unit and closed-loop tests. All headless and free-running: no sockets, no
# wall clock. They use CHECK (tests/check.h), never assert(), so Release
# builds still test.
set(OC_TESTS
    test_j1939
    test_j1939_81
    test_machine_ctrl
    test_mc_claim
    test_ecu
    test_plant
    test_plant_l2
    test_l2_loop
    test_hydraulic_pump
    test_two_stroke
    test_engine_ecs
    test_oc_me_msgs
    test_oc_ep_msgs
    test_propulsion_ctrl
    test_pms_ctrl
    test_propeller
    test_engine_ecu
    test_bench
    test_two_engines
    test_four_engines
    test_elec
    test_crane
    test_crane_external
    test_crane_msgs
    test_crane_ctrl
    test_switchboard
    test_vessel
    test_scenario
    test_closed_loop
    test_accept
)
foreach(test_name ${OC_TESTS})
    add_executable(${test_name} ${test_name}.c)
    target_link_libraries(${test_name} PRIVATE opencrank_sim m)
    add_test(NAME ${test_name} COMMAND ${test_name})
endforeach()

target_link_libraries(test_accept PRIVATE opencrank_accept)

# The board's way out of bus-off (SR-44): a header of platforms/stm32g4 with no register, so the host tests it.
add_executable(test_bus_off test_bus_off.c)
target_include_directories(test_bus_off PRIVATE ${PROJECT_SOURCE_DIR}/platforms/stm32g4/board)
add_test(NAME test_bus_off COMMAND test_bus_off)
target_compile_definitions(test_two_engines PRIVATE OC_SCENARIOS="${PROJECT_SOURCE_DIR}/scenarios")

set(OC_SCENARIO_DIR ${PROJECT_SOURCE_DIR}/scenarios)
target_compile_definitions(test_closed_loop PRIVATE OC_SCENARIO_DIR="${OC_SCENARIO_DIR}")
target_compile_definitions(test_crane_ctrl PRIVATE OC_SCENARIO_DIR="${OC_SCENARIO_DIR}")

# Every shipped scenario must parse, so a broken demo file fails the build.
# The machines other than single have their scenarios in scenarios/<machine>/ (v0.5).
set(OC_MULTI_MACHINES twin mixed twin_conflict_a_wins twin_conflict_b_wins vessel power crane)
set(OC_MACHINE_SCENARIO_GLOBS)
foreach(machine ${OC_MULTI_MACHINES})
    list(APPEND OC_MACHINE_SCENARIO_GLOBS ${OC_SCENARIO_DIR}/${machine}/*.csv)
endforeach()
file(GLOB OC_SCENARIO_FILES CONFIGURE_DEPENDS ${OC_SCENARIO_DIR}/*.csv ${OC_SCENARIO_DIR}/board/*.csv ${OC_SCENARIO_DIR}/l2/*.csv
     ${OC_SCENARIO_DIR}/crane_l2/*.csv ${OC_SCENARIO_DIR}/crane_mj/*.csv ${OC_MACHINE_SCENARIO_GLOBS})
list(FILTER OC_SCENARIO_FILES EXCLUDE REGEX "\\.accept\\.csv$") # acceptance criteria, not scenarios
if(NOT OC_SCENARIO_FILES)
    message(FATAL_ERROR "no scenario files found in ${OC_SCENARIO_DIR}")
endif()
add_test(NAME test_scenario_files COMMAND test_scenario ${OC_SCENARIO_FILES})
# v1.0: the API against its snapshot and the version against the CHANGELOG (docs/api.md).
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
    add_test(NAME api_snapshot COMMAND Python3::Interpreter ${CMAKE_SOURCE_DIR}/tools/check_api.py)
endif()
# v1.0: the board tools pick a board by its ST-LINK serial and refuse two unnamed (F-105),
# against a fake sysfs: no board needed.
if(Python3_FOUND)
    add_test(NAME board_select COMMAND bash ${CMAKE_SOURCE_DIR}/tools/board/test_select.sh)
endif()
# bench.sh refuses the crane and names the tools that run it (F-169): no board needed.
add_test(NAME bench_machine COMMAND bash ${CMAKE_SOURCE_DIR}/tools/board/test_bench_machine.sh)

# Smoke test of the headless runner, as a user would call it.
add_test(NAME run_hoist_step COMMAND open-crank-run ${OC_SCENARIO_DIR}/hoist_step.csv --quiet)

# The reference controller passes the acceptance suite in the in-memory loop:
# one test per scenarios/<name>.accept.csv, named accept_<name>. Each also writes
# its verdict file (open-tick docs/verdict-format.md) into the build tree.
file(GLOB OC_ACCEPT_FILES CONFIGURE_DEPENDS ${OC_SCENARIO_DIR}/*.accept.csv)
foreach(criteria ${OC_ACCEPT_FILES})
    get_filename_component(criteria_name ${criteria} NAME)
    string(REGEX REPLACE "\\.accept\\.csv$" "" scenario_name ${criteria_name})
    add_test(NAME accept_${scenario_name}
             COMMAND open-crank-accept-loop ${OC_SCENARIO_DIR}/${scenario_name}.csv
                     --verdicts ${CMAKE_CURRENT_BINARY_DIR}/${scenario_name}.verdicts.csv)
endforeach()

# The two-engine machines (v0.5): each scenarios/<machine>/<name>.accept.csv
# passes with --machine <machine>, and two runs give the same trace and frame
# log, byte for byte.
foreach(machine ${OC_MULTI_MACHINES})
    file(GLOB machine_accept CONFIGURE_DEPENDS ${OC_SCENARIO_DIR}/${machine}/*.accept.csv)
    if(NOT machine_accept)
        message(FATAL_ERROR "no scenarios/${machine}/*.accept.csv")
    endif()
    foreach(criteria ${machine_accept})
        get_filename_component(criteria_name ${criteria} NAME)
        string(REGEX REPLACE "\\.accept\\.csv$" "" scenario_name ${criteria_name})
        set(id ${machine}_${scenario_name})
        add_test(NAME accept_${id}
                 COMMAND open-crank-accept-loop --machine ${machine} ${OC_SCENARIO_DIR}/${machine}/${scenario_name}.csv
                         --verdicts ${CMAKE_CURRENT_BINARY_DIR}/${id}.verdicts.csv)
        foreach(run a b)
            add_test(NAME run_${id}_${run}
                     COMMAND open-crank-run --machine ${machine} ${OC_SCENARIO_DIR}/${machine}/${scenario_name}.csv --quiet
                             --trace ${CMAKE_CURRENT_BINARY_DIR}/${id}_${run}.trace.csv
                             --frames ${CMAKE_CURRENT_BINARY_DIR}/${id}_${run}.frames.csv)
            set_tests_properties(run_${id}_${run} PROPERTIES FIXTURES_SETUP runs_${id})
        endforeach()
        add_test(NAME deterministic_${id}
                 COMMAND sh -c "cmp '${CMAKE_CURRENT_BINARY_DIR}/${id}_a.trace.csv' '${CMAKE_CURRENT_BINARY_DIR}/${id}_b.trace.csv' && cmp '${CMAKE_CURRENT_BINARY_DIR}/${id}_a.frames.csv' '${CMAKE_CURRENT_BINARY_DIR}/${id}_b.frames.csv'")
        set_tests_properties(deterministic_${id} PROPERTIES FIXTURES_REQUIRED runs_${id})
    endforeach()
endforeach()

# v1.1: the external crane (crane_mj). The link and criterion 5 run everywhere with Python, against a
# kinematic peer of the standard library (tools/cosim/crane_kinematic_peer.py). The scenarios of
# scenarios/crane_mj/ need the real peer, MuJoCo's crane (open-crane's ohm_cosim.py): configure with
# -DOC_CRANE_MJ_PEER="<open-crane python> <open-crane>/ohm_cosim.py" (CI's job crane_mj does).
if(Python3_FOUND AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_test(NAME crane_mj_link COMMAND bash ${CMAKE_CURRENT_SOURCE_DIR}/crane_mj_link.sh ${CMAKE_BINARY_DIR} ${Python3_EXECUTABLE})
    add_test(NAME crane_mj_compare_reference COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_CURRENT_SOURCE_DIR}/test_compare_reference.py)
endif()
set(OC_CRANE_MJ_PEER "" CACHE STRING "The command of crane_mj's peer (open-crane's ohm_cosim.py); empty: its scenarios are not run")
if(OC_CRANE_MJ_PEER)
    file(GLOB crane_mj_accept CONFIGURE_DEPENDS ${OC_SCENARIO_DIR}/crane_mj/*.accept.csv)
    # v1.2: free_operation waits 10 minutes for a cab, a node no in-memory runner has; it runs on vcan
    # (tools/free_vcan_check.sh), so it has no run, determinism or reference here.
    list(FILTER crane_mj_accept EXCLUDE REGEX "/free_operation\\.accept\\.csv$")
    foreach(criteria ${crane_mj_accept})
        get_filename_component(criteria_name ${criteria} NAME)
        string(REGEX REPLACE "\\.accept\\.csv$" "" scenario_name ${criteria_name})
        set(id crane_mj_${scenario_name})
        add_test(NAME accept_${id}
                 COMMAND open-crank-accept-loop --machine crane_mj ${OC_SCENARIO_DIR}/crane_mj/${scenario_name}.csv
                         --peer ${OC_CRANE_MJ_PEER} --verdicts ${CMAKE_CURRENT_BINARY_DIR}/${id}.verdicts.csv)
        foreach(run a b)
            add_test(NAME run_${id}_${run}
                     COMMAND open-crank-run --machine crane_mj ${OC_SCENARIO_DIR}/crane_mj/${scenario_name}.csv --quiet
                             --peer ${OC_CRANE_MJ_PEER}
                             --trace ${CMAKE_CURRENT_BINARY_DIR}/${id}_${run}.trace.csv
                             --frames ${CMAKE_CURRENT_BINARY_DIR}/${id}_${run}.frames.csv)
            set_tests_properties(run_${id}_${run} PROPERTIES FIXTURES_SETUP runs_${id} LABELS crane_mj)
        endforeach()
        # Criterion 3: two runs on one machine, byte for byte.
        add_test(NAME deterministic_${id}
                 COMMAND sh -c "cmp '${CMAKE_CURRENT_BINARY_DIR}/${id}_a.trace.csv' '${CMAKE_CURRENT_BINARY_DIR}/${id}_b.trace.csv' && cmp '${CMAKE_CURRENT_BINARY_DIR}/${id}_a.frames.csv' '${CMAKE_CURRENT_BINARY_DIR}/${id}_b.frames.csv'")
        set_tests_properties(deterministic_${id} PROPERTIES FIXTURES_REQUIRED runs_${id} LABELS crane_mj)
        set_tests_properties(accept_${id} PROPERTIES FIXTURES_SETUP runs_${id} LABELS crane_mj)
        # Criterion 3: against the reference (scenarios/crane_mj/reference/), within tolerance.csv.
        add_test(NAME reference_${id}
                 COMMAND ${Python3_EXECUTABLE} -I ${CMAKE_SOURCE_DIR}/tools/cosim/compare_reference.py
                         ${OC_SCENARIO_DIR}/crane_mj/reference ${scenario_name}
                         ${CMAKE_CURRENT_BINARY_DIR}/${id}_a.trace.csv ${CMAKE_CURRENT_BINARY_DIR}/${id}.verdicts.csv)
        set_tests_properties(reference_${id} PROPERTIES FIXTURES_REQUIRED runs_${id} LABELS crane_mj)
    endforeach()
endif()

# Level 2 refuses a machine it cannot run, and says why: mixed's engine B has
# no Level 2 section (SIL only); twin has two engines; the vessel is Level 1 only (v0.6).
add_test(NAME l2_refuses_power
         COMMAND sh -c "$<TARGET_FILE:open-crank-l2-run> --machine power ${OC_SCENARIO_DIR}/l2/hold_750.csv --quiet 2>&1 | grep -q 'has no level2 section'")
add_test(NAME l2_refuses_vessel
         COMMAND sh -c "$<TARGET_FILE:open-crank-l2-run> --machine vessel ${OC_SCENARIO_DIR}/l2/hold_750.csv --quiet 2>&1 | grep -q 'has no level2 section'")
# Since v0.9 a machine with a second engine runs at Level 2: engine B as Level 1 runs it, and the ECU and
# the controller claim their addresses. v0.4's criteria still pass on engine A.
foreach(m twin mixed crane)
    add_test(NAME l2_runs_${m}
             COMMAND $<TARGET_FILE:open-crank-l2-run> --machine ${m} ${OC_SCENARIO_DIR}/l2/hold_750.csv --quiet
             WORKING_DIRECTORY ${PROJECT_SOURCE_DIR})
endforeach()

# Every machine profile is known to the runners by its name (--machine).
file(GLOB OC_MACHINE_PROFILES CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/profiles/machines/*.yml)
foreach(profile ${OC_MACHINE_PROFILES})
    get_filename_component(machine ${profile} NAME_WE)
    add_test(NAME machine_listed_${machine}
             COMMAND open-crank-run --machine ${machine} ${OC_SCENARIO_DIR}/hoist_step.csv --quiet)
endforeach()

# hoist_step's verdict file is the one kept in tests/data, byte for byte.
set_tests_properties(accept_hoist_step PROPERTIES FIXTURES_SETUP hoist_step_verdicts)
# Level 2: the reference ECU passes each scenarios/l2/<name>.accept.csv in the
# in-memory Level 2 loop (open-crank-l2-run), with its jitter budget written next
# to its verdicts.
file(GLOB OC_L2_ACCEPT_FILES CONFIGURE_DEPENDS ${OC_SCENARIO_DIR}/l2/*.accept.csv)
foreach(criteria ${OC_L2_ACCEPT_FILES})
    get_filename_component(criteria_name ${criteria} NAME)
    string(REGEX REPLACE "\\.accept\\.csv$" "" scenario_name ${criteria_name})
    add_test(NAME l2_accept_${scenario_name}
             COMMAND open-crank-l2-run ${OC_SCENARIO_DIR}/l2/${scenario_name}.csv --quiet
                     --verdicts ${CMAKE_CURRENT_BINARY_DIR}/l2_${scenario_name}.verdicts.csv
                     --jitter ${CMAKE_CURRENT_BINARY_DIR}/l2_${scenario_name}.jitter.csv)
endforeach()
# v0.9: the crane at Level 2 (scenarios/crane_l2/), engine A at Level 2 beside engine B and the crane.
file(GLOB OC_CRANE_L2_ACCEPT_FILES CONFIGURE_DEPENDS ${OC_SCENARIO_DIR}/crane_l2/*.accept.csv)
foreach(criteria ${OC_CRANE_L2_ACCEPT_FILES})
    get_filename_component(criteria_name ${criteria} NAME)
    string(REGEX REPLACE "\\.accept\\.csv$" "" scenario_name ${criteria_name})
    add_test(NAME l2_accept_crane_${scenario_name}
             COMMAND open-crank-l2-run --machine crane ${OC_SCENARIO_DIR}/crane_l2/${scenario_name}.csv --quiet
                     --verdicts ${CMAKE_CURRENT_BINARY_DIR}/l2_crane_${scenario_name}.verdicts.csv)
endforeach()

add_test(NAME accept_verdicts_hoist_step
         COMMAND ${CMAKE_COMMAND} -E compare_files ${CMAKE_CURRENT_SOURCE_DIR}/data/hoist_step.verdicts.csv
                 ${CMAKE_CURRENT_BINARY_DIR}/hoist_step.verdicts.csv)
set_tests_properties(accept_verdicts_hoist_step PROPERTIES FIXTURES_REQUIRED hoist_step_verdicts)

# Frame logs (--frames, open-tick docs/frame-log-format.md): in memory, two runs
# of a fault scenario give the same file, byte for byte.
foreach(run a b)
    add_test(NAME accept_frames_${run}
             COMMAND open-crank-accept-loop ${OC_SCENARIO_DIR}/speed_command_corrupt.csv
                     --frames ${CMAKE_CURRENT_BINARY_DIR}/speed_command_corrupt_${run}.frames.csv)
    set_tests_properties(accept_frames_${run} PROPERTIES FIXTURES_SETUP frames_runs)
endforeach()
add_test(NAME accept_frames_deterministic
         COMMAND ${CMAKE_COMMAND} -E compare_files ${CMAKE_CURRENT_BINARY_DIR}/speed_command_corrupt_a.frames.csv
                 ${CMAKE_CURRENT_BINARY_DIR}/speed_command_corrupt_b.frames.csv)
set_tests_properties(accept_frames_deterministic PROPERTIES FIXTURES_REQUIRED frames_runs)

# open-crank-run --frames: the trace and the frame log come from the same run.
# Two runs give the same frame log; the trace is the same with and without
# --frames; and the frames are those of open-crank-accept-loop for the same
# scenario, byte for byte except the header's source.
set(OC_RUN_OUT ${CMAKE_CURRENT_BINARY_DIR}/run_hoist_step)
foreach(run a b)
    add_test(NAME run_frames_hoist_step_${run}
             COMMAND open-crank-run ${OC_SCENARIO_DIR}/hoist_step.csv --quiet
                     --trace ${OC_RUN_OUT}_${run}.trace.csv --frames ${OC_RUN_OUT}_${run}.frames.csv)
    set_tests_properties(run_frames_hoist_step_${run} PROPERTIES FIXTURES_SETUP run_frames)
endforeach()
add_test(NAME run_trace_hoist_step_no_frames
         COMMAND open-crank-run ${OC_SCENARIO_DIR}/hoist_step.csv --quiet --trace ${OC_RUN_OUT}_plain.trace.csv)
set_tests_properties(run_trace_hoist_step_no_frames PROPERTIES FIXTURES_SETUP run_frames)
add_test(NAME accept_frames_hoist_step
         COMMAND open-crank-accept-loop ${OC_SCENARIO_DIR}/hoist_step.csv
                 --frames ${CMAKE_CURRENT_BINARY_DIR}/accept_hoist_step.frames.csv)
set_tests_properties(accept_frames_hoist_step PROPERTIES FIXTURES_SETUP run_frames)

add_test(NAME run_frames_hoist_step
         COMMAND ${CMAKE_COMMAND} -E compare_files ${OC_RUN_OUT}_a.frames.csv ${OC_RUN_OUT}_b.frames.csv)
add_test(NAME run_trace_same_with_frames
         COMMAND ${CMAKE_COMMAND} -E compare_files ${OC_RUN_OUT}_plain.trace.csv ${OC_RUN_OUT}_a.trace.csv)
add_test(NAME run_frames_same_as_accept_loop
         COMMAND sh -c "sed '1s/; source=open-crank-run$/; source=open-crank-accept-loop/' '${OC_RUN_OUT}_a.frames.csv' | cmp - '${CMAKE_CURRENT_BINARY_DIR}/accept_hoist_step.frames.csv'")
set_tests_properties(run_frames_hoist_step run_trace_same_with_frames run_frames_same_as_accept_loop
                     PROPERTIES FIXTURES_REQUIRED run_frames)

# open-crank.dbc agrees with the encoders (tools/check_dbc.py, cantools).
# Skipped (77) when cantools is not installed; CI installs it.
add_executable(oc-dbc-vectors dbc_vectors.c)
target_link_libraries(oc-dbc-vectors PRIVATE opencrank_sim m)
find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
    add_test(NAME dbc_agrees_with_encoders
             COMMAND sh -c "$<TARGET_FILE:oc-dbc-vectors> | ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/check_dbc.py ${PROJECT_SOURCE_DIR}/open-crank.dbc")
    set_tests_properties(dbc_agrees_with_encoders PROPERTIES SKIP_RETURN_CODE 77)
    # v0.9: the crane's viewer layout (open-rig) names columns of crane's trace, and its joint chain ends where
    # the plant's radius and hook height say.
    add_test(NAME viewer_crane_agrees_with_trace
             COMMAND sh -c "$<TARGET_FILE:open-crank-run> --machine crane ${OC_SCENARIO_DIR}/crane/movements_light.csv --quiet --trace viewer_crane.trace.csv && ${Python3_EXECUTABLE} ${PROJECT_SOURCE_DIR}/tools/check_viewer.py ${PROJECT_SOURCE_DIR}/viewer-crane.json viewer_crane.trace.csv")
endif()

# The machine's profiles (profiles/, open-tick docs/profile-format.md): the
# tables of docs/parameters.md, and Level 2's fidelity file against
# sim/l2/fidelity.csv, the one open-crank-hil --fidelity is given.
otk_profile_doc_test(NAME parameters_doc SCHEMA ${OC_PROFILE_SCHEMA}
                     DOC ${PROJECT_SOURCE_DIR}/docs/parameters.md PROFILES ${OC_PROFILES})
add_test(NAME fidelity_file
         COMMAND ${CMAKE_COMMAND} -E compare_files ${PROJECT_SOURCE_DIR}/sim/l2/fidelity.csv
                 ${CMAKE_BINARY_DIR}/sim/profiles/single.fidelity.csv)

# Zone 2: sim. Host-only simulator: plant, loads, engine ECU, runtime.
# May depend on portable and open-tick; never on platforms.

# J1939 frames to and from open-tick's CAN frames. A library of its own so
# that a device-under-test program (open-crank-mc) can use open-tick's CAN
# bridge without linking the simulator.
add_library(opencrank_can_otk STATIC can_otk/src/can_otk.c)
target_include_directories(opencrank_can_otk PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/can_otk/include)
target_link_libraries(opencrank_can_otk PUBLIC opencrank_portable opentick::core)

add_library(opencrank_sim STATIC
    core/src/plant.c
    l2/src/plant_l2.c
    l2/src/l2_loop.c
    l2/src/l2_accept.c
    loads/src/hydraulic_pump.c
    loads/src/propeller.c
    plants/s50me/src/two_stroke.c
    engine_ecu/src/engine_ecu.c
    engine_ecu/src/j1939_diag_tx.c
    engine_ecs/src/engine_ecs.c
    elec/src/elec.c
    crane/src/crane.c
    crane/src/crane_hyd.c
    runtime/src/bench.c
    runtime/src/load.c
    runtime/src/load_external.c
    runtime/src/switchboard.c
    runtime/src/crane_bus.c
    runtime/src/machines.c
    runtime/src/signals.c
    runtime/src/scenario.c
    runtime/src/loop.c
    runtime/src/trace.c
    runtime/src/engine.c
    runtime/src/engine_four_stroke.c
    runtime/src/engine_two_stroke.c
)
target_include_directories(opencrank_sim PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/l2/include
    ${CMAKE_CURRENT_SOURCE_DIR}/plants/d936la6/include
    ${CMAKE_CURRENT_SOURCE_DIR}/plants/s50me/include
    ${CMAKE_CURRENT_SOURCE_DIR}/loads/include
    ${CMAKE_CURRENT_SOURCE_DIR}/elec/include
    ${CMAKE_CURRENT_SOURCE_DIR}/crane/include
    ${CMAKE_CURRENT_SOURCE_DIR}/engine_ecu/include
    ${CMAKE_CURRENT_SOURCE_DIR}/engine_ecs/include
    ${CMAKE_CURRENT_SOURCE_DIR}/runtime/include
)
target_link_libraries(opencrank_sim PUBLIC opencrank_portable opencrank_can_otk opentick::core m)

# The machine's parameters are profiles (profiles/, open-tick docs/profile-format.md):
# PLANT_D936LA6, ENGINE_ECU_D936LA6, L2_D936LA6, HYDRAULIC_PUMP_HOIST and
# OC_BENCH_SINGLE are generated at build time (since v0.6 also PLANT2S_S50ME
# and PROPELLER_FPP); their headers stay where they
# were. Needs external/open-tick/tools/profile/install.sh.
include(${OC_OPEN_TICK_DIR}/tools/profile/OtkProfile.cmake)
set(OC_PROFILE_SCHEMA ${PROJECT_SOURCE_DIR}/profiles/schema.yml)
set(OC_PROFILES
    ${PROJECT_SOURCE_DIR}/profiles/engines/d936la6.yml
    ${PROJECT_SOURCE_DIR}/profiles/engines/d9508a7.yml
    ${PROJECT_SOURCE_DIR}/profiles/engines/s50me.yml
    ${PROJECT_SOURCE_DIR}/profiles/engines/aux4s.yml
    ${PROJECT_SOURCE_DIR}/profiles/loads/hoist.yml
    ${PROJECT_SOURCE_DIR}/profiles/loads/fpp.yml
    ${PROJECT_SOURCE_DIR}/profiles/loads/msb.yml
    ${PROJECT_SOURCE_DIR}/profiles/loads/ls180.yml
    ${PROJECT_SOURCE_DIR}/profiles/cranes/boom60.yml
    ${PROJECT_SOURCE_DIR}/profiles/machines/single.yml
    ${PROJECT_SOURCE_DIR}/profiles/machines/twin.yml
    ${PROJECT_SOURCE_DIR}/profiles/machines/mixed.yml
    ${PROJECT_SOURCE_DIR}/profiles/machines/twin_conflict_a_wins.yml
    ${PROJECT_SOURCE_DIR}/profiles/machines/twin_conflict_b_wins.yml
    ${PROJECT_SOURCE_DIR}/profiles/machines/vessel.yml
    ${PROJECT_SOURCE_DIR}/profiles/machines/power.yml
    ${PROJECT_SOURCE_DIR}/profiles/machines/crane.yml
)
otk_profile_c(TARGET opencrank_sim SCHEMA ${OC_PROFILE_SCHEMA} PROFILES ${OC_PROFILES}
              OUT ${CMAKE_CURRENT_BINARY_DIR}/profiles/oc_profiles)
# Level 2's fidelity file, generated; tests check it against sim/l2/fidelity.csv
otk_profile_fidelity(NAME oc_fidelity SCHEMA ${OC_PROFILE_SCHEMA} PROFILE single PROFILES ${OC_PROFILES}
                     OUT ${CMAKE_CURRENT_BINARY_DIR}/profiles/single.fidelity.csv)
set(OC_PROFILE_SCHEMA ${OC_PROFILE_SCHEMA} PARENT_SCOPE)
set(OC_PROFILES ${OC_PROFILES} PARENT_SCOPE)

# open-crank's observables for the oracle: what the device under test sends.
add_library(opencrank_accept STATIC accept/src/accept.c accept/src/accept_power.c accept/src/accept_crane.c)
target_include_directories(opencrank_accept PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/accept/include)
# The crane's table computes the utilisation from the crane's data (sim/crane, v0.9).
target_link_libraries(opencrank_accept PUBLIC opentick::core opencrank_can_otk opencrank_portable opencrank_sim)

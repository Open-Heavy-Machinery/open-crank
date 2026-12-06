# Zone 1: portable. Goes to firmware. Depends on nothing else in the repository,
# and builds on its own so that firmware projects (and the Cortex-M4F
# portability check) can consume it without the simulator:
#
#   cmake -S portable -B build-m4f -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake
cmake_minimum_required(VERSION 3.20)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
    project(opencrank_portable C)
    set(CMAKE_C_STANDARD 11)
    set(CMAKE_C_STANDARD_REQUIRED ON)
    set(CMAKE_C_EXTENSIONS OFF)
    option(OC_WERROR "Treat warnings as errors" OFF)
endif()

add_library(opencrank_portable STATIC
    j1939/src/j1939.c
    j1939/src/j1939_81.c
    j1939/src/j1939_diag.c
    j1939/src/oc_msgs.c
    j1939/src/oc_me_msgs.c
    j1939/src/oc_ep_msgs.c
    j1939/src/oc_crane_msgs.c
    machine_ctrl/src/machine_ctrl.c
    propulsion_ctrl/src/propulsion_ctrl.c
    pms_ctrl/src/pms_ctrl.c
    engine_ecu/src/ecu.c
)
target_include_directories(opencrank_portable PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/j1939/include
    ${CMAKE_CURRENT_SOURCE_DIR}/machine_ctrl/include
    ${CMAKE_CURRENT_SOURCE_DIR}/propulsion_ctrl/include
    ${CMAKE_CURRENT_SOURCE_DIR}/pms_ctrl/include
    ${CMAKE_CURRENT_SOURCE_DIR}/engine_ecu/include
)
# Stricter than the rest of the tree: narrowing and float->double promotion
# are bugs on a single-precision FPU.
target_compile_options(opencrank_portable PRIVATE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion
    $<$<BOOL:${OC_WERROR}>:-Werror>
)

# The API (docs/api.md): the library and the contract's headers, for a
# firmware project that consumes portable/ as an installed package
# (examples/api_consumer builds against nothing else):
#
#   cmake -S portable -B build-m4f -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake
#   cmake --build build-m4f && cmake --install build-m4f --prefix <prefix>
install(TARGETS opencrank_portable ARCHIVE DESTINATION lib)
install(DIRECTORY
    ${CMAKE_CURRENT_SOURCE_DIR}/j1939/include/
    ${CMAKE_CURRENT_SOURCE_DIR}/machine_ctrl/include/
    ${CMAKE_CURRENT_SOURCE_DIR}/propulsion_ctrl/include/
    ${CMAKE_CURRENT_SOURCE_DIR}/pms_ctrl/include/
    ${CMAKE_CURRENT_SOURCE_DIR}/engine_ecu/include/
    DESTINATION include
    FILES_MATCHING PATTERN "*.h"
)

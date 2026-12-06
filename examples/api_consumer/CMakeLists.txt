# SPDX-License-Identifier: Apache-2.0
#
# An example that uses open-crank's API (docs/api.md) as a firmware project
# would: only the installed headers and library of portable/, nothing else
# from the repository. CI builds it for the Cortex-M4F, linked, and for the
# host, where it runs and must return 0.
#
#   cmake -S portable -B build-portable [-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake]
#   cmake --build build-portable && cmake --install build-portable --prefix /tmp/opencrank
#   cmake -S examples/api_consumer -B build-example -DOPENCRANK_PREFIX=/tmp/opencrank \
#         [-DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi.cmake]
#   cmake --build build-example
cmake_minimum_required(VERSION 3.20)
project(opencrank_api_consumer C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(OPENCRANK_PREFIX "" CACHE PATH "where portable/ was installed (cmake --install --prefix)")
if(NOT OPENCRANK_PREFIX)
    message(FATAL_ERROR "set OPENCRANK_PREFIX to the prefix portable/ was installed to")
endif()
find_library(OPENCRANK_LIB opencrank_portable PATHS "${OPENCRANK_PREFIX}/lib" NO_DEFAULT_PATH REQUIRED)

add_executable(api_consumer main.c)
target_include_directories(api_consumer PRIVATE "${OPENCRANK_PREFIX}/include")
target_link_libraries(api_consumer PRIVATE "${OPENCRANK_LIB}")
target_compile_options(api_consumer PRIVATE
    -Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wdouble-promotion -Werror)
if(CMAKE_SYSTEM_NAME STREQUAL "Generic")
    # Bare metal: newlib's stubs stand in for an operating system; the program is linked, not run.
    target_link_options(api_consumer PRIVATE --specs=nosys.specs -Wl,--gc-sections)
endif()

cmake_minimum_required(VERSION 3.22.1)

project(duet_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT DEFINED DUET_VERSION OR DUET_VERSION STREQUAL "")
    set(DUET_VERSION "0.0.0-dev")
endif()

option(DUET_BUILD_TESTS "Build the host native test executables" OFF)

# Platform-neutral CPU library. It has no Android, JNI, or OS dependencies.
add_library(duet_cpu STATIC
    src/cpu/alu.cpp
    src/cpu/arm.cpp
    src/cpu/arm9.cpp
    src/cpu/cpu.cpp
    src/cpu/thumb.cpp
)
target_include_directories(duet_cpu PUBLIC include)
target_compile_options(duet_cpu PRIVATE -Wall -Wextra -Wpedantic)

# Platform-neutral shared memory bus. It depends only on the CPU bus interface.
add_library(duet_memory STATIC
    src/memory/memory_bus.cpp
)
target_include_directories(duet_memory PUBLIC include)
target_compile_options(duet_memory PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(duet_memory PUBLIC duet_cpu)

# Android JNI library. The CPU core and memory bus are linked in so the app
# build compiles and links the real implementation, even though no JNI entry
# point runs them yet.
if(ANDROID)
    add_library(duet_core SHARED
        src/jni.cpp
        src/version.cpp
    )
    target_include_directories(duet_core PRIVATE include)
    target_compile_definitions(duet_core PRIVATE "DUET_VERSION=\"${DUET_VERSION}\"")
    target_compile_options(duet_core PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(duet_core PRIVATE duet_cpu duet_memory log)
endif()

if(DUET_BUILD_TESTS AND NOT ANDROID)
    enable_testing()

    add_executable(duet_cpu_tests tests/cpu_tests.cpp)
    target_link_libraries(duet_cpu_tests PRIVATE duet_cpu)
    target_compile_options(duet_cpu_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME duet_cpu_tests COMMAND duet_cpu_tests)

    add_executable(duet_memory_tests tests/memory_tests.cpp)
    target_link_libraries(duet_memory_tests PRIVATE duet_memory duet_cpu)
    target_compile_options(duet_memory_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME duet_memory_tests COMMAND duet_memory_tests)

    add_executable(duet_cpu_memory_tests tests/cpu_memory_tests.cpp)
    target_link_libraries(duet_cpu_memory_tests PRIVATE duet_memory duet_cpu)
    target_compile_options(duet_cpu_memory_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME duet_cpu_memory_tests COMMAND duet_cpu_memory_tests)
endif()

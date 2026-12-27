cmake_minimum_required(VERSION 3.22.1)

project(duet_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT DEFINED DUET_VERSION OR DUET_VERSION STREQUAL "")
    set(DUET_VERSION "0.0.0-dev")
endif()

add_library(duet_core SHARED
    src/jni.cpp
    src/version.cpp
)

target_include_directories(duet_core PRIVATE include)
target_compile_definitions(duet_core PRIVATE "DUET_VERSION=\"${DUET_VERSION}\"")
target_compile_options(duet_core PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(duet_core PRIVATE log)

cmake_minimum_required(VERSION 3.22.1)

project(duet_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT DEFINED DUET_VERSION OR DUET_VERSION STREQUAL "")
    set(DUET_VERSION "0.0.0-dev")
endif()

find_package(Threads REQUIRED)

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
    src/memory/builtin_bios.cpp
    src/memory/memory_bus.cpp
)
target_include_directories(duet_memory PUBLIC include)
target_compile_options(duet_memory PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(duet_memory PUBLIC duet_cpu)

# Platform-neutral video core: bankable VRAM, standard palettes, OAM, display
# registers and timing state, and the 2D software renderer. It has no
# Android, JNI, or system-layer dependencies.
add_library(duet_video STATIC
    src/video/display.cpp
    src/video/renderer.cpp
    src/video/video_memory.cpp
)
target_include_directories(duet_video PUBLIC include)
target_compile_options(duet_video PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(duet_video PUBLIC duet_cpu)

# Platform-neutral sound hardware: 16 DS sound channels, sample FIFOs,
# PSG/noise, timer-driven playback, mixing and 10-bit output stage. No
# Android, JNI, OS, or system-layer dependencies.
add_library(duet_audio STATIC
    src/audio/sound.cpp
)
target_include_directories(duet_audio PUBLIC include)
target_compile_options(duet_audio PRIVATE -Wall -Wextra -Wpedantic)

# Platform-neutral Game Card controller, cartridge/ROM view and backup
# transport hook. No Android, JNI, OS, or system-layer dependencies.
add_library(duet_cart STATIC
    src/cart/backup_chip.cpp
    src/cart/cartridge.cpp
    src/cart/game_card.cpp
)
target_include_directories(duet_cart PUBLIC include)
target_compile_options(duet_cart PRIVATE -Wall -Wextra -Wpedantic)

# Platform-neutral firmware image validation, user-settings access, CRC-16 and
# SPI flash command state machine. No host file I/O or bundled firmware.
add_library(duet_firmware STATIC
    src/firmware/firmware.cpp
)
target_include_directories(duet_firmware PUBLIC include)
target_compile_options(duet_firmware PRIVATE -Wall -Wextra -Wpedantic)

# Platform-neutral system infrastructure: MMIO register table, interrupt
# controllers, timers, keypad, DMA, IPC, sound registers, Game Card registers,
# SPI host, boot controller, system bus, and the deterministic machine
# scheduler. Depends only on the CPU, memory, video, audio, cartridge, and
# firmware libraries.
add_library(duet_system STATIC
    src/system/arm9_math.cpp
    src/system/dma.cpp
    src/system/interrupt_controller.cpp
    src/system/ipc.cpp
    src/system/arm7_halt.cpp
    src/system/keypad.cpp
    src/system/rtc.cpp
    src/system/machine.cpp
    src/system/mmio_bus.cpp
    src/system/powerman.cpp
    src/system/session.cpp
    src/system/spi.cpp
    src/system/boot.cpp
    src/system/system_bus.cpp
    src/system/timers.cpp
    src/system/touchscreen.cpp
)
target_include_directories(duet_system PUBLIC include)
target_compile_options(duet_system PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(duet_system PUBLIC duet_memory duet_video duet_audio duet_cart duet_firmware duet_cpu Threads::Threads)

# Android JNI library. The CPU, memory, video, audio, cartridge, and system
# libraries are linked in so the Android adapter can own a Machine and receive
# completed frames and audio samples.
# jnigraphics provides AndroidBitmap_lockPixels for copying straight into the
# caller's ARGB_8888 Bitmap.
if(ANDROID)
    add_library(duet_core SHARED
        src/jni.cpp
        src/version.cpp
    )
    target_include_directories(duet_core PRIVATE include)
    target_compile_definitions(duet_core PRIVATE "DUET_VERSION=\"${DUET_VERSION}\"")
    target_compile_options(duet_core PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(duet_core PRIVATE duet_cpu duet_memory duet_video duet_audio duet_cart duet_firmware duet_system jnigraphics log)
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

    add_executable(duet_audio_tests tests/audio_tests.cpp)
    target_link_libraries(duet_audio_tests PRIVATE duet_audio)
    target_compile_options(duet_audio_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME duet_audio_tests COMMAND duet_audio_tests)

    add_executable(duet_cart_tests tests/cart_tests.cpp)
    target_link_libraries(duet_cart_tests PRIVATE duet_cart duet_cpu)
    target_compile_options(duet_cart_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME duet_cart_tests COMMAND duet_cart_tests)

    add_executable(duet_system_tests tests/system_tests.cpp)
    target_link_libraries(duet_system_tests PRIVATE duet_system duet_memory duet_video duet_audio duet_cpu)
    target_compile_options(duet_system_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME duet_system_tests COMMAND duet_system_tests)

    add_executable(duet_boot_tests tests/boot_tests.cpp)
    target_link_libraries(duet_boot_tests PRIVATE duet_system duet_memory duet_video duet_audio duet_cart duet_firmware duet_cpu)
    target_compile_options(duet_boot_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME duet_boot_tests COMMAND duet_boot_tests)

    add_executable(duet_session_tests tests/session_tests.cpp)
    target_link_libraries(duet_session_tests PRIVATE duet_system duet_memory duet_video duet_audio duet_cart duet_firmware duet_cpu Threads::Threads)
    target_compile_options(duet_session_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME duet_session_tests COMMAND duet_session_tests)
endif()

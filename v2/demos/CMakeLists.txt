# Copyright 2024 - 2025 Khalil Estell and the libhal contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 4.5)

project(demos LANGUAGES CXX)

find_package(LibhalCMakeUtil REQUIRED)
find_package(libhal REQUIRED)
find_package(libhal-util REQUIRED)
find_package(libhal-arm-mcu REQUIRED)
find_package(libhal-usb REQUIRED)
find_package(libexcept REQUIRED)

libhal_project_init()

if(NOT LIBHAL_PLATFORM)
    message(FATAL_ERROR
        "LIBHAL_PLATFORM must be set (see conanfile.py's `platform` option)")
endif()

# The stm32f103zg has every peripheral and pin the stm32f103c8 platform uses,
# so it builds from the same platform file.
set(platform_source platforms/${LIBHAL_PLATFORM}.cpp)
if(LIBHAL_PLATFORM STREQUAL "stm32f103zg")
    set(platform_source platforms/stm32f103c8.cpp)
endif()

# Startup code shared by every demo: the resource module (resource_list.cppm)
# that supplies each driver, the selected platform's initialize_platform(),
# and main().
add_library(startup_code STATIC)
target_sources(startup_code PUBLIC
    FILE_SET CXX_MODULES
    TYPE CXX_MODULES
    FILES resource_list.cppm
)
target_sources(startup_code PRIVATE
    main.cpp
    ${platform_source}
)
target_link_libraries(startup_code PUBLIC
    libhal::libhal
    libhal::util
    libhal::arm-mcu
    libexcept::libexcept
)
target_compile_features(startup_code PUBLIC cxx_std_23)
libhal_apply_compile_options(startup_code)
# The demos run on one thread with no RTOS, so function-local statics don't
# need the C++ runtime's thread-safe guards (__cxa_guard_acquire() and
# friends). PUBLIC, so every demo gets the flag too.
target_compile_options(startup_code PUBLIC -fno-threadsafe-statics)

set(DEMOS
    adc
    blank
    blinker
    can
    dma
    edge_interrupt
    gpio
    i2c
    pwm
    quadrature_encoder
    serial_interrupt
    spi
    stacktrace
    stdio
    stream_adc
    timer
    timer_clock
    uart
    usb
)

# These don't link printf(): they don't print through stdio, or only print plain
# text, which the compiler turns into puts(). The option below would add it.
set(DEMOS_WITHOUT_PRINTF
    blank
    blinker
    gpio
    serial_interrupt
    stacktrace
    uart
)

foreach(demo IN LISTS DEMOS)
    libhal_add_executable(${demo}
        SOURCES applications/${demo}.cpp
        LINK_LIBRARIES startup_code
    )

    libhal_apply_icf(${demo})
    if(NOT demo IN_LIST DEMOS_WITHOUT_PRINTF)
        # The demos don't print floats, so link picolibc's printf() without them,
        # which saves about 5 KB. It still prints 64-bit integers, and prints
        # "*float*" for a float. To print floats, remove this option.
        target_link_options(${demo} PRIVATE
            LINKER:--defsym=vfprintf=__l_vfprintf
        )
    endif()

    target_link_libraries(${demo} PUBLIC
        libhal::libhal
        libhal::util
        libhal::arm-mcu
    )

    if(CMAKE_CROSSCOMPILING)
        libhal_create_hex_file_from(${demo})
        libhal_create_binary_file_from(${demo})
        libhal_print_size_of(${demo})
        libhal_create_disassembly_from(${demo})
        libhal_create_disassembly_with_source_from(${demo})
    endif()
endforeach()

# The usb demo uses libhal-usb's enumerator and serial port
target_link_libraries(usb PUBLIC libhal::usb)

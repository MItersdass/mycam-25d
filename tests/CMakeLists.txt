cmake_minimum_required(VERSION 3.21)

# ---------------------------------------------------------------------------
# Standalone core tests: no Qt / OpenCASCADE dependency.
#
#   Modules under test: model/Tool.h, toolpath/ContourToolpath, gcode/GCodeWriter
#
#   Targets:
#     cam_test         functional self-test (assertions, exit code matters)
#     offset_stress    directional test on reflex-vertex contours
#
# Usage:
#   cmake -S tests -B tests/build -G "Visual Studio 17 2022" -A x64
#   cmake --build tests/build --config Release
#   .\tests\build\bin\cam_test.exe
#   .\tests\build\bin\offset_stress.exe
# ---------------------------------------------------------------------------
project(MyCAMCoreTests VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(PROJECT_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(CORE_SOURCES
    ${PROJECT_ROOT}/src/toolpath/ContourToolpath.cpp
    ${PROJECT_ROOT}/src/gcode/GCodeWriter.cpp
)

# Put every executable in one folder regardless of configuration.
function(cam_set_output_dir target)
    set_target_properties(${target} PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY_DEBUG          ${CMAKE_BINARY_DIR}/bin
        RUNTIME_OUTPUT_DIRECTORY_RELEASE        ${CMAKE_BINARY_DIR}/bin
        RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO ${CMAKE_BINARY_DIR}/bin
        RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL     ${CMAKE_BINARY_DIR}/bin
    )
endfunction()

# ---------------------------------------------------------------------------
# 1. Functional self-test
# ---------------------------------------------------------------------------
add_executable(cam_test main_test.cpp ${CORE_SOURCES})
target_include_directories(cam_test PRIVATE ${PROJECT_ROOT}/src)
cam_set_output_dir(cam_test)

# ---------------------------------------------------------------------------
# 2. Reflex-vertex offset stress test
# ---------------------------------------------------------------------------
add_executable(offset_stress offset_stress.cpp ${CORE_SOURCES})
target_include_directories(offset_stress PRIVATE ${PROJECT_ROOT}/src)
cam_set_output_dir(offset_stress)

# ---------------------------------------------------------------------------
# Warnings
# ---------------------------------------------------------------------------
foreach(tgt cam_test offset_stress)
    if(MSVC)
        target_compile_options(${tgt} PRIVATE /W4 /utf-8 /EHsc)
    else()
        target_compile_options(${tgt} PRIVATE -Wall -Wextra)
    endif()
endforeach()
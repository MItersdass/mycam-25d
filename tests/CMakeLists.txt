cmake_minimum_required(VERSION 3.21)

# ---------------------------------------------------------------------------
# 独立测试工程：只编译不依赖 Qt / OpenCASCADE 的核心模块
#
#   适用模块：model/Tool.h、toolpath/ContourToolpath、gcode/GCodeWriter
#
# 用法：
#   cmake -S tests -B build -G "Visual Studio 17 2022" -A x64
#   cmake --build build --config Release
#   .\build\bin\cam_test.exe
# ---------------------------------------------------------------------------
project(MyCAMCoreTests VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(PROJECT_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

add_executable(cam_test
    main_test.cpp
    ${PROJECT_ROOT}/src/toolpath/ContourToolpath.cpp
    ${PROJECT_ROOT}/src/gcode/GCodeWriter.cpp
)

target_include_directories(cam_test PRIVATE ${PROJECT_ROOT}/src)

if(MSVC)
    target_compile_options(cam_test PRIVATE /W4 /utf-8 /EHsc)
else()
    target_compile_options(cam_test PRIVATE -Wall -Wextra)
endif()

set_target_properties(cam_test PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY_DEBUG          ${CMAKE_BINARY_DIR}/bin
    RUNTIME_OUTPUT_DIRECTORY_RELEASE        ${CMAKE_BINARY_DIR}/bin
    RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO ${CMAKE_BINARY_DIR}/bin
    RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL     ${CMAKE_BINARY_DIR}/bin
)
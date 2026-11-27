cmake_minimum_required(VERSION 3.21)

project(MyCAM VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# ---------------------------------------------------------------------------
# Dependencies (managed by vcpkg manifest mode)
# ---------------------------------------------------------------------------
find_package(Qt6 REQUIRED COMPONENTS Widgets)
find_package(OpenCASCADE REQUIRED)
find_package(Clipper2 CONFIG REQUIRED)

# Qt6 may provide a runtime deploy helper; make available if present
qt_standard_project_setup()

# ---------------------------------------------------------------------------
# Collect OpenCASCADE include dirs / libs
# ---------------------------------------------------------------------------
# OpenCASCADE::TKxxx targets are provided by the CONFIG package on most builds.
# Build a flat list of include dirs from the standard variables as a fallback.
set(OCCT_INCLUDE_DIRS
    ${OpenCASCADE_INCLUDE_DIR}
    ${OpenCASCADE_INCLUDE_DIR}/opencascade
    ${OpenCASCADE_INCLUDE_DIR}/open cascade  # noop, kept for safety
)

# ---------------------------------------------------------------------------
# Sources
# ---------------------------------------------------------------------------
set(APP_SOURCES
    src/main.cpp
    src/app/MainWindow.cpp
    src/app/MainWindow.h
    src/render/OcctView.cpp
    src/render/OcctView.h
    src/geometry/StepImporter.cpp
    src/geometry/StepImporter.h
    src/geometry/ContourExtractor.cpp
    src/geometry/ContourExtractor.h
    src/toolpath/ContourToolpath.cpp
    src/toolpath/ContourToolpath.h
    src/gcode/GCodeWriter.cpp
    src/gcode/GCodeWriter.h
    src/model/Tool.h
)

add_executable(MyCAM ${APP_SOURCES})

target_include_directories(MyCAM PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${OCCT_INCLUDE_DIRS}
)

# ---------------------------------------------------------------------------
# Link libraries
# ---------------------------------------------------------------------------
# OCCT modules we use: core geometry, STEP IO, visualization, viewer
set(OCCT_LIBS
    TKernel
    TKMath
    TKG2d
    TKG3d
    TKGeomBase
    TKBRep
    TKGeomAlgo
    TKTopAlgo
    TKPrim
    TKBO
    TKBool
    TKSTEP
    TKSTEPBase
    TKSTEPAttr
    TKXDESTEP
    TKXSBase
    TKService
    TKV3d
    TKOpenGl
)

# Map to imported targets if available, otherwise raw names resolved by OCCT's
# library search path.
set(OCCT_LINK_TARGETS)
foreach(_lib ${OCCT_LIBS})
    if(TARGET OpenCASCADE::${_lib})
        list(APPEND OCCT_LINK_TARGETS OpenCASCADE::${_lib})
    else()
        list(APPEND OCCT_LINK_TARGETS ${_lib})
    endif()
endforeach()

target_link_libraries(MyCAM PRIVATE
    Qt6::Widgets
    Clipper2::clipper2
    ${OCCT_LINK_TARGETS}
)

if(OpenCASCADE_LIBRARY_DIRS)
    target_link_directories(MyCAM PRIVATE ${OpenCASCADE_LIBRARY_DIRS})
endif()

# Windows: make sure the process is a GUI app (no console window)
if(WIN32)
    set_target_properties(MyCAM PROPERTIES WIN32_EXECUTABLE TRUE)
endif()

# ---------------------------------------------------------------------------
# Copy required runtime DLLs next to the exe after build (Windows convenience)
# ---------------------------------------------------------------------------
if(WIN32)
    add_custom_command(TARGET MyCAM POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E echo "Run 'windeployqt \$<TARGET_FILE:MyCAM>' to deploy Qt runtime."
    )
endif()

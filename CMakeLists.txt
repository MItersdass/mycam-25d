cmake_minimum_required(VERSION 3.21)

project(MyCAM VERSION 0.2.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

# ---------------------------------------------------------------------------
# Qt 6
#
# Qt is installed outside the project (official installer). Point CMake at it
# with CMAKE_PREFIX_PATH. Override on the command line if yours differs:
#   cmake -S . -B build -DCMAKE_PREFIX_PATH="D:/Qt/6.12.0/msvc2022_64"
# ---------------------------------------------------------------------------
if(NOT DEFINED CMAKE_PREFIX_PATH OR CMAKE_PREFIX_PATH STREQUAL "")
    set(CMAKE_PREFIX_PATH "D:/Qt/6.12.0/msvc2022_64" CACHE PATH "Qt6 installation prefix")
endif()

find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets)
qt_standard_project_setup()

message(STATUS "Qt6 version: ${Qt6_VERSION}")

# ---------------------------------------------------------------------------
# Optional: OpenCASCADE (needed for STEP import and 3D display)
#
# Disabled by default so the project configures and builds without OCCT.
# Enable once OCCT is installed:
#   cmake -S . -B build -DMYCAM_ENABLE_OCCT=ON
# ---------------------------------------------------------------------------
option(MYCAM_ENABLE_OCCT "Build with OpenCASCADE (STEP import / 3D view)" OFF)

# OCCT modules used: core geometry, STEP IO, visualization, viewer.
# Listed so we can detect which ones the installed OCCT actually provides.
set(OCCT_MODULES
    TKernel TKMath TKG2d TKG3d TKGeomBase TKBRep TKGeomAlgo TKTopAlgo
    TKPrim TKBO TKBool TKSTEP TKSTEPBase TKSTEPAttr TKXDESTEP TKXSBase
    TKService TKV3d TKOpenGl
)

if(MYCAM_ENABLE_OCCT)
    find_package(OpenCASCADE REQUIRED)
    message(STATUS "OpenCASCADE version: ${OpenCASCADE_VERSION}")

    set(OCCT_TARGETS)
    foreach(_lib ${OCCT_MODULES})
        if(TARGET OpenCASCADE::${_lib})
            list(APPEND OCCT_TARGETS OpenCASCADE::${_lib})
        elseif(TARGET OpenCASCADE::OpenCASCADE_${_lib})
            list(APPEND OCCT_TARGETS OpenCASCADE::OpenCASCADE_${_lib})
        else()
            message(WARNING "OCCT module ${_lib} not found; linking by raw name.")
            list(APPEND OCCT_TARGETS ${_lib})
        endif()
    endforeach()
else()
    message(STATUS "OpenCASCADE disabled (MYCAM_ENABLE_OCCT=OFF)")
    set(OCCT_TARGETS)
endif()

# ---------------------------------------------------------------------------
# Optional: Clipper2 (robust polygon offsetting for reflex shapes)
# ---------------------------------------------------------------------------
option(MYCAM_ENABLE_CLIPPER2 "Build with Clipper2 polygon offsetting" OFF)

if(MYCAM_ENABLE_CLIPPER2)
    find_package(Clipper2 CONFIG QUIET)
    if(TARGET Clipper2::clipper2)
        set(CLIPPER2_TARGET Clipper2::clipper2)
    elseif(TARGET Clipper2::Clipper2)
        set(CLIPPER2_TARGET Clipper2::Clipper2)
    else()
        message(WARNING "Clipper2 package found but no known target; disabling.")
        set(CLIPPER2_TARGET "")
        set(MYCAM_ENABLE_CLIPPER2 OFF CACHE BOOL "Build with Clipper2 polygon offsetting" FORCE)
    endif()
    message(STATUS "Clipper2 target: ${CLIPPER2_TARGET}")
else()
    set(CLIPPER2_TARGET "")
    message(STATUS "Clipper2 disabled (MYCAM_ENABLE_CLIPPER2=OFF)")
endif()

# ---------------------------------------------------------------------------
# Sources
#
# Modules that require Qt / OCCT are only compiled when the dependency is on,
# so the project stays buildable at every step of the port.
# ---------------------------------------------------------------------------
set(APP_SOURCES
    src/main.cpp
    src/app/MainWindow.cpp
    src/app/MainWindow.h
    src/app/GCodeHighlighter.cpp
    src/app/GCodeHighlighter.h
)

# Dependency-free core (always built).
list(APPEND APP_SOURCES
    src/model/Tool.h
    src/toolpath/ContourToolpath.cpp
    src/toolpath/ContourToolpath.h
    src/gcode/GCodeWriter.cpp
    src/gcode/GCodeWriter.h
)

# 2D contour preview. Despite the file name, this implementation uses Qt only
# (it will be replaced by the real OCCT 3D view once OpenCASCADE is enabled).
list(APPEND APP_SOURCES
    src/render/OcctView.cpp
    src/render/OcctView.h
)

# STEP import and contour extraction genuinely require OpenCASCADE.
if(MYCAM_ENABLE_OCCT)
    list(APPEND APP_SOURCES
        src/geometry/StepImporter.cpp
        src/geometry/StepImporter.h
        src/geometry/ContourExtractor.cpp
        src/geometry/ContourExtractor.h
    )
endif()

add_executable(MyCAM ${APP_SOURCES})

target_include_directories(MyCAM PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

target_link_libraries(MyCAM PRIVATE
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
)

if(MYCAM_ENABLE_OCCT AND OCCT_TARGETS)
    target_link_libraries(MyCAM PRIVATE ${OCCT_TARGETS})
endif()

if(MYCAM_ENABLE_CLIPPER2 AND CLIPPER2_TARGET)
    target_link_libraries(MyCAM PRIVATE ${CLIPPER2_TARGET})
    target_compile_definitions(MyCAM PRIVATE MYCAM_HAS_CLIPPER2)
endif()

if(MYCAM_ENABLE_OCCT)
    target_compile_definitions(MyCAM PRIVATE MYCAM_HAS_OCCT)
endif()

if(MSVC)
    target_compile_options(MyCAM PRIVATE /W4 /utf-8 /EHsc)
endif()

# GUI subsystem on Windows: no console window.
set_target_properties(MyCAM PROPERTIES WIN32_EXECUTABLE TRUE)

# Keep every configuration in one folder so the exe path is predictable.
set_target_properties(MyCAM PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY_DEBUG          ${CMAKE_BINARY_DIR}/bin
    RUNTIME_OUTPUT_DIRECTORY_RELEASE        ${CMAKE_BINARY_DIR}/bin
    RUNTIME_OUTPUT_DIRECTORY_RELWITHDEBINFO ${CMAKE_BINARY_DIR}/bin
    RUNTIME_OUTPUT_DIRECTORY_MINSIZEREL     ${CMAKE_BINARY_DIR}/bin
)

# ---------------------------------------------------------------------------
# Deploy Qt runtime next to the exe (Windows only).
# Runs windeployqt after each build so the exe can be launched directly.
# ---------------------------------------------------------------------------
if(WIN32)
    get_target_property(QT_QMAKE Qt6::qmake IMPORTED_LOCATION)
    get_filename_component(QT_BIN_DIR "${QT_QMAKE}" DIRECTORY)

    add_custom_command(TARGET MyCAM POST_BUILD
        COMMAND "${QT_BIN_DIR}/windeployqt.exe"
                --no-translations
                --no-system-d3d-compiler
                --no-opengl-sw
                "$<TARGET_FILE:MyCAM>"
        COMMENT "Deploying Qt runtime next to MyCAM.exe"
    )
endif()

# ---------------------------------------------------------------------------
# Summary
# ---------------------------------------------------------------------------
message(STATUS "----------------------------------------------------------")
message(STATUS "MyCAM build configuration")
message(STATUS "  Qt6              : ${Qt6_VERSION}")
message(STATUS "  OpenCASCADE      : ${MYCAM_ENABLE_OCCT}")
message(STATUS "  Clipper2         : ${MYCAM_ENABLE_CLIPPER2}")
message(STATUS "  Output directory : ${CMAKE_BINARY_DIR}/bin")
message(STATUS "----------------------------------------------------------")
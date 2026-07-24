cmake_minimum_required(VERSION 3.16)
project(astrodyn LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(astrodyn
    src/SpaceObject.cpp
    src/LargeBody.cpp
    src/SmallBody.cpp
    src/SpaceCraft.cpp
    src/TestParticle.cpp
    src/Universe.cpp
    src/Presets.cpp
    src/astro.cpp
    src/csv.cpp
    src/integrators.cpp
    src/reachability/reachability.cpp
    src/reachability/search_results.cpp
)

target_include_directories(astrodyn PUBLIC include)

# Original Phase 1 SFML + Dear ImGui sandbox. Kept intact, but optional so
# the core engine can still build on machines without SFML installed.
find_package(SFML 2.5 QUIET COMPONENTS graphics window system)
find_package(OpenGL QUIET)
if(SFML_FOUND AND OpenGL_FOUND AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/external/imgui/imgui.cpp")
    add_library(imgui_sfml_manual
        external/imgui/imgui.cpp
        external/imgui/imgui_draw.cpp
        external/imgui/imgui_widgets.cpp
        external/imgui/imgui_tables.cpp
        external/imgui-sfml/imgui-SFML.cpp
    )

    target_include_directories(imgui_sfml_manual PUBLIC
        external/imgui
        external/imgui-sfml
    )

    target_link_libraries(imgui_sfml_manual PUBLIC
        sfml-graphics
        sfml-window
        sfml-system
        OpenGL::GL
    )

    add_executable(astrodyn_app app/main.cpp)
    target_link_libraries(astrodyn_app PRIVATE astrodyn imgui_sfml_manual)
else()
    message(STATUS "SFML/OpenGL/ImGui-SFML not found; original astrodyn_app target will not be built.")
endif()

# New optional Qt/OpenGL GUI with the Phase 1 sandbox controls plus Phase 3 reachability UI.
find_package(Qt6 QUIET COMPONENTS Widgets OpenGLWidgets)
if(Qt6_FOUND)
    add_executable(astrodyn_qt app/qt/astrodyn_qt.cpp)
    target_link_libraries(astrodyn_qt PRIVATE astrodyn Qt6::Widgets Qt6::OpenGLWidgets)
    target_compile_definitions(astrodyn_qt PRIVATE ASTRODYN_QT_GUI=1)
else()
    message(STATUS "Qt6 Widgets/OpenGLWidgets not found; astrodyn_qt target will not be built.")
endif()

# Examples and Phase 3 regression executables were intentionally removed during
# the trajectory-search refactor. New scenario-driven validation will be added
# against the public TrajectorySearchSummary2D API.

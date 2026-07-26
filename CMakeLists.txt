cmake_minimum_required(VERSION 3.16)

project(Meridian VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(meridian_core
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
)

add_library(Meridian::Core ALIAS meridian_core)

target_include_directories(meridian_core PUBLIC include)
target_compile_features(meridian_core PUBLIC cxx_std_17)

find_package(Qt6 QUIET COMPONENTS Widgets)

if(Qt6_FOUND)
    add_executable(meridian app/qt/meridian.cpp)
    target_link_libraries(meridian PRIVATE Meridian::Core Qt6::Widgets)
else()
    message(STATUS "Qt6 Widgets not found; the Meridian GUI will not be built.")
endif()

include(CTest)

if(BUILD_TESTING)
    add_executable(meridian_regression tests/meridian_regression.cpp)
    target_link_libraries(meridian_regression PRIVATE Meridian::Core)

    add_executable(meridian_reachability_regression
        tests/meridian_reachability_regression.cpp
    )
    target_link_libraries(meridian_reachability_regression PRIVATE Meridian::Core)

    add_test(NAME meridian_regression COMMAND meridian_regression)
    add_test(
        NAME meridian_reachability_regression
        COMMAND meridian_reachability_regression
    )
endif()

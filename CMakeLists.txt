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

find_package(Qt6 QUIET COMPONENTS Core Widgets)

if(Qt6_FOUND)
    if(WIN32)
        add_executable(meridian WIN32 app/qt/meridian.cpp)
    else()
        add_executable(meridian app/qt/meridian.cpp)
    endif()

    target_link_libraries(meridian PRIVATE Meridian::Core Qt6::Widgets)

    # CPack's NSIS shortcut generation expects application executables in bin/.
    # Keep the executable and Qt runtime DLLs together so Start Menu, desktop,
    # and finish-page launch shortcuts all resolve to the installed application.
    install(TARGETS meridian RUNTIME DESTINATION bin)

    # On Windows, let Qt collect the DLLs and platform plugins required by the
    # executable. CPack uses this install tree for both the portable ZIP and
    # the installer EXE.
    if(WIN32)
        qt_generate_deploy_app_script(
            TARGET meridian
            OUTPUT_SCRIPT meridian_deploy_script
            NO_UNSUPPORTED_PLATFORM_ERROR
        )
        install(SCRIPT ${meridian_deploy_script})
    endif()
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

# Release packaging. On Windows this creates one downloadable NSIS installer.
# The installer deploys Meridian.exe together with the Qt runtime files it needs.
set(CPACK_PACKAGE_NAME "Meridian")
set(CPACK_PACKAGE_VENDOR "Meridian")
set(CPACK_PACKAGE_DESCRIPTION_SUMMARY
    "Spacecraft dynamics, maneuver exploration, and reachability analysis"
)
set(CPACK_PACKAGE_VERSION ${PROJECT_VERSION})
set(CPACK_PACKAGE_INSTALL_DIRECTORY "Meridian")
set(CPACK_PACKAGE_EXECUTABLES "meridian" "Meridian")

if(WIN32)
    set(CPACK_GENERATOR "NSIS")
    set(CPACK_PACKAGE_FILE_NAME "Meridian-Windows-x64")
    set(CPACK_NSIS_DISPLAY_NAME "Meridian")
    set(CPACK_NSIS_PACKAGE_NAME "Meridian")
    set(CPACK_NSIS_ENABLE_UNINSTALL_BEFORE_INSTALL ON)
    set(CPACK_NSIS_MODIFY_PATH OFF)
    set(CPACK_NSIS_MUI_FINISHPAGE_RUN "bin\\meridian.exe")
    set(CPACK_CREATE_DESKTOP_LINKS "meridian")
endif()

include(CPack)

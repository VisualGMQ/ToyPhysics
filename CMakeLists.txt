cmake_minimum_required(VERSION 4.0)

project(ToyPhysics)

enable_testing()

option(TOYPHYSICS_BUILD_SANDBOX "build toy physics sandbox" OFF)
option(TOYPHYSICS_BUILD_TEST "build toy physics unittests" OFF)
option(TOYPHYSICS_USE_DOUBLE "use double floating-point" OFF)
option(TOYPHYSICS_ENABLE_PROFILE "enable profile" OFF)

if(NOT DEFINED ENV{CPM_SOURCE_CACHE})
    set(CPM_SOURCE_CACHE ${CMAKE_CURRENT_SOURCE_DIR}/.deps CACHE PATH "ToyPhysics dependencies cache")
endif()
include(cmake/CPM.cmake)

if (TOYPHYSICS_ENABLE_PROFILE)
    CPMAddPackage(
        NAME tracy
        GITHUB_REPOSITORY wolfpld/tracy
        VERSION 0.15.0
        OPTIONS
            "TRACY_ENABLE ON"
            "TRACY_ON_DEMAND ON"
            # "TRACY_NO_EXIT ON"
    )
endif()

add_subdirectory(physics)

if (NOT ANDROID)
    if(PROJECT_IS_TOP_LEVEL)
        add_subdirectory(sandbox)
        add_subdirectory(tests)
    else()
        if(TOYPHYSICS_BUILD_SANDBOX)
            add_subdirectory(sandbox)
        endif()
        if(TOYPHYSICS_BUILD_TEST)
            add_subdirectory(tests)
        endif()
    endif()
endif()

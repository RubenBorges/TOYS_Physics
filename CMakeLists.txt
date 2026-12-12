cmake_minimum_required(VERSION 3.24)
project(raylibEnttPhysics LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(BUILD_JOLT   "Build joltRayEntt (Raylib + EnTT + Jolt)"   ON)
option(BUILD_BOX2D  "Build box2dRayEntt (Raylib + EnTT + Box2D)" ON)
option(JOLT_FROM_SOURCE  "Build Jolt from source instead of the installed copy"  OFF)
option(BOX2D_FROM_SOURCE "Build Box2D from source instead of the installed copy" OFF)

set(RAYLIB_ROOT "/usr/local" CACHE PATH "Prefix of the custom Raylib installation")
find_package(PkgConfig REQUIRED)
set(ENV{PKG_CONFIG_PATH}
    "${RAYLIB_ROOT}/lib/pkgconfig:$ENV{PKG_CONFIG_PATH}")
set(PKG_CONFIG_ARGN "--static")
pkg_check_modules(RAYLIB REQUIRED IMPORTED_TARGET raylib)
find_package(EnTT REQUIRED)

# ---------------------------------------------------------------- Jolt -----
if(BUILD_JOLT)
  if(JOLT_FROM_SOURCE)
    include(FetchContent)
    set(INTERPROCEDURAL_OPTIMIZATION OFF CACHE BOOL "" FORCE)
    set(TARGET_UNIT_TESTS OFF CACHE BOOL "" FORCE)
    set(TARGET_HELLO_WORLD OFF CACHE BOOL "" FORCE)
    set(TARGET_PERFORMANCE_TEST OFF CACHE BOOL "" FORCE)
    set(TARGET_SAMPLES OFF CACHE BOOL "" FORCE)
    set(TARGET_VIEWER OFF CACHE BOOL "" FORCE)
    set(USE_STATIC_MSVC_RUNTIME_LIBRARY OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(JoltPhysics
      GIT_REPOSITORY https://github.com/jrouwe/JoltPhysics.git
      GIT_TAG cb1a6244912555d12b580265ce7540de262eab44
      SOURCE_SUBDIR Build)
    FetchContent_MakeAvailable(JoltPhysics)
    set(JOLT_TARGET Jolt)
  else()
    find_package(Jolt REQUIRED)
    set(JOLT_TARGET Jolt::Jolt)
  endif()

  add_executable(joltRayEntt joltRayEntt.cpp)
  target_link_libraries(joltRayEntt PRIVATE PkgConfig::RAYLIB EnTT::EnTT ${JOLT_TARGET})
endif()

# --------------------------------------------------------------- Box2D -----
if(BUILD_BOX2D)
  if(BOX2D_FROM_SOURCE)
    include(FetchContent)
    set(BOX2D_SAMPLES OFF CACHE BOOL "" FORCE)
    set(BOX2D_UNIT_TESTS OFF CACHE BOOL "" FORCE)
    set(BOX2D_BENCHMARKS OFF CACHE BOOL "" FORCE)
    set(BOX2D_DOCS OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(box2d
      GIT_REPOSITORY https://github.com/erincatto/box2d.git
      GIT_TAG 21e7c0bd138b7bdd4e6ac62a3c6dcfa73de51bc0)
    FetchContent_MakeAvailable(box2d)
    set(BOX2D_TARGET box2d)
  else()
    find_package(box2d CONFIG QUIET)
    if(TARGET box2d::box2d)
      set(BOX2D_TARGET box2d::box2d)
    else()
      # Installed without a CMake config (e.g. plain make install): fall back
      # to locating the header and library directly.
      find_path(BOX2D_INCLUDE_DIR box2d/box2d.h REQUIRED)
      find_library(BOX2D_LIBRARY box2d REQUIRED)
      add_library(box2d_manual INTERFACE)
      target_include_directories(box2d_manual INTERFACE ${BOX2D_INCLUDE_DIR})
      target_link_libraries(box2d_manual INTERFACE ${BOX2D_LIBRARY} m)
      set(BOX2D_TARGET box2d_manual)
    endif()
  endif()

  add_executable(box2dRayEntt boxEnTTRay.cpp)
  target_link_libraries(box2dRayEntt PRIVATE PkgConfig::RAYLIB EnTT::EnTT ${BOX2D_TARGET})
endif()

install(TARGETS box2dRayEntt DESTINATION .)
install(TARGETS joltRayEntt DESTINATION .)

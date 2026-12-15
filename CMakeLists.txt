cmake_minimum_required(VERSION 3.16)
project(pso_autotuner VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

add_library(pso_autotuner
  src/pso.cpp
  src/safeguards.cpp
  src/gantry.cpp
  src/tuner.cpp
)
target_include_directories(pso_autotuner PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
if(MSVC)
  target_compile_options(pso_autotuner PRIVATE /W4)
else()
  target_compile_options(pso_autotuner PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(tune_gantry examples/tune_gantry.cpp)
target_link_libraries(tune_gantry PRIVATE pso_autotuner)

include(CTest)
if(BUILD_TESTING)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  )
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  add_executable(unit_tests
    tests/test_pso.cpp
    tests/test_safeguards.cpp
    tests/test_gantry.cpp
  )
  target_link_libraries(unit_tests PRIVATE pso_autotuner GTest::gtest_main)
  include(GoogleTest)
  gtest_discover_tests(unit_tests)
endif()

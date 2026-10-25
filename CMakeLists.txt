cmake_minimum_required(VERSION 3.20)

project(AutonomousRobotics VERSION 1.0 LANGUAGES CXX)

enable_testing()

set(CMAKE_CXX_Standard 20)
set(CMAKE_CXX_Standard REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(robot_core STATIC)
target_sources(robot_core PRIVATE src/controller.cpp)

add_executable(Robot_Example)
target_sources(Robot_Example PRIVATE src/main.cpp src/controller.h)
target_link_libraries(Robot_Example PRIVATE robot_core)

find_package(GTest REQUIRED)

add_executable(robot_tests)
target_sources(robot_tests PRIVATE tests/controller_test.cpp)
target_link_libraries(robot_tests PRIVATE robot_core GTest::gtest GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(robot_tests)



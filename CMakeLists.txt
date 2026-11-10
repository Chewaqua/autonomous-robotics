cmake_minimum_required(VERSION 3.20)

project(AutonomousRobotics VERSION 1.0 LANGUAGES CXX)

enable_testing()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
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

set(MUJOCO_ROOT "$ENV{HOME}/dev/mujoco-3.16.0" CACHE PATH "MuJoCo Installation Directory")

add_executable(pendulum_sim)
target_sources(pendulum_sim PRIVATE src/pendulum.cpp)
target_include_directories(pendulum_sim PRIVATE "${MUJOCO_ROOT}/include/")

find_library(mujocolib NAMES mujoco HINTS "${MUJOCO_ROOT}/lib/")
if(NOT mujocolib)
    message(FATAL_ERROR "MuJoCo Library Not Found")
endif()
target_link_libraries(pendulum_sim PRIVATE ${mujocolib})

add_executable(pendulum_test)
target_sources(pendulum_test PRIVATE tests/pendulum_test.cpp)
target_include_directories(pendulum_test PRIVATE "${MUJOCO_ROOT}/include/")
target_link_libraries(pendulum_test PRIVATE ${mujocolib} GTest::gtest GTest::gtest_main)
gtest_discover_tests(pendulum_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

add_executable(repeatability_test)
target_sources(repeatability_test PRIVATE tests/simulation_repeatability_test.cpp)
target_include_directories(repeatability_test PRIVATE "${MUJOCO_ROOT}/include/")
target_link_libraries(repeatability_test PRIVATE ${mujocolib} GTest::gtest GTest::gtest_main)
gtest_discover_tests(repeatability_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

add_executable(valid_numerical_states_test)
target_sources(valid_numerical_states_test PRIVATE tests/valid_numerical_states_test.cpp)
target_include_directories(valid_numerical_states_test PRIVATE "${MUJOCO_ROOT}/include/")
target_link_libraries(valid_numerical_states_test PRIVATE ${mujocolib} GTest::gtest GTest::gtest_main)
gtest_discover_tests(valid_numerical_states_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

add_executable(model_inspector)
target_sources(model_inspector PRIVATE src/model_inspector.cpp)
target_include_directories(model_inspector PRIVATE "${MUJOCO_ROOT}/include/")
target_link_libraries(model_inspector PRIVATE ${mujocolib})

add_executable(model_loading_test)
target_sources(model_loading_test PRIVATE tests/model_loading_test.cpp)
target_include_directories(model_loading_test PRIVATE "${MUJOCO_ROOT}/include/")
target_link_libraries(model_loading_test PRIVATE ${mujocolib} GTest::gtest GTest::gtest_main)
gtest_discover_tests(model_loading_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
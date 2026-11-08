cmake_minimum_required(VERSION 3.20)

project(AutonomousRobotics LANGUAGES CXX)

set(MUJOCO_ROOT "" CACHE PATH "Path to the extracted MuJoCo directory")

add_library(MuJoCo::MuJoCo SHARED IMPORTED)

set_target_properties(MuJoCo::MuJoCo PROPERTIES IMPORTED_LOCATION "${MUJOCO_ROOT}/lib/libmujoco.so" INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_ROOT}/include")

add_library(robotics_core STATIC
    src/model_loader.cpp
    src/model_inspection.cpp
    src/simulation.cpp
)

target_include_directories(robotics_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(robotics_core PUBLIC cxx_std_20)

target_link_libraries(robotics_core PUBLIC MuJoCo::MuJoCo)


add_executable(robot_simulator main.cpp)

target_link_libraries(robot_simulator PRIVATE robotics_core)

add_executable(model_inventory src/model_inventory.cpp)
target_link_libraries(model_inventory PRIVATE robotics_core)

add_executable(free_response src/free_response.cpp)
target_link_libraries(free_response PRIVATE robotics_core)

include(FetchContent)

# GoogleTest itself needs at least C++17.
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.17.0
    GIT_SHALLOW TRUE
)

FetchContent_MakeAvailable(googletest)

enable_testing()

add_executable(robotics_tests
    tests/model_loader_test.cpp
    tests/model_inspection_test.cpp
    tests/simulation_test.cpp
)

target_link_libraries(robotics_tests PRIVATE
    robotics_core
    GTest::gtest_main
)

include(GoogleTest)

gtest_discover_tests(robotics_tests
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
)

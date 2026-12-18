cmake_minimum_required(VERSION 3.20)

project(AutonomousRobotics VERSION 1.0 LANGUAGES CXX)

enable_testing()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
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

set(MUJOCO_ROOT "$ENV{MUJOCO_ROOT}" CACHE PATH "MuJoCo Installation Directory")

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

add_library(p_controller_core STATIC)
target_sources(p_controller_core PRIVATE src/p_controller.cpp src/p_controller.h)
target_include_directories(p_controller_core PUBLIC "${CMAKE_SOURCE_DIR}/src")

add_executable(p_controller)
target_sources(p_controller PRIVATE  src/p_controller_demo.cpp)
target_link_libraries(p_controller PRIVATE p_controller_core)

add_executable(p_controller_test)
target_sources(p_controller_test PRIVATE tests/p_controller_test.cpp)
target_link_libraries(p_controller_test PRIVATE p_controller_core GTest::gtest GTest::gtest_main)
gtest_discover_tests(p_controller_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

add_library(pi_controller_core STATIC)
target_sources(pi_controller_core PRIVATE src/pi_controller.cpp src/pi_controller.h)
target_include_directories(pi_controller_core PUBLIC "${CMAKE_SOURCE_DIR}/src")

add_executable(pi_controller_test)
target_sources(pi_controller_test PRIVATE tests/pi_controller_test.cpp)
target_link_libraries(pi_controller_test PRIVATE pi_controller_core GTest::gtest GTest::gtest_main)
gtest_discover_tests(pi_controller_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

add_library(pid_controller_core STATIC)
target_sources(pid_controller_core PRIVATE src/pid_controller.cpp src/pid_controller.h)
target_include_directories(pid_controller_core PUBLIC "${CMAKE_SOURCE_DIR}/src")

add_executable(pid_controller_test)
target_sources(pid_controller_test PRIVATE tests/pid_controller_test.cpp)
target_link_libraries(pid_controller_test PRIVATE pid_controller_core GTest::gtest GTest::gtest_main)
gtest_discover_tests(pid_controller_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

add_executable(toy_plant_demo)
target_sources(toy_plant_demo PRIVATE src/toy_plant_demo.cpp)
target_link_libraries(toy_plant_demo PRIVATE pid_controller_core)

add_executable(pendulum_controlled)
target_sources(pendulum_controlled PRIVATE src/pendulum_controlled.cpp)
target_include_directories(pendulum_controlled PRIVATE "${MUJOCO_ROOT}/include/")
target_link_libraries(pendulum_controlled PRIVATE pid_controller_core ${mujocolib})


add_executable(pendulum_controlled_test)
target_sources(pendulum_controlled_test PRIVATE tests/pendulum_controlled_test.cpp)
target_include_directories(pendulum_controlled_test PRIVATE "${MUJOCO_ROOT}/include/")
target_link_libraries(pendulum_controlled_test PRIVATE pid_controller_core ${mujocolib} GTest::gtest GTest::gtest_main)
gtest_discover_tests(pendulum_controlled_test  WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
# Module 3: trajectory generation can be tested without loading MuJoCo.
add_library(trajectory_core STATIC)
target_sources(trajectory_core PRIVATE src/trajectory.cpp src/trajectory.h)
target_include_directories(trajectory_core PUBLIC "${CMAKE_SOURCE_DIR}/src")

add_executable(trajectory_test)
target_sources(trajectory_test PRIVATE tests/trajectory_test.cpp)
target_link_libraries(trajectory_test PRIVATE trajectory_core GTest::gtest GTest::gtest_main)
gtest_discover_tests(trajectory_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

# Inspector takes the local humanoid.xml path as its command-line argument.
add_executable(humanoid_inspector)
target_sources(humanoid_inspector PRIVATE src/humanoid_inspector.cpp)
target_include_directories(humanoid_inspector PRIVATE "${MUJOCO_ROOT}/include/")
target_link_libraries(humanoid_inspector PRIVATE ${mujocolib})

# Module 3 Task 4: one-joint humanoid feedback control; reuse Module 2 PID.
add_library(humanoid_joint_control_core STATIC)
target_sources(humanoid_joint_control_core PRIVATE
    src/humanoid_joint_controller.cpp src/humanoid_joint_controller.h)
target_include_directories(humanoid_joint_control_core PUBLIC
    "${CMAKE_SOURCE_DIR}/src" "${MUJOCO_ROOT}/include/")
target_link_libraries(humanoid_joint_control_core PUBLIC pid_controller_core ${mujocolib})

add_executable(humanoid_joint_demo)
target_sources(humanoid_joint_demo PRIVATE src/humanoid_joint_demo.cpp)
target_link_libraries(humanoid_joint_demo PRIVATE humanoid_joint_control_core)

add_executable(humanoid_joint_controller_test)
target_sources(humanoid_joint_controller_test PRIVATE tests/humanoid_joint_controller_test.cpp)
target_link_libraries(humanoid_joint_controller_test PRIVATE
    humanoid_joint_control_core GTest::gtest GTest::gtest_main)
gtest_discover_tests(humanoid_joint_controller_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

# Original free-root humanoid: unassisted balance baseline diagnostic.
add_executable(humanoid_balance_baseline src/humanoid_balance_baseline.cpp)
target_include_directories(humanoid_balance_baseline PRIVATE "${MUJOCO_ROOT}/include/")
target_link_libraries(humanoid_balance_baseline PRIVATE ${mujocolib})


# Module 3 C++20 whole-body LQR + shoulder PD (MuJoCo 4.1.0).
# qref, uref and K are all generated natively with MuJoCo + Eigen at startup.
find_package(Eigen3 CONFIG REQUIRED)
add_executable(humanoid_lqr_cpp src/humanoid_lqr_cpp.cpp src/humanoid_lqr_native.cpp src/humanoid_lqr_native.h)
target_include_directories(humanoid_lqr_cpp PRIVATE "${MUJOCO_ROOT}/include/" "${CMAKE_SOURCE_DIR}/src")
target_link_libraries(humanoid_lqr_cpp PRIVATE ${mujocolib} Eigen3::Eigen)

add_executable(humanoid_lqr_port_core_test tests/humanoid_lqr_port_core_test.cpp)
target_include_directories(humanoid_lqr_port_core_test PRIVATE "${CMAKE_SOURCE_DIR}/src")
target_link_libraries(humanoid_lqr_port_core_test PRIVATE GTest::gtest GTest::gtest_main)
gtest_discover_tests(humanoid_lqr_port_core_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")
# C++ native Windows viewer: same physics simulation, no Python/GLFW runtime.
if(WIN32)
    target_sources(humanoid_lqr_cpp PRIVATE src/humanoid_win32_viewer.cpp src/humanoid_win32_viewer.h)
    target_link_libraries(humanoid_lqr_cpp PRIVATE opengl32 gdi32 user32)
endif()

# Pure C++ Riccati tests, independent of MuJoCo runtime.
add_executable(discrete_lqr_test tests/discrete_lqr_test.cpp)
target_include_directories(discrete_lqr_test PRIVATE "${CMAKE_SOURCE_DIR}/src")
target_link_libraries(discrete_lqr_test PRIVATE Eigen3::Eigen GTest::gtest GTest::gtest_main)
gtest_discover_tests(discrete_lqr_test WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

#ifndef ROBOTICS_SIMULATION_HPP
#define ROBOTICS_SIMULATION_HPP
#include <mujoco/mujoco.h>
#include <cstddef>
#include <filesystem>
#include <vector>

struct InitialState {
    double angle_rad = 0.3;
    double angular_velocity_rad_s = 0.0;
};
struct SimulationSample {
    double time_s;
    double angle_rad;
    double angular_velocity_rad_s;
};
using SimulationTrace = std::vector<SimulationSample>;
// Absolute tolerances, respectively seconds, radians, and radians/second.
inline constexpr double replayTimeTolerance = 1e-12;
inline constexpr double replayStateTolerance = 1e-12;

std::size_t simulationStepCount(double duration_s, double timestep_s);
void resetSimulation(const mjModel& model, mjData& data, InitialState initial = {});
// Starts at the current state; callers reset explicitly before each replay.
SimulationTrace simulate(const mjModel& model, mjData& data, double duration_s);
void compareTraces(const SimulationTrace& first, const SimulationTrace& second);
void writeSimulationCsv(const std::filesystem::path& path, const SimulationTrace& trace);
#endif

#include "robotics/simulation.hpp"
#include "robotics/model_inspection.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <stdexcept>
#include <string>

namespace {
void checkState(const mjModel& model, const mjData& data, std::size_t step) {
    const auto fail = [step](const std::string& reason) {
        throw std::runtime_error("Simulation sample " + std::to_string(step) + ": " + reason);
    };
    if (!std::isfinite(data.time)) fail("nonfinite time");
    for (int i = 0; i < model.nq; ++i)
        if (!std::isfinite(data.qpos[i])) fail("nonfinite qpos[" + std::to_string(i) + "]");
    for (int i = 0; i < model.nv; ++i)
        if (!std::isfinite(data.qvel[i])) fail("nonfinite qvel[" + std::to_string(i) + "]");
    for (int i = 0; i < mjNWARNING; ++i)
        if (data.warning[i].number)
            fail("MuJoCo warning " + std::to_string(i) + " count=" +
                 std::to_string(data.warning[i].number) + " lastinfo=" +
                 std::to_string(data.warning[i].lastinfo));
}
}

std::size_t simulationStepCount(double duration_s, double timestep_s) {
    if (!std::isfinite(duration_s) || duration_s <= 0 ||
        !std::isfinite(timestep_s) || timestep_s <= 0)
        throw std::invalid_argument("Duration and timestep must be finite and positive (seconds)");
    const double ratio = duration_s / timestep_s;
    const double rounded = std::round(ratio);
    // Only absorb floating-point representation error, not a partial timestep.
    const double tolerance = 32 * std::numeric_limits<double>::epsilon() * std::max(1.0, std::abs(ratio));
    if (!std::isfinite(ratio) || rounded < 1 ||
        rounded >= static_cast<double>(std::numeric_limits<std::size_t>::max()) ||
        std::abs(ratio - rounded) > tolerance)
        throw std::invalid_argument("Duration must represent a positive integral number of timesteps within floating-point tolerance");
    return static_cast<std::size_t>(rounded);
}

void resetSimulation(const mjModel& model, mjData& data, InitialState initial) {
    if (!std::isfinite(initial.angle_rad) || !std::isfinite(initial.angular_velocity_rad_s))
        throw std::invalid_argument("Initial angle (rad) and angular velocity (rad/s) must be finite");
    simulationStepCount(model.opt.timestep, model.opt.timestep);
    const int hinge = checkedHingeId(model, "hinge");
    mj_resetData(&model, &data);
    data.qpos[model.jnt_qposadr[hinge]] = initial.angle_rad;
    data.qvel[model.jnt_dofadr[hinge]] = initial.angular_velocity_rad_s;
    mj_forward(&model, &data);
    checkState(model, data, 0);
}

SimulationTrace simulate(const mjModel& model, mjData& data, double duration_s) {
    const auto steps = simulationStepCount(duration_s, model.opt.timestep);
    const int hinge = checkedHingeId(model, "hinge");
    const int q = model.jnt_qposadr[hinge], v = model.jnt_dofadr[hinge];
    SimulationTrace trace;
    if (steps >= trace.max_size()) throw std::invalid_argument("Requested trace is too large");
    trace.reserve(steps + 1);
    const double start = data.time;
    for (std::size_t step = 0; step <= steps; ++step) {
        checkState(model, data, step);
        const double expected = start + static_cast<double>(step) * model.opt.timestep;
        const double tolerance = 128 * std::numeric_limits<double>::epsilon() *
                                 std::max(1.0, std::abs(expected)) * std::max(1.0, static_cast<double>(step));
        if (std::abs(data.time - expected) > tolerance)
            throw std::runtime_error("Unexpected simulation time at step " + std::to_string(step) + "; possible numerical recovery");
        trace.push_back({data.time, data.qpos[q], data.qvel[v]});
        if (step < steps) mj_step(&model, &data);
    }
    return trace;
}

void compareTraces(const SimulationTrace& first, const SimulationTrace& second) {
    if (first.size() != second.size()) throw std::runtime_error("Replay sample count mismatch");
    for (std::size_t i = 0; i < first.size(); ++i) {
        const auto close = [](double a, double b, double tolerance) {
            return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tolerance;
        };
        if (!close(first[i].time_s, second[i].time_s, replayTimeTolerance) ||
            !close(first[i].angle_rad, second[i].angle_rad, replayStateTolerance) ||
            !close(first[i].angular_velocity_rad_s, second[i].angular_velocity_rad_s, replayStateTolerance))
            throw std::runtime_error("Replay mismatch at sample " + std::to_string(i));
    }
}

void writeSimulationCsv(const std::filesystem::path& path, const SimulationTrace& trace) {
    if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
    std::ofstream out(path);
    if (!out) throw std::runtime_error("Cannot open CSV: " + path.string());
    out.imbue(std::locale::classic());
    out << std::setprecision(std::numeric_limits<double>::max_digits10)
        << "time_s,angle_rad,angular_velocity_rad_s\n";
    for (const auto& sample : trace)
        out << sample.time_s << ',' << sample.angle_rad << ',' << sample.angular_velocity_rad_s << '\n';
    out.close();
    if (!out) throw std::runtime_error("Cannot write/close CSV: " + path.string());
}

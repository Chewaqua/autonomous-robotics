#include "trajectory.h"
#include <cmath>
#include <numbers>
#include <stdexcept>

// All angles are in radians; all times are in seconds.
double TrajectoryGenerator::step(double startAngle, double targetAngle, double switchTime, double time) {
    if (!std::isfinite(startAngle) || !std::isfinite(targetAngle) ||
        !std::isfinite(switchTime) || !std::isfinite(time) || switchTime < 0 || time < 0) {
        throw std::invalid_argument("Step trajectory requires finite values and nonnegative times");
    }
    return time < switchTime ? startAngle : targetAngle;
}

double TrajectoryGenerator::ramp(double startAngle, double targetAngle, double startTime, double duration, double time) {
    if (!std::isfinite(startAngle) || !std::isfinite(targetAngle) ||
        !std::isfinite(startTime) || !std::isfinite(duration) || !std::isfinite(time) ||
        startTime < 0 || duration <= 0 || time < 0) {
        throw std::invalid_argument("Ramp trajectory requires finite values, positive duration, and nonnegative times");
    }
    if (time <= startTime) {
        return startAngle;
    }
    // Subtract before dividing to avoid overflowing startTime + duration.
    double elapsed = time - startTime;
    if (!std::isfinite(elapsed) || elapsed >= duration) {
        return targetAngle;
    }
    double fraction = elapsed / duration;
    double angle = (1.0 - fraction) * startAngle + fraction * targetAngle;
    if (!std::isfinite(angle)) {
        throw std::invalid_argument("Ramp result is not finite");
    }
    return angle;
}

double TrajectoryGenerator::sine(double offset, double amplitude, double frequency, double time, double phase) {
    if (!std::isfinite(offset) || !std::isfinite(amplitude) ||
        !std::isfinite(frequency) || !std::isfinite(time) || !std::isfinite(phase) ||
        amplitude < 0 || frequency < 0 || time < 0) {
        throw std::invalid_argument("Sine trajectory requires finite values and nonnegative amplitude, frequency, and time");
    }
    // remainder keeps the argument small without changing the periodic trajectory.
    double cycles = frequency * time;
    if (!std::isfinite(cycles)) {
        throw std::invalid_argument("Sine frequency times time is not finite");
    }
    double argument = 2.0 * std::numbers::pi * std::remainder(cycles, 1.0) + phase;
    double angle = offset + amplitude * std::sin(argument);
    if (!std::isfinite(angle)) {
        throw std::invalid_argument("Sine trajectory result is not finite");
    }
    return angle;
}

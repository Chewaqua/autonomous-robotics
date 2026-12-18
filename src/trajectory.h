#pragma once

class TrajectoryGenerator {
    public:
        static double step(double startAngle, double targetAngle, double switchTime, double time);
        static double ramp(double startAngle, double targetAngle, double startTime, double duration, double time);
        static double sine(double offset, double amplitude, double frequency, double time, double phase = 0.0);
};

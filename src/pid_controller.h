#pragma once
class PIDController {
    private:
        double Kp;
        double Ki;
        double Kd;
        double accumulatedError;
        double previousMeasuredAngle;
        bool hasPreviousValue;
        double minTorque;
        double maxTorque;
    public:
        explicit PIDController(double Kp,double Ki,double Kd);
        explicit PIDController(double Kp, double Ki, double Kd, double minTorque, double maxTorque);
        double calculate(double desiredAngle, double measuredAngle,double dt);
        void reset();
};
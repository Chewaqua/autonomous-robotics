#pragma once
class PIController {
    private:
        double Kp;
        double Ki;
        double accumulatedError;
        double minTorque;
        double maxTorque;
    public:
        explicit PIController(double Kp,double Ki);
        explicit PIController(double Kp,double Ki,double minTorque, double maxTorque);
        double calculate(double desiredAngle, double measuredAngle,double dt);
        void reset();
};
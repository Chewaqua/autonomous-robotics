#pragma once
class PController {
    private:
        double Kp;
    public:
        explicit PController(double Kp);
        double calculate(double desiredAngle, double measuredAngle) const;
};
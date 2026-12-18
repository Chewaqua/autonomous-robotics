#pragma once

#include "pid_controller.h"
#include <mujoco/mujoco.h>
#include <string>

// Controls one hinge joint with a directly connected MuJoCo motor.
// PID works in joint torque units; ctrl = torque / actuator gear.
class HumanoidJointController {
    private:
        struct JointMapping {
            int jointID;
            int actuatorID;
            int qposAddress;
            int qvelAddress;
            double minimumControl;
            double maximumControl;
            double gear;
            bool hasJointLimits;
            double minimumAngle;
            double maximumAngle;
        };

        static JointMapping findJoint(const mjModel* model, const std::string& jointName);
        HumanoidJointController(JointMapping mapping, double Kp, double Ki, double Kd);

        JointMapping joint;
        PIDController pidController;

    public:
        HumanoidJointController(const mjModel* model, const std::string& jointName,
                                double Kp, double Ki, double Kd);

        double update(mjData* data, double targetAngle, double timestep);
        double getAngle(const mjData* data) const;
        double getVelocity(const mjData* data) const;
        int getActuatorID() const;
        int getJointID() const;
        double getMinimumControl() const;
        double getMaximumControl() const;
        void reset();
};

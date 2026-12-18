#include "humanoid_joint_controller.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

HumanoidJointController::JointMapping HumanoidJointController::findJoint(
    const mjModel* model, const std::string& jointName) {
    if (!model) {
        throw std::invalid_argument("MuJoCo model cannot be null");
    }

    int jointID = mj_name2id(model, mjOBJ_JOINT, jointName.c_str());
    if (jointID == -1) {
        throw std::invalid_argument("Joint not found: " + jointName);
    }
    if (model->jnt_type[jointID] != mjJNT_HINGE) {
        throw std::invalid_argument("Controller requires a hinge joint: " + jointName);
    }

    int actuatorID = -1;
    for (int i = 0; i < model->nu; i++) {
        if (model->actuator_trntype[i] == mjTRN_JOINT &&
            model->actuator_trnid[2 * i] == jointID) {
            if (actuatorID != -1) {
                throw std::invalid_argument("More than one actuator controls: " + jointName);
            }
            actuatorID = i;
        }
    }
    if (actuatorID == -1) {
        throw std::invalid_argument("No joint motor found for: " + jointName);
    }
    // For a direct motor, a fixed gain and no bias make ctrl * gear a joint torque.
    if (model->actuator_dyntype[actuatorID] != mjDYN_NONE ||
        model->actuator_gaintype[actuatorID] != mjGAIN_FIXED ||
        model->actuator_biastype[actuatorID] != mjBIAS_NONE) {
        throw std::invalid_argument("Expected a direct MuJoCo motor for: " + jointName);
    }
    if (!model->actuator_ctrllimited[actuatorID]) {
        throw std::invalid_argument("Motor must have a finite ctrlrange: " + jointName);
    }

    double minimumControl = model->actuator_ctrlrange[2 * actuatorID];
    double maximumControl = model->actuator_ctrlrange[2 * actuatorID + 1];
    double gear = model->actuator_gear[6 * actuatorID];
    double minimumTorque = minimumControl * gear;
    double maximumTorque = maximumControl * gear;
    if (!std::isfinite(minimumControl) || !std::isfinite(maximumControl) ||
        minimumControl >= maximumControl || !std::isfinite(gear) || gear <= 0 ||
        !std::isfinite(minimumTorque) || !std::isfinite(maximumTorque)) {
        throw std::invalid_argument("Invalid motor limits or gear for: " + jointName);
    }

    bool hasJointLimits = model->jnt_limited[jointID] != 0;
    double minimumAngle = model->jnt_range[2 * jointID];
    double maximumAngle = model->jnt_range[2 * jointID + 1];
    if (hasJointLimits && (!std::isfinite(minimumAngle) ||
                           !std::isfinite(maximumAngle) || minimumAngle >= maximumAngle)) {
        throw std::invalid_argument("Invalid joint range for: " + jointName);
    }

    return {jointID, actuatorID, model->jnt_qposadr[jointID],
            model->jnt_dofadr[jointID], minimumControl, maximumControl, gear,
            hasJointLimits, minimumAngle, maximumAngle};
}

HumanoidJointController::HumanoidJointController(JointMapping mapping,
                                                 double Kp, double Ki, double Kd)
    : joint(mapping),
      pidController(Kp, Ki, Kd, mapping.minimumControl * mapping.gear,
                    mapping.maximumControl * mapping.gear) {}

HumanoidJointController::HumanoidJointController(const mjModel* model,
                                                 const std::string& jointName,
                                                 double Kp, double Ki, double Kd)
    : HumanoidJointController(findJoint(model, jointName), Kp, Ki, Kd) {}

double HumanoidJointController::update(mjData* data, double targetAngle, double timestep) {
    if (!data) {
        throw std::invalid_argument("MuJoCo simulation data cannot be null");
    }
    if (joint.hasJointLimits && std::isfinite(targetAngle) &&
        (targetAngle < joint.minimumAngle || targetAngle > joint.maximumAngle)) {
        throw std::invalid_argument("Target angle is outside the joint limits");
    }
    double angle = getAngle(data);
    double torque = pidController.calculate(targetAngle, angle, timestep);
    double control = std::clamp(torque / joint.gear,
                                joint.minimumControl, joint.maximumControl);
    if (!std::isfinite(control)) {
        throw std::invalid_argument("Calculated actuator control is not finite");
    }
    data->ctrl[joint.actuatorID] = control;
    return control;
}

double HumanoidJointController::getAngle(const mjData* data) const {
    if (!data || !std::isfinite(data->qpos[joint.qposAddress])) {
        throw std::invalid_argument("Joint position is unavailable or not finite");
    }
    return data->qpos[joint.qposAddress];
}

double HumanoidJointController::getVelocity(const mjData* data) const {
    if (!data || !std::isfinite(data->qvel[joint.qvelAddress])) {
        throw std::invalid_argument("Joint velocity is unavailable or not finite");
    }
    return data->qvel[joint.qvelAddress];
}

int HumanoidJointController::getActuatorID() const { return joint.actuatorID; }
int HumanoidJointController::getJointID() const { return joint.jointID; }
double HumanoidJointController::getMinimumControl() const { return joint.minimumControl; }
double HumanoidJointController::getMaximumControl() const { return joint.maximumControl; }
void HumanoidJointController::reset() { pidController.reset(); }

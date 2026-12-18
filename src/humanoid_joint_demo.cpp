#include "humanoid_joint_controller.h"
#include <mujoco/mujoco.h>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

int main(int argc, char* argv[]) {
    const char* filePath = argc > 1 ? argv[1] : "models/humanoid.xml";
    if (argc > 2) {
        std::cerr << "Usage: " << argv[0] << " [models/humanoid.xml]" << std::endl;
        return 1;
    }

    char loadingError[1000] = {};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML(filePath, nullptr, loadingError, sizeof(loadingError)), &mj_deleteModel);
    if (!model) {
        std::cerr << "Failed to load " << filePath << ": " << loadingError << std::endl;
        return 1;
    }
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(
        mj_makeData(model.get()), &mj_deleteData);
    if (!data) {
        std::cerr << "Failed to allocate MuJoCo simulation data" << std::endl;
        return 1;
    }

    try {
        constexpr double targetAngle = 0.25; // radians, inside the inspected shoulder range
        constexpr double finalTime = 0.50;   // short free-standing test, not a balance demo
        HumanoidJointController shoulder(model.get(), "shoulder1_right", 10.0, 0.0, 1.0);
        int jointID = shoulder.getJointID();
        if (model->jnt_limited[jointID] &&
            (targetAngle < model->jnt_range[2 * jointID] ||
             targetAngle > model->jnt_range[2 * jointID + 1])) {
            throw std::runtime_error("Target angle exceeds joint range");
        }
        if (!std::isfinite(model->opt.timestep) || model->opt.timestep <= 0) {
            throw std::runtime_error("Invalid model timestep");
        }

        mj_forward(model.get(), data.get());
        std::ofstream file("humanoid_shoulder_task4.csv");
        if (!file) {
            throw std::runtime_error("Cannot open humanoid_shoulder_task4.csv");
        }
        file << std::setprecision(12);
        file << "time,setpoint,angle,angular_velocity,control,error\n";
        file << data->time << "," << targetAngle << "," << shoulder.getAngle(data.get())
             << "," << shoulder.getVelocity(data.get()) << ",0,"
             << targetAngle - shoulder.getAngle(data.get()) << "\n";

        // Use simulation time, not wall-clock time. No rendering is required.
        while (data->time < finalTime - 1e-10) {
            double control = shoulder.update(data.get(), targetAngle, model->opt.timestep);
            mj_step(model.get(), data.get());
            for (int i = 0; i < model->nq; i++) {
                if (!std::isfinite(data->qpos[i])) {
                    throw std::runtime_error("Nonfinite MuJoCo position state");
                }
            }
            for (int i = 0; i < model->nv; i++) {
                if (!std::isfinite(data->qvel[i])) {
                    throw std::runtime_error("Nonfinite MuJoCo velocity state");
                }
            }
            double angle = shoulder.getAngle(data.get());
            file << data->time << "," << targetAngle << "," << angle << ","
                 << shoulder.getVelocity(data.get()) << "," << control << ","
                 << targetAngle - angle << "\n";
        }

        std::cout << "Joint: shoulder1_right, actuator ID: " << shoulder.getActuatorID()
                  << ", control range: [" << shoulder.getMinimumControl() << ", "
                  << shoulder.getMaximumControl() << "]" << std::endl;
        std::cout << "Final time: " << data->time << " s, final angle: "
                  << shoulder.getAngle(data.get()) << " rad, target: " << targetAngle
                  << " rad" << std::endl;
        std::cout << "Results: humanoid_shoulder_task4.csv" << std::endl;
        std::cout << "Note: the free-root humanoid is not balance-controlled." << std::endl;
    } catch (const std::exception& error) {
        std::cerr << "Humanoid joint demo failed: " << error.what() << std::endl;
        return 1;
    }
    return 0;
}

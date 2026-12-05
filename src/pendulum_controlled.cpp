#include <iostream>
#include <memory>
#include <mujoco/mujoco.h>
#include "pid_controller.h"
#include <filesystem>
#include<fstream>
#include <iomanip>
#include <algorithm>

int main() {
    const char * filePath = "models/pendulum_controlled.xml";
    char loadingError[1000];
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    if(!model) {
         std::cout << "Failed to load file path : "<< filePath<< std::endl;
         std::cout << "MuJoCo Error: " << loadingError << std::endl;
         return -1;
    }
    std::filesystem::path path = filePath;
    std::cout << "Opened " << path.filename().string() << " Successfuly" << std::endl;

    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()), &mj_deleteData);
    if(!data) {
        std::cout << "Failed to allocate MuJoCo simulation data" << std::endl;
        return -1;
    }

    std::cout << "Number of actuators in the model: " << model->nu << std::endl;
    int actuatorID = mj_name2id(model.get(), mjOBJ_ACTUATOR, "pendulum_motor");
    if(actuatorID == -1) {
        std::cout << "Actuator name changed or is missing" << std::endl;
        return -1;
    }

    std::cout << "Pendulum Motor ID: " << actuatorID << std::endl;

    data->qpos[0] = 0.0;
    data->qvel[0] = 0;
    mj_forward(model.get(), data.get());
    constexpr int timesteps = 10000;
    double targetAngle = 0.5;
    double applied_torque = 0;
    double maximum_angle = 0.0;
    double tolarance = targetAngle * 0.02;
    double lastOutsideTime = 0;
    PIDController pid_controller(2.0,0.0,0.1,-2,2);
    std::ofstream file("pendulum_controlled_run1.csv");
    if(file.is_open()) {
        file << std::setprecision(12);
        file << "time,setpoint,angle,angular_velocity,applied_torque,error\n";
    }
    else {
        std::cout << "Error Opening File" << std::endl; 
        return -1;
    }
    file << data->time << "," << targetAngle << "," << data->qpos[0] << "," << data->qvel[0] << "," << applied_torque << "," << targetAngle - data->qpos[0] <<"\n";

    for(int i = 0; i < timesteps;i++) {
        double torque = pid_controller.calculate(targetAngle, data->qpos[0], model->opt.timestep);
        data->ctrl[actuatorID] = torque;
        mj_step(model.get(),data.get());
        if(data->qpos[0] > maximum_angle) {
            maximum_angle = data->qpos[0];
        }
        double absoluteError = std::abs(targetAngle - data->qpos[0]);
        if(absoluteError > tolarance) {
            lastOutsideTime = data->time;
        }
        file << data->time << "," << targetAngle << "," << data->qpos[0] << "," << data->qvel[0] << "," << torque << "," << targetAngle - data->qpos[0] << "\n";
    }
    double overshoot = std::max(0.0, maximum_angle - targetAngle);
    std::cout << "Run 1 Max Angle: " << maximum_angle << std:: endl;
    std::cout << "Run 1 Overshoot: " << overshoot << std::endl;
    std::cout << "Run 1 Final Tracking Error: "  << targetAngle - data->qpos[0] << std::endl;
    if(data->qpos[0] >= targetAngle - tolarance && data->qpos[0] <= targetAngle + tolarance) {
        double settlingTIme = lastOutsideTime;
        std::cout << "Run 1 Settling TIme: " << settlingTIme << std::endl;
    }
    else {
        std::cout << "Run 1 Controller Not Settled Within " << data->time << " Seconds" << std::endl;
    }

    //Reset values for run 2
    mj_resetData(model.get(), data.get());
    data->qpos[0] = 0.0;
    data->qvel[0] = 0;
    lastOutsideTime = 0;
    maximum_angle = 0;
    overshoot = 0;
    mj_forward(model.get(), data.get());
    PIDController pid_controller2(5.0,0.0,0.1,-2,2);
    std::ofstream file2("pendulum_controlled_run2.csv");
    if(file2.is_open()) {
        file2 << std::setprecision(12);
        file2 << "time,setpoint,angle,angular_velocity,applied_torque,error\n";
    }
    else {
        std::cout << "Error Opening File" << std::endl; 
        return -1;
    }
    file2 << data->time << "," << targetAngle << "," << data->qpos[0] << "," << data->qvel[0] << "," << applied_torque << "," << targetAngle - data->qpos[0] <<"\n";

    for(int i = 0; i < timesteps;i++) {
        double torque = pid_controller2.calculate(targetAngle, data->qpos[0], model->opt.timestep);
        data->ctrl[actuatorID] = torque;
        mj_step(model.get(),data.get());
        if(data->qpos[0] > maximum_angle) {
            maximum_angle = data->qpos[0];
        }
        double absoluteError = std::abs(targetAngle - data->qpos[0]);
        if(absoluteError > tolarance) {
            lastOutsideTime = data->time;
        }
        file2 << data->time << "," << targetAngle << "," << data->qpos[0] << "," << data->qvel[0] << "," << torque << "," << targetAngle - data->qpos[0] << "\n";
    }
    overshoot = std::max(0.0, maximum_angle - targetAngle);
    std::cout << "Run 2 Max Angle: " << maximum_angle << std:: endl;
    std::cout << "Run 2 Overshoot: " << overshoot << std::endl;
    std::cout << "Run 2 Final Tracking Error: "  << targetAngle - data->qpos[0] << std::endl;
    if(data->qpos[0] >= targetAngle - tolarance && data->qpos[0] <= targetAngle + tolarance) {
        double settlingTIme = lastOutsideTime;
        std::cout << "Run 2 Settling TIme: " << settlingTIme << std::endl;
    }
    else {
        std::cout << "Run 2 Controller Not Settled Within " << data->time << " Seconds" << std::endl;
    }

    //Reset values for run 3
    mj_resetData(model.get(), data.get());
    data->qpos[0] = 0.0;
    data->qvel[0] = 0;
    lastOutsideTime = 0;
    maximum_angle = 0;
    overshoot = 0;
    mj_forward(model.get(), data.get());
    PIDController pid_controller3(5.0,0.0,0.5,-2,2);
    std::ofstream file3("pendulum_controlled_run3.csv");
    if(file3.is_open()) {
        file3 << std::setprecision(12);
        file3 << "time,setpoint,angle,angular_velocity,applied_torque,error\n";
    }
    else {
        std::cout << "Error Opening File" << std::endl; 
        return -1;
    }
    file3 << data->time << "," << targetAngle << "," << data->qpos[0] << "," << data->qvel[0] << "," << applied_torque << "," << targetAngle - data->qpos[0] <<"\n";

    for(int i = 0; i < timesteps;i++) {
        double torque = pid_controller3.calculate(targetAngle, data->qpos[0], model->opt.timestep);
        data->ctrl[actuatorID] = torque;
        mj_step(model.get(),data.get());
        if(data->qpos[0] > maximum_angle) {
            maximum_angle = data->qpos[0];
        }
        double absoluteError = std::abs(targetAngle - data->qpos[0]);
        if(absoluteError > tolarance) {
            lastOutsideTime = data->time;
        }
        file3 << data->time << "," << targetAngle << "," << data->qpos[0] << "," << data->qvel[0] << "," << torque << "," << targetAngle - data->qpos[0] << "\n";
    }
    overshoot = std::max(0.0, maximum_angle - targetAngle);
    std::cout << "Run 3 Max Angle: " << maximum_angle << std:: endl;
    std::cout << "Run 3 Overshoot: " << overshoot << std::endl;
    std::cout << "Run 3 Final Tracking Error: "  << targetAngle - data->qpos[0] << std::endl;
    if(data->qpos[0] >= targetAngle - tolarance && data->qpos[0] <= targetAngle + tolarance) {
        double settlingTIme = lastOutsideTime;
        std::cout << "Run 3 Settling TIme: " << settlingTIme << std::endl;
    }
    else {
        std::cout << "Run 3 Controller Not Settled Within " << data->time << " Seconds" << std::endl;
    }
   

    //Reset values for run 4
    mj_resetData(model.get(), data.get());
    data->qpos[0] = 0.0;
    data->qvel[0] = 0;
    lastOutsideTime = 0;
    maximum_angle = 0;
    overshoot = 0;
    mj_forward(model.get(), data.get());
    PIDController pid_controller4(5.0,2.7,0.5,-2,2);
    std::ofstream file4("pendulum_controlled_run4.csv");
    if(file4.is_open()) {
        file4 << std::setprecision(12);
        file4 << "time,setpoint,angle,angular_velocity,applied_torque,error\n";
    }
    else {
        std::cout << "Error Opening File" << std::endl; 
        return -1;
    }
    file4 << data->time << "," << targetAngle << "," << data->qpos[0] << "," << data->qvel[0] << "," << applied_torque << "," << targetAngle - data->qpos[0] <<"\n";

    for(int i = 0; i < timesteps;i++) {
        double torque = pid_controller4.calculate(targetAngle, data->qpos[0], model->opt.timestep);
        data->ctrl[actuatorID] = torque;
        mj_step(model.get(),data.get());
         if(data->qpos[0] > maximum_angle) {
            maximum_angle = data->qpos[0];
        }
        double absoluteError = std::abs(targetAngle - data->qpos[0]);
        if(absoluteError > tolarance) {
            lastOutsideTime = data->time;
        }
        file4 << data->time << "," << targetAngle << "," << data->qpos[0] << "," << data->qvel[0] << "," << torque << "," << targetAngle - data->qpos[0] << "\n";
    }
    overshoot = std::max(0.0, maximum_angle - targetAngle);
    std::cout << "Run 4 Max Angle: " << maximum_angle << std:: endl;
    std::cout << "Run 4 Overshoot: " << overshoot << std::endl;
    std::cout << "Run 4 Final Tracking Error: "  << targetAngle - data->qpos[0] << std::endl;
    if(data->qpos[0] >= targetAngle - tolarance && data->qpos[0] <= targetAngle + tolarance) {
        double settlingTIme = lastOutsideTime;
        std::cout << "Run 4 Settling TIme: " << settlingTIme << std::endl;
    }
    else {
        std::cout << "Run 4 Controller Not Settled Within " << data->time << " Seconds" << std::endl;
    }  
}
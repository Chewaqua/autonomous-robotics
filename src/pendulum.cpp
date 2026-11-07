#include <iostream>
#include <memory>
#include <mujoco/mujoco.h>
#include <filesystem>
#include <cmath>
#include<fstream>

//"/home/spdev/dev/mujoco-3.16.0/model/balloons/balloons.xml";
int main() {
    const char * filePath = "models/pendulum.xml";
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

    constexpr int timesteps = 2500;
    data->qpos[0] = 0.5; // joint angle
    data->qvel[0] = 0; // angulur velocity
    double initial_joint_angle = data->qpos[0];
    double initial_angular_velocity = data->qvel[0];
    mj_forward(model.get(),data.get()); // ensures angle and velocity changes are properly applied.


    std::cout << "First Simulation Run" << std::endl;
    std::cout << "Initial Simulation Time: " << data->time << std::endl;
    std::cout << "Configured timestep before loop: " << model->opt.timestep << std::endl;
    std::cout << "Initial joint angle: " << data->qpos[0]<< std::endl;
    std::cout << "Initial joint velocity: " << data->qvel[0] << std::endl;

    std::ofstream file("pendulum_run1.csv");
    if(file.is_open()) {
        file << "time,angle,angular_velocity\n";
    }
    else {
        std::cout << "Error Opening File" << std::endl; 
        return -1;
    }
    
    file << data->time << "," << data->qpos[0] << "," << data->qvel[0] << "\n"; // Record the initial state before the simulation runs
    for (int i = 0; i < timesteps; i++){
        mj_step(model.get(),data.get());
        file << data->time << "," << data->qpos[0] << "," << data->qvel[0] << "\n";
    }

    std::cout << "Final Simulation Time Run 1: " << data->time << std::endl;
    std::cout << "Final joint angle Run 1:" << data->qpos[0]<< std::endl;
    std::cout << "Final joint velocity Run 1: " << data->qvel[0] << std::endl;
    std::cout <<"-------------------------------------------" << std::endl;

    mj_resetData(model.get(), data.get());
    data->qpos[0] = initial_joint_angle;
    data->qvel[0] = initial_angular_velocity;
    mj_forward(model.get(), data.get());

    std::cout << "Second Simulation Run" << std::endl;
    std::cout << "Initial Simulation Time: " << data->time << std::endl;
    std::cout << "Configured timestep before loop: " << model->opt.timestep << std::endl;
    std::cout << "Initial joint angle: " << data->qpos[0]<< std::endl;
    std::cout << "Initial joint velocity: " << data->qvel[0] << std::endl;

    std::ofstream file2("pendulum_run2.csv");
    if(file2.is_open()) {
        file2 << "time,angle,angular_velocity\n";
    }
    else {
        std::cout << "Error Opening File" << std::endl; 
        return -1;
    }
    file2 << data->time << "," << data->qpos[0] << data->qvel[0] << "\n";
    for (int i = 0; i < timesteps; i++){
        mj_step(model.get(),data.get());
        file2 << data->time << "," << data->qpos[0] << "," << data->qvel[0] << "\n";
    }
    std::cout << "Final Simulation Time Run 2: " << data->time << std::endl;
    std::cout << "Final joint angle Run 2:" << data->qpos[0]<< std::endl;
    std::cout << "Final joint velocity Run 2: " << data->qvel[0] << std::endl;

    double tolerance = 1e-9;
    double expectedTime = model->opt.timestep * timesteps;
    double finalTime = data->time;
    if(std::abs(expectedTime - finalTime) < tolerance) {
        std::cout << "Final time matches expected duration" << std::endl;
    }
    else {
        std::cout << "Final time does not match expected duration"; 
        return -1;
    }
    return 0;
}

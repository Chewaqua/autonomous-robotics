#include <iostream>
#include <memory>
#include <mujoco/mujoco.h>
#include <filesystem>
#include <cmath>

int main() {
    const char * filePath = "/home/spdev/dev/mujoco-3.16.0/model/balloons/balloons.xml";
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

    std::cout << "Initial Simulation Time: " << data->time << std::endl;
    std::cout << "Configured timestep before loop: " << model->opt.timestep << std::endl;
    for (int i = 0; i < 1000; i++){
        mj_step(model.get(),data.get());
    }
    std::cout << "Final Simulation Time: " << data->time << std::endl;

    double tolerance = 1e-9;
    double expectedTime = model->opt.timestep * 1000;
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

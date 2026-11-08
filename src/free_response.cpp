#include "robotics/model_loader.hpp"
#include "robotics/simulation.hpp"
#include <exception>
#include <iostream>
#include <stdexcept>

int main(int argc, char** argv) {
    try {
        auto model = loadModel("models/pendulum.xml");
        if (model->nu != 0) throw std::runtime_error("Baseline requires no actuators");
        DataOwner data(mj_makeData(model.get()));
        if (!data) throw std::runtime_error("Failed to allocate simulation data");
        resetSimulation(*model, *data);
        const auto first = simulate(*model, *data, 5.0);
        resetSimulation(*model, *data);
        const auto replay = simulate(*model, *data, 5.0);
        compareTraces(first, replay);
        const char* path = argc > 1 ? argv[1] : "output/section_c.csv";
        writeSimulationCsv(path, first);
        std::cout << "Initial angle: 0.3 rad; angular velocity: 0 rad/s\n"
                  << "Steps: " << first.size() - 1 << "; samples: " << first.size()
                  << "; final simulation time: " << first.back().time_s
                  << " s\nReset/replay matched; CSV: " << path << '\n';
    } catch (const std::exception& error) {
        std::cerr << "Free-response experiment failed: " << error.what() << '\n';
        return 1;
    }
}

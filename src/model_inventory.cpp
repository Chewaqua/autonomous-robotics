#include "robotics/model_inspection.hpp"
#include "robotics/model_loader.hpp"
#include <exception>
#include <iostream>
#include <stdexcept>

int main(int argc, char** argv) {
    try {
        auto model = loadModel(argc > 1 ? argv[1] : "models/pendulum.xml");
        DataOwner data(mj_makeData(model.get()));
        if (!data) throw std::runtime_error("Failed to create data");
        writeModelInventory(std::cout, *model, *data, "hinge");
    } catch (const std::exception& error) {
        std::cerr << "Model inventory failed: " << error.what() << '\n';
        return 1;
    }
}

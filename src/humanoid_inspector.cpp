#include <mujoco/mujoco.h>
#include <cmath>
#include <iostream>
#include <memory>

// Inspect a local humanoid MJCF without assuming joint or actuator names.
// Usage: ./build/humanoid_inspector /path/to/humanoid.xml
int main(int argc, char* argv[]) {
    if (argc != 2) {
        std::cerr << "Usage: " << argv[0] << " /path/to/humanoid.xml" << std::endl;
        return 1;
    }

    char loadingError[1000] = {};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML(argv[1], nullptr, loadingError, sizeof(loadingError)), &mj_deleteModel);
    if (!model) {
        std::cerr << "Failed to load humanoid model: " << loadingError << std::endl;
        return 1;
    }

    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), &mj_deleteData);
    if (!data) {
        std::cerr << "Failed to allocate MuJoCo simulation data" << std::endl;
        return 1;
    }
    mj_forward(model.get(), data.get());

    std::cout << "Model: " << argv[1] << std::endl;
    std::cout << "Bodies: " << model->nbody << " Joints: " << model->njnt
              << " Actuators: " << model->nu << " nq: " << model->nq
              << " nv: " << model->nv << std::endl;
    std::cout << "Timestep: " << model->opt.timestep << " s" << std::endl;

    std::cout << "Joints:" << std::endl;
    for (int i = 0; i < model->njnt; i++) {
        const char* jointName = mj_id2name(model.get(), mjOBJ_JOINT, i);
        std::cout << "  " << i << " " << (jointName ? jointName : "(unnamed)")
                  << " type=" << model->jnt_type[i]
                  << " qpos address=" << model->jnt_qposadr[i]
                  << " qvel address=" << model->jnt_dofadr[i];
        if (model->jnt_limited[i]) {
            std::cout << " range=[" << model->jnt_range[2 * i] << ", "
                      << model->jnt_range[2 * i + 1] << "]";
        }
        std::cout << std::endl;
    }

    std::cout << "Actuators:" << std::endl;
    for (int i = 0; i < model->nu; i++) {
        const char* actuatorName = mj_id2name(model.get(), mjOBJ_ACTUATOR, i);
        int transmissionType = model->actuator_trntype[i];
        int transmissionId = model->actuator_trnid[2 * i];
        std::cout << "  " << i << " " << (actuatorName ? actuatorName : "(unnamed)")
                  << " transmission type=" << transmissionType
                  << " transmission id=" << transmissionId
                  << " gear=" << model->actuator_gear[6 * i];
        if (transmissionType == mjTRN_JOINT && transmissionId >= 0 && transmissionId < model->njnt) {
            const char* jointName = mj_id2name(model.get(), mjOBJ_JOINT, transmissionId);
            std::cout << " joint=" << (jointName ? jointName : "(unnamed)");
        }
        if (model->actuator_ctrllimited[i]) {
            std::cout << " ctrlrange=[" << model->actuator_ctrlrange[2 * i] << ", "
                      << model->actuator_ctrlrange[2 * i + 1] << "]";
        }
        std::cout << std::endl;
    }

    for (int i = 0; i < model->nq; i++) {
        if (!std::isfinite(data->qpos[i])) {
            std::cerr << "Nonfinite initial qpos at index " << i << std::endl;
            return 1;
        }
    }
    for (int i = 0; i < model->nv; i++) {
        if (!std::isfinite(data->qvel[i])) {
            std::cerr << "Nonfinite initial qvel at index " << i << std::endl;
            return 1;
        }
    }
    std::cout << "Initial qpos/qvel are finite" << std::endl;
    return 0;
}

#pragma once
#include <mujoco/mujoco.h>
#include <vector>

namespace humanoid_native {
struct ComputedController {
    std::vector<double> qref;  // nq
    std::vector<double> uref;  // nu
    std::vector<double> gains; // nu x 2*nv, row-major
    double candidateScore = 0;
    double rootAccel = 0;
    double jointAccel = 0;
    double riccatiResidual = 0;
    int riccatiIterations = 0;
};
ComputedController compute(const mjModel* model);
}

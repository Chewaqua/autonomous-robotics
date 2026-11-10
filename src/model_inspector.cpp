#include "mujoco/mjtype.h"
#include <iostream>
#include <mujoco/mujoco.h>
#include <memory>

int main() {
    const char * filePath = "models/pendulum.xml";
    char loadingError[1000];
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    if(!model) {
         std::cout << "Failed to load file path : "<< filePath<< std::endl;
         std::cout << "MuJoCo Error: " << loadingError << std::endl;
         return -1;
    }

    std::cout << "Mujoco Model Inspector" << std::endl;
    std::cout << "----------------------" << std::endl;
    std::cout << "Bodies: " << model->nbody << std::endl;
    std::cout << "Joints: " << model->njnt << std::endl;
    std::cout << "Geometries: " << model->ngeom << std::endl;
    std::cout << "Position Coordinates: " << model->nq << std::endl;
    std::cout << "Velocity Coordinates: " << model->nv << std::endl;

    std::cout << std::endl;

    std::cout << "Rotating Body Mass: " << model->body_mass[1]<< std::endl;
    std::cout << "Center of Mass: " << model->body_ipos[3] << " " <<  model->body_ipos[4] << " " <<  model->body_ipos[5] << std::endl;
    std::cout << "Principal Inertia: " << model->body_inertia[3] << " " << model->body_inertia[4] <<  " " <<  model->body_inertia[5] << std::endl;

    std::cout << std::endl;

    if(model->jnt_type[0] == mjJNT_HINGE) {
         std::cout << "Joint Type: Hinge " << std::endl;
    }
    else {
        std::cout << "Invalid Hinge Type " << std::endl;
    }
    std::cout << "Joint Axis: " << model->jnt_axis[0] << " " <<  model->jnt_axis[1]<< " " << model->jnt_axis[2] << std::endl;
    std::cout << "Joint Limits: " << model->jnt_limited[0]<< std::endl;
    std::cout << "Joint Damping: " << model->dof_damping[model->jnt_dofadr[0]]<< std::endl;

    std::cout << std::endl;
    std::cout << "Gravity: " <<  model->opt.gravity[0] << " " << model->opt.gravity[1] << " " << model->opt.gravity[2]<< std::endl;
    std::cout << "Timestep: " << model->opt.timestep<< std::endl;

}
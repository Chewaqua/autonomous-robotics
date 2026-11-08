#ifndef ROBOTICS_MODEL_LOADER_HPP
#define ROBOTICS_MODEL_LOADER_HPP

#include<memory>
#include<mujoco/mujoco.h>

struct ModelDeleter{
    void operator()(mjModel* model)const{
        mj_deleteModel(model);
    }
};
using ModelOwner = std::unique_ptr<mjModel, ModelDeleter>;

struct DataDeleter{
    void operator()(mjData* data)const{
        mj_deleteData(data);
    }
};
using DataOwner = std::unique_ptr<mjData, DataDeleter>;

ModelOwner loadModel(const char* path);
#endif

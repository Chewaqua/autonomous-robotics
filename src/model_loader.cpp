#include<robotics/model_loader.hpp>
#include<stdexcept>

ModelOwner loadModel(const char* path){
    char error[1024] = {};
    ModelOwner model(
        mj_loadXML(path,nullptr,error,sizeof(error))
    );
    if(!model){
        throw std::runtime_error("Failed to load model");
    }
    return model;
}
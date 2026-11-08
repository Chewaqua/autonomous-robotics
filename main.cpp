#include<iostream>
#include <exception>
#include<mujoco/mujoco.h>
#include<memory>
#include"robotics/model_loader.hpp"
#include<stdexcept> 

using namespace std;
void startRobot(){
        cout<<"Initializing startup sequence..."<<endl;
    }

int main(){
    startRobot();
    try {
        auto model = loadModel("models/pendulum.xml");
        DataOwner data(
            mj_makeData(model.get())
        ); 
        if(!data){
            throw std::runtime_error("Failed to create data");

        }
        cout <<  "Initial simulation time: " << data->time << '\n';
        for (int step = 0; step < 1000; ++step) {
            mj_step(model.get(), data.get());
        }
        cout << "Final simulation time: " << data->time << '\n';
        cout << "Model loaded successfully!\n";
    } catch (const std::exception& error) {
        cerr << "Simulation setup failed: " << error.what() << '\n';
        return 1;
    }
    return 0;
}

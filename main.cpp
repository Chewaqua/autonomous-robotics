#include<iostream>
#include <exception>
#include<mujoco/mujoco.h>
#include<memory>
#include"robotics/model_loader.hpp"

using namespace std;
void startRobot(){
        cout<<"Initializing startup sequence..."<<endl;
    }

int main(){
    startRobot();
    try {
        auto model = loadModel("models/pendulum.xml");
        cout << "Model loaded successfully!\n";
    } catch (const std::exception& error) {
        cerr << "Failed to load model: " << error.what() << '\n';
        return 1;
    }
    return 0;
}

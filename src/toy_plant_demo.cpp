#include "pid_controller.h"
#include <cstdlib>
#include <iostream>
#include <cmath>
#include <stdexcept>
#include <fstream>
#include <iomanip>
#include <algorithm>
int main() {
    double plant_state = 0;
    double desired_setpoint = 0.5;
    double time_constant_tau = 0.5;
    double time_step_dt = 0.01;
    double simulation_duration = 30;
    int simulation_run =  simulation_duration/time_step_dt;
    double maximum = 0;
    double overshoot = 0;
    double tolerance = 0.02 * desired_setpoint;
    int lastOutsideTimestep = 0;
    //PID Controller Simulation
    std::ofstream file("toy_pid.csv");
    if(file.is_open()) {
        file << std::setprecision(12);
        file << "time,setpoint,plant_state,error,control_output\n";
    }
    else {
        std::cout << "Failed to open file" << std::endl;
        return -1;
    }

    PIDController pid_controller(2.0,1.0,0.1,-2,2);
    file << 0 << "," << desired_setpoint << "," << plant_state << "," << desired_setpoint- plant_state << "," << 0<< "\n";
    for(int i = 0; i < simulation_run; i++) {
        double controllerOutput = pid_controller.calculate(desired_setpoint, plant_state, time_step_dt);
        plant_state = plant_state + (controllerOutput - plant_state)/time_constant_tau * time_step_dt;
        if(!std::isfinite(plant_state)) {
            throw std::invalid_argument("plant_state is not finite");
        }
        if(plant_state > maximum) {
            maximum = plant_state;
        }
        double absoluteError = std::abs(desired_setpoint - plant_state);
        if(absoluteError > tolerance) {
            lastOutsideTimestep = i+1;
        }
        file << time_step_dt*(i+1) << "," << desired_setpoint << "," << plant_state << "," << desired_setpoint - plant_state << "," << controllerOutput << "\n";
    }
    overshoot = std::max(0.0, maximum - desired_setpoint);
    std::cout << "Maximum Plant State for PID Controller:" << maximum << std::endl;
    std::cout << "Overshoot for PID Controller:" << overshoot << std::endl;
    if(plant_state >= desired_setpoint - tolerance && plant_state <= desired_setpoint+tolerance) {
        double settlingTime = (lastOutsideTimestep+1) * time_step_dt;
        std::cout << "Settling Time for PID Controller : " << settlingTime << std::endl;
    }
    else {
        std::cout << "PID Controller Not Settled Within " << simulation_duration << " Seconds" << std::endl;
    }
  
    //PI Controller Simulation
    std::ofstream file2("toy_pi.csv");
    if(file2.is_open()) {
        file2 << std::setprecision(12);
        file2 << "time,setpoint,plant_state,error,control_output\n";
    }
    else {
        std::cout << "Failed to open file" << std::endl;
        return -1;
    }
    //Reset Values for PI Controller
    maximum = 0;
    overshoot = 0;
    plant_state = 0;
    lastOutsideTimestep = 0;
    PIDController pid_controller2(2.0,1.0,0.0,-2,2);
    file2 << 0 << "," << desired_setpoint << "," << plant_state << "," << desired_setpoint- plant_state << "," << 0<< "\n";
    for(int i = 0; i < simulation_run; i++) {
        double controllerOutput = pid_controller2.calculate(desired_setpoint, plant_state, time_step_dt);
        plant_state = plant_state + (controllerOutput - plant_state)/time_constant_tau * time_step_dt;
        if(!std::isfinite(plant_state)) {
            throw std::invalid_argument("plant_state is not finite");
        }
        if(plant_state > maximum) {
            maximum = plant_state;
        }
        double absoluteError = std::abs(desired_setpoint - plant_state);
        if(absoluteError > tolerance) {
            lastOutsideTimestep = i+1;
        }
        file2 << time_step_dt*(i+1) << "," << desired_setpoint << "," << plant_state << "," << desired_setpoint - plant_state << "," << controllerOutput << "\n";
    }
    overshoot = std::max(0.0, maximum - desired_setpoint);
    std::cout << "Maximum Plant State for PI Controller:" << maximum << std::endl;
    std::cout << "Overshoot for PI Controller:" << overshoot << std::endl;
    if(plant_state >= desired_setpoint - tolerance && plant_state <= desired_setpoint+tolerance) {
        double settlingTime = (lastOutsideTimestep+1) * time_step_dt;
        std::cout << "Settling Time for PI Controller : " << settlingTime << std::endl;
    }
    else {
        std::cout << "PI Controller Not Settled Within " << simulation_duration << " Seconds" << std::endl;
    }

    //P Controller Simulation
    std::ofstream file3("toy_p.csv");
    if(file3.is_open()) {
        file3 << std::setprecision(12);
        file3 << "time,setpoint,plant_state,error,control_output\n";
    }
    else {
        std::cout << "Failed to open file" << std::endl;
        return -1;
    }
    //Reset Values for P Controller
    maximum = 0;
    overshoot = 0;
    plant_state = 0;
    lastOutsideTimestep = 0;
    PIDController pid_controller3(2.0,0.0,0.0,-2,2);
    file3 << 0 << "," << desired_setpoint << "," << plant_state << "," << desired_setpoint- plant_state << "," << 0<< "\n";
      for(int i = 0; i < simulation_run; i++) {
        double controllerOutput = pid_controller3.calculate(desired_setpoint, plant_state, time_step_dt);
        plant_state = plant_state + (controllerOutput - plant_state)/time_constant_tau * time_step_dt;
        if(!std::isfinite(plant_state)) {
            throw std::invalid_argument("plant_state is not finite");
        }
        if(plant_state > maximum) {
            maximum = plant_state;
        }
        double absoluteError = std::abs(desired_setpoint - plant_state);
        if(absoluteError > tolerance) {
            lastOutsideTimestep = i+1;
        }
        file3 << time_step_dt*(i+1) << "," << desired_setpoint << "," << plant_state << "," << desired_setpoint - plant_state << "," << controllerOutput << "\n";
    }
    overshoot = std::max(0.0, maximum - desired_setpoint);
    std::cout << "Maximum Plant State for P Controller:" << maximum << std::endl;
    std::cout << "Overshoot for P Controller:" << overshoot << std::endl;
    if(plant_state >= desired_setpoint - tolerance && plant_state <= desired_setpoint+tolerance) {
        double settlingTime = (lastOutsideTimestep+1) * time_step_dt;
        std::cout << "Settling Time for P Controller : " << settlingTime << std::endl;
    }
    else {
        std::cout << "P Controller Not Settled Within " << simulation_duration << " Seconds" << std::endl;
    }
}
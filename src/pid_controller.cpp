#include "pid_controller.h"
#include <limits>
#include <algorithm>
#include <cmath>
#include <stdexcept>
PIDController::PIDController(double Kp, double Ki, double Kd): Kp{Kp}, Ki{Ki}, Kd{Kd}, accumulatedError(0),previousMeasuredAngle{0} ,hasPreviousValue(false), minTorque(std::numeric_limits<double>::lowest()), maxTorque(std::numeric_limits<double>::max()) {
    if(!std::isfinite(Kp) || Kp < 0) {
        throw std::invalid_argument("Kp cannot be infinite or negative");
    }
    if(!std::isfinite(Ki) || Ki < 0) {
        throw std::invalid_argument("Ki cannot be infinite or negative");
    }
    if(!std::isfinite(Kd) || Kd < 0) {
        throw std::invalid_argument("Kd cannot be infinite or negative");
    }
    if(!std::isfinite(minTorque)) {
        throw std::invalid_argument("minTorque cannot be infinite");
    }
    if(!std::isfinite(maxTorque)) {
        throw std::invalid_argument("maxTorque cannot be infinite");
    }
    if(minTorque >= maxTorque) {
        throw std::invalid_argument("minTorque must be less than maxTorque");
    }

}
PIDController::PIDController(double Kp, double Ki, double Kd, double minTorque, double maxTorque): Kp{Kp}, Ki{Ki}, Kd{Kd}, accumulatedError(0),previousMeasuredAngle(0), hasPreviousValue(false), minTorque(minTorque),maxTorque(maxTorque){
     if(!std::isfinite(Kp) || Kp < 0) {
        throw std::invalid_argument("Kp cannot be infinite or negative");
    }
    if(!std::isfinite(Ki) || Ki < 0) {
        throw std::invalid_argument("Ki cannot be infinite or negative");
    }
    if(!std::isfinite(Kd) || Kd < 0) {
        throw std::invalid_argument("Kd cannot be infinite or negative");
    }
    if(!std::isfinite(minTorque)) {
        throw std::invalid_argument("minTorque cannot be infinite");
    }
    if(!std::isfinite(maxTorque)) {
        throw std::invalid_argument("maxTorque cannot be infinite");
    }
    if(minTorque >= maxTorque) {
        throw std::invalid_argument("minTorque must be less than maxTorque");
    }

}
double PIDController::calculate(double desiredAngle, double measuredAngle, double dt) {
    if(!std::isfinite(dt) || dt<=0) {
        throw std::invalid_argument("dt must be finite and greater than 0");
    }
    if(!std::isfinite(desiredAngle)) {
        throw std::invalid_argument("desiredAngle is either infinite or NaN");
    }
    if(!std::isfinite(measuredAngle)) {
        throw std::invalid_argument("measuredAngle is either infinite or NaN");
    }

    double error = desiredAngle - measuredAngle;

    if(!std::isfinite(error)) {
        throw std::invalid_argument("Error is not finite");
    }

    double change = 0.0;

    if(hasPreviousValue) {
          change = measuredAngle - previousMeasuredAngle;
    }
    if(!std::isfinite(change/dt)) {
        throw std::invalid_argument("Derivative is not finite");
    }
  
    double candidateAccumulatedError = accumulatedError + (error * dt);

    if(!std::isfinite(candidateAccumulatedError)) {
        throw std::invalid_argument("Candidate Integral is not finite");
    }

    double candidateTorque = (Kp * error) + (Ki * candidateAccumulatedError) - Kd*(change/dt);

    if(!std::isfinite(candidateTorque)) {
        throw std::invalid_argument("Candidate Torque is not finite");
    }

    bool canUpdate = true;
   
    if(candidateTorque > maxTorque) {
        if(error > 0) {
            canUpdate = false;
        }
    }
    if(candidateTorque < minTorque) {
        if(error < 0) {
            canUpdate = false;
        }
    }

    double acceptedIntegral = accumulatedError;

    if(canUpdate) {
         acceptedIntegral = candidateAccumulatedError;
    }

  
    double torque = (Kp * error) + (Ki * acceptedIntegral)-Kd*(change/dt);
    if(!std::isfinite(torque)) {
        throw std::invalid_argument("Torque before clamping is not finite");
    }
    double limitedTorque = std::clamp(torque, minTorque, maxTorque);
    if(!std::isfinite(limitedTorque)) {
        throw std::invalid_argument("Final Torque is not finite");
    }
  
    previousMeasuredAngle = measuredAngle;
    hasPreviousValue = true;
    accumulatedError = acceptedIntegral;
    return limitedTorque;
}

void PIDController::reset() {
    accumulatedError = 0;
    previousMeasuredAngle = 0;
    hasPreviousValue = false;
}
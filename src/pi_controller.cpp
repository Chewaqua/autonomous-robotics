#include <pi_controller.h>
#include <algorithm>
#include <limits>
PIController::PIController(double Kp,double Ki): Kp{Kp} , Ki{Ki},accumulatedError(0), minTorque(std::numeric_limits<double>::lowest()), maxTorque(std::numeric_limits<double>::max()) {}
PIController::PIController(double Kp, double Ki, double minTorque, double maxTorque): Kp{Kp},Ki{Ki}, accumulatedError(0), minTorque(minTorque), maxTorque(maxTorque){}

double PIController::calculate(double desiredAngle, double measuredAngle, double dt) {
  double error = desiredAngle - measuredAngle;

  double candidateAccumulatedError = accumulatedError + (error*dt);
  double candidateTorque = (Kp*error)+(Ki * candidateAccumulatedError);
  bool canUpdate = true;

  if((candidateTorque> maxTorque)) {
    if(error > 0) {
      canUpdate = false;
    }
  }
  if(candidateTorque < minTorque) {
    if(error < 0) {
      canUpdate = false;
    }
  }
  
  if(canUpdate) {
    accumulatedError += (error*dt);
  }
  
  double finalTorque = (Kp*error)+(Ki * accumulatedError);
  double limitedTorque = std::clamp(finalTorque , minTorque, maxTorque);
  return limitedTorque;
}
void PIController::reset() {
   accumulatedError = 0;
}


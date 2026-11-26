#include "p_controller.h"

PController::PController(double Kp): Kp{Kp} {}
double PController::calculate(double desiredAngle, double measuredAngle) const {
  double error = desiredAngle - measuredAngle;
  return Kp * error;
}


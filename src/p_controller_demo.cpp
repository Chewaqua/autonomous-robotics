#include "p_controller.h"
#include <iostream>
int main() {
  PController pcontroller0(3.0);
  PController pcontroller1(5.0);
  PController pcontroller2(2.0);
  std::cout << pcontroller0.calculate(0.5, 0.2) << " N*m" << std::endl;
  std::cout << pcontroller1.calculate(0, -0.4) << " N*m" << std::endl;
  std::cout << pcontroller2.calculate(0.3, 0.8) << " N*m" << std::endl;
}
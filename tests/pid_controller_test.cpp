#include "pid_controller.h"
#include <gtest/gtest.h>
#include <stdexcept>
#include <limits>
TEST(PIDControllerTest,FirstUpdate) {
    PIDController pidController(2,5,0.4);
    EXPECT_NEAR(pidController.calculate(0.5, 0.3, 0.1),0.5,1e-9);
}

TEST(PIDControllerTest,SecondUpdate) {
    PIDController pidController(2,5,0.4);
    pidController.calculate(0.5, 0.3, 0.1);
    EXPECT_NEAR(pidController.calculate(0.5, 0.4, 0.1), -0.05, 1e-9);
}

TEST(PIDControllerTest,ThirdUpdate) {
    PIDController pidController(2,5,0.4);
    pidController.calculate(0.5, 0.3, 0.1);
    pidController.calculate(0.5, 0.4, 0.1);
    EXPECT_NEAR(pidController.calculate(0.5, 0.45, 0.1), 0.075, 1e-9);
}

TEST(PIDControllerTest,ResetRun) {
    PIDController pidController(2,5,0.4);
    pidController.calculate(0.5, 0.3, 0.1);
    pidController.calculate(0.5, 0.4, 0.1);
    pidController.calculate(0.5, 0.45, 0.1);
    pidController.reset();
    EXPECT_NEAR(pidController.calculate(0.5, 0.3, 0.1),0.5,1e-9);
}

TEST(PIDControllerTest,PositiveSaturation) {
    PIDController pidController(2,5,0.0,-2,2);
    EXPECT_NEAR(pidController.calculate(2.0, 1.0, 0.1),2.0,1e-9);
}

TEST(PIDControllerTest,NegativeSaturation) {
    PIDController pidController(2,5,0.0,-2,2);
    EXPECT_NEAR(pidController.calculate(1.0, 2.0, 0.1),-2.0,1e-9);
}

TEST(PIDControllerTest,WithinLimits) {
   PIDController pidController(2,5,0.0,-2,2);
   EXPECT_NEAR(pidController.calculate(0.4, 0.2, 0.1),0.5,1e-9);
}

TEST(PIDControllerTest,DerivativePreventsSaturation) {
   PIDController pidController(2,0,0.4,-2,2);
   pidController.calculate(1.5, 0.0, 0.1);
   EXPECT_NEAR(pidController.calculate(1.5, 0.5, 0.1),0.0,1e-9);
}

TEST(PIDControllerTest,PositiveAntiWindup) {
    PIDController pidController(2,5,0,-2,2);
    for(int i =0; i<10;i++) {
        pidController.calculate(2.0,1.0,0.1);
    }
    EXPECT_NEAR(pidController.calculate(1.0,1.0,0.1), 0.0, 1e-9);
}

TEST(PIDControllerTest,NegativeAntiWindup) {
    PIDController pidController(2,5,0,-2,2);
    for(int i =0; i<10;i++) {
        pidController.calculate(1.0,2.0,0.1);
    }
    EXPECT_NEAR(pidController.calculate(2.0,2.0,0.1), 0.0, 1e-9);
}

TEST(PIDControllerTest,RecoveryAfterSaturation) {
    PIDController pidController(2,5,0,-2,2);
    for(int i =0; i<10;i++) {
        pidController.calculate(2.0,1.0,0.1);
    }
    EXPECT_NEAR(pidController.calculate(0.8,1.0,0.1), -0.5, 1e-9);
}

TEST(PIDControllerTest, DerivativeAllowsIntegration) {
    PIDController pidController(2,5,0.4,-2,2);
    pidController.calculate(0.0, 0.0,  0.1);
    pidController.calculate(1.5, 0.5,  0.1);
    EXPECT_NEAR(pidController.calculate(0.5,0.5,0.1), 0.5, 1e-9);
}

TEST(PIDControllerTest, NegativeProportionalGain) {
    EXPECT_THROW(PIDController pidController(-2,5,0.4), std::invalid_argument);
}

TEST(PIDControllerTest, NegativeIntegralGain) {
    EXPECT_THROW(PIDController pidController(2,-5,0.4), std::invalid_argument);
}

TEST(PIDControllerTest, NegativeDerivativeGain) {
    EXPECT_THROW(PIDController pidController(2,5,-0.4), std::invalid_argument);
}

TEST(PIDControllerTest, ReversedTorqueLimits) {
    EXPECT_THROW(PIDController pidController(2,5,0.4,2,-2), std::invalid_argument);
}

TEST(PIDControllerTest, EqualTorqueLimits) {
    EXPECT_THROW(PIDController pidController(2,5,0.4,2,2), std::invalid_argument);
}

TEST(PIDControllerTest, InfiniteProportionalGain) {
    double inf = std::numeric_limits<double>::infinity();
    EXPECT_THROW(PIDController pidController(inf,5,0.4), std::invalid_argument);
}

TEST(PIDControllerTest, InfiniteIntegralGain) {
    double inf = std::numeric_limits<double>::infinity();
    EXPECT_THROW(PIDController pidController(2,inf,0.4), std::invalid_argument);
}

TEST(PIDControllerTest, InfiniteDerivativeGain) {
    double inf = std::numeric_limits<double>::infinity();
    EXPECT_THROW(PIDController pidController(2,5,inf), std::invalid_argument);
}

TEST(PIDControllerTest, InfiniteMinimumTorque) {
    double inf = std::numeric_limits<double>::infinity();
    EXPECT_THROW(PIDController pidController(2,5,0.4,inf,2), std::invalid_argument);
}

TEST(PIDControllerTest, InfiniteMaximumTorque) {
    double inf = std::numeric_limits<double>::infinity();
    EXPECT_THROW(PIDController pidController(2,5,0.4,-2,inf), std::invalid_argument);
}


TEST(PIDControllerTest, NaNProportionalGain) {
    double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(PIDController pidController(nan,5,0.4), std::invalid_argument);
}

TEST(PIDControllerTest, NaNIntegralGain) {
    double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(PIDController pidController(2,nan,0.4), std::invalid_argument);
}

TEST(PIDControllerTest, NaNDerivativeGain) {
    double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(PIDController pidController(2,5,nan), std::invalid_argument);
}

TEST(PIDControllerTest, NaNMinimumTorque) {
    double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(PIDController pidController(2,5,0.4,nan,2), std::invalid_argument);
}

TEST(PIDControllerTest, NaNMaximumTorque) {
    double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(PIDController pidController(2,5,0.4,-2,nan), std::invalid_argument);
}

TEST(PIDControllerTest, ZeroTimestep) {
    PIDController pidController(2,5,0.4,-2,2);
    EXPECT_THROW(pidController.calculate(1.0, 0.5, 0), std::invalid_argument);
}

TEST(PIDControllerTest, NegativeTimestep) {
    PIDController pidController(2,5,0.4,-2,2);
    EXPECT_THROW(pidController.calculate(1.0, 0.5, -2), std::invalid_argument);
}

TEST(PIDControllerTest, InfiniteTimestep) {
    double inf = std::numeric_limits<double>::infinity();
    PIDController pidController(2,5,0.4,-2,2);
    EXPECT_THROW(pidController.calculate(1.0, 0.5, inf), std::invalid_argument);
}

TEST(PIDControllerTest, NaNTimestep) {
     double nan = std::numeric_limits<double>::quiet_NaN();
    PIDController pidController(2,5,0.4,-2,2);
    EXPECT_THROW(pidController.calculate(1.0, 0.5, nan), std::invalid_argument);
}

TEST(PIDControllerTest, NaNDesiredAngle) {
     double nan = std::numeric_limits<double>::quiet_NaN();
    PIDController pidController(2,5,0.4,-2,2);
    EXPECT_THROW(pidController.calculate(nan, 0.5, 0.1), std::invalid_argument);
}

TEST(PIDControllerTest, InfiniteDesiredAngle) {
     double inf = std::numeric_limits<double>::infinity();
    PIDController pidController(2,5,0.4,-2,2);
    EXPECT_THROW(pidController.calculate(inf, 0.5, 0.1), std::invalid_argument);
}


TEST(PIDControllerTest, NaNMeasuredAngle) {
     double nan = std::numeric_limits<double>::quiet_NaN();
    PIDController pidController(2,5,0.4,-2,2);
    EXPECT_THROW(pidController.calculate(1.0, nan, 0.1), std::invalid_argument);
}

TEST(PIDControllerTest, InfiniteMeasuredAngle) {
     double inf = std::numeric_limits<double>::infinity();
    PIDController pidController(2,5,0.4,-2,2);
    EXPECT_THROW(pidController.calculate(1.0, inf, 0.1), std::invalid_argument);
}

TEST(PIDControllerTest,InvalidInputPreservesState) {
    double nan = std::numeric_limits<double>::quiet_NaN();
    PIDController pidController(2.0,5.0,0.4);
    pidController.calculate(0.5, 0.3, 0.1);
    EXPECT_THROW(pidController.calculate(1.0, nan, 0.1), std::invalid_argument);
    EXPECT_NEAR(pidController.calculate(0.5,0.4, 0.1), -0.05, 1e-9);
}

TEST(PIDControllerTest,ErrorOverflowThrows) {
    PIDController pidController(2,5,0.4);
    double large = std::numeric_limits<double>::max();
    EXPECT_THROW(pidController.calculate(large, -large, 0.1), std::invalid_argument);
}

TEST(PIDControllerTest,DerivativeOverflowThrows) {
    PIDController pidController(0.0,0.0,0.4);
    pidController.calculate(0.0, 0.0, 0.1);
    EXPECT_THROW(pidController.calculate(0.0, 1.0, 1e-320), std::invalid_argument);
    EXPECT_NEAR(pidController.calculate(0.0,0.1,0.1),-0.4,1e-9);
}

TEST(PIDControllerTest,OverflowPreservesState) {
    PIDController pidController(2,5,0.4);
    pidController.calculate(0.5,0.3,0.1);
    double large = std::numeric_limits<double>::max();
    EXPECT_THROW(pidController.calculate(large, -large, 0.1), std::invalid_argument);
    EXPECT_NEAR(pidController.calculate(0.5,0.4,0.1),-0.05,1e-9);
}
    
    

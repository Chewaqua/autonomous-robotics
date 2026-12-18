#include <gtest/gtest.h>
#include "humanoid_lqr_port_core.h"
#include <vector>
using namespace humanoid_lqr_port;
TEST(HumanoidLqrPort, Timeline) {
    EXPECT_DOUBLE_EQ(armOffset(0.,.35),0.);
    EXPECT_NEAR(armOffset(1.5,.35),.175,1e-12);
    EXPECT_DOUBLE_EQ(armOffset(2.5,.35),.35);
    EXPECT_NEAR(armOffset(3.5,.35),.175,1e-12);
    EXPECT_DOUBLE_EQ(armOffset(4.5,.35),0.);
}
TEST(HumanoidLqrPort, LqrMatrixMultiplication) {
    const std::vector<double> uref{0.1,0.2}, k{1,2,3,4,5,6}, state{.1,.2,.3}, lower{-1,-1}, upper{1,1};
    const auto result=control(uref,k,state,lower,upper);
    EXPECT_NEAR(result[0],-1.3,1e-12);
    EXPECT_NEAR(result[1],-3.0,1e-12); // clipping is performed after shoulder assist
}
TEST(HumanoidLqrPort, ShoulderBoundAndSign) {
    EXPECT_NEAR(shoulderAssist(.35,0,0,25,3,20,.6),.4375,1e-12);
    EXPECT_DOUBLE_EQ(shoulderAssist(1,0,0,25,3,20,.6),.6);
    EXPECT_LT(shoulderAssist(0,.1,0,25,3,20,.6),0);
}
TEST(HumanoidLqrPort, RejectsBadShapes) {
    EXPECT_THROW(control({0},{1,2},{1},{-1},{1}),std::invalid_argument);
    EXPECT_THROW(shoulderAssist(0,0,0,25,3,0,.6),std::invalid_argument);
}

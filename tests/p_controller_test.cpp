#include "p_controller.h"
#include <gtest/gtest.h>
TEST(PControllerTest,PositiveError) {
   PController pController(3.0);   
   EXPECT_DOUBLE_EQ(pController.calculate(0.5,0.2), 0.9);
}
TEST(PControllerTest,NegativeMeasuredAngle){
    PController pController(5.0);
    EXPECT_DOUBLE_EQ(pController.calculate(0.0,-0.4),2.0);
}
TEST(PControllerTest,NegativeError) {
    PController pController(2.0);
    EXPECT_DOUBLE_EQ(pController.calculate(0.3,0.8),-1.0);
}
TEST(PControllerTest,ZeroError) {
    PController pController(4.0);
    EXPECT_DOUBLE_EQ(pController.calculate(0.5,0.5), 0.0);
}
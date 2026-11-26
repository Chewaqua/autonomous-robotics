#include "pi_controller.h"
#include <gtest/gtest.h>

TEST(PIControllerTest, FirstUpdate) {
    PIController piController(2,5);
    EXPECT_NEAR(piController.calculate(0.5, 0.3 ,0.1), 0.5, 1e-9);
}

TEST(PIControllerTest, SecondUpdate) {
    PIController piController(2,5);
    piController.calculate(0.5, 0.3, 0.1);
    EXPECT_NEAR(piController.calculate(0.5, 0.3 ,0.1), 0.6, 1e-9);
}

TEST(PIControllerTest, ThirdUpdate) {
    PIController piController(2,5);
    piController.calculate(0.5, 0.3, 0.1);
    piController.calculate(0.5, 0.3, 0.1);
    EXPECT_NEAR(piController.calculate(0.5, 0.3 ,0.1), 0.7, 1e-9);
}

TEST(PIControllerTest, ResetRun) {
    PIController piController(2,5);
    piController.calculate(0.5, 0.3, 0.1);
    piController.calculate(0.5, 0.3, 0.1);
    piController.calculate(0.5, 0.3, 0.1);
    piController.reset();
    EXPECT_NEAR(piController.calculate(0.5, 0.3 ,0.1), 0.5, 1e-9);
}

TEST(PIControllerTest, PositiveSaturation) {
    PIController piController(2,5,-2,2);
    EXPECT_NEAR(piController.calculate(2.0, 1.0, 0.1), 2.0, 1e-9);
}

TEST(PIControllerTest, NegativeSaturation) {
    PIController piController(2,5,-2,2);
    EXPECT_NEAR(piController.calculate(1.0, 2.0, 0.1), -2.0, 1e-9);
}

TEST(PIControllerTest, WithinLimits) {
    PIController piController(2,5,-2,2);
    EXPECT_NEAR(piController.calculate(0.4, 0.2, 0.1), 0.5, 1e-9);
}

TEST(PIControllerTest, PositiveAntiWindup){
    PIController piController(2,5,-2,2);
    for(int i =0; i<10;i++) {
         piController.calculate(2.0,1.0,0.1);
    }
    EXPECT_NEAR(piController.calculate(1.0,1.0,0.1),0.0, 1e-9);
}

TEST(PIControllerTest, NegativeAntiWindup){
    PIController piController(2,5,-2,2);
    for(int i = 0; i<10; i++) {
        piController.calculate(1.0,2.0,0.1);
    }
    EXPECT_NEAR(piController.calculate(2.0,2.0,0.1),0.0, 1e-9);
}

TEST(PIControllerTest, RecoveryAfterSaturation){
   PIController piController(2,5,-2,2);
   for(int i = 0; i<10; i++) {
     piController.calculate(2.0,1.0,0.1);
   }
   EXPECT_NEAR(piController.calculate(0.8, 1.0, 0.1), -0.5, 1e-9);
}

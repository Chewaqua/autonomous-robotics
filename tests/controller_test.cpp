#include <iostream>
#include <sstream>
#include <gtest/gtest.h>
#include "../src/controller.h"

TEST(CapturedOutputTest,RobotOutput){
    std::stringstream buffer;
    std::streambuf* originalBuffer = std::cout.rdbuf(buffer.rdbuf());
    moveRobot();
    std::cout.rdbuf(originalBuffer);
    std::string output = buffer.str();
    EXPECT_EQ(output, "Robot is Moving Now\n");
}
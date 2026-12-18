#include "trajectory.h"
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include <stdexcept>

TEST(TrajectoryTest, StepBeforeSwitch) {
    EXPECT_DOUBLE_EQ(TrajectoryGenerator::step(0.0, 0.5, 1.0, 0.99), 0.0);
}

TEST(TrajectoryTest, StepAtSwitch) {
    EXPECT_DOUBLE_EQ(TrajectoryGenerator::step(0.0, 0.5, 1.0, 1.0), 0.5);
}

TEST(TrajectoryTest, StepAfterSwitch) {
    EXPECT_DOUBLE_EQ(TrajectoryGenerator::step(0.0, 0.5, 1.0, 2.0), 0.5);
}

TEST(TrajectoryTest, RampBeforeStart) {
    EXPECT_DOUBLE_EQ(TrajectoryGenerator::ramp(0.0, 0.5, 1.0, 2.0, 0.5), 0.0);
}

TEST(TrajectoryTest, RampAtStart) {
    EXPECT_DOUBLE_EQ(TrajectoryGenerator::ramp(0.0, 0.5, 1.0, 2.0, 1.0), 0.0);
}

TEST(TrajectoryTest, RampMidpoint) {
    EXPECT_NEAR(TrajectoryGenerator::ramp(0.0, 0.5, 1.0, 2.0, 2.0), 0.25, 1e-12);
}

TEST(TrajectoryTest, RampAtEnd) {
    EXPECT_DOUBLE_EQ(TrajectoryGenerator::ramp(0.0, 0.5, 1.0, 2.0, 3.0), 0.5);
}

TEST(TrajectoryTest, RampAfterEnd) {
    EXPECT_DOUBLE_EQ(TrajectoryGenerator::ramp(0.0, 0.5, 1.0, 2.0, 8.0), 0.5);
}

TEST(TrajectoryTest, RampCanReturn) {
    EXPECT_NEAR(TrajectoryGenerator::ramp(0.5, 0.0, 1.0, 2.0, 2.0), 0.25, 1e-12);
}

TEST(TrajectoryTest, SineAtZero) {
    EXPECT_NEAR(TrajectoryGenerator::sine(0.3, 0.2, 1.0, 0.0), 0.3, 1e-12);
}

TEST(TrajectoryTest, SineQuarterCycle) {
    EXPECT_NEAR(TrajectoryGenerator::sine(0.3, 0.2, 1.0, 0.25), 0.5, 1e-12);
}

TEST(TrajectoryTest, SineHalfCycle) {
    EXPECT_NEAR(TrajectoryGenerator::sine(0.3, 0.2, 1.0, 0.5), 0.3, 1e-12);
}

TEST(TrajectoryTest, SineThreeQuarterCycle) {
    EXPECT_NEAR(TrajectoryGenerator::sine(0.3, 0.2, 1.0, 0.75), 0.1, 1e-12);
}

TEST(TrajectoryTest, SinePhase) {
    EXPECT_NEAR(TrajectoryGenerator::sine(0.3, 0.2, 1.0, 0.0, 1.5707963267948966), 0.5, 1e-12);
}

TEST(TrajectoryTest, ZeroFrequencyIsConstant) {
    EXPECT_NEAR(TrajectoryGenerator::sine(0.3, 0.2, 0.0, 10.0), 0.3, 1e-12);
}

TEST(TrajectoryTest, RejectsNegativeTime) {
    EXPECT_THROW(TrajectoryGenerator::step(0.0, 0.5, 1.0, -0.1), std::invalid_argument);
    EXPECT_THROW(TrajectoryGenerator::ramp(0.0, 0.5, 1.0, 2.0, -0.1), std::invalid_argument);
    EXPECT_THROW(TrajectoryGenerator::sine(0.0, 0.5, 1.0, -0.1), std::invalid_argument);
}

TEST(TrajectoryTest, RejectsInvalidDuration) {
    EXPECT_THROW(TrajectoryGenerator::ramp(0.0, 0.5, 1.0, 0.0, 1.0), std::invalid_argument);
    EXPECT_THROW(TrajectoryGenerator::ramp(0.0, 0.5, 1.0, -1.0, 1.0), std::invalid_argument);
}

TEST(TrajectoryTest, RejectsNegativeSineAmplitudeOrFrequency) {
    EXPECT_THROW(TrajectoryGenerator::sine(0.0, -0.5, 1.0, 1.0), std::invalid_argument);
    EXPECT_THROW(TrajectoryGenerator::sine(0.0, 0.5, -1.0, 1.0), std::invalid_argument);
}

TEST(TrajectoryTest, RejectsNonfiniteParameters) {
    double infinity = std::numeric_limits<double>::infinity();
    double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(TrajectoryGenerator::step(0.0, nan, 0.0, 0.0), std::invalid_argument);
    EXPECT_THROW(TrajectoryGenerator::ramp(0.0, 0.5, 0.0, infinity, 1.0), std::invalid_argument);
    EXPECT_THROW(TrajectoryGenerator::sine(0.0, 0.5, 1.0, infinity), std::invalid_argument);
}

TEST(TrajectoryTest, RejectsOverflow) {
    double largest = std::numeric_limits<double>::max();
    EXPECT_THROW(TrajectoryGenerator::sine(0.0, 0.1, largest, largest), std::invalid_argument);
}

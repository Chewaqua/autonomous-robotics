#include "robotics/model_loader.hpp"
#include "robotics/model_inspection.hpp"
#include "robotics/simulation.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>

class FreeResponse : public ::testing::Test {
protected:
    ModelOwner model = loadModel("models/pendulum.xml");
    DataOwner data{mj_makeData(model.get())};
    void SetUp() override { ASSERT_TRUE(data); }
};

TEST_F(FreeResponse, AppliesRequestedInitialStateAndDerivedPosition) {
    resetSimulation(*model, *data, {0.3, 0.7});
    const int hinge = checkedHingeId(*model, "hinge");
    EXPECT_DOUBLE_EQ(data->qpos[model->jnt_qposadr[hinge]], 0.3);
    EXPECT_DOUBLE_EQ(data->qvel[model->jnt_dofadr[hinge]], 0.7);
    const int body = mj_name2id(model.get(), mjOBJ_BODY, "pendulum");
    EXPECT_NEAR(data->xipos[3 * body], -0.25 * std::sin(0.3), 1e-12);
    EXPECT_DOUBLE_EQ(data->time, 0.0);
}

TEST_F(FreeResponse, ResetRestoresSameDataAndRuntimeState) {
    auto* original = data.get();
    resetSimulation(*model, *data);
    simulate(*model, *data, 0.1);
    ASSERT_GT(data->time, 0);
    data->qfrc_applied[0] = 42;
    data->qacc_warmstart[0] = 99;
    data->warning[mjWARN_BADQVEL].number = 1;
    resetSimulation(*model, *data);
    EXPECT_EQ(data.get(), original);
    EXPECT_DOUBLE_EQ(data->time, 0);
    EXPECT_DOUBLE_EQ(data->qpos[0], 0.3);
    EXPECT_DOUBLE_EQ(data->qvel[0], 0);
    EXPECT_DOUBLE_EQ(data->qfrc_applied[0], 0);
    EXPECT_DOUBLE_EQ(data->qacc_warmstart[0], 0);
    EXPECT_EQ(data->warning[mjWARN_BADQVEL].number, 0);
}

TEST_F(FreeResponse, FiveSecondsHasExpectedSamplesAndFiniteStates) {
    resetSimulation(*model, *data);
    const auto trace = simulate(*model, *data, 5);
    ASSERT_EQ(trace.size(), 2501);
    EXPECT_DOUBLE_EQ(trace.front().time_s, 0);
    EXPECT_DOUBLE_EQ(trace.front().angle_rad, 0.3);
    EXPECT_DOUBLE_EQ(trace.front().angular_velocity_rad_s, 0);
    EXPECT_NEAR(trace.back().time_s, 5, 1e-10);
    EXPECT_GT(std::abs(trace[1].angular_velocity_rad_s), 0);
    for (const auto& sample : trace) {
        EXPECT_TRUE(std::isfinite(sample.time_s));
        EXPECT_TRUE(std::isfinite(sample.angle_rad));
        EXPECT_TRUE(std::isfinite(sample.angular_velocity_rad_s));
    }
}

TEST_F(FreeResponse, ResetReplayMatchesEntireTraceAndDetectsMismatch) {
    resetSimulation(*model, *data);
    const auto first = simulate(*model, *data, 5);
    resetSimulation(*model, *data);
    auto second = simulate(*model, *data, 5);
    EXPECT_NO_THROW(compareTraces(first, second));
    second[100].angle_rad += 1e-6;
    EXPECT_THROW(compareTraces(first, second), std::runtime_error);
    second = first;
    second[100].angular_velocity_rad_s += 1e-6;
    EXPECT_THROW(compareTraces(first, second), std::runtime_error);
    second = first;
    second[100].time_s += 1e-6;
    EXPECT_THROW(compareTraces(first, second), std::runtime_error);
    second.pop_back();
    EXPECT_THROW(compareTraces(first, second), std::runtime_error);
}

TEST_F(FreeResponse, RejectsInvalidSettingsAndInitialConditions) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    for (double invalid : {0.0, -1.0, nan, inf}) {
        EXPECT_THROW(simulationStepCount(invalid, 0.002), std::invalid_argument);
        EXPECT_THROW(simulationStepCount(5, invalid), std::invalid_argument);
    }
    EXPECT_THROW(simulationStepCount(0.003, 0.002), std::invalid_argument);
    EXPECT_THROW(simulationStepCount(1e300, 1e-300), std::invalid_argument);
    EXPECT_EQ(simulationStepCount(5, 0.002), 2500);
    EXPECT_THROW(resetSimulation(*model, *data, {nan, 0}), std::invalid_argument);
    EXPECT_THROW(resetSimulation(*model, *data, {0, inf}), std::invalid_argument);
    EXPECT_THROW(simulate(*model, *data, -1), std::invalid_argument);
    model->opt.timestep = 0;
    EXPECT_THROW(resetSimulation(*model, *data), std::invalid_argument);
    EXPECT_THROW(simulate(*model, *data, 5), std::invalid_argument);
}

TEST_F(FreeResponse, RejectsNonfiniteStatesAndWarningsEvenWithFiniteState) {
    resetSimulation(*model, *data);
    data->time = std::numeric_limits<double>::infinity();
    EXPECT_THROW(simulate(*model, *data, 0.002), std::runtime_error);
    resetSimulation(*model, *data);
    data->qpos[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(simulate(*model, *data, 0.002), std::runtime_error);
    resetSimulation(*model, *data);
    data->qvel[0] = std::numeric_limits<double>::infinity();
    EXPECT_THROW(simulate(*model, *data, 0.002), std::runtime_error);
    resetSimulation(*model, *data);
    data->warning[mjWARN_BADQACC].number = 1;
    EXPECT_THROW(simulate(*model, *data, 0.002), std::runtime_error);
    resetSimulation(*model, *data);
    // Finite but numerically unacceptable velocity triggers MuJoCo's recovery.
    data->qvel[0] = 1e20;
    EXPECT_THROW(simulate(*model, *data, 0.002), std::runtime_error);
}

TEST_F(FreeResponse, CsvContainsHeaderAndAllSamplesAtRoundTripPrecision) {
    resetSimulation(*model, *data);
    const auto trace = simulate(*model, *data, 5);
    const auto path = std::filesystem::path("output/tests/section_c.csv");
    writeSimulationCsv(path, trace);
    std::ifstream in(path);
    ASSERT_TRUE(in);
    std::string line;
    ASSERT_TRUE(static_cast<bool>(std::getline(in, line)));
    EXPECT_EQ(line, "time_s,angle_rad,angular_velocity_rad_s");
    std::size_t row = 0;
    while (std::getline(in, line)) {
        ASSERT_LT(row, trace.size());
        std::istringstream fields(line);
        double time, angle, velocity;
        char comma1, comma2;
        ASSERT_TRUE(static_cast<bool>(fields >> time >> comma1 >> angle >> comma2 >> velocity));
        EXPECT_EQ(comma1, ',');
        EXPECT_EQ(comma2, ',');
        EXPECT_DOUBLE_EQ(time, trace[row].time_s);
        EXPECT_DOUBLE_EQ(angle, trace[row].angle_rad);
        EXPECT_DOUBLE_EQ(velocity, trace[row].angular_velocity_rad_s);
        ++row;
    }
    EXPECT_EQ(row, 2501);
    EXPECT_THROW(writeSimulationCsv(path / "impossible.csv", trace), std::filesystem::filesystem_error);
    EXPECT_THROW(writeSimulationCsv("output/tests", trace), std::runtime_error);
    if (std::filesystem::exists("/dev/full"))
        EXPECT_THROW(writeSimulationCsv("/dev/full", trace), std::runtime_error);
}

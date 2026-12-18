#include "humanoid_joint_controller.h"
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include <cmath>
#include <filesystem>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

namespace {
using ModelPtr = std::unique_ptr<mjModel, decltype(&mj_deleteModel)>;
using DataPtr = std::unique_ptr<mjData, decltype(&mj_deleteData)>;

ModelPtr loadTestModel() {
    char loadingError[1000] = {};
    ModelPtr model(mj_loadXML("models/shoulder_joint_test.xml", nullptr,
                              loadingError, sizeof(loadingError)), &mj_deleteModel);
    if (!model) {
        throw std::runtime_error(loadingError);
    }
    return model;
}
}

TEST(HumanoidJointControlTest, JointAndActuatorLookup) {
    auto model = loadTestModel();
    HumanoidJointController controller(model.get(), "shoulder1_right", 10, 0, 1);
    EXPECT_EQ(controller.getJointID(), mj_name2id(model.get(), mjOBJ_JOINT, "shoulder1_right"));
    EXPECT_EQ(controller.getActuatorID(), mj_name2id(model.get(), mjOBJ_ACTUATOR, "shoulder1_right"));
    EXPECT_DOUBLE_EQ(controller.getMinimumControl(), -1);
    EXPECT_DOUBLE_EQ(controller.getMaximumControl(), 1);
}

TEST(HumanoidJointControlTest, RejectsUnknownJointAndNullModel) {
    auto model = loadTestModel();
    EXPECT_THROW(HumanoidJointController(nullptr, "shoulder1_right", 10, 0, 1), std::invalid_argument);
    EXPECT_THROW(HumanoidJointController(model.get(), "missing_joint", 10, 0, 1), std::invalid_argument);
}

TEST(HumanoidJointControlTest, ConvertsTorqueToNormalizedControl) {
    auto model = loadTestModel();
    DataPtr data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr);
    HumanoidJointController controller(model.get(), "shoulder1_right", 10, 0, 0);
    // error = 0.25, Kp = 10, torque = 2.5, gear = 20, ctrl = 0.125
    double control = controller.update(data.get(), 0.25, model->opt.timestep);
    EXPECT_NEAR(control, 0.125, 1e-12);
    EXPECT_NEAR(data->ctrl[controller.getActuatorID()], 0.125, 1e-12);
}

TEST(HumanoidJointControlTest, ObeysControlLimits) {
    auto model = loadTestModel();
    DataPtr data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr);
    HumanoidJointController controller(model.get(), "shoulder1_right", 1000, 0, 0);
    EXPECT_DOUBLE_EQ(controller.update(data.get(), 0.5, model->opt.timestep), 1);
    controller.reset();
    EXPECT_DOUBLE_EQ(controller.update(data.get(), -0.5, model->opt.timestep), -1);
}

TEST(HumanoidJointControlTest, InvalidInputDoesNotWriteControl) {
    auto model = loadTestModel();
    DataPtr data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr);
    HumanoidJointController controller(model.get(), "shoulder1_right", 10, 0, 1);
    data->ctrl[controller.getActuatorID()] = 0.2;
    EXPECT_THROW(controller.update(data.get(), std::numeric_limits<double>::quiet_NaN(),
                                   model->opt.timestep), std::invalid_argument);
    EXPECT_DOUBLE_EQ(data->ctrl[controller.getActuatorID()], 0.2);
    EXPECT_THROW(controller.update(data.get(), 0.25, 0), std::invalid_argument);
    EXPECT_DOUBLE_EQ(data->ctrl[controller.getActuatorID()], 0.2);
    EXPECT_THROW(controller.update(nullptr, 0.25, model->opt.timestep), std::invalid_argument);
}

TEST(HumanoidJointControlTest, RejectsTargetBeyondJointRange) {
    auto model = loadTestModel();
    DataPtr data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr);
    HumanoidJointController controller(model.get(), "shoulder1_right", 10, 0, 1);
    data->ctrl[controller.getActuatorID()] = 0.2;
    EXPECT_THROW(controller.update(data.get(), 2.0, model->opt.timestep), std::invalid_argument);
    EXPECT_DOUBLE_EQ(data->ctrl[controller.getActuatorID()], 0.2);
}

TEST(HumanoidJointControlTest, JointMovesTowardSetpoint) {
    auto model = loadTestModel();
    DataPtr data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr);
    mj_forward(model.get(), data.get());
    HumanoidJointController controller(model.get(), "shoulder1_right", 10, 0, 1);
    for (int i = 0; i < 100; i++) {
        double control = controller.update(data.get(), 0.25, model->opt.timestep);
        ASSERT_TRUE(std::isfinite(control));
        ASSERT_GE(control, -1);
        ASSERT_LE(control, 1);
        mj_step(model.get(), data.get());
        ASSERT_TRUE(std::isfinite(controller.getAngle(data.get())));
        ASSERT_TRUE(std::isfinite(controller.getVelocity(data.get())));
    }
    EXPECT_GT(controller.getAngle(data.get()), 0.05);
}

TEST(HumanoidJointControlTest, RepeatableAfterReset) {
    auto model = loadTestModel();
    DataPtr data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr);
    HumanoidJointController controller(model.get(), "shoulder1_right", 10, 0, 1);
    std::vector<double> firstRun;
    for (int run = 0; run < 2; run++) {
        mj_resetData(model.get(), data.get());
        mj_forward(model.get(), data.get());
        controller.reset();
        for (int i = 0; i < 100; i++) {
            controller.update(data.get(), 0.25, model->opt.timestep);
            mj_step(model.get(), data.get());
            if (run == 0) {
                firstRun.push_back(controller.getAngle(data.get()));
            } else {
                EXPECT_NEAR(controller.getAngle(data.get()), firstRun[i], 1e-10);
            }
        }
    }
}

TEST(HumanoidJointControlTest, OriginalHumanoidMotorMapping) {
    if (!std::filesystem::exists("models/humanoid.xml")) {
        GTEST_SKIP() << "Place the official humanoid.xml in models/ to enable this test";
    }
    char loadingError[1000] = {};
    ModelPtr model(mj_loadXML("models/humanoid.xml", nullptr, loadingError,
                              sizeof(loadingError)), &mj_deleteModel);
    ASSERT_NE(model, nullptr) << "Failed to load humanoid.xml: " << loadingError;
    HumanoidJointController controller(model.get(), "shoulder1_right", 10, 0, 1);
    int jointID = mj_name2id(model.get(), mjOBJ_JOINT, "shoulder1_right");
    EXPECT_EQ(controller.getJointID(), jointID);
    EXPECT_EQ(controller.getActuatorID(), 15); // verified in user's humanoid inspector output
    EXPECT_DOUBLE_EQ(controller.getMinimumControl(), -1);
    EXPECT_DOUBLE_EQ(controller.getMaximumControl(), 1);
    DataPtr data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr);
    mj_forward(model.get(), data.get());
    double control = controller.update(data.get(), 0.25, model->opt.timestep);
    EXPECT_TRUE(std::isfinite(control));
    EXPECT_GE(control, -1);
    EXPECT_LE(control, 1);
}

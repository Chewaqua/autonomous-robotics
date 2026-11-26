#include "mujoco/mjtype.h"
#include "pid_controller.h"
#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include <cmath>
#include <vector>

struct JointState {
    double angle;
    double angular_velocity;
};

TEST(ControlledPendulumTest, ActuatorExists) {
    const char * filePath = "models/pendulum_controlled.xml";
    char loadingError[1000] ={};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_NE(model, nullptr) << "Failed to load file path. MuJoCo Error: " << loadingError;
    ASSERT_EQ(model->nu, 1);
    int actuatorID = mj_name2id(model.get(), mjOBJ_ACTUATOR, "pendulum_motor");
    ASSERT_NE(actuatorID, -1);
}

TEST(ControlledPendulumTest, TorqueStayWithinLimits) {
    const char * filePath = "models/pendulum_controlled.xml";
    char loadingError[1000] ={};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_NE(model, nullptr) << "Failed to load file path. MuJoCo Error: " << loadingError;

    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr) << "Failed to allocate MuJoCo simulation data";

    data->qpos[0] = 0;
    data->qvel[0] = 0;
    mj_forward(model.get(), data.get());

    PIDController pidController(5.0,2.7,0.5,-2,2);
    double targetAngle = 0.5;
    constexpr int timesteps = 2500;
    int actuatorID = mj_name2id(model.get(), mjOBJ_ACTUATOR, "pendulum_motor");
    ASSERT_NE(actuatorID, -1);
    
    for(int i =0; i < timesteps;i++) {
        double torque = pidController.calculate(targetAngle, data->qpos[0], model->opt.timestep);
        EXPECT_TRUE(std::isfinite(torque));
        EXPECT_GE(torque, -2);
        EXPECT_LE(torque, 2);
        data->ctrl[actuatorID] = torque;
        mj_step(model.get(), data.get());
    }

}

TEST(ControlledPendulumTest, StatesRemainFinite) {
    const char * filePath = "models/pendulum_controlled.xml";
    char loadingError[1000] ={};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_NE(model, nullptr) << "Failed to load file path. MuJoCo Error: " << loadingError;

    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr) << "Failed to allocate MuJoCo simulation data";

    data->qpos[0] = 0;
    data->qvel[0] = 0;
    mj_forward(model.get(), data.get());

    PIDController pidController(5.0,2.7,0.5,-2,2);
    double targetAngle = 0.5;
    constexpr int timesteps = 2500;
    int actuatorID = mj_name2id(model.get(), mjOBJ_ACTUATOR, "pendulum_motor");
    ASSERT_NE(actuatorID, -1);
    
    for(int i =0; i < timesteps;i++) {
        double torque = pidController.calculate(targetAngle, data->qpos[0], model->opt.timestep);
        EXPECT_TRUE(std::isfinite(torque));
        EXPECT_GE(torque, -2);
        EXPECT_LE(torque, 2);
        data->ctrl[actuatorID] = torque;
        mj_step(model.get(), data.get());
        EXPECT_TRUE(std::isfinite(data->qpos[0]));
        EXPECT_TRUE(std::isfinite(data->qvel[0]));
    }
}

TEST(ControlledPendulumTest, SetPointTracking) {
    const char * filePath = "models/pendulum_controlled.xml";
    char loadingError[1000] ={};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_NE(model, nullptr) << "Failed to load file path. MuJoCo Error: " << loadingError;

    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr) << "Failed to allocate MuJoCo simulation data";

    data->qpos[0] = 0;
    data->qvel[0] = 0;
    mj_forward(model.get(), data.get());

    PIDController pidController(5.0,2.7,0.5,-2,2);
    double targetAngle = 0.5;
    constexpr int timesteps = 10000;
    double tolerance = targetAngle * 0.02;
    int actuatorID = mj_name2id(model.get(), mjOBJ_ACTUATOR, "pendulum_motor");
    ASSERT_NE(actuatorID, -1);
    
    for(int i =0; i < timesteps;i++) {
        double torque = pidController.calculate(targetAngle, data->qpos[0], model->opt.timestep);
        EXPECT_TRUE(std::isfinite(torque));
        EXPECT_GE(torque, -2);
        EXPECT_LE(torque, 2);
        data->ctrl[actuatorID] = torque;
        mj_step(model.get(), data.get());
        EXPECT_TRUE(std::isfinite(data->qpos[0]));
        EXPECT_TRUE(std::isfinite(data->qvel[0]));
    }
    EXPECT_NEAR(data->qpos[0], targetAngle, tolerance);
}

TEST(ControlledPendulumTest, RepeatableAfterReset) {
    const char * filePath = "models/pendulum_controlled.xml";
    char loadingError[1000] ={};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_NE(model, nullptr) << "Failed to load file path. MuJoCo Error: " << loadingError;

    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr) << "Failed to allocate MuJoCo simulation data";

    data->qpos[0] = 0;
    data->qvel[0] = 0;
    mj_forward(model.get(), data.get());
    std::vector<JointState> simulation_values_r1;
    simulation_values_r1.push_back({data->qpos[0],data->qvel[0]});

    PIDController pidController(5.0,2.7,0.5,-2,2);
    double targetAngle = 0.5;
    constexpr int timesteps = 10000;
    double tolerance = targetAngle * 0.02;
    int actuatorID = mj_name2id(model.get(), mjOBJ_ACTUATOR, "pendulum_motor");
    ASSERT_NE(actuatorID, -1);
    
    for(int i =0; i < timesteps;i++) {
        double torque = pidController.calculate(targetAngle, data->qpos[0], model->opt.timestep);
        EXPECT_TRUE(std::isfinite(torque));
        EXPECT_GE(torque, -2);
        EXPECT_LE(torque, 2);
        data->ctrl[actuatorID] = torque;
        mj_step(model.get(), data.get());
        EXPECT_TRUE(std::isfinite(data->qpos[0]));
        EXPECT_TRUE(std::isfinite(data->qvel[0]));
        simulation_values_r1.push_back({data->qpos[0],data->qvel[0]});
    }

    mj_resetData(model.get(), data.get());
    data->qpos[0] = 0;
    data->qvel[0] = 0;
    mj_forward(model.get(), data.get());
    pidController.reset();
    std::vector<JointState>simulation_values_r2;
    simulation_values_r2.push_back({data->qpos[0],data->qvel[0]});

    for(int i =0; i < timesteps;i++) {
        double torque = pidController.calculate(targetAngle, data->qpos[0], model->opt.timestep);
        EXPECT_TRUE(std::isfinite(torque));
        EXPECT_GE(torque, -2);
        EXPECT_LE(torque, 2);
        data->ctrl[actuatorID] = torque;
        mj_step(model.get(), data.get());
        EXPECT_TRUE(std::isfinite(data->qpos[0]));
        EXPECT_TRUE(std::isfinite(data->qvel[0]));
        simulation_values_r2.push_back({data->qpos[0],data->qvel[0]});
    }

    ASSERT_EQ(simulation_values_r1.size(), simulation_values_r2.size());
    for(int i = 0; i < simulation_values_r1.size();i++) {
        SCOPED_TRACE(i);
        EXPECT_NEAR(simulation_values_r1[i].angle, simulation_values_r2[i].angle, 1e-9);
        EXPECT_NEAR(simulation_values_r1[i].angular_velocity, simulation_values_r2[i].angular_velocity, 1e-9);
    }
}
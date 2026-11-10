#include <gtest/gtest.h>
#include <memory>
#include <mujoco/mujoco.h>
#include <vector>

struct JointState {
  double angle;
  double angularVelocity;
};


TEST(RepeatableTest,IsRepeatable){
  const char * filePath = "models/pendulum.xml";
  const int timesteps = 2500;
    char loadingError[1000];
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_NE(model, nullptr) << "Failed to load file path. MuJoCo Error: " << loadingError;

    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr) << "Failed to allocate MuJoCo simulation data";

    data->qpos[0] = 0.5;
    data->qvel[0] = 0;
    double initial_joint_angle = data->qpos[0];
    double initial_joint_velocity = data->qvel[0];
    mj_forward(model.get(), data.get());

    std::vector<JointState> simulation_values_r1;
    simulation_values_r1.push_back({data->qpos[0],data->qvel[0]});

    for(int i = 0; i<timesteps;i++) {
      mj_step(model.get(), data.get());
      simulation_values_r1.push_back({data->qpos[0],data->qvel[0]});
    }

    double tolerance = 1e-9;
    double expectedTime = model->opt.timestep * timesteps;
    double finalTime = data->time;

    EXPECT_NEAR(expectedTime, finalTime, tolerance);

    mj_resetData(model.get(), data.get());
    data->qpos[0] = initial_joint_angle;
    data->qvel[0] = initial_joint_velocity;
    mj_forward(model.get(),data.get());



    std::vector<JointState> simulation_values_r2;
    simulation_values_r2.push_back({data->qpos[0],data->qvel[0]});
    for(int i = 0; i<timesteps;i++) {
      mj_step(model.get(),data.get());
      simulation_values_r2.push_back({data->qpos[0],data->qvel[0]});
    }

    finalTime = data->time;
    EXPECT_NEAR(expectedTime, finalTime, tolerance);
    ASSERT_EQ(simulation_values_r1.size(), simulation_values_r2.size());

    for(int i =0; i<simulation_values_r1.size();i++) {
      SCOPED_TRACE(i);
      EXPECT_NEAR(simulation_values_r2[i].angle, simulation_values_r1[i].angle, tolerance);
      EXPECT_NEAR(simulation_values_r2[i].angularVelocity, simulation_values_r1[i].angularVelocity, tolerance);
    }

}
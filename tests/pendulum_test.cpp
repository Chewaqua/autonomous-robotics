#include <gtest/gtest.h>
#include <memory>
#include <mujoco/mujoco.h>


TEST(PendulumTimeTest,FinalNearExpected) {
    const char * filePath = "/home/spdev/dev/mujoco-3.16.0/model/balloons/balloons.xml";
    char loadingError[1000];
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_NE(model, nullptr) << "Failed to load file path. MuJoCo Error: " << loadingError;

    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr) << "Failed to allocate MuJoCo simulation data";

    for (int i = 0; i < 1000; i++){
        mj_step(model.get(),data.get());
    }
    double tolerance = 1e-9;
    double expectedTime = model->opt.timestep * 1000;
    double finalTime = data->time;
    EXPECT_NEAR(finalTime, expectedTime, tolerance);
}
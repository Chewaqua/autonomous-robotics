#include <gtest/gtest.h>
#include <memory>
#include <mujoco/mujoco.h>
#include <cmath>


TEST(NumericalStatesTest,isValidState) {
    const char * filePath = "models/pendulum.xml";
    const int timesteps = 2500;
    char loadingError[1000];
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_NE(model, nullptr) << "Failed to load file path. MuJoCo Error: " << loadingError;

    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()), &mj_deleteData);
    ASSERT_NE(data, nullptr) << "Failed to allocate MuJoCo simulation data";


    data->qpos[0] = 0.5;
    data->qvel[0] = 0;
    mj_forward(model.get(), data.get());
    ASSERT_TRUE(std::isfinite(data->time));
    ASSERT_TRUE(std::isfinite(data->qpos[0]));
    ASSERT_TRUE(std::isfinite(data->qvel[0]));


    for (int i = 0; i < timesteps; i++){
        mj_step(model.get(),data.get());
        SCOPED_TRACE(i);
        ASSERT_TRUE(std::isfinite(data->time));
        ASSERT_TRUE(std::isfinite(data->qpos[0]));
        ASSERT_TRUE(std::isfinite(data->qvel[0]));
    }
}
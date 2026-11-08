#include "robotics/model_loader.hpp"

#include <gtest/gtest.h>
#include <stdexcept>

TEST(ModelLoader, LoadsValidModel) {
    auto model = loadModel("models/pendulum.xml");
    ASSERT_TRUE(model);
}

TEST(ModelLoader, ThrowsForMissingFile) {
    EXPECT_THROW(loadModel("models/does_not_exist.xml"), std::runtime_error);
}

TEST(ModelLoader, ThrowsForInvalidXml) {
    EXPECT_THROW(loadModel("tests/fixtures/invalid.xml"), std::runtime_error);
}

TEST(SimulationData, StartsAtTimeZero) {
    auto model = loadModel("models/pendulum.xml");
    DataOwner data(mj_makeData(model.get()));
    ASSERT_TRUE(data);
    EXPECT_DOUBLE_EQ(data->time, 0.0);
}

TEST(SimulationData, AdvancesOneThousandSteps) {
    auto model = loadModel("models/pendulum.xml");
    DataOwner data(mj_makeData(model.get()));
    ASSERT_TRUE(data);

    const double initialTime = data->time;
    for (int step = 0; step < 1000; ++step) {
        mj_step(model.get(), data.get());
    }

    const double expectedTime = initialTime + 1000 * model->opt.timestep;
    EXPECT_NEAR(data->time, expectedTime, 1e-10);
}

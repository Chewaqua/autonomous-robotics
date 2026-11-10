#include <gtest/gtest.h>
#include <memory>
#include <mujoco/mujoco.h>

TEST(ModelLoadingTest,MissingModel) {
    const char * filePath = "models/pendulums.xml";
    char loadingError[1000] ={};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_EQ(model, nullptr);
    EXPECT_NE(loadingError[0], '\0') << loadingError;
}


TEST(ModelLoadingTest, InvalidMJCF) {
    const char * filePath = "models/model_test.xml";
    char loadingError[1000] ={};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(filePath, nullptr, loadingError, 1000),&mj_deleteModel);
    ASSERT_EQ(model, nullptr);
    EXPECT_NE(loadingError[0], '\0') << loadingError;
}
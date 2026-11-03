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

#include "robotics/model_inspection.hpp"
#include "robotics/model_loader.hpp"
#include <gtest/gtest.h>
#include <sstream>
#include <stdexcept>

TEST(PendulumModel, DimensionsAndNamedHingeState) {
    auto model = loadModel("models/pendulum.xml");
    EXPECT_EQ(model->nq, 1);
    EXPECT_EQ(model->nv, 1);
    EXPECT_EQ(model->njnt, 1);
    EXPECT_EQ(model->nu, 0);
    EXPECT_EQ(model->nsensor, 0);
    const int id = mj_name2id(model.get(), mjOBJ_JOINT, "hinge");
    ASSERT_GE(id, 0);
    ASSERT_LT(id, model->njnt);
    EXPECT_EQ(model->jnt_type[id], mjJNT_HINGE);
    EXPECT_EQ(checkedHingeId(*model, "hinge"), id);
    const int q = model->jnt_qposadr[id];
    const int v = model->jnt_dofadr[id];
    ASSERT_GE(q, 0);
    ASSERT_LT(q, model->nq);
    ASSERT_GE(v, 0);
    ASSERT_LT(v, model->nv);
    EXPECT_EQ(q, 0);
    EXPECT_EQ(v, 0);
    DataOwner data(mj_makeData(model.get()));
    ASSERT_TRUE(data);
    EXPECT_NEAR(data->qpos[q], 0.0, 1e-12);
    EXPECT_NEAR(data->qvel[v], 0.0, 1e-12);
}

TEST(PendulumModel, PhysicalPropertiesAndUnrestrictedHinge) {
    auto model = loadModel("models/pendulum.xml");
    const int body = mj_name2id(model.get(), mjOBJ_BODY, "pendulum");
    ASSERT_GE(body, 0);
    ASSERT_LT(body, model->nbody);
    EXPECT_NEAR(model->body_mass[body], 1.0, 1e-12);
    EXPECT_NEAR(model->body_ipos[3 * body + 2], -0.25, 1e-12);
    for (int k = 0; k < 3; ++k) EXPECT_GT(model->body_inertia[3 * body + k], 0.0);
    const int id = checkedHingeId(*model, "hinge");
    EXPECT_EQ(model->jnt_limited[id], 0);
    EXPECT_NEAR(model->jnt_axis[3 * id + 1], 1.0, 1e-12);
    EXPECT_NEAR(model->dof_damping[model->jnt_dofadr[id]], 0.0, 1e-12);
    EXPECT_NEAR(model->opt.gravity[2], -9.81, 1e-12);
    EXPECT_NEAR(model->opt.timestep, 0.002, 1e-12);
}

TEST(ModelInspection, RejectsMissingOrNonHingeBeforeStateAccess) {
    auto model = loadModel("models/pendulum.xml");
    EXPECT_THROW(checkedHingeId(*model, "missing"), std::runtime_error);
    const int id = checkedHingeId(*model, "hinge");
    model->jnt_type[id] = mjJNT_SLIDE;
    EXPECT_THROW(checkedHingeId(*model, "hinge"), std::runtime_error);
    model->jnt_type[id] = mjJNT_HINGE;
    model->jnt_qposadr[id] = model->nq;
    EXPECT_THROW(checkedHingeId(*model, "hinge"), std::runtime_error);
}

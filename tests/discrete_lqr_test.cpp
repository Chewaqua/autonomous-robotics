#include "discrete_lqr.h"
#include <gtest/gtest.h>
#include <Eigen/Dense>

TEST(NativeLQR, ScalarStableSolution) {
    Eigen::MatrixXd A(1,1),B(1,1),Q(1,1),R(1,1);
    A(0,0)=1.1; B(0,0)=1.0; Q(0,0)=1.0; R(0,0)=1.0;
    auto result=humanoid_native::solveDiscreteLQR(A,B,Q,R);
    EXPECT_LT(result.relativeResidual,1e-9);
    EXPECT_LT(std::abs(A(0,0)-B(0,0)*result.gains(0,0)),1.0);
    EXPECT_NEAR(result.gains(0,0),0.703427929,1e-5);
}
TEST(NativeLQR, DoubleIntegrator) {
    Eigen::Matrix2d A; A<<1.,.01,0.,1.;
    Eigen::Matrix<double,2,1> B; B<<.00005,.01;
    Eigen::Matrix2d Q=Eigen::Vector2d(10.,1.).asDiagonal();
    Eigen::Matrix<double,1,1> R;R(0,0)=1.;
    auto result=humanoid_native::solveDiscreteLQR(A,B,Q,R);
    EXPECT_LT(result.relativeResidual,1e-8);
    EXPECT_NEAR(result.gains(0,0),3.11977442,1e-5);
    EXPECT_NEAR(result.gains(0,1),2.68567460,1e-5);
}
TEST(NativeLQR, RejectInvalidPenalty) {
    Eigen::MatrixXd A=Eigen::MatrixXd::Identity(1,1);
    Eigen::MatrixXd B=A,Q=A,R=-A;
    EXPECT_THROW(humanoid_native::solveDiscreteLQR(A,B,Q,R),std::runtime_error);
}

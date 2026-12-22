#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <limits>
#include "batch_lio/sparse_gicp.h"

namespace {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using batchlio::MakeSparseFactor;
using batchlio::SparseFactor;
const Vec patch[] = {{1,0,0}, {-1,0,0}, {0,1,0}, {0,-1,0}, {0,0,0}};

TEST(SparseGicp, NearestTargetAndPlanarWhitening) {
    SparseFactor f;
    const Vec world(.1, .02, -.05);
    ASSERT_TRUE(MakeSparseFactor(patch, 5, patch, 5, world, Mat::Identity(), .3, .05, f));
    EXPECT_TRUE(f.innovation.isApprox(-f.W * world, 1e-12));
    EXPECT_NEAR(f.innovation.z(), .05, 1e-12);
    EXPECT_LT(f.W(0,0), .06);
    EXPECT_LT(f.W(1,1), .06);
}

TEST(SparseGicp, RotatesSourceCovarianceIntoMapFrame) {
    SparseFactor f;
    const Mat R = Eigen::AngleAxisd(.73, Vec::UnitY()).toRotationMatrix();
    const Vec world(.1, .02, .05);
    ASSERT_TRUE(MakeSparseFactor(patch, 5, patch, 5, world, R, .3, .1, f));
    const Mat C = Vec(.5, .5, 0).asDiagonal();
    const Mat sum = C + R*C*R.transpose() + .01*Mat::Identity();
    EXPECT_TRUE((f.W * sum * f.W.transpose()).isApprox(.01*Mat::Identity(), 1e-10));
    EXPECT_NEAR(f.innovation.squaredNorm(), .01*world.dot(sum.inverse()*world), 1e-11);
}

TEST(SparseGicp, RejectsDegenerateAndUnmatchedSupports) {
    SparseFactor f;
    const Vec line[] = {{0,0,0}, {1,0,0}, {2,0,0}};
    EXPECT_FALSE(MakeSparseFactor(patch, 2, patch, 5, Vec::Zero(), Mat::Identity(), .3, .1, f));
    EXPECT_FALSE(MakeSparseFactor(line, 3, patch, 5, Vec::Zero(), Mat::Identity(), .3, .1, f));
    EXPECT_FALSE(MakeSparseFactor(patch, 5, line, 3, Vec::Zero(), Mat::Identity(), .3, .1, f));
    EXPECT_FALSE(MakeSparseFactor(patch, 5, patch, 5, Vec(4,0,0), Mat::Identity(), .3, .1, f));
    EXPECT_FALSE(MakeSparseFactor(patch, 5, patch, 5, Vec::Zero(), Mat::Identity(), .3, 0, f));
    Vec invalid[] = {{0,0,0}, {0,1,0}, {std::numeric_limits<double>::quiet_NaN(),0,0}};
    EXPECT_FALSE(MakeSparseFactor(patch, 5, invalid, 3, Vec::Zero(), Mat::Identity(), .3, .1, f));
}
}  // namespace

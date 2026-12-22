#include <gtest/gtest.h>

#include <limits>

#include <Eigen/Core>

#include <batch_lio/gravity_alignment.h>

namespace {

void ExpectProperAlignment(const Eigen::Vector3d& source,
                           const Eigen::Vector3d& target) {
  Eigen::Matrix3d rotation;
  ASSERT_TRUE(batchlio::GravityAlignmentRotation(source, target, rotation));
  EXPECT_TRUE(rotation.allFinite());
  EXPECT_NEAR(rotation.determinant(), 1.0, 1e-12);
  EXPECT_TRUE(rotation.isUnitary(1e-12));
  EXPECT_TRUE((rotation * source.normalized()).isApprox(target.normalized(), 1e-12));
}

TEST(GravityAlignment, HandlesParallelAndQuarterTurn) {
  ExpectProperAlignment(Eigen::Vector3d(0.0, 0.0, -1.0),
                        Eigen::Vector3d(0.0, 0.0, -9.81));
  ExpectProperAlignment(Eigen::Vector3d(1.0, 0.0, 0.0),
                        Eigen::Vector3d(0.0, 0.0, -9.81));
}

TEST(GravityAlignment, AntiparallelResultIsRotationNotReflection) {
  Eigen::Matrix3d rotation;
  ASSERT_TRUE(batchlio::GravityAlignmentRotation(Eigen::Vector3d::UnitZ(),
                                                  -Eigen::Vector3d::UnitZ(),
                                                  rotation));
  EXPECT_TRUE((rotation * Eigen::Vector3d::UnitZ()).isApprox(
      -Eigen::Vector3d::UnitZ(), 1e-12));
  EXPECT_NEAR(rotation.determinant(), 1.0, 1e-12);
  EXPECT_FALSE(rotation.isApprox(-Eigen::Matrix3d::Identity(), 1e-12));
}

TEST(GravityAlignment, RejectsDegenerateOrNonfiniteInput) {
  Eigen::Matrix3d rotation;
  EXPECT_FALSE(batchlio::GravityAlignmentRotation(Eigen::Vector3d::Zero(),
                                                   -Eigen::Vector3d::UnitZ(),
                                                   rotation));
  Eigen::Vector3d nonfinite = Eigen::Vector3d::UnitX();
  nonfinite.x() = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(batchlio::GravityAlignmentRotation(nonfinite,
                                                   -Eigen::Vector3d::UnitZ(),
                                                   rotation));
}

TEST(GravityAlignment, NormalizationRejectsZeroAndScalesFiniteVector) {
  Eigen::Vector3d output;
  ASSERT_TRUE(batchlio::NormalizeToMagnitude(Eigen::Vector3d(0.0, 0.0, -2.0),
                                             9.81, output));
  EXPECT_NEAR(output.norm(), 9.81, 1e-12);
  EXPECT_LT(output.z(), 0.0);
  EXPECT_FALSE(batchlio::NormalizeToMagnitude(Eigen::Vector3d::Zero(), 9.81,
                                              output));
}

}  // namespace

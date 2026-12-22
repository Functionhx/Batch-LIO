#include <gtest/gtest.h>

#include <limits>

#include <common_lib.h>

namespace {

TEST(TimeCompression, EmptyCloudProducesNoBatches) {
  PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
  EXPECT_TRUE(time_compressing<int>(cloud).empty());
  EXPECT_TRUE(time_compressing_batch<int>(cloud, 1.0).empty());
}

TEST(TimeCompression, AccountsForEveryPoint) {
  PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
  cloud->resize(5);
  cloud->points[0].curvature = 0.0f;
  cloud->points[1].curvature = 0.2f;
  cloud->points[2].curvature = 0.9f;
  cloud->points[3].curvature = 1.0f;
  cloud->points[4].curvature = 2.1f;
  EXPECT_EQ(time_compressing_batch<int>(cloud, 1.0), (std::vector<int>{3, 1, 1}));
  EXPECT_EQ(time_compressing<int>(cloud), (std::vector<int>{1, 1, 1, 1, 1}));
}

TEST(PlaneFit, RejectsDegenerateAndNonfiniteInputs) {
  PointVector points(NUM_MATCH_POINTS);
  for (PointType& point : points) {
    point.x = point.y = point.z = 0.0f;
  }
  Eigen::Vector4d plane;
  EXPECT_FALSE(esti_plane(plane, points, 0.1));
  EXPECT_TRUE(plane.isZero());

  points[0].x = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(esti_plane(plane, points, 0.1));
  EXPECT_TRUE(plane.isZero());
}

TEST(PlaneFit, AcceptsAValidPlane) {
  PointVector points(NUM_MATCH_POINTS);
  const float coordinates[NUM_MATCH_POINTS][2] = {
      {0.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f}, {-1.0f, 0.0f}, {0.0f, -1.0f}};
  for (int i = 0; i < NUM_MATCH_POINTS; ++i) {
    points[static_cast<std::size_t>(i)].x = coordinates[i][0];
    points[static_cast<std::size_t>(i)].y = coordinates[i][1];
    points[static_cast<std::size_t>(i)].z = 1.0f;
  }
  Eigen::Vector4d plane;
  ASSERT_TRUE(esti_plane(plane, points, 1e-6));
  EXPECT_TRUE(plane.allFinite());
  EXPECT_NEAR(std::abs(plane.z()), 1.0, 1e-9);
}

}  // namespace

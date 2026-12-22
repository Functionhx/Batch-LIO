#include <gtest/gtest.h>

#include "ivox/eigen_types.h"
#include "ivox/ivox3d.h"

#include <limits>

namespace {

using TestIvox = faster_lio::IVox<3, faster_lio::IVoxNodeType::DEFAULT,
                                  pcl::PointXYZINormal>;

pcl::PointXYZINormal Point(float x, float y, float z) {
    pcl::PointXYZINormal point;
    point.x = x;
    point.y = y;
    point.z = z;
    return point;
}

TEST(Ivox, ThreeDimensionalComparatorIsLexicographic) {
    faster_lio::less_vec<3> less;
    const Eigen::Vector3i low_y(4, 1, 9);
    const Eigen::Vector3i high_y(4, 2, -100);
    EXPECT_TRUE(less(low_y, high_y));
    EXPECT_FALSE(less(high_y, low_y));
    EXPECT_TRUE(less(Eigen::Vector3i(4, 2, -101), high_y));
}

TEST(Ivox, CapacityMeansMaximumRetainedVoxelCount) {
    TestIvox::Options options;
    options.resolution_ = 1.0f;
    options.nearby_type_ = TestIvox::NearbyType::CENTER;
    options.capacity_ = 1U;
    TestIvox map(options);
    TestIvox::PointVector points{Point(0.1f, 0.1f, 0.1f)};
    map.AddPoints(points);
    EXPECT_EQ(map.NumValidGrids(), 1U);
    EXPECT_EQ(map.NumPoints(), 1U);
}

TEST(Ivox, FailedQueryClearsPreviousNeighbors) {
    TestIvox::Options options;
    options.resolution_ = 1.0f;
    options.nearby_type_ = TestIvox::NearbyType::CENTER;
    TestIvox map(options);
    TestIvox::PointVector points{
        Point(0.10f, 0.10f, 0.10f), Point(0.20f, 0.10f, 0.10f),
        Point(0.30f, 0.10f, 0.10f), Point(0.40f, 0.10f, 0.10f),
        Point(0.50f, 0.10f, 0.10f)};
    map.AddPoints(points);

    TestIvox::PointVector neighbors;
    EXPECT_TRUE(map.GetClosestPoint(Point(0.25f, 0.10f, 0.10f), neighbors, 5, 5.0));
    ASSERT_FALSE(neighbors.empty());
    EXPECT_FALSE(map.GetClosestPoint(Point(100.0f, 100.0f, 100.0f), neighbors, 5, 5.0));
    EXPECT_TRUE(neighbors.empty());
}

TEST(Ivox, InvalidInputsFailSafely) {
    TestIvox::Options invalid;
    invalid.resolution_ = 0.0f;
    EXPECT_THROW(TestIvox map(invalid), std::invalid_argument);

    TestIvox::Options options;
    TestIvox map(options);
    TestIvox::PointVector points{Point(
        std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f)};
    map.AddPoints(points);
    EXPECT_EQ(map.NumValidGrids(), 0U);
    EXPECT_EQ(map.StatGridPoints(), (std::vector<float>{0, 0, 0, 0, 0}));

    TestIvox::PointVector neighbors{Point(1.0f, 1.0f, 1.0f)};
    const auto far = Point(std::numeric_limits<float>::max(), 0.0f, 0.0f);
    EXPECT_FALSE(map.GetClosestPoint(far, neighbors, 5, 5.0));
    EXPECT_TRUE(neighbors.empty());
    points = {far};
    map.AddPoints(points);
    EXPECT_EQ(map.NumValidGrids(), 0U);
    EXPECT_THROW(map.Pos2Grid(far.getVector3fMap()), std::out_of_range);
}

}  // namespace

TEST(IvoxWorkspace, BothAllocationModesReturnTheSamePoints) {
    TestIvox::Options options;
    TestIvox reused(options);
    options.reuse_candidates_ = false;
    TestIvox local(options);
    TestIvox::PointVector points{Point(.11f, 0, 0), Point(.21f, 0, 0), Point(.31f, 0, 0)};
    reused.AddPoints(points);
    local.AddPoints(points);
    TestIvox::PointVector a, b;
    for (const float x : {.2f, 8.f, .19f}) {
        const auto q = Point(x, 0, 0);
        EXPECT_EQ(reused.GetClosestPoint(q, a, 2, 5.), local.GetClosestPoint(q, b, 2, 5.));
        ASSERT_EQ(a.size(), b.size());
        for (size_t i = 0; i < a.size(); ++i) EXPECT_EQ(a[i].x, b[i].x);
    }
}

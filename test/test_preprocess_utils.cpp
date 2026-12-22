#include <gtest/gtest.h>

#include "batch_lio/preprocess_utils.h"

#include <cstddef>
#include <vector>

TEST(PreprocessUtils, RejectsInvalidRings) {
    EXPECT_FALSE(batchlio::ValidScanRing(0U, 0));
    EXPECT_TRUE(batchlio::ValidScanRing(0U, 1));
    EXPECT_TRUE(batchlio::ValidScanRing(127U, 128));
    EXPECT_FALSE(batchlio::ValidScanRing(128U, 128));
}

TEST(PreprocessUtils, EmptyOrInvalidPartitionRequestProducesNoRanges) {
    EXPECT_TRUE(batchlio::EqualPointPartitions(0U, 4).empty());
    EXPECT_TRUE(batchlio::EqualPointPartitions(4U, 0).empty());
    EXPECT_TRUE(batchlio::EqualPointPartitions(4U, -1).empty());
}

TEST(PreprocessUtils, PartitionsCoverEveryPointExactlyOnce) {
    for (std::size_t points = 1; points <= 25; ++points) {
        for (int requested = 1; requested <= 30; ++requested) {
            const auto ranges = batchlio::EqualPointPartitions(points, requested);
            ASSERT_FALSE(ranges.empty());
            EXPECT_EQ(ranges.front().first, 0U);
            EXPECT_EQ(ranges.back().second, points);

            std::vector<int> visits(points, 0);
            std::size_t previous_end = 0;
            for (const auto& range : ranges) {
                EXPECT_EQ(range.first, previous_end);
                EXPECT_LT(range.first, range.second);
                for (std::size_t index = range.first; index < range.second; ++index) {
                    ++visits[index];
                }
                previous_end = range.second;
            }
            for (const int count : visits) EXPECT_EQ(count, 1);
        }
    }
}

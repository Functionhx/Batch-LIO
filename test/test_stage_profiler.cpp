#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include <stage_profiler.h>

TEST(StageStats, RejectsInvalidSamples) {
    batchlio::StageStats stats;
    stats.add(-1.0);
    stats.add(std::numeric_limits<double>::quiet_NaN());
    EXPECT_EQ(stats.count, 0U);
    EXPECT_TRUE(stats.samples.empty());
}

TEST(StageStats, LongRunUsesBoundedReservoirAndPreservesAggregates) {
    batchlio::StageStats stats;
    const std::uint64_t sample_count =
        static_cast<std::uint64_t>(batchlio::StageStats::kMaxSamples) * 3U;
    for (std::uint64_t i = 0; i < sample_count; ++i) {
        stats.add(static_cast<double>(i % 100U));
    }
    EXPECT_EQ(stats.count, sample_count);
    EXPECT_EQ(stats.samples.size(), batchlio::StageStats::kMaxSamples);
    EXPECT_NEAR(stats.mean(), 49.5, 0.01);
    EXPECT_DOUBLE_EQ(stats.max_ms, 99.0);
    const auto percentiles = stats.report_percentiles();
    EXPECT_NEAR(percentiles[0], 49.0, 2.0);
    EXPECT_NEAR(percentiles[2], 94.0, 2.0);
    EXPECT_NEAR(percentiles[3], 98.0, 2.0);
}

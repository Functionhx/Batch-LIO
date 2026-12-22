#include <gtest/gtest.h>

#include "ivox/adaptive_measurement.h"

TEST(AdaptiveResidualThreshold, TracksRmsWithinBounds) {
    batchlio::AdaptiveResidualConfig config;
    config.initial_threshold = 0.20;
    config.minimum_threshold = 0.05;
    config.maximum_threshold = 0.40;
    config.standard_deviation_multiplier = 2.0;
    config.ema_alpha = 0.5;
    batchlio::AdaptiveResidualThreshold threshold(config);

    EXPECT_TRUE(threshold.Update(100.0 * 0.01 * 0.01, 100));
    EXPECT_NEAR(threshold.threshold(), 0.125, 1e-12);
    EXPECT_TRUE(threshold.Update(100.0, 100));
    EXPECT_NEAR(threshold.threshold(), 0.2625, 1e-12);
    EXPECT_EQ(threshold.updates(), 2U);
    EXPECT_FALSE(threshold.Update(0.0, 0));
}

TEST(AdaptiveResidualThreshold, RejectsInvalidConfig) {
    batchlio::AdaptiveResidualConfig config;
    config.ema_alpha = 0.0;
    EXPECT_THROW(batchlio::AdaptiveResidualThreshold threshold(config), std::invalid_argument);
}

TEST(CauchyWeight, IsBoundedAndSymmetric) {
    EXPECT_DOUBLE_EQ(batchlio::CauchyWeight(0.0, 0.1), 1.0);
    EXPECT_NEAR(batchlio::CauchyWeight(0.1, 0.1), 0.5, 1e-12);
    EXPECT_DOUBLE_EQ(batchlio::CauchyWeight(-0.2, 0.1),
                     batchlio::CauchyWeight(0.2, 0.1));
    EXPECT_DOUBLE_EQ(batchlio::CauchyWeight(1.0, 0.0), 1.0);
}

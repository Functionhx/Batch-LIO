#include <gtest/gtest.h>

#include "batch_lio/config_validation.h"

#include <limits>
#include <stdexcept>

namespace {

batchlio::RuntimeConfig ValidConfig() {
    batchlio::RuntimeConfig config;
    config.lidar_topic = "/lidar";
    config.imu_topic = "/imu";
    config.gravity = {0.0, 0.0, -9.81};
    config.gravity_init = {0.0, 0.0, -9.81};
    config.extrinsic_translation = {0.0, 0.0, 0.0};
    config.extrinsic_rotation = {1.0, 0.0, 0.0,
                                 0.0, 1.0, 0.0,
                                 0.0, 0.0, 1.0};
    config.positive_values = {{"positive", 1.0}};
    config.nonnegative_values = {{"nonnegative", 0.0}};
    config.finite_values = {{"finite", -1.0}};
    return config;
}

TEST(ConfigValidation, AcceptsSafeDefaultsAndDerivesFrameCounts) {
    auto config = ValidConfig();
    EXPECT_NO_THROW(batchlio::ValidateRuntimeConfig(config));
    const auto derived = batchlio::DeriveFrameConfig(config);
    EXPECT_FALSE(derived.cut_frame_enabled);
    EXPECT_EQ(derived.cut_frame_count, 1);
    EXPECT_EQ(derived.nominal_lidar_frequency, 10);

    config.cut_frame = true;
    config.cut_frame_time_interval = 0.02;
    const auto cut = batchlio::DeriveFrameConfig(config);
    EXPECT_TRUE(cut.cut_frame_enabled);
    EXPECT_EQ(cut.cut_frame_count, 5);
}

TEST(ConfigValidation, RejectsArrayAndRotationErrors) {
    auto config = ValidConfig();
    config.gravity.clear();
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.extrinsic_rotation[0] = 2.0;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.extrinsic_rotation[8] = -1.0;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);
}

TEST(ConfigValidation, RejectsCrashProneIntegerValues) {
    auto config = ValidConfig();
    config.point_filter_num = 0;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.scan_lines = 129;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.profiling_report_interval = 0;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.representative_prune_interval = 0;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.ivox_capacity = 0;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.lidar_qos_depth = 0;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.imu_qos_depth = 65537;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);
}

TEST(ConfigValidation, RejectsInvalidCutFrameAndConflictingModes) {
    auto config = ValidConfig();
    config.cut_frame = true;
    config.cut_frame_time_interval = 0.03;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.cut_frame = true;
    config.con_frame = true;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.lidar_time_interval = 1e-9;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);
}

TEST(ConfigValidation, RejectsNonFiniteAndOutOfRangeValues) {
    auto config = ValidConfig();
    config.batch_dt = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.blind = config.detection_range;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.map_backend = "typo";
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);

    config = ValidConfig();
    config.representative_prune_radius = -1.0;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);
}

}  // namespace

TEST(ConfigValidation, AcceptsExplicitFullHistoryAndBothCpuMaps) {
    auto config = ValidConfig();
    config.path_max_poses = 0;
    EXPECT_NO_THROW(batchlio::ValidateRuntimeConfig(config));
    config.map_backend = "representative_cpu";
    EXPECT_NO_THROW(batchlio::ValidateRuntimeConfig(config));
    config.path_max_poses = -1;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);
}

TEST(ConfigValidation, DispatchAndSparseMatchingAreExplicit) {
    auto config = ValidConfig();
    config.sparse_gicp = true;
    EXPECT_NO_THROW(batchlio::ValidateRuntimeConfig(config));
    config.map_backend = "representative_cuda";
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);
    config.sparse_gicp = false;
    EXPECT_NO_THROW(batchlio::ValidateRuntimeConfig(config));
    config.cuda_min_batch_points = 0;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);
    config.cuda_min_batch_points = 512;
    config.representative_adaptive_density = true;
    EXPECT_THROW(batchlio::ValidateRuntimeConfig(config), std::invalid_argument);
}

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace batchlio {

struct RuntimeConfig {
    int init_map_size = 100;
    int point_filter_num = 2;
    int con_frame_num = 1;
    int scan_lines = 16;
    int scan_rate = 10;
    int timestamp_unit = 1;
    int lidar_type = 1;
    int cuda_min_batch_points = 512;
    int batch_omp_min_points = 8;
    int profiling_report_interval = 100;
    int ivox_nearby_type = 18;
    int ivox_capacity = 1000000;
    int representative_max_points_per_voxel = 4;
    int representative_min_points_per_voxel = 2;
    int representative_map_capacity = 262144;
    int representative_nearby_type = 18;
    int representative_prune_interval = 100;
    int pcd_save_interval = -1;
    int path_publish_interval = 1;
    int path_max_poses = 4096;
    int lidar_qos_depth = 32;
    int imu_qos_depth = 512;

    bool sparse_gicp = false;
    bool con_frame = false;
    bool cut_frame = false;
    bool sensor_qos_reliable = false;
    bool representative_adaptive_density = false;

    double batch_dt = 0.001;
    double cut_frame_time_interval = 0.1;
    double lidar_time_interval = 0.1;
    double blind = 1.0;
    double detection_range = 300.0;
    double field_of_view_degrees = 180.0;
    double robust_cauchy_scale = 0.0;
    double representative_density_near_range = 20.0;
    double representative_density_far_range = 120.0;
    double representative_prune_radius = 0.0;

    std::string lidar_topic;
    std::string imu_topic;
    std::string map_backend = "original_cpu";
    std::vector<double> gravity;
    std::vector<double> gravity_init;
    std::vector<double> extrinsic_translation;
    std::vector<double> extrinsic_rotation;

    // Values are grouped here so the real parameter loader can validate every
    // covariance/threshold without duplicating validation code or losing the
    // parameter name in an error message.
    std::vector<std::pair<std::string, double>> positive_values;
    std::vector<std::pair<std::string, double>> nonnegative_values;
    std::vector<std::pair<std::string, double>> finite_values;
};

struct DerivedFrameConfig {
    bool cut_frame_enabled = false;
    int cut_frame_count = 1;
    int nominal_lidar_frequency = 10;
};

constexpr int kMaximumDerivedFrameRate = 10000;

inline void RequireFinite(const std::string& name, double value) {
    if (!std::isfinite(value)) {
        throw std::invalid_argument(name + " must be finite");
    }
}

inline void RequirePositive(const std::string& name, double value) {
    if (!(value > 0.0) || !std::isfinite(value)) {
        throw std::invalid_argument(name + " must be finite and positive");
    }
}

inline void RequireNonnegative(const std::string& name, double value) {
    if (!(value >= 0.0) || !std::isfinite(value)) {
        throw std::invalid_argument(name + " must be finite and non-negative");
    }
}

inline void RequireVector(const std::string& name, const std::vector<double>& values,
                          std::size_t expected_size) {
    if (values.size() != expected_size) {
        throw std::invalid_argument(
            name + " must contain exactly " + std::to_string(expected_size) + " values");
    }
    for (const double value : values) RequireFinite(name, value);
}

inline bool IsSupportedNearbyType(int value) {
    return value == 0 || value == 6 || value == 18 || value == 26;
}

inline void ValidateRotationMatrix(const std::string& name,
                                   const std::vector<double>& rotation) {
    RequireVector(name, rotation, 9U);
    constexpr double kTolerance = 5e-3;
    for (int row_a = 0; row_a < 3; ++row_a) {
        for (int row_b = 0; row_b < 3; ++row_b) {
            double dot = 0.0;
            for (int column = 0; column < 3; ++column) {
                dot += rotation[3 * row_a + column] * rotation[3 * row_b + column];
            }
            const double expected = row_a == row_b ? 1.0 : 0.0;
            if (std::abs(dot - expected) > kTolerance) {
                throw std::invalid_argument(name + " must be an orthonormal rotation matrix");
            }
        }
    }
    const double determinant =
        rotation[0] * (rotation[4] * rotation[8] - rotation[5] * rotation[7]) -
        rotation[1] * (rotation[3] * rotation[8] - rotation[5] * rotation[6]) +
        rotation[2] * (rotation[3] * rotation[7] - rotation[4] * rotation[6]);
    if (std::abs(determinant - 1.0) > kTolerance) {
        throw std::invalid_argument(name + " must have determinant +1");
    }
}

inline void ValidateNonzeroVector(const std::string& name,
                                  const std::vector<double>& values) {
    RequireVector(name, values, 3U);
    double norm_squared = 0.0;
    for (const double value : values) norm_squared += value * value;
    if (!(norm_squared > 0.0) || !std::isfinite(norm_squared)) {
        throw std::invalid_argument(name + " must be a finite non-zero vector");
    }
}

inline void ValidateRuntimeConfig(const RuntimeConfig& config) {
    if (config.init_map_size <= 0) {
        throw std::invalid_argument("init_map_size must be positive");
    }
    if (config.point_filter_num <= 0) {
        throw std::invalid_argument("point_filter_num must be positive");
    }
    if (config.con_frame_num <= 0) {
        throw std::invalid_argument("common.con_frame_num must be positive");
    }
    if (config.con_frame && config.cut_frame) {
        throw std::invalid_argument("common.con_frame and common.cut_frame cannot both be enabled");
    }
    if (config.scan_lines < 1 || config.scan_lines > 128) {
        throw std::invalid_argument("preprocess.scan_line must be in [1, 128]");
    }
    if (config.scan_rate <= 0) {
        throw std::invalid_argument("preprocess.scan_rate must be positive");
    }
    if (config.timestamp_unit < 0 || config.timestamp_unit > 3) {
        throw std::invalid_argument("preprocess.timestamp_unit must be in [0, 3]");
    }
    if (config.lidar_type < 1 || config.lidar_type > 4) {
        throw std::invalid_argument("preprocess.lidar_type must be in [1, 4]");
    }
    if (config.batch_omp_min_points <= 0) {
        throw std::invalid_argument("batch_omp_min_points must be positive");
    }
    if (config.profiling_report_interval <= 0) {
        throw std::invalid_argument("profiling_report_interval must be positive");
    }
    if (config.pcd_save_interval == 0 || config.pcd_save_interval < -1) {
        throw std::invalid_argument("pcd_save.interval must be -1 or positive");
    }
    if (config.path_publish_interval <= 0) {
        throw std::invalid_argument("publish.path_publish_interval must be positive");
    }
    if (config.path_max_poses < 0) {
        throw std::invalid_argument("publish.path_max_poses must be nonnegative");
    }
    // LiDAR samples can be large, so keep this bounded. IMU samples are small
    // and need a deeper history to bridge a slow point-cloud callback.
    if (config.lidar_qos_depth < 1 || config.lidar_qos_depth > 1024) {
        throw std::invalid_argument("common.lidar_qos_depth must be in [1, 1024]");
    }
    if (config.imu_qos_depth < 1 || config.imu_qos_depth > 65536) {
        throw std::invalid_argument("common.imu_qos_depth must be in [1, 65536]");
    }

    RequireFinite("batch_dt", config.batch_dt);
    RequirePositive("common.cut_frame_time_interval", config.cut_frame_time_interval);
    RequirePositive("mapping.lidar_time_inte", config.lidar_time_interval);
    if (1.0 / config.lidar_time_interval >
        static_cast<double>(kMaximumDerivedFrameRate)) {
        throw std::invalid_argument("mapping.lidar_time_inte implies an unsupported frame rate");
    }
    RequireNonnegative("preprocess.blind", config.blind);
    RequirePositive("mapping.det_range", config.detection_range);
    if (!(config.blind < config.detection_range)) {
        throw std::invalid_argument("preprocess.blind must be smaller than mapping.det_range");
    }
    RequirePositive("mapping.fov_degree", config.field_of_view_degrees);
    if (config.field_of_view_degrees > 360.0) {
        throw std::invalid_argument("mapping.fov_degree must not exceed 360 degrees");
    }
    RequireNonnegative("robust_cauchy_scale", config.robust_cauchy_scale);

    if (!IsSupportedNearbyType(config.ivox_nearby_type)) {
        throw std::invalid_argument("ivox_nearby_type must be 0, 6, 18, or 26");
    }
    if (config.ivox_capacity <= 0) {
        throw std::invalid_argument("mapping.ivox_capacity must be positive");
    }
    if (!IsSupportedNearbyType(config.representative_nearby_type)) {
        throw std::invalid_argument("representative_nearby_type must be 0, 6, 18, or 26");
    }
    if (config.representative_max_points_per_voxel < 1 ||
        config.representative_max_points_per_voxel > 8) {
        throw std::invalid_argument("representative_max_points_per_voxel must be in [1, 8]");
    }
    if (config.representative_min_points_per_voxel < 1 ||
        config.representative_min_points_per_voxel >
            config.representative_max_points_per_voxel) {
        throw std::invalid_argument(
            "representative_min_points_per_voxel must be in [1, max_points_per_voxel]");
    }
    if (config.representative_map_capacity <= 0) {
        throw std::invalid_argument("representative_map_capacity must be positive");
    }
    if (config.representative_prune_interval <= 0) {
        throw std::invalid_argument("representative_prune_interval must be positive");
    }
    RequireNonnegative("representative_prune_radius", config.representative_prune_radius);
    if (config.representative_prune_radius >
        static_cast<double>(std::numeric_limits<float>::max())) {
        throw std::invalid_argument("representative_prune_radius exceeds float range");
    }
    if (config.representative_adaptive_density) {
        RequireNonnegative("representative_density_near_range",
                           config.representative_density_near_range);
        RequirePositive("representative_density_far_range",
                        config.representative_density_far_range);
        if (!(config.representative_density_far_range >
              config.representative_density_near_range)) {
            throw std::invalid_argument(
                "representative density ranges must be strictly increasing");
        }
    }

    if (config.lidar_topic.empty() || config.imu_topic.empty()) {
        throw std::invalid_argument("common LiDAR and IMU topics must not be empty");
    }
    if (config.sparse_gicp && config.map_backend == "representative_cuda") {
        throw std::invalid_argument("sparse_gicp requires a CPU map");
    }
    if (config.cuda_min_batch_points < 1) {
        throw std::invalid_argument("cuda_min_batch_points must be positive");
    }
    if (config.map_backend == "representative_cuda" && config.representative_adaptive_density) {
        throw std::invalid_argument("adaptive density requires representative_cpu");
    }
    if (config.map_backend != "original" && config.map_backend != "original_cpu" &&
        config.map_backend != "representative_cpu" && config.map_backend != "representative_cuda") {
        throw std::invalid_argument(
            "map_backend must be original_cpu, representative_cpu or representative_cuda");
    }

    ValidateNonzeroVector("mapping.gravity", config.gravity);
    ValidateNonzeroVector("mapping.gravity_init", config.gravity_init);
    RequireVector("mapping.extrinsic_T", config.extrinsic_translation, 3U);
    ValidateRotationMatrix("mapping.extrinsic_R", config.extrinsic_rotation);

    for (const auto& value : config.positive_values) {
        RequirePositive(value.first, value.second);
    }
    for (const auto& value : config.nonnegative_values) {
        RequireNonnegative(value.first, value.second);
    }
    for (const auto& value : config.finite_values) {
        RequireFinite(value.first, value.second);
    }

    if (config.cut_frame) {
        const double ratio = config.lidar_time_interval / config.cut_frame_time_interval;
        const double rounded = std::round(ratio);
        const double tolerance = 1e-6 * std::max(1.0, std::abs(ratio));
        if (rounded < 1.0 || rounded > static_cast<double>(kMaximumDerivedFrameRate) ||
            std::abs(ratio - rounded) > tolerance) {
            throw std::invalid_argument(
                "common.cut_frame_time_interval must evenly divide mapping.lidar_time_inte and produce at most 10000 subframes");
        }
    }
}

inline DerivedFrameConfig DeriveFrameConfig(const RuntimeConfig& config) {
    ValidateRuntimeConfig(config);
    DerivedFrameConfig result;
    result.nominal_lidar_frequency = std::max(
        1, static_cast<int>(std::lround(1.0 / config.lidar_time_interval)));
    result.cut_frame_enabled = config.cut_frame;
    if (config.cut_frame) {
        result.cut_frame_count = std::max(
            1, static_cast<int>(std::lround(
                   config.lidar_time_interval / config.cut_frame_time_interval)));
    }
    return result;
}

}  // namespace batchlio

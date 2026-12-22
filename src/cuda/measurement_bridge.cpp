#include "cuda/measurement_bridge.h"
#include "cuda/cuda_representative_ivox.h"

#include <algorithm>
#include <iostream>
#include <sstream>

namespace batchlio {
namespace {
std::unique_ptr<CudaRepresentativeIvox> gpu;
std::vector<CudaMeasurementInput> inputs;
std::vector<uint8_t> insert_flags;
std::vector<Point3f> snapshot;
constexpr uint8_t kCpuDecision = 2;
struct Counters {
    uint64_t batches = 0, points = 0, small = 0, rebuilds = 0, fallbacks = 0;
} counters;

void FallBack() {
    std::cerr << "[Batch-LIO] " << gpu->LastError()
              << ". Continuing with the representative CPU mirror." << std::endl;
    gpu.reset();
    ++counters.fallbacks;
}
}  // namespace

bool StartCudaMap(const RepresentativeIvoxConfig& config) {
    counters = {};
    gpu.reset(new CudaRepresentativeIvox(config));
    if (!gpu->IsReady()) FallBack();
    return gpu != nullptr;
}

void ResetCudaMap() {
    counters = {};
    insert_flags.clear();
    if (gpu && !gpu->Reset()) FallBack();
}

void SyncCudaMap(const RepresentativeIvox& mirror, const std::vector<Point3f>& points,
                 bool rebuild) {
    if (!gpu) return;
    // Replay retained representatives only after an actual eviction. Rebuilding
    // avoids stale GPU neighbors without adding a second eviction policy.
    if (rebuild) {
        mirror.CopyPoints(snapshot);
        if (!gpu->Reset() || !gpu->AddPoints(snapshot.data(), snapshot.size())) {
            FallBack();
            return;
        }
        ++counters.rebuilds;
    } else if (!gpu->AddPoints(points.data(), points.size())) {
        FallBack();
    }
}

void BeginCudaFrame(std::size_t count) {
    if (gpu) insert_flags.assign(count, kCpuDecision);
    else insert_flags.clear();
}

bool CudaInsertionDecision(std::size_t index, bool& insert) {
    if (index >= insert_flags.size() || insert_flags[index] == kCpuDecision) return false;
    insert = insert_flags[index] != 0;
    return true;
}

bool TryCudaMeasurement(const M3D& rotation, const V3D& position, const M3D& sensor_rotation,
                        const V3D& sensor_translation, AdaptiveResidualThreshold& gate,
                        esekfom::dyn_share_modified<double>& data) {
    if (!gpu) return false;
    const int count = time_seq[k];
    if (count < cuda_min_batch_points) {
        ++counters.small;
        return false;
    }
    const int start = idx + 1;
    inputs.resize(count);
    for (int j = 0; j < count; ++j) {
        const V3D& body = pbody_list[start+j];
        const M3D& cross = crossmat_list[start+j];
        inputs[j].body_point = {float(body.x()), float(body.y()), float(body.z())};
        inputs[j].jacobian_point = {float(cross(2,1)), float(cross(0,2)), float(cross(1,0))};
    }
    CudaMeasurementConfig config;
    for (int r = 0; r < 3; ++r) {
        config.state_position[r] = position[r];
        config.sensor_translation[r] = sensor_translation[r];
        for (int c = 0; c < 3; ++c) {
            config.state_rotation[3*r+c] = rotation(r,c);
            config.sensor_rotation[3*r+c] = sensor_rotation(r,c);
        }
    }
    config.extrinsic_estimation = extrinsic_est_en;
    config.plane_threshold = plane_thr;
    config.match_s = match_s;
    config.max_abs_residual = adaptive_residual_threshold_enabled ? gate.threshold() : 0.;
    config.cauchy_scale = robust_cauchy_scale;
    config.map_filter_size = filter_size_map_min;
    CudaMeasurementResult result;
    auto* flags = insert_flags.data() + start;
    if (!gpu->AccumulateMeasurements(inputs.data(), count, config, &result, nullptr, flags)) {
        std::fill_n(flags, count, kCpuDecision);
        FallBack();
        return false;
    }
    ++counters.batches;
    counters.points += count;
    if (adaptive_residual_threshold_enabled)
        gate.Update(result.residual_squared_sum, result.range_gate_count);
    // A rejected update skips the normal post-update world transform.
    if (!result.valid_count) {
        for (int j = start; j < start+count; ++j)
            pointBodyToWorld(&feats_down_body->points[j], &feats_down_world->points[j]);
        data.valid = false;
        return true;
    }
    data.M_Noise = laser_point_cov;
    data.information_valid = true;
    data.information_rows = static_cast<int>(result.valid_count);
    data.hth = Eigen::Map<const Eigen::Matrix<double, 12, 12, Eigen::RowMajor>>(result.hth);
    data.htz = Eigen::Map<const Eigen::Matrix<double, 12, 1>>(result.htz);
    effct_feat_num += data.information_rows;
    return true;
}

std::string CudaMapReport() {
    std::ostringstream s;
    s << " gpu_active=" << (gpu ? 1 : 0) << " gpu_batches=" << counters.batches
      << " gpu_points=" << counters.points << " small_cpu_batches=" << counters.small
      << " gpu_rebuilds=" << counters.rebuilds << " gpu_fallbacks=" << counters.fallbacks;
    if (gpu) {
        const auto stats = gpu->Stats();
        s << " gpu_voxels=" << stats.voxel_count << " gpu_capacity=" << gpu->config().capacity
          << " gpu_rejected_since_reset=" << stats.rejected_points;
    }
    return s.str();
}
}  // namespace batchlio

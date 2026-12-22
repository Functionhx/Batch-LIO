#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "ivox/representative_ivox.h"

namespace batchlio {

// Fixed-size point-to-plane model shared by the CPU reference path and CUDA.
// Keeping the solver here (without Eigen/PCL types) makes host/device numerical
// equivalence directly testable.
struct PlaneModel {
    int valid = 0;
    float coefficients[4]{};  // normalized [nx, ny, nz, d]
    float max_abs_distance = 0.0f;
};

#if defined(__CUDACC__)
#define BATCH_LIO_HOST_DEVICE __host__ __device__
#else
#define BATCH_LIO_HOST_DEVICE
#endif

namespace detail {

BATCH_LIO_HOST_DEVICE inline float PlaneAbs(float value) {
    return value < 0.0f ? -value : value;
}

BATCH_LIO_HOST_DEVICE inline bool PlaneFinite(float value) {
    // Avoid depending on different host/device overload sets for isfinite.
    constexpr float kMaxFloat = 3.402823466e+38F;
    return value == value && value <= kMaxFloat && value >= -kMaxFloat;
}

}  // namespace detail

// Solve A*n=-1 for the five closest points with a compact column-pivoted
// Householder QR. This follows the historical esti_plane formulation, while
// adding deterministic host/device arithmetic and explicit rank checks.
BATCH_LIO_HOST_DEVICE inline PlaneModel FitPlaneFromNeighbors(
    const NeighborSet& neighbors, float threshold) {
    PlaneModel result;
    if (neighbors.count != kRepresentativeIvoxMaxNeighbors ||
        !(threshold > 0.0f) || !detail::PlaneFinite(threshold)) {
        return result;
    }

    float matrix[kRepresentativeIvoxMaxNeighbors][3];
    float rhs[kRepresentativeIvoxMaxNeighbors];
    int permutation[3] = {0, 1, 2};
    for (int row = 0; row < kRepresentativeIvoxMaxNeighbors; ++row) {
        const Point3f point = neighbors.points[row];
        if (!detail::PlaneFinite(point.x) || !detail::PlaneFinite(point.y) ||
            !detail::PlaneFinite(point.z)) {
            return result;
        }
        matrix[row][0] = point.x;
        matrix[row][1] = point.y;
        matrix[row][2] = point.z;
        rhs[row] = -1.0f;
    }

    float max_diagonal = 0.0f;
    for (int column = 0; column < 3; ++column) {
        int pivot = column;
        float pivot_norm_squared = -1.0f;
        for (int candidate = column; candidate < 3; ++candidate) {
            float norm_squared = 0.0f;
            for (int row = column; row < kRepresentativeIvoxMaxNeighbors; ++row) {
                norm_squared += matrix[row][candidate] * matrix[row][candidate];
            }
            if (norm_squared > pivot_norm_squared) {
                pivot_norm_squared = norm_squared;
                pivot = candidate;
            }
        }
        if (pivot != column) {
            for (int row = 0; row < kRepresentativeIvoxMaxNeighbors; ++row) {
                const float temporary = matrix[row][column];
                matrix[row][column] = matrix[row][pivot];
                matrix[row][pivot] = temporary;
            }
            const int temporary = permutation[column];
            permutation[column] = permutation[pivot];
            permutation[pivot] = temporary;
        }

        float norm_squared = 0.0f;
        for (int row = column; row < kRepresentativeIvoxMaxNeighbors; ++row) {
            norm_squared += matrix[row][column] * matrix[row][column];
        }
        const float norm = sqrtf(norm_squared);
        if (!(norm > 0.0f) || !detail::PlaneFinite(norm)) return result;
        const float alpha = matrix[column][column] >= 0.0f ? -norm : norm;
        float reflector[kRepresentativeIvoxMaxNeighbors]{};
        for (int row = column; row < kRepresentativeIvoxMaxNeighbors; ++row) {
            reflector[row] = matrix[row][column];
        }
        reflector[column] -= alpha;
        float reflector_norm_squared = 0.0f;
        for (int row = column; row < kRepresentativeIvoxMaxNeighbors; ++row) {
            reflector_norm_squared += reflector[row] * reflector[row];
        }
        if (!(reflector_norm_squared > 0.0f) ||
            !detail::PlaneFinite(reflector_norm_squared)) {
            return result;
        }
        const float beta = 2.0f / reflector_norm_squared;
        for (int target = column; target < 3; ++target) {
            float projection = 0.0f;
            for (int row = column; row < kRepresentativeIvoxMaxNeighbors; ++row) {
                projection += reflector[row] * matrix[row][target];
            }
            projection *= beta;
            for (int row = column; row < kRepresentativeIvoxMaxNeighbors; ++row) {
                matrix[row][target] -= reflector[row] * projection;
            }
        }
        float rhs_projection = 0.0f;
        for (int row = column; row < kRepresentativeIvoxMaxNeighbors; ++row) {
            rhs_projection += reflector[row] * rhs[row];
        }
        rhs_projection *= beta;
        for (int row = column; row < kRepresentativeIvoxMaxNeighbors; ++row) {
            rhs[row] -= reflector[row] * rhs_projection;
        }
        matrix[column][column] = alpha;
        for (int row = column + 1; row < kRepresentativeIvoxMaxNeighbors; ++row) {
            matrix[row][column] = 0.0f;
        }
        const float diagonal = detail::PlaneAbs(alpha);
        if (diagonal > max_diagonal) max_diagonal = diagonal;
    }

    float pivoted_solution[3]{};
    const float rank_threshold = max_diagonal * 5.0f * 1.1920928955078125e-7f;
    for (int row = 2; row >= 0; --row) {
        const float diagonal = matrix[row][row];
        if (!(detail::PlaneAbs(diagonal) > rank_threshold)) return result;
        float value = rhs[row];
        for (int column = row + 1; column < 3; ++column) {
            value -= matrix[row][column] * pivoted_solution[column];
        }
        pivoted_solution[row] = value / diagonal;
    }

    float normal[3]{};
    for (int column = 0; column < 3; ++column) {
        normal[permutation[column]] = pivoted_solution[column];
    }
    const float normal_norm = sqrtf(normal[0] * normal[0] + normal[1] * normal[1] +
                                    normal[2] * normal[2]);
    if (!(normal_norm > rank_threshold) || !detail::PlaneFinite(normal_norm)) return result;
    const float inverse_norm = 1.0f / normal_norm;
    result.coefficients[0] = normal[0] * inverse_norm;
    result.coefficients[1] = normal[1] * inverse_norm;
    result.coefficients[2] = normal[2] * inverse_norm;
    result.coefficients[3] = inverse_norm;

    for (int row = 0; row < kRepresentativeIvoxMaxNeighbors; ++row) {
        const Point3f point = neighbors.points[row];
        const float distance = detail::PlaneAbs(result.coefficients[0] * point.x +
                                                result.coefficients[1] * point.y +
                                                result.coefficients[2] * point.z +
                                                result.coefficients[3]);
        if (!detail::PlaneFinite(distance)) return PlaneModel{};
        if (distance > result.max_abs_distance) result.max_abs_distance = distance;
        if (distance > threshold) return PlaneModel{};
    }
    result.valid = 1;
    return result;
}

#undef BATCH_LIO_HOST_DEVICE

struct CudaRepresentativeIvoxStats {
    std::uint64_t voxel_count = 0;
    std::uint64_t accepted_points = 0;
    std::uint64_t rejected_points = 0;
    float last_insert_kernel_ms = 0.0f;
    float last_query_kernel_ms = 0.0f;
    float last_query_end_to_end_ms = 0.0f;
};

constexpr int kCudaMeasurementJacobianColumns = 12;

struct CudaMeasurementInput {
    Point3f body_point{};
    // Vector whose skew matrix is used by Batch-LIO's fixed-extrinsic
    // Jacobian. It is kept separate because the existing deskew path can
    // intentionally differ from body_point after calibration is applied.
    Point3f jacobian_point{};
};

// All matrices are row-major. The structure deliberately contains only POD
// fields so the estimator does not expose Eigen types at the CUDA boundary.
struct CudaMeasurementConfig {
    double state_rotation[9]{};
    double state_position[3]{};
    double sensor_rotation[9]{};
    double sensor_translation[3]{};
    float plane_threshold = 0.1f;
    double match_s = 81.0;
    // <= 0 disables the additional adaptive residual gate.
    double max_abs_residual = 0.0;
    // <= 0 disables Cauchy IRLS weighting.
    double cauchy_scale = 0.0;
    // Batch-LIO map-insertion voxel filter. <= 0 disables the decision output.
    float map_filter_size = 0.0f;
    int extrinsic_estimation = 0;
};

struct CudaMeasurementRow {
    int valid = 0;
    int plane_valid = 0;
    int range_gate_valid = 0;
    int map_insert_allowed = 1;
    Point3f world_point{};
    PlaneModel plane{};
    // Diagnostic copies transfer the entire row. Initialize the alignment
    // gap before the first double instead of copying uninitialized padding.
    std::uint32_t reserved = 0;
    double residual = 0.0;
    double robust_weight = 1.0;
    double h[kCudaMeasurementJacobianColumns]{};
    double z = 0.0;
};

struct CudaMeasurementResult {
    std::uint64_t valid_count = 0;
    std::uint64_t plane_candidate_count = 0;
    std::uint64_t range_gate_count = 0;
    double hth[kCudaMeasurementJacobianColumns * kCudaMeasurementJacobianColumns]{};
    double htz[kCudaMeasurementJacobianColumns]{};
    double residual_squared_sum = 0.0;
    double residual_abs_sum = 0.0;
    double max_abs_residual = 0.0;
    float kernel_ms = 0.0f;
    float end_to_end_ms = 0.0f;
};

class CudaRepresentativeIvox {
public:
    explicit CudaRepresentativeIvox(RepresentativeIvoxConfig config);
    ~CudaRepresentativeIvox();

    CudaRepresentativeIvox(const CudaRepresentativeIvox&) = delete;
    CudaRepresentativeIvox& operator=(const CudaRepresentativeIvox&) = delete;
    CudaRepresentativeIvox(CudaRepresentativeIvox&&) noexcept;
    CudaRepresentativeIvox& operator=(CudaRepresentativeIvox&&) noexcept;

    static bool IsCompiled();
    static bool RuntimeAvailable(std::string* reason = nullptr);

    bool IsReady() const;
    const std::string& LastError() const;
    const RepresentativeIvoxConfig& config() const;

    bool Reset();
    bool AddPoints(const Point3f* points, std::size_t count);
    bool Query(const Point3f* queries, std::size_t count, NeighborSet* results);
    // Fused query + plane fit. Only the compact plane model crosses PCIe;
    // callers that need raw neighbors can continue using Query().
    bool QueryPlanes(const Point3f* queries, std::size_t count, float plane_threshold,
                     PlaneModel* results);
    // Transform -> hash query -> plane -> residual/Jacobian -> deterministic
    // H^T H/H^T z reduction. Per-point rows are optional diagnostics; the
    // normal production path transfers only CudaMeasurementResult.
    bool AccumulateMeasurements(const CudaMeasurementInput* inputs, std::size_t count,
                                const CudaMeasurementConfig& config,
                                CudaMeasurementResult* result,
                                CudaMeasurementRow* diagnostic_rows = nullptr,
                                std::uint8_t* map_insert_flags = nullptr);
    CudaRepresentativeIvoxStats Stats() const;

private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace batchlio

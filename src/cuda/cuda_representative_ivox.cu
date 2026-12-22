#include "cuda/cuda_representative_ivox.h"

#include <cuda_runtime.h>

#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <limits>
#include <sstream>
#include <type_traits>
#include <utility>

namespace batchlio {
namespace {

constexpr int kEmpty = 0;
constexpr int kOccupied = 2;
constexpr int kQueryThreads = 128;
constexpr int kMeasurementMatrixElements =
    kCudaMeasurementJacobianColumns * kCudaMeasurementJacobianColumns;
constexpr int kMeasurementReductionThreads = 256;

static_assert(std::is_trivially_copyable<Point3f>::value, "Point3f must be CUDA-copyable");
static_assert(std::is_trivially_copyable<NeighborSet>::value, "NeighborSet must be CUDA-copyable");
static_assert(std::is_trivially_copyable<PlaneModel>::value, "PlaneModel must be CUDA-copyable");
static_assert(std::is_trivially_copyable<CudaMeasurementInput>::value,
              "CudaMeasurementInput must be CUDA-copyable");
static_assert(std::is_trivially_copyable<CudaMeasurementConfig>::value,
              "CudaMeasurementConfig must be CUDA-copyable");
static_assert(offsetof(CudaMeasurementRow, residual) ==
              offsetof(CudaMeasurementRow, reserved) + sizeof(std::uint32_t),
              "CUDA diagnostic row must not contain a padding gap before residual");
static_assert(std::is_trivially_copyable<CudaMeasurementRow>::value,
              "CudaMeasurementRow must be CUDA-copyable");
static_assert(std::is_trivially_copyable<CudaMeasurementResult>::value,
              "CudaMeasurementResult must be CUDA-copyable");

struct DeviceTable {
    int4* keys = nullptr;                 // xyz = signed voxel key, w = occupancy
    unsigned int* counts = nullptr;       // representative count for each slot
    Point3f* points = nullptr;            // [slot * max_points_per_voxel + point]
    unsigned long long* counters = nullptr;
    std::size_t slot_count = 0;
    std::size_t voxel_capacity = 0;
    int max_points_per_voxel = 0;
    int nearby_type = 0;
    float resolution = 0.0f;
    float inv_resolution = 0.0f;
    float max_squared_range = 0.0f;
};

__host__ std::size_t NextPowerOfTwo(std::size_t value) {
    if (value <= 1) return 1;
    --value;
    for (std::size_t shift = 1; shift < sizeof(std::size_t) * CHAR_BIT; shift <<= 1U) {
        value |= value >> shift;
    }
    return value + 1;
}

__host__ __device__ inline std::uint64_t Mix64(std::uint64_t value) {
    value ^= value >> 30U;
    value *= 0xbf58476d1ce4e5b9ULL;
    value ^= value >> 27U;
    value *= 0x94d049bb133111ebULL;
    value ^= value >> 31U;
    return value;
}

__device__ inline std::size_t HashKey(int x, int y, int z, std::size_t mask) {
    std::uint64_t value = static_cast<std::uint32_t>(x);
    value = Mix64(value ^ (static_cast<std::uint64_t>(static_cast<std::uint32_t>(y)) << 1U));
    value = Mix64(value ^ (static_cast<std::uint64_t>(static_cast<std::uint32_t>(z)) << 32U));
    return static_cast<std::size_t>(value) & mask;
}

__device__ inline bool SamePointDevice(const Point3f& lhs, const Point3f& rhs) {
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.z == rhs.z;
}

__device__ inline bool PointLessDevice(const Point3f& lhs, const Point3f& rhs) {
    if (lhs.x != rhs.x) return lhs.x < rhs.x;
    if (lhs.y != rhs.y) return lhs.y < rhs.y;
    return lhs.z < rhs.z;
}

__device__ inline float SquaredDistanceDevice(const Point3f& lhs, const Point3f& rhs) {
    const float dx = lhs.x - rhs.x;
    const float dy = lhs.y - rhs.y;
    const float dz = lhs.z - rhs.z;
    return dx * dx + dy * dy + dz * dz;
}

__device__ inline bool PositionToKeyDevice(const Point3f& point, float inv_resolution,
                                           int& x, int& y, int& z) {
    if (!isfinite(point.x) || !isfinite(point.y) || !isfinite(point.z)) return false;
    const float sx = floorf(point.x * inv_resolution);
    const float sy = floorf(point.y * inv_resolution);
    const float sz = floorf(point.z * inv_resolution);
    constexpr float kIntMinAsFloat = -2147483648.0f;
    constexpr float kIntMaxExclusiveAsFloat = 2147483648.0f;
    if (sx < kIntMinAsFloat || sx >= kIntMaxExclusiveAsFloat ||
        sy < kIntMinAsFloat || sy >= kIntMaxExclusiveAsFloat ||
        sz < kIntMinAsFloat || sz >= kIntMaxExclusiveAsFloat) {
        return false;
    }
    x = static_cast<int>(sx);
    y = static_cast<int>(sy);
    z = static_cast<int>(sz);
    return true;
}

__device__ inline float RepresentativeScoreDevice(int key_x, int key_y, int key_z,
                                                   float resolution, const Point3f& point) {
    const Point3f center{(static_cast<float>(key_x) + 0.5f) * resolution,
                         (static_cast<float>(key_y) + 0.5f) * resolution,
                         (static_cast<float>(key_z) + 0.5f) * resolution};
    return SquaredDistanceDevice(point, center);
}

__device__ inline bool RepresentativeLessDevice(int key_x, int key_y, int key_z,
                                                float resolution,
                                                const Point3f& lhs, const Point3f& rhs) {
    const float lhs_score = RepresentativeScoreDevice(key_x, key_y, key_z, resolution, lhs);
    const float rhs_score = RepresentativeScoreDevice(key_x, key_y, key_z, resolution, rhs);
    if (lhs_score != rhs_score) return lhs_score < rhs_score;
    return PointLessDevice(lhs, rhs);
}

__device__ inline bool CreateVoxel(DeviceTable table, std::size_t slot,
                                   int key_x, int key_y, int key_z,
                                   const Point3f& point) {
    if (table.counters[0] >= table.voxel_capacity) return false;
    int4& key = table.keys[slot];
    key.x = key_x;
    key.y = key_y;
    key.z = key_z;
    key.w = kOccupied;
    table.counts[slot] = 1U;
    table.points[slot * static_cast<std::size_t>(table.max_points_per_voxel)] = point;
    ++table.counters[0];
    ++table.counters[1];
    return true;
}

__global__ void InsertPointsKernel(DeviceTable table, const Point3f* input, std::size_t count) {
    // Applying updates in one
    // deterministic device thread makes the retained representative set exactly
    // reproducible and avoids lock-order effects; KNN remains fully parallel.
    if (blockIdx.x != 0 || threadIdx.x != 0) return;

    const std::size_t mask = table.slot_count - 1U;
    for (std::size_t input_index = 0; input_index < count; ++input_index) {
        const Point3f point = input[input_index];
        int key_x = 0;
        int key_y = 0;
        int key_z = 0;
        if (!PositionToKeyDevice(point, table.inv_resolution, key_x, key_y, key_z)) {
            ++table.counters[2];
            continue;
        }

        std::size_t slot = HashKey(key_x, key_y, key_z, mask);
        bool handled = false;
        for (std::size_t probe = 0; probe < table.slot_count; ++probe) {
            int4& key = table.keys[slot];
            if (key.w == kEmpty) {
                if (!CreateVoxel(table, slot, key_x, key_y, key_z, point)) {
                    ++table.counters[2];
                }
                handled = true;
                break;
            }

            if (key.w == kOccupied && key.x == key_x && key.y == key_y && key.z == key_z) {
                unsigned int voxel_count = table.counts[slot];
                const unsigned int target_count = static_cast<unsigned int>(
                    table.max_points_per_voxel);
                if (voxel_count > target_count) {
                    voxel_count = target_count;
                    table.counts[slot] = target_count;
                }
                Point3f* representatives =
                    table.points + slot * static_cast<std::size_t>(table.max_points_per_voxel);
                bool duplicate = false;
                for (unsigned int j = 0; j < voxel_count; ++j) {
                    if (SamePointDevice(representatives[j], point)) {
                        duplicate = true;
                        break;
                    }
                }
                if (duplicate) {
                    handled = true;
                    break;
                }

                if (voxel_count < target_count) {
                    representatives[voxel_count] = point;
                    table.counts[slot] = voxel_count + 1U;
                    ++table.counters[1];
                    handled = true;
                    break;
                }

                unsigned int worst = 0;
                for (unsigned int j = 1; j < voxel_count; ++j) {
                    if (RepresentativeLessDevice(key_x, key_y, key_z, table.resolution,
                                                 representatives[worst], representatives[j])) {
                        worst = j;
                    }
                }
                if (RepresentativeLessDevice(key_x, key_y, key_z, table.resolution,
                                             point, representatives[worst])) {
                    representatives[worst] = point;
                    ++table.counters[1];
                }
                handled = true;
                break;
            }
            slot = (slot + 1U) & mask;
        }
        if (!handled) ++table.counters[2];
    }
}

__device__ inline bool IncludeNeighborOffset(int nearby_type, int dx, int dy, int dz) {
    const int manhattan = abs(dx) + abs(dy) + abs(dz);
    return nearby_type == 26 ||
           (nearby_type == 18 && manhattan <= 2) ||
           (nearby_type == 6 && manhattan <= 1) ||
           (nearby_type == 0 && manhattan == 0);
}

__device__ inline bool CandidateLess(float lhs_distance, const Point3f& lhs,
                                     float rhs_distance, const Point3f& rhs) {
    if (lhs_distance != rhs_distance) return lhs_distance < rhs_distance;
    return PointLessDevice(lhs, rhs);
}

__device__ inline void InsertCandidate(NeighborSet& result, const Point3f& point, float distance) {
    int insert_at = result.count;
    if (result.count == kRepresentativeIvoxMaxNeighbors) {
        const int last = kRepresentativeIvoxMaxNeighbors - 1;
        if (!CandidateLess(distance, point, result.squared_distances[last], result.points[last])) return;
        insert_at = last;
    } else {
        ++result.count;
    }

    while (insert_at > 0 &&
           CandidateLess(distance, point, result.squared_distances[insert_at - 1],
                         result.points[insert_at - 1])) {
        if (insert_at < kRepresentativeIvoxMaxNeighbors) {
            result.points[insert_at] = result.points[insert_at - 1];
            result.squared_distances[insert_at] = result.squared_distances[insert_at - 1];
        }
        --insert_at;
    }
    result.points[insert_at] = point;
    result.squared_distances[insert_at] = distance;
}

__device__ inline void QueryOne(DeviceTable table, const Point3f& query, NeighborSet& result) {
    result.count = 0;
    for (int i = 0; i < kRepresentativeIvoxMaxNeighbors; ++i) {
        result.points[i].x = 0.0f;
        result.points[i].y = 0.0f;
        result.points[i].z = 0.0f;
        result.squared_distances[i] = 0.0f;
    }

    int center_x = 0;
    int center_y = 0;
    int center_z = 0;
    if (!PositionToKeyDevice(query, table.inv_resolution, center_x, center_y, center_z)) return;

    const std::size_t mask = table.slot_count - 1U;
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                if (!IncludeNeighborOffset(table.nearby_type, dx, dy, dz)) continue;
                const long long candidate_x = static_cast<long long>(center_x) + dx;
                const long long candidate_y = static_cast<long long>(center_y) + dy;
                const long long candidate_z = static_cast<long long>(center_z) + dz;
                if (candidate_x < INT_MIN || candidate_x > INT_MAX ||
                    candidate_y < INT_MIN || candidate_y > INT_MAX ||
                    candidate_z < INT_MIN || candidate_z > INT_MAX) {
                    continue;
                }
                const int key_x = static_cast<int>(candidate_x);
                const int key_y = static_cast<int>(candidate_y);
                const int key_z = static_cast<int>(candidate_z);
                std::size_t slot = HashKey(key_x, key_y, key_z, mask);

                for (std::size_t probe = 0; probe < table.slot_count; ++probe) {
                    const int4 key = table.keys[slot];
                    if (key.w == kEmpty) break;
                    if (key.w == kOccupied && key.x == key_x && key.y == key_y && key.z == key_z) {
                        const unsigned int voxel_count = table.counts[slot];
                        const unsigned int visible_count = min(
                            voxel_count, static_cast<unsigned int>(
                                table.max_points_per_voxel));
                        const Point3f* representatives =
                            table.points + slot * static_cast<std::size_t>(table.max_points_per_voxel);
                        for (unsigned int j = 0; j < visible_count; ++j) {
                            const float distance = SquaredDistanceDevice(representatives[j], query);
                            if (distance < table.max_squared_range) {
                                InsertCandidate(result, representatives[j], distance);
                            }
                        }
                        break;
                    }
                    slot = (slot + 1U) & mask;
                }
            }
        }
    }
}

__global__ void QueryKernel(DeviceTable table, const Point3f* queries,
                            std::size_t count, NeighborSet* results) {
    const std::size_t query_index = blockIdx.x * blockDim.x + threadIdx.x;
    if (query_index >= count) return;
    QueryOne(table, queries[query_index], results[query_index]);
}

__global__ void QueryPlaneKernel(DeviceTable table, const Point3f* queries,
                                 std::size_t count, float plane_threshold,
                                 PlaneModel* results) {
    const std::size_t query_index = blockIdx.x * blockDim.x + threadIdx.x;
    if (query_index >= count) return;
    NeighborSet neighbors;
    QueryOne(table, queries[query_index], neighbors);
    results[query_index] = FitPlaneFromNeighbors(neighbors, plane_threshold);
}

__device__ inline void MatrixVector(const double matrix[9], const double vector[3],
                                    double result[3]) {
    for (int row = 0; row < 3; ++row) {
        result[row] = matrix[row * 3] * vector[0] +
                      matrix[row * 3 + 1] * vector[1] +
                      matrix[row * 3 + 2] * vector[2];
    }
}

__device__ inline void TransposeMatrixVector(const double matrix[9], const double vector[3],
                                             double result[3]) {
    for (int column = 0; column < 3; ++column) {
        result[column] = matrix[column] * vector[0] +
                         matrix[3 + column] * vector[1] +
                         matrix[6 + column] * vector[2];
    }
}

__device__ inline void CrossProduct(const double lhs[3], const double rhs[3],
                                    double result[3]) {
    result[0] = lhs[1] * rhs[2] - lhs[2] * rhs[1];
    result[1] = lhs[2] * rhs[0] - lhs[0] * rhs[2];
    result[2] = lhs[0] * rhs[1] - lhs[1] * rhs[0];
}

__global__ void MeasurementRowsKernel(DeviceTable table,
                                      const CudaMeasurementInput* inputs,
                                      std::size_t count,
                                      CudaMeasurementConfig config,
                                      CudaMeasurementRow* rows,
                                      std::uint8_t* map_insert_flags) {
    const std::size_t index = blockIdx.x * blockDim.x + threadIdx.x;
    if (index >= count) return;
    CudaMeasurementRow row{};
    const CudaMeasurementInput input = inputs[index];
    const double body[3] = {static_cast<double>(input.body_point.x),
                            static_cast<double>(input.body_point.y),
                            static_cast<double>(input.body_point.z)};
    double point_imu[3]{};
    MatrixVector(config.sensor_rotation, body, point_imu);
    for (int axis = 0; axis < 3; ++axis) point_imu[axis] += config.sensor_translation[axis];
    double world[3]{};
    MatrixVector(config.state_rotation, point_imu, world);
    for (int axis = 0; axis < 3; ++axis) world[axis] += config.state_position[axis];
    row.world_point = Point3f{static_cast<float>(world[0]), static_cast<float>(world[1]),
                              static_cast<float>(world[2])};

    NeighborSet neighbors;
    QueryOne(table, row.world_point, neighbors);
    if (config.map_filter_size > 0.0f && neighbors.count > 0) {
        const float inverse_filter = 1.0f / config.map_filter_size;
        const Point3f center{
            (floorf(row.world_point.x * inverse_filter) + 0.5f) * config.map_filter_size,
            (floorf(row.world_point.y * inverse_filter) + 0.5f) * config.map_filter_size,
            (floorf(row.world_point.z * inverse_filter) + 0.5f) * config.map_filter_size};
        const float half_filter = 0.5f * config.map_filter_size;
        for (int neighbor = 0; neighbor < neighbors.count; ++neighbor) {
            const Point3f point = neighbors.points[neighbor];
            if (fabsf(point.x - center.x) < half_filter &&
                fabsf(point.y - center.y) < half_filter &&
                fabsf(point.z - center.z) < half_filter) {
                row.map_insert_allowed = 0;
                break;
            }
        }
    }
    map_insert_flags[index] = static_cast<std::uint8_t>(row.map_insert_allowed != 0);
    row.plane = FitPlaneFromNeighbors(neighbors, config.plane_threshold);
    row.plane_valid = row.plane.valid;
    if (!row.plane.valid) {
        rows[index] = row;
        return;
    }

    const float gate_residual = row.plane.coefficients[0] * row.world_point.x +
                                row.plane.coefficients[1] * row.world_point.y +
                                row.plane.coefficients[2] * row.world_point.z +
                                row.plane.coefficients[3];
    const double normal[3] = {static_cast<double>(row.plane.coefficients[0]),
                              static_cast<double>(row.plane.coefficients[1]),
                              static_cast<double>(row.plane.coefficients[2])};
    row.residual = normal[0] * static_cast<double>(row.world_point.x) +
                   normal[1] * static_cast<double>(row.world_point.y) +
                   normal[2] * static_cast<double>(row.world_point.z) +
                   static_cast<double>(row.plane.coefficients[3]);
    const double body_norm = sqrt(body[0] * body[0] + body[1] * body[1] + body[2] * body[2]);
    const double gate_residual_abs = fabs(static_cast<double>(gate_residual));
    if (!(body_norm > config.match_s * gate_residual_abs * gate_residual_abs)) {
        rows[index] = row;
        return;
    }
    row.range_gate_valid = 1;
    if (config.max_abs_residual > 0.0 && fabs(row.residual) > config.max_abs_residual) {
        rows[index] = row;
        return;
    }

    double c[3]{};
    TransposeMatrixVector(config.state_rotation, normal, c);
    double rotation_jacobian[3]{};
    if (config.extrinsic_estimation != 0) {
        double lidar_rotation_normal[3]{};
        const double body_point[3] = {body[0], body[1], body[2]};
        CrossProduct(point_imu, c, rotation_jacobian);
        TransposeMatrixVector(config.sensor_rotation, c, lidar_rotation_normal);
        double extrinsic_rotation_jacobian[3]{};
        CrossProduct(body_point, lidar_rotation_normal, extrinsic_rotation_jacobian);
        for (int axis = 0; axis < 3; ++axis) {
            row.h[axis] = normal[axis];
            row.h[3 + axis] = rotation_jacobian[axis];
            row.h[6 + axis] = extrinsic_rotation_jacobian[axis];
            row.h[9 + axis] = c[axis];
        }
    } else {
        const double jacobian_point[3] = {
            static_cast<double>(input.jacobian_point.x),
            static_cast<double>(input.jacobian_point.y),
            static_cast<double>(input.jacobian_point.z)};
        CrossProduct(jacobian_point, c, rotation_jacobian);
        for (int axis = 0; axis < 3; ++axis) {
            row.h[axis] = normal[axis];
            row.h[3 + axis] = rotation_jacobian[axis];
        }
    }
    row.z = -row.residual;
    if (config.cauchy_scale > 0.0) {
        const double ratio = row.residual / config.cauchy_scale;
        row.robust_weight = 1.0 / (1.0 + ratio * ratio);
        const double square_root_weight = sqrt(row.robust_weight);
        for (int column = 0; column < kCudaMeasurementJacobianColumns; ++column) {
            row.h[column] *= square_root_weight;
        }
        row.z *= square_root_weight;
    }
    row.valid = 1;
    rows[index] = row;
}

__global__ void ReduceMeasurementKernel(const CudaMeasurementRow* rows,
                                        std::size_t count,
                                        CudaMeasurementResult* result) {
    if (blockIdx.x != 0) return;
    const int output = static_cast<int>(threadIdx.x);

    // Assign one thread to each information-matrix/vector element. Every
    // thread visits rows in the original increasing order, so this removes the
    // single-thread bottleneck without changing the floating-point summation
    // order of an individual output element.
    if (output < kMeasurementMatrixElements) {
        const int lhs = output / kCudaMeasurementJacobianColumns;
        const int rhs = output % kCudaMeasurementJacobianColumns;
        double sum = 0.0;
        for (std::size_t index = 0; index < count; ++index) {
            const CudaMeasurementRow& row = rows[index];
            if (row.valid != 0) sum += row.h[lhs] * row.h[rhs];
        }
        result->hth[output] = sum;
        return;
    }

    const int htz_column = output - kMeasurementMatrixElements;
    if (htz_column >= 0 && htz_column < kCudaMeasurementJacobianColumns) {
        double sum = 0.0;
        for (std::size_t index = 0; index < count; ++index) {
            const CudaMeasurementRow& row = rows[index];
            if (row.valid != 0) sum += row.h[htz_column] * row.z;
        }
        result->htz[htz_column] = sum;
        return;
    }

    if (output == kMeasurementMatrixElements + kCudaMeasurementJacobianColumns) {
        std::uint64_t valid_count = 0;
        std::uint64_t plane_candidate_count = 0;
        std::uint64_t range_gate_count = 0;
        double residual_squared_sum = 0.0;
        double residual_abs_sum = 0.0;
        double max_abs_residual = 0.0;
        for (std::size_t index = 0; index < count; ++index) {
            const CudaMeasurementRow& row = rows[index];
            if (row.plane_valid != 0) ++plane_candidate_count;
            if (row.range_gate_valid != 0) {
                ++range_gate_count;
                const double residual_abs = fabs(row.residual);
                residual_squared_sum += row.residual * row.residual;
                residual_abs_sum += residual_abs;
                if (residual_abs > max_abs_residual) max_abs_residual = residual_abs;
            }
            if (row.valid != 0) ++valid_count;
        }
        result->valid_count = valid_count;
        result->plane_candidate_count = plane_candidate_count;
        result->range_gate_count = range_gate_count;
        result->residual_squared_sum = residual_squared_sum;
        result->residual_abs_sum = residual_abs_sum;
        result->max_abs_residual = max_abs_residual;
        result->kernel_ms = 0.0f;
        result->end_to_end_ms = 0.0f;
    }
}

}  // namespace

class CudaRepresentativeIvox::Impl {
public:
    explicit Impl(RepresentativeIvoxConfig value) : config(std::move(value)) {
        RepresentativeIvox::ValidateConfig(config);
        Initialize();
    }

    ~Impl() { Release(); }

    bool Check(cudaError_t status, const char* operation) {
        if (status == cudaSuccess) return true;
        std::ostringstream stream_message;
        stream_message << operation << ": " << cudaGetErrorString(status);
        error = stream_message.str();
        ready = false;
        return false;
    }

    void Initialize() {
        std::string runtime_reason;
        if (!CudaRepresentativeIvox::RuntimeAvailable(&runtime_reason)) {
            error = runtime_reason;
            return;
        }

        if (config.capacity > std::numeric_limits<std::size_t>::max() / (4U * sizeof(Point3f) * kRepresentativeIvoxMaxPointsPerVoxel)) {
            error = "CUDA representative iVox capacity is too large";
            return;
        }
        if (config.adaptive_density) {
            error = "adaptive density requires the CPU map";
            return;
        }
        table.slot_count = NextPowerOfTwo(std::max<std::size_t>(16U, config.capacity * 2U));
        table.voxel_capacity = config.capacity;
        table.max_points_per_voxel = config.max_points_per_voxel;
        table.nearby_type = static_cast<int>(config.nearby_type);
        table.resolution = config.resolution;
        table.inv_resolution = 1.0f / config.resolution;
        table.max_squared_range = config.max_range * config.max_range;

        if (!Check(cudaStreamCreateWithFlags(&stream, cudaStreamNonBlocking), "cudaStreamCreateWithFlags") ||
            !Check(cudaEventCreate(&start_event), "cudaEventCreate(start)") ||
            !Check(cudaEventCreate(&stop_event), "cudaEventCreate(stop)") ||
            !Check(cudaMalloc(reinterpret_cast<void**>(&table.keys), table.slot_count * sizeof(int4)),
                   "cudaMalloc(keys)") ||
            !Check(cudaMalloc(reinterpret_cast<void**>(&table.counts),
                              table.slot_count * sizeof(unsigned int)), "cudaMalloc(counts)") ||
            !Check(cudaMalloc(reinterpret_cast<void**>(&table.points),
                              table.slot_count * static_cast<std::size_t>(table.max_points_per_voxel) *
                                  sizeof(Point3f)), "cudaMalloc(points)") ||
            !Check(cudaMalloc(reinterpret_cast<void**>(&table.counters),
                              3U * sizeof(unsigned long long)), "cudaMalloc(counters)")) {
            Release();
            return;
        }
        ready = true;
        if (!Reset()) Release();
    }

    bool Reset() {
        if (!ready) return false;
        if (!Check(cudaMemsetAsync(table.keys, 0, table.slot_count * sizeof(int4), stream),
                   "cudaMemsetAsync(keys)") ||
            !Check(cudaMemsetAsync(table.counts, 0, table.slot_count * sizeof(unsigned int), stream),
                   "cudaMemsetAsync(counts)") ||
            !Check(cudaMemsetAsync(table.counters, 0, 3U * sizeof(unsigned long long), stream),
                   "cudaMemsetAsync(counters)") ||
            !Check(cudaStreamSynchronize(stream), "cudaStreamSynchronize(reset)")) {
            return false;
        }
        last_insert_kernel_ms = 0.0f;
        last_query_kernel_ms = 0.0f;
        error.clear();
        return true;
    }

    bool EnsureInsertCapacity(std::size_t count) {
        if (count <= insert_capacity) return true;
        Point3f* replacement = nullptr;
        if (!Check(cudaMalloc(reinterpret_cast<void**>(&replacement), count * sizeof(Point3f)),
                   "cudaMalloc(insert buffer)")) return false;
        if (insert_buffer != nullptr) cudaFree(insert_buffer);
        insert_buffer = replacement;
        insert_capacity = count;
        return true;
    }

    bool EnsureQueryCapacity(std::size_t count) {
        if (count <= query_capacity) return true;
        Point3f* replacement_queries = nullptr;
        NeighborSet* replacement_results = nullptr;
        if (!Check(cudaMalloc(reinterpret_cast<void**>(&replacement_queries), count * sizeof(Point3f)),
                   "cudaMalloc(query buffer)")) return false;
        if (!Check(cudaMalloc(reinterpret_cast<void**>(&replacement_results), count * sizeof(NeighborSet)),
                   "cudaMalloc(result buffer)")) {
            cudaFree(replacement_queries);
            return false;
        }
        if (query_buffer != nullptr) cudaFree(query_buffer);
        if (result_buffer != nullptr) cudaFree(result_buffer);
        query_buffer = replacement_queries;
        result_buffer = replacement_results;
        query_capacity = count;
        return true;
    }

    bool EnsurePlaneCapacity(std::size_t count) {
        if (count <= plane_capacity) return true;
        PlaneModel* replacement = nullptr;
        if (!Check(cudaMalloc(reinterpret_cast<void**>(&replacement),
                              count * sizeof(PlaneModel)),
                   "cudaMalloc(plane result buffer)")) return false;
        if (plane_result_buffer != nullptr) cudaFree(plane_result_buffer);
        plane_result_buffer = replacement;
        plane_capacity = count;
        return true;
    }

    bool EnsureMeasurementCapacity(std::size_t count) {
        if (measurement_result_buffer == nullptr &&
            !Check(cudaMalloc(reinterpret_cast<void**>(&measurement_result_buffer),
                              sizeof(CudaMeasurementResult)),
                   "cudaMalloc(measurement result)")) {
            return false;
        }
        if (count <= measurement_capacity) return true;
        CudaMeasurementInput* replacement_inputs = nullptr;
        CudaMeasurementRow* replacement_rows = nullptr;
        std::uint8_t* replacement_flags = nullptr;
        if (!Check(cudaMalloc(reinterpret_cast<void**>(&replacement_inputs),
                              count * sizeof(CudaMeasurementInput)),
                   "cudaMalloc(measurement input)")) {
            return false;
        }
        if (!Check(cudaMalloc(reinterpret_cast<void**>(&replacement_rows),
                              count * sizeof(CudaMeasurementRow)),
                   "cudaMalloc(measurement rows)")) {
            cudaFree(replacement_inputs);
            return false;
        }
        if (!Check(cudaMalloc(reinterpret_cast<void**>(&replacement_flags),
                              count * sizeof(std::uint8_t)),
                   "cudaMalloc(map insertion flags)")) {
            cudaFree(replacement_inputs);
            cudaFree(replacement_rows);
            return false;
        }
        if (measurement_input_buffer != nullptr) cudaFree(measurement_input_buffer);
        if (measurement_row_buffer != nullptr) cudaFree(measurement_row_buffer);
        if (map_insert_flag_buffer != nullptr) cudaFree(map_insert_flag_buffer);
        measurement_input_buffer = replacement_inputs;
        measurement_row_buffer = replacement_rows;
        map_insert_flag_buffer = replacement_flags;
        measurement_capacity = count;
        return true;
    }

    bool AddPoints(const Point3f* points, std::size_t count) {
        if (!ready) return false;
        if (count == 0) return true;
        if (points == nullptr) {
            error = "CudaRepresentativeIvox::AddPoints received a null pointer";
            return false;
        }
        if (!EnsureInsertCapacity(count) ||
            !Check(cudaMemcpyAsync(insert_buffer, points, count * sizeof(Point3f),
                                   cudaMemcpyHostToDevice, stream), "cudaMemcpyAsync(insert input)") ||
            !Check(cudaEventRecord(start_event, stream), "cudaEventRecord(insert start)")) {
            return false;
        }

        InsertPointsKernel<<<1, 1, 0, stream>>>(table, insert_buffer, count);
        if (!Check(cudaGetLastError(), "InsertPointsKernel launch") ||
            !Check(cudaEventRecord(stop_event, stream), "cudaEventRecord(insert stop)") ||
            !Check(cudaEventSynchronize(stop_event), "cudaEventSynchronize(insert)")) {
            return false;
        }
        if (!Check(cudaEventElapsedTime(&last_insert_kernel_ms, start_event, stop_event),
                   "cudaEventElapsedTime(insert)")) return false;
        error.clear();
        return true;
    }

    bool Query(const Point3f* queries, std::size_t count, NeighborSet* results) {
        if (!ready) return false;
        if (count == 0) return true;
        if (queries == nullptr || results == nullptr) {
            error = "CudaRepresentativeIvox::Query received a null pointer";
            return false;
        }
        const auto wall_start = std::chrono::steady_clock::now();
        if (!EnsureQueryCapacity(count) ||
            !Check(cudaMemcpyAsync(query_buffer, queries, count * sizeof(Point3f),
                                   cudaMemcpyHostToDevice, stream), "cudaMemcpyAsync(query input)") ||
            !Check(cudaEventRecord(start_event, stream), "cudaEventRecord(query start)")) {
            return false;
        }

        const unsigned int blocks = static_cast<unsigned int>((count + kQueryThreads - 1U) / kQueryThreads);
        QueryKernel<<<blocks, kQueryThreads, 0, stream>>>(table, query_buffer, count, result_buffer);
        if (!Check(cudaGetLastError(), "QueryKernel launch") ||
            !Check(cudaEventRecord(stop_event, stream), "cudaEventRecord(query stop)") ||
            !Check(cudaMemcpyAsync(results, result_buffer, count * sizeof(NeighborSet),
                                   cudaMemcpyDeviceToHost, stream), "cudaMemcpyAsync(query output)") ||
            !Check(cudaStreamSynchronize(stream), "cudaStreamSynchronize(query)")) {
            return false;
        }
        if (!Check(cudaEventElapsedTime(&last_query_kernel_ms, start_event, stop_event),
                   "cudaEventElapsedTime(query)")) return false;
        last_query_end_to_end_ms = static_cast<float>(
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - wall_start).count());
        error.clear();
        return true;
    }

    bool QueryPlanes(const Point3f* queries, std::size_t count, float plane_threshold,
                     PlaneModel* results) {
        if (!ready) return false;
        if (count == 0) return true;
        if (queries == nullptr || results == nullptr) {
            error = "CudaRepresentativeIvox::QueryPlanes received a null pointer";
            return false;
        }
        if (!(plane_threshold > 0.0f) || !std::isfinite(plane_threshold)) {
            error = "CudaRepresentativeIvox::QueryPlanes requires a finite positive threshold";
            return false;
        }
        const auto wall_start = std::chrono::steady_clock::now();
        if (!EnsureQueryCapacity(count) || !EnsurePlaneCapacity(count) ||
            !Check(cudaMemcpyAsync(query_buffer, queries, count * sizeof(Point3f),
                                   cudaMemcpyHostToDevice, stream),
                   "cudaMemcpyAsync(plane query input)") ||
            !Check(cudaEventRecord(start_event, stream), "cudaEventRecord(plane start)")) {
            return false;
        }
        const unsigned int blocks =
            static_cast<unsigned int>((count + kQueryThreads - 1U) / kQueryThreads);
        QueryPlaneKernel<<<blocks, kQueryThreads, 0, stream>>>(
            table, query_buffer, count, plane_threshold, plane_result_buffer);
        if (!Check(cudaGetLastError(), "QueryPlaneKernel launch") ||
            !Check(cudaEventRecord(stop_event, stream), "cudaEventRecord(plane stop)") ||
            !Check(cudaMemcpyAsync(results, plane_result_buffer, count * sizeof(PlaneModel),
                                   cudaMemcpyDeviceToHost, stream),
                   "cudaMemcpyAsync(plane output)") ||
            !Check(cudaStreamSynchronize(stream), "cudaStreamSynchronize(plane query)")) {
            return false;
        }
        if (!Check(cudaEventElapsedTime(&last_query_kernel_ms, start_event, stop_event),
                   "cudaEventElapsedTime(plane query)")) return false;
        last_query_end_to_end_ms = static_cast<float>(
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - wall_start).count());
        error.clear();
        return true;
    }

    bool AccumulateMeasurements(const CudaMeasurementInput* inputs, std::size_t count,
                                const CudaMeasurementConfig& measurement_config,
                                CudaMeasurementResult* result,
                                CudaMeasurementRow* diagnostic_rows,
                                std::uint8_t* map_insert_flags) {
        if (!ready) return false;
        if (count == 0) {
            if (result != nullptr) *result = CudaMeasurementResult{};
            return result != nullptr;
        }
        if (inputs == nullptr || result == nullptr) {
            error = "CudaRepresentativeIvox::AccumulateMeasurements received a null pointer";
            return false;
        }
        if (!(measurement_config.plane_threshold > 0.0f) ||
            !std::isfinite(measurement_config.plane_threshold) ||
            !(measurement_config.match_s > 0.0) || !std::isfinite(measurement_config.match_s) ||
            !std::isfinite(measurement_config.max_abs_residual) ||
            !std::isfinite(measurement_config.cauchy_scale) ||
            !std::isfinite(measurement_config.map_filter_size)) {
            error = "invalid CUDA measurement thresholds";
            return false;
        }
        for (double value : measurement_config.state_rotation) {
            if (!std::isfinite(value)) {
                error = "non-finite CUDA state rotation";
                return false;
            }
        }
        for (double value : measurement_config.state_position) {
            if (!std::isfinite(value)) {
                error = "non-finite CUDA state position";
                return false;
            }
        }
        for (double value : measurement_config.sensor_rotation) {
            if (!std::isfinite(value)) {
                error = "non-finite CUDA sensor rotation";
                return false;
            }
        }
        for (double value : measurement_config.sensor_translation) {
            if (!std::isfinite(value)) {
                error = "non-finite CUDA sensor translation";
                return false;
            }
        }

        const auto wall_start = std::chrono::steady_clock::now();
        if (!EnsureMeasurementCapacity(count) ||
            !Check(cudaMemcpyAsync(measurement_input_buffer, inputs,
                                   count * sizeof(CudaMeasurementInput),
                                   cudaMemcpyHostToDevice, stream),
                   "cudaMemcpyAsync(measurement input)") ||
            !Check(cudaEventRecord(start_event, stream), "cudaEventRecord(measurement start)")) {
            return false;
        }
        const unsigned int blocks =
            static_cast<unsigned int>((count + kQueryThreads - 1U) / kQueryThreads);
        MeasurementRowsKernel<<<blocks, kQueryThreads, 0, stream>>>(
            table, measurement_input_buffer, count, measurement_config,
            measurement_row_buffer, map_insert_flag_buffer);
        ReduceMeasurementKernel<<<1, kMeasurementReductionThreads, 0, stream>>>(
            measurement_row_buffer, count, measurement_result_buffer);
        if (!Check(cudaGetLastError(), "CUDA measurement kernel launch") ||
            !Check(cudaEventRecord(stop_event, stream), "cudaEventRecord(measurement stop)") ||
            !Check(cudaMemcpyAsync(result, measurement_result_buffer,
                                   sizeof(CudaMeasurementResult), cudaMemcpyDeviceToHost, stream),
                   "cudaMemcpyAsync(measurement result)")) {
            return false;
        }
        if (diagnostic_rows != nullptr &&
            !Check(cudaMemcpyAsync(diagnostic_rows, measurement_row_buffer,
                                   count * sizeof(CudaMeasurementRow),
                                   cudaMemcpyDeviceToHost, stream),
                   "cudaMemcpyAsync(measurement rows)")) {
            return false;
        }
        if (map_insert_flags != nullptr &&
            !Check(cudaMemcpyAsync(map_insert_flags, map_insert_flag_buffer,
                                   count * sizeof(std::uint8_t),
                                   cudaMemcpyDeviceToHost, stream),
                   "cudaMemcpyAsync(map insertion flags)")) {
            return false;
        }
        if (!Check(cudaStreamSynchronize(stream), "cudaStreamSynchronize(measurement)")) {
            return false;
        }
        if (!Check(cudaEventElapsedTime(&last_query_kernel_ms, start_event, stop_event),
                   "cudaEventElapsedTime(measurement)")) return false;
        last_query_end_to_end_ms = static_cast<float>(
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - wall_start).count());
        result->kernel_ms = last_query_kernel_ms;
        result->end_to_end_ms = last_query_end_to_end_ms;
        error.clear();
        return true;
    }

    CudaRepresentativeIvoxStats Stats() const {
        CudaRepresentativeIvoxStats result;
        result.last_insert_kernel_ms = last_insert_kernel_ms;
        result.last_query_kernel_ms = last_query_kernel_ms;
        result.last_query_end_to_end_ms = last_query_end_to_end_ms;
        if (!ready || table.counters == nullptr) return result;
        unsigned long long counters[3] = {0, 0, 0};
        if (cudaMemcpyAsync(counters, table.counters, sizeof(counters),
                            cudaMemcpyDeviceToHost, stream) == cudaSuccess &&
            cudaStreamSynchronize(stream) == cudaSuccess) {
            result.voxel_count = counters[0];
            result.accepted_points = counters[1];
            result.rejected_points = counters[2];
        }
        return result;
    }

    void Release() {
        if (insert_buffer != nullptr) cudaFree(insert_buffer);
        if (query_buffer != nullptr) cudaFree(query_buffer);
        if (result_buffer != nullptr) cudaFree(result_buffer);
        if (plane_result_buffer != nullptr) cudaFree(plane_result_buffer);
        if (measurement_input_buffer != nullptr) cudaFree(measurement_input_buffer);
        if (measurement_row_buffer != nullptr) cudaFree(measurement_row_buffer);
        if (measurement_result_buffer != nullptr) cudaFree(measurement_result_buffer);
        if (map_insert_flag_buffer != nullptr) cudaFree(map_insert_flag_buffer);
        if (table.keys != nullptr) cudaFree(table.keys);
        if (table.counts != nullptr) cudaFree(table.counts);
        if (table.points != nullptr) cudaFree(table.points);
        if (table.counters != nullptr) cudaFree(table.counters);
        if (start_event != nullptr) cudaEventDestroy(start_event);
        if (stop_event != nullptr) cudaEventDestroy(stop_event);
        if (stream != nullptr) cudaStreamDestroy(stream);
        insert_buffer = nullptr;
        query_buffer = nullptr;
        result_buffer = nullptr;
        plane_result_buffer = nullptr;
        measurement_input_buffer = nullptr;
        measurement_row_buffer = nullptr;
        measurement_result_buffer = nullptr;
        map_insert_flag_buffer = nullptr;
        table.keys = nullptr;
        table.counts = nullptr;
        table.points = nullptr;
        table.counters = nullptr;
        start_event = nullptr;
        stop_event = nullptr;
        stream = nullptr;
        ready = false;
    }

    RepresentativeIvoxConfig config;
    DeviceTable table;
    cudaStream_t stream = nullptr;
    cudaEvent_t start_event = nullptr;
    cudaEvent_t stop_event = nullptr;
    Point3f* insert_buffer = nullptr;
    Point3f* query_buffer = nullptr;
    NeighborSet* result_buffer = nullptr;
    PlaneModel* plane_result_buffer = nullptr;
    CudaMeasurementInput* measurement_input_buffer = nullptr;
    CudaMeasurementRow* measurement_row_buffer = nullptr;
    CudaMeasurementResult* measurement_result_buffer = nullptr;
    std::uint8_t* map_insert_flag_buffer = nullptr;
    std::size_t insert_capacity = 0;
    std::size_t query_capacity = 0;
    std::size_t plane_capacity = 0;
    std::size_t measurement_capacity = 0;
    float last_insert_kernel_ms = 0.0f;
    float last_query_kernel_ms = 0.0f;
    float last_query_end_to_end_ms = 0.0f;
    bool ready = false;
    std::string error;
};

CudaRepresentativeIvox::CudaRepresentativeIvox(RepresentativeIvoxConfig config)
    : impl_(new Impl(std::move(config))) {}

CudaRepresentativeIvox::~CudaRepresentativeIvox() = default;
CudaRepresentativeIvox::CudaRepresentativeIvox(CudaRepresentativeIvox&&) noexcept = default;
CudaRepresentativeIvox& CudaRepresentativeIvox::operator=(CudaRepresentativeIvox&&) noexcept = default;

bool CudaRepresentativeIvox::IsCompiled() { return true; }

bool CudaRepresentativeIvox::RuntimeAvailable(std::string* reason) {
    int count = 0;
    const cudaError_t status = cudaGetDeviceCount(&count);
    if (status != cudaSuccess) {
        if (reason != nullptr) {
            *reason = std::string("cudaGetDeviceCount: ") + cudaGetErrorString(status);
        }
        // Clear the sticky runtime error so a later diagnostic remains meaningful.
        cudaGetLastError();
        return false;
    }
    if (count <= 0) {
        if (reason != nullptr) *reason = "no CUDA device is visible";
        return false;
    }
    if (reason != nullptr) reason->clear();
    return true;
}

bool CudaRepresentativeIvox::IsReady() const { return impl_ != nullptr && impl_->ready; }
const std::string& CudaRepresentativeIvox::LastError() const { return impl_->error; }
const RepresentativeIvoxConfig& CudaRepresentativeIvox::config() const { return impl_->config; }
bool CudaRepresentativeIvox::Reset() { return impl_->Reset(); }
bool CudaRepresentativeIvox::AddPoints(const Point3f* points, std::size_t count) {
    return impl_->AddPoints(points, count);
}
bool CudaRepresentativeIvox::Query(const Point3f* queries, std::size_t count, NeighborSet* results) {
    return impl_->Query(queries, count, results);
}
bool CudaRepresentativeIvox::QueryPlanes(const Point3f* queries, std::size_t count,
                                         float plane_threshold, PlaneModel* results) {
    return impl_->QueryPlanes(queries, count, plane_threshold, results);
}
bool CudaRepresentativeIvox::AccumulateMeasurements(
    const CudaMeasurementInput* inputs, std::size_t count,
    const CudaMeasurementConfig& config, CudaMeasurementResult* result,
    CudaMeasurementRow* diagnostic_rows, std::uint8_t* map_insert_flags) {
    return impl_->AccumulateMeasurements(inputs, count, config, result, diagnostic_rows,
                                         map_insert_flags);
}
CudaRepresentativeIvoxStats CudaRepresentativeIvox::Stats() const { return impl_->Stats(); }

}  // namespace batchlio

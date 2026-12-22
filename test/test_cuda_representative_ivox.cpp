#include "cuda/cuda_representative_ivox.h"
#include "ivox/representative_ivox.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <vector>

namespace {

using batchlio::CudaRepresentativeIvox;
using batchlio::NeighborSet;
using batchlio::Point3f;
using batchlio::PlaneModel;
using batchlio::RepresentativeIvox;
using batchlio::RepresentativeIvoxConfig;
using batchlio::RepresentativeNearbyType;

bool SameResult(const NeighborSet& cpu, const NeighborSet& gpu, std::string& reason) {
    if (cpu.count != gpu.count) {
        reason = "neighbor count differs";
        return false;
    }
    for (int i = 0; i < cpu.count; ++i) {
        const Point3f& lhs = cpu.points[i];
        const Point3f& rhs = gpu.points[i];
        const float coordinate_error =
            std::max({std::abs(lhs.x - rhs.x), std::abs(lhs.y - rhs.y), std::abs(lhs.z - rhs.z)});
        if (coordinate_error > 1e-6f ||
            std::abs(cpu.squared_distances[i] - gpu.squared_distances[i]) > 1e-4f) {
            reason = "neighbor value differs at rank " + std::to_string(i);
            return false;
        }
    }
    return true;
}

template <typename Function>
double MeanMicroseconds(int repetitions, Function&& function) {
    const auto begin = std::chrono::steady_clock::now();
    for (int i = 0; i < repetitions; ++i) function();
    const auto end = std::chrono::steady_clock::now();
    return std::chrono::duration<double, std::micro>(end - begin).count() /
           static_cast<double>(repetitions);
}

}  // namespace

int main() {
    std::string runtime_reason;
    if (!CudaRepresentativeIvox::RuntimeAvailable(&runtime_reason)) {
        std::cout << "SKIP: " << runtime_reason << '\n';
        return 77;
    }

    RepresentativeIvoxConfig config;
    config.resolution = 0.5f;
    config.max_points_per_voxel = 4;
    config.nearby_type = RepresentativeNearbyType::NEARBY18;
    config.capacity = 65536;
    config.max_range = 5.0f;
    config.preexpand_neighborhoods = false;

    RepresentativeIvox cpu(config);
    CudaRepresentativeIvox gpu(config);
    if (!gpu.IsReady()) {
        std::cerr << "CUDA map initialization failed: " << gpu.LastError() << '\n';
        return 1;
    }

    std::mt19937 random(0xBA7C110U);
    std::uniform_real_distribution<float> map_distribution(-20.0f, 20.0f);
    std::uniform_real_distribution<float> query_distribution(-18.0f, 18.0f);
    std::vector<Point3f> map_points(20000);
    for (Point3f& point : map_points) {
        point = Point3f{map_distribution(random), map_distribution(random), map_distribution(random)};
    }
    // Explicit signed-coordinate and duplicate probes.
    map_points.push_back(Point3f{-0.01f, -0.01f, -0.01f});
    map_points.push_back(Point3f{-0.01f, -0.01f, -0.01f});
    map_points.push_back(Point3f{std::numeric_limits<float>::max(), 0.0f, 0.0f});

    const std::size_t split = map_points.size() / 2U;
    cpu.AddPoints(map_points.data(), split);
    cpu.AddPoints(map_points.data() + split, map_points.size() - split);
    if (!gpu.AddPoints(map_points.data(), split) ||
        !gpu.AddPoints(map_points.data() + split, map_points.size() - split)) {
        std::cerr << "CUDA map insertion failed: " << gpu.LastError() << '\n';
        return 1;
    }

    const auto stats = gpu.Stats();
    if (stats.voxel_count != cpu.NumVoxels()) {
        std::cerr << "voxel count differs: CPU=" << cpu.NumVoxels()
                  << " GPU=" << stats.voxel_count << '\n';
        return 1;
    }

    std::vector<Point3f> queries(4096);
    for (Point3f& point : queries) {
        point = Point3f{query_distribution(random), query_distribution(random), query_distribution(random)};
    }
    queries[0] = Point3f{-0.01f, -0.01f, -0.01f};
    queries[1] = Point3f{std::numeric_limits<float>::max(), 0.0f, 0.0f};

    std::vector<NeighborSet> cpu_results(queries.size());
    std::vector<NeighborSet> gpu_results(queries.size());
    cpu.Query(queries.data(), queries.size(), cpu_results.data());
    if (!gpu.Query(queries.data(), queries.size(), gpu_results.data())) {
        std::cerr << "CUDA query failed: " << gpu.LastError() << '\n';
        return 1;
    }
    for (std::size_t i = 0; i < queries.size(); ++i) {
        std::string reason;
        if (!SameResult(cpu_results[i], gpu_results[i], reason)) {
            std::cerr << "CPU/CUDA mismatch at query " << i << ": " << reason << '\n';
            return 1;
        }
    }

    std::vector<PlaneModel> cpu_planes(queries.size());
    std::vector<PlaneModel> gpu_planes(queries.size());
    for (std::size_t i = 0; i < queries.size(); ++i) {
        cpu_planes[i] = batchlio::FitPlaneFromNeighbors(cpu_results[i], 0.1f);
    }
    if (!gpu.QueryPlanes(queries.data(), queries.size(), 0.1f, gpu_planes.data())) {
        std::cerr << "CUDA plane query failed: " << gpu.LastError() << '\n';
        return 1;
    }
    std::size_t valid_planes = 0;
    for (std::size_t i = 0; i < queries.size(); ++i) {
        if (cpu_planes[i].valid != gpu_planes[i].valid) {
            std::cerr << "CPU/CUDA plane validity mismatch at query " << i << '\n';
            return 1;
        }
        if (!cpu_planes[i].valid) continue;
        ++valid_planes;
        for (int coefficient = 0; coefficient < 4; ++coefficient) {
            if (std::abs(cpu_planes[i].coefficients[coefficient] -
                         gpu_planes[i].coefficients[coefficient]) > 2e-5f) {
                std::cerr << "CPU/CUDA plane mismatch at query " << i
                          << " coefficient " << coefficient << '\n';
                return 1;
            }
        }
    }
    std::cout << "CPU/CUDA plane consistency: " << valid_planes
              << " valid planes passed\n";

    // A dense synthetic plane exercises the full fused measurement path. The
    // random 3-D map above intentionally contains almost no valid planes.
    RepresentativeIvoxConfig surface_config = config;
    surface_config.max_points_per_voxel = 8;
    surface_config.nearby_type = RepresentativeNearbyType::NEARBY26;
    surface_config.max_range = 2.0f;
    RepresentativeIvox surface_cpu(surface_config);
    CudaRepresentativeIvox surface_gpu(surface_config);
    if (!surface_gpu.IsReady()) {
        std::cerr << "CUDA surface map initialization failed: "
                  << surface_gpu.LastError() << '\n';
        return 1;
    }
    std::vector<Point3f> surface_points;
    for (int y = -32; y <= 32; ++y) {
        for (int x = -32; x <= 32; ++x) {
            surface_points.push_back(Point3f{0.25f * static_cast<float>(x),
                                             0.25f * static_cast<float>(y), 1.0f});
        }
    }
    surface_cpu.AddPoints(surface_points.data(), surface_points.size());
    if (!surface_gpu.AddPoints(surface_points.data(), surface_points.size())) {
        std::cerr << "CUDA surface insertion failed: " << surface_gpu.LastError() << '\n';
        return 1;
    }

    std::vector<batchlio::CudaMeasurementInput> measurement_inputs(512);
    std::uniform_real_distribution<float> surface_distribution(-6.0f, 6.0f);
    for (auto& input : measurement_inputs) {
        input.body_point = Point3f{surface_distribution(random), surface_distribution(random),
                                   1.01f};
        input.jacobian_point = input.body_point;
    }
    batchlio::CudaMeasurementConfig measurement_config;
    measurement_config.state_rotation[0] = 1.0;
    measurement_config.state_rotation[4] = 1.0;
    measurement_config.state_rotation[8] = 1.0;
    measurement_config.sensor_rotation[0] = 1.0;
    measurement_config.sensor_rotation[4] = 1.0;
    measurement_config.sensor_rotation[8] = 1.0;
    measurement_config.plane_threshold = 0.02f;
    measurement_config.match_s = 81.0;
    measurement_config.max_abs_residual = 0.05;
    measurement_config.cauchy_scale = 0.03;

    for (const int estimate_extrinsics : {0, 1}) {
        measurement_config.extrinsic_estimation = estimate_extrinsics;
        std::vector<batchlio::CudaMeasurementRow> measurement_rows(measurement_inputs.size());
        batchlio::CudaMeasurementResult information;
        if (!surface_gpu.AccumulateMeasurements(
                measurement_inputs.data(), measurement_inputs.size(), measurement_config,
                &information, measurement_rows.data())) {
            std::cerr << "CUDA measurement accumulation failed: "
                      << surface_gpu.LastError() << '\n';
            return 1;
        }
        std::uint64_t expected_valid = 0;
        double expected_hth[batchlio::kCudaMeasurementJacobianColumns *
                            batchlio::kCudaMeasurementJacobianColumns]{};
        double expected_htz[batchlio::kCudaMeasurementJacobianColumns]{};
        for (std::size_t i = 0; i < measurement_inputs.size(); ++i) {
            const Point3f world = measurement_inputs[i].body_point;
            const NeighborSet neighbors = surface_cpu.Query(world);
            const PlaneModel plane = batchlio::FitPlaneFromNeighbors(
                neighbors, measurement_config.plane_threshold);
            const auto& actual = measurement_rows[i];
            if (actual.reserved != 0U) {
                std::cerr << "Uninitialized CUDA diagnostic row " << i << '\n';
                return 1;
            }
            if (!plane.valid) {
                if (actual.valid != 0) {
                    std::cerr << "unexpected valid CUDA measurement row " << i << '\n';
                    return 1;
                }
                continue;
            }
            const double normal[3] = {plane.coefficients[0], plane.coefficients[1],
                                      plane.coefficients[2]};
            const double point[3] = {world.x, world.y, world.z};
            const double residual = normal[0] * point[0] + normal[1] * point[1] +
                                    normal[2] * point[2] + plane.coefficients[3];
            const double point_norm = std::sqrt(point[0] * point[0] + point[1] * point[1] +
                                                point[2] * point[2]);
            const bool selected = point_norm > measurement_config.match_s * residual * residual &&
                                  std::abs(residual) <= measurement_config.max_abs_residual;
            if (actual.valid != static_cast<int>(selected)) {
                std::cerr << "CUDA measurement selection mismatch at row " << i << '\n';
                return 1;
            }
            if (!selected) continue;
            ++expected_valid;
            double expected_h[batchlio::kCudaMeasurementJacobianColumns]{};
            const double cross[3] = {point[1] * normal[2] - point[2] * normal[1],
                                     point[2] * normal[0] - point[0] * normal[2],
                                     point[0] * normal[1] - point[1] * normal[0]};
            for (int axis = 0; axis < 3; ++axis) {
                expected_h[axis] = normal[axis];
                expected_h[3 + axis] = cross[axis];
                if (estimate_extrinsics != 0) {
                    expected_h[6 + axis] = cross[axis];
                    expected_h[9 + axis] = normal[axis];
                }
            }
            const double ratio = residual / measurement_config.cauchy_scale;
            const double robust_weight = 1.0 / (1.0 + ratio * ratio);
            const double square_root_weight = std::sqrt(robust_weight);
            double expected_z = -residual * square_root_weight;
            for (double& value : expected_h) value *= square_root_weight;
            if (std::abs(actual.residual - residual) > 2e-5 ||
                std::abs(actual.robust_weight - robust_weight) > 5e-6 ||
                std::abs(actual.z - expected_z) > 2e-5) {
                std::cerr << "CUDA residual/weight mismatch at row " << i
                          << " residual=" << actual.residual << '/' << residual
                          << " weight=" << actual.robust_weight << '/' << robust_weight
                          << " z=" << actual.z << '/' << expected_z << '\n';
                return 1;
            }
            for (int column = 0; column < batchlio::kCudaMeasurementJacobianColumns; ++column) {
                if (std::abs(actual.h[column] - expected_h[column]) > 2e-5) {
                    std::cerr << "CUDA Jacobian mismatch at row " << i
                              << " column " << column << '\n';
                    return 1;
                }
                expected_htz[column] += actual.h[column] * actual.z;
                for (int rhs = 0; rhs < batchlio::kCudaMeasurementJacobianColumns; ++rhs) {
                    expected_hth[column * batchlio::kCudaMeasurementJacobianColumns + rhs] +=
                        actual.h[column] * actual.h[rhs];
                }
            }
        }
        if (information.valid_count != expected_valid) {
            std::cerr << "CUDA information valid count mismatch\n";
            return 1;
        }
        for (int lhs = 0; lhs < batchlio::kCudaMeasurementJacobianColumns; ++lhs) {
            const double htz_tolerance = 2e-8 * std::max(1.0, std::abs(expected_htz[lhs]));
            if (std::abs(information.htz[lhs] - expected_htz[lhs]) > htz_tolerance) {
                std::cerr << "CUDA Htz reduction mismatch at column " << lhs << '\n';
                return 1;
            }
            for (int rhs = 0; rhs < batchlio::kCudaMeasurementJacobianColumns; ++rhs) {
                const int element = lhs * batchlio::kCudaMeasurementJacobianColumns + rhs;
                const double tolerance = 2e-8 * std::max(1.0, std::abs(expected_hth[element]));
                if (std::abs(information.hth[element] - expected_hth[element]) > tolerance) {
                    std::cerr << "CUDA HtH reduction mismatch at element " << element << '\n';
                    return 1;
                }
            }
        }
        std::cout << "CUDA fused measurement consistency: extrinsics="
                  << estimate_extrinsics << " rows=" << expected_valid
                  << " kernel_us=" << information.kernel_ms * 1000.0f << '\n';
    }

    std::cout << "CPU/CUDA consistency: " << queries.size() << " queries passed\n";
    std::cout << "map voxels=" << stats.voxel_count
              << " accepted_updates=" << stats.accepted_points
              << " rejected=" << stats.rejected_points << '\n';
    std::cout << "batch,CPU_us,CUDA_e2e_us,CUDA_kernel_us\n";

    for (const std::size_t batch : {8U, 16U, 32U, 64U, 128U, 192U, 256U, 320U, 384U, 448U, 512U, 768U,
                                    1024U, 1536U, 2048U, 4096U}) {
        const int repetitions = batch <= 128U ? 200 : 50;
        std::vector<NeighborSet> scratch(batch);
        for (int warmup = 0; warmup < 5; ++warmup) {
            gpu.Query(queries.data(), batch, scratch.data());
        }
        const double cpu_us = MeanMicroseconds(repetitions, [&] {
            cpu.Query(queries.data(), batch, scratch.data());
        });
        const double gpu_us = MeanMicroseconds(repetitions, [&] {
            if (!gpu.Query(queries.data(), batch, scratch.data())) {
                std::cerr << "CUDA benchmark query failed: " << gpu.LastError() << '\n';
                std::exit(2);
            }
        });
        std::cout << batch << ',' << std::fixed << std::setprecision(3)
                  << cpu_us << ',' << gpu_us << ',' << gpu.Stats().last_query_kernel_ms * 1000.0f << '\n';
    }

    if (!gpu.Reset() || gpu.Stats().voxel_count != 0U) return 1;
    // Exercise capacity overflow, then confirm that the existing voxel is queryable.
    auto tiny_config = config;
    tiny_config.capacity = 1;
    CudaRepresentativeIvox tiny(tiny_config);
    const Point3f inputs[] = {{0.1f,0.1f,0.1f}, {3.f,3.f,3.f}};
    NeighborSet neighbors;
    if (!tiny.IsReady() || !tiny.AddPoints(inputs, 2) ||
        tiny.Stats().voxel_count != 1 || tiny.Stats().rejected_points != 1 ||
        !tiny.Query(inputs, 1, &neighbors) || neighbors.count != 1) return 1;
    return 0;
}

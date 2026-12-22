#pragma once

#include <Eigen/Core>
#include <cstddef>

namespace batchlio {

// Rows of W are projected through the existing LiDAR Jacobian, using the
// same three whitened components for the innovation and the Jacobian.
struct SparseFactor {
    Eigen::Matrix3d W;
    Eigen::Vector3d innovation;
};

// The source and target supports are in LiDAR and world coordinates,
// respectively. The source query is already transformed into the world frame.
bool MakeSparseFactor(const Eigen::Vector3d* source, std::size_t source_count,
                      const Eigen::Vector3d* target, std::size_t target_count,
                      const Eigen::Vector3d& world, const Eigen::Matrix3d& lidar_to_world,
                      double max_distance, double sigma, SparseFactor& result);

}  // namespace batchlio

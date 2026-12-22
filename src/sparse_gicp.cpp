#include "batch_lio/sparse_gicp.h"
#include <Eigen/Cholesky>
#include <cmath>
#include <limits>

namespace batchlio {
namespace {
bool Covariance(const Eigen::Vector3d* support, std::size_t n, Eigen::Matrix3d& C) {
    if (!support || n < 3) return false;
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < n; ++i) mean += support[i];
    mean /= static_cast<double>(n);
    C.setZero();
    for (std::size_t i = 0; i < n; ++i) {
        const Eigen::Vector3d d = support[i] - mean;
        C.noalias() += d * d.transpose();
    }
    C /= static_cast<double>(n - 1);
    // Sum of pairwise eigenvalue products. Rank-one and collapsed patches
    // cannot constrain a surface, even if regularization makes them invertible.
    const double trace2 = C.trace() * C.trace();
    return C.allFinite() && trace2 > 1e-14 && trace2 - C.squaredNorm() > 1e-4 * trace2;
}
}  // namespace

bool MakeSparseFactor(const Eigen::Vector3d* source, std::size_t source_count,
                      const Eigen::Vector3d* target, std::size_t target_count,
                      const Eigen::Vector3d& world, const Eigen::Matrix3d& lidar_to_world,
                      double max_distance, double sigma, SparseFactor& result) {
    if (!world.allFinite() || !lidar_to_world.allFinite() ||
        !std::isfinite(max_distance) || max_distance <= 0 ||
        !std::isfinite(sigma) || sigma <= 0) return false;
    Eigen::Matrix3d Cs, Ct;
    if (!Covariance(source, source_count, Cs) || !Covariance(target, target_count, Ct)) return false;

    // Map query order is backend-dependent. Find the nearest correspondence.
    double best = std::numeric_limits<double>::infinity();
    Eigen::Vector3d delta = Eigen::Vector3d::Zero();
    for (std::size_t i = 0; i < target_count; ++i) {
        const Eigen::Vector3d d = target[i] - world;
        if (d.squaredNorm() < best) {
            best = d.squaredNorm();
            delta = d;
        }
    }
    if (best > max_distance * max_distance) return false;

    // W^T W = sigma^2 (Ct + R Cs R^T + sigma^2 I)^-1. Keep the base
    // LiDAR noise in the filter and attenuate uncertain directions here.
    Eigen::Matrix3d C = Ct + lidar_to_world * Cs * lidar_to_world.transpose();
    C.diagonal().array() += sigma * sigma;
    if (!C.allFinite()) return false;
    const Eigen::LLT<Eigen::Matrix3d> llt(C);
    if (llt.info() != Eigen::Success) return false;
    result.W = llt.matrixL().solve(sigma * Eigen::Matrix3d::Identity());
    result.innovation = result.W * delta;
    return result.W.allFinite() && result.innovation.allFinite();
}
}  // namespace batchlio

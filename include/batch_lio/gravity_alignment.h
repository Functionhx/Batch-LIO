#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace batchlio {

inline bool NormalizeToMagnitude(const Eigen::Vector3d& input,
                                 double magnitude,
                                 Eigen::Vector3d& output,
                                 double epsilon = 1e-9) {
  output.setZero();
  const double norm = input.norm();
  if (!input.allFinite() || !std::isfinite(magnitude) || magnitude <= epsilon ||
      !std::isfinite(norm) || norm <= epsilon) {
    return false;
  }
  output = input * (magnitude / norm);
  return output.allFinite();
}

// Return a proper rotation that maps `source` onto the direction of `target`.
// The antiparallel case needs an explicit 180-degree rotation; using -Identity
// there would be a reflection (determinant -1).  Building the quaternion
// directly also avoids Eigen::FromTwoVectors' tiny SVD and its GCC 14 false
// positive about an uninitialized coefficient.
inline bool GravityAlignmentRotation(const Eigen::Vector3d& source,
                                     const Eigen::Vector3d& target,
                                     Eigen::Matrix3d& rotation,
                                     double epsilon = 1e-9) {
  rotation.setIdentity();
  const double source_norm = source.norm();
  const double target_norm = target.norm();
  if (!source.allFinite() || !target.allFinite() ||
      !std::isfinite(source_norm) || !std::isfinite(target_norm) ||
      source_norm <= epsilon || target_norm <= epsilon) {
    return false;
  }

  const Eigen::Vector3d source_unit = source / source_norm;
  const Eigen::Vector3d target_unit = target / target_norm;
  const double dot =
      std::max(-1.0, std::min(1.0, source_unit.dot(target_unit)));
  const Eigen::Vector3d cross = source_unit.cross(target_unit);
  const double cross_norm = cross.norm();
  if (!cross.allFinite() || !std::isfinite(cross_norm)) {
    return false;
  }

  if (cross_norm <= epsilon && dot >= 0.0) {
    return true;
  }

  if (cross_norm <= epsilon) {
    Eigen::Vector3d basis = Eigen::Vector3d::UnitX();
    if (std::abs(source_unit.y()) < std::abs(source_unit.x())) {
      basis = Eigen::Vector3d::UnitY();
    }
    if (std::abs(source_unit.z()) < std::abs(source_unit.dot(basis))) {
      basis = Eigen::Vector3d::UnitZ();
    }
    const Eigen::Vector3d axis = source_unit.cross(basis).normalized();
    rotation = 2.0 * axis * axis.transpose() - Eigen::Matrix3d::Identity();
    return rotation.allFinite() &&
           std::abs(rotation.determinant() - 1.0) <= 1e-9;
  }

  Eigen::Quaterniond alignment(1.0 + dot, cross.x(), cross.y(), cross.z());
  if (!alignment.coeffs().allFinite() || alignment.norm() <= epsilon) {
    return false;
  }
  alignment.normalize();
  rotation = alignment.toRotationMatrix();
  return rotation.allFinite() && std::abs(rotation.determinant() - 1.0) <= 1e-9;
}

}  // namespace batchlio

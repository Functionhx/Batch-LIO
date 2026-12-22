#pragma once

#include "Estimator.h"
#include "ivox/adaptive_measurement.h"
#include "ivox/representative_ivox.h"

namespace batchlio {
bool StartCudaMap(const RepresentativeIvoxConfig& config);
void ResetCudaMap();
void SyncCudaMap(const RepresentativeIvox& mirror, const std::vector<Point3f>& points,
                 bool rebuild);
void BeginCudaFrame(std::size_t count);
bool CudaInsertionDecision(std::size_t index, bool& insert);
bool TryCudaMeasurement(const M3D& rotation, const V3D& position, const M3D& sensor_rotation,
                        const V3D& sensor_translation, AdaptiveResidualThreshold& gate,
                        esekfom::dyn_share_modified<double>& data);
std::string CudaMapReport();
}  // namespace batchlio

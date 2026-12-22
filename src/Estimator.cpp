// #include <../include/IKFoM/IKFoM_toolkit/esekfom/esekfom.hpp>
#include "Estimator.h"
#include "stage_profiler.h"   // measurement_build timing
#include "ivox/adaptive_measurement.h"
#include "batch_lio/sparse_gicp.h"
#ifdef BATCH_LIO_ENABLE_CUDA
#include "cuda/measurement_bridge.h"
#endif
#include "ivox/representative_ivox.h"

#include <algorithm>
#include <atomic>
#include <memory>
#include <sstream>

PointCloudXYZI::Ptr normvec(new PointCloudXYZI());
std::vector<int> time_seq;
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
std::vector<V3D> pbody_list;
std::vector<PointVector> Nearest_Points; 
std::shared_ptr<IVoxType> ivox_ = nullptr;                    // localmap in ivox
std::vector<std::uint8_t> point_selected_surf;
std::vector<M3D> crossmat_list;
int effct_feat_num = 0;
int k = 0;
int idx = -1;
esekfom::esekf<state_input, 24, input_ikfom> kf_input;
esekfom::esekf<state_output, 30, input_ikfom> kf_output;
input_ikfom input_in;
V3D angvel_avr, acc_avr, acc_avr_norm;
int feats_down_size = 0;  
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);
double G_m_s2 = 9.81;

namespace {

enum class ActiveMapBackend {
	ORIGINAL_CPU,
	REPRESENTATIVE_CPU,
};

ActiveMapBackend active_map_backend = ActiveMapBackend::ORIGINAL_CPU;
std::unique_ptr<batchlio::RepresentativeIvox> representative_cpu_map;
std::vector<batchlio::Point3f> representative_insert_buffer;
std::vector<double> measurement_robust_weights;
std::vector<batchlio::SparseFactor, Eigen::aligned_allocator<batchlio::SparseFactor>> sparse_factors;
std::uint64_t gicp_matches = 0;
batchlio::AdaptiveResidualThreshold adaptive_residual_model;
std::string map_backend_status = "original_cpu";
std::atomic<std::uint64_t> preexpanded_verified_queries{0};
std::atomic<std::uint64_t> preexpanded_query_mismatches{0};
std::uint64_t representative_insert_batches = 0;
std::uint64_t representative_prune_events = 0;
std::uint64_t representative_pruned_voxels = 0;

batchlio::RepresentativeNearbyType ParseNearbyType(int value)
{
	switch (value)
	{
		case 0: return batchlio::RepresentativeNearbyType::CENTER;
		case 6: return batchlio::RepresentativeNearbyType::NEARBY6;
		case 18: return batchlio::RepresentativeNearbyType::NEARBY18;
		case 26: return batchlio::RepresentativeNearbyType::NEARBY26;
		default: throw std::invalid_argument("representative_nearby_type must be 0, 6, 18, or 26");
	}
}

batchlio::RepresentativeIvoxConfig MakeRepresentativeConfig()
{
	if (representative_map_capacity <= 0)
	{
		throw std::invalid_argument("representative_map_capacity must be positive");
	}
	batchlio::RepresentativeIvoxConfig config;
	config.resolution = representative_map_resolution;
	config.max_points_per_voxel = representative_max_points_per_voxel;
	config.nearby_type = ParseNearbyType(representative_nearby_type);
	config.capacity = static_cast<std::size_t>(representative_map_capacity);
	config.max_range = static_cast<float>(representative_max_range);
	config.preexpand_neighborhoods = representative_preexpand_neighborhoods;
	config.adaptive_density = representative_adaptive_density;
	config.min_points_per_voxel = representative_min_points_per_voxel;
	config.density_near_range = static_cast<float>(representative_density_near_range);
	config.density_far_range = static_cast<float>(representative_density_far_range);
	batchlio::RepresentativeIvox::ValidateConfig(config);
	return config;
}

batchlio::AdaptiveResidualConfig MakeAdaptiveResidualConfig()
{
	batchlio::AdaptiveResidualConfig config;
	config.initial_threshold = adaptive_residual_initial;
	config.minimum_threshold = adaptive_residual_min;
	config.maximum_threshold = adaptive_residual_max;
	config.standard_deviation_multiplier = adaptive_residual_sigma;
	config.ema_alpha = adaptive_residual_ema_alpha;
	batchlio::AdaptiveResidualThreshold::Validate(config);
	return config;
}

template <typename State>
batchlio::Point3f UpdateRepresentativeMapCenter(const State& state)
{
	const batchlio::Point3f center{static_cast<float>(state.pos[0]),
		static_cast<float>(state.pos[1]), static_cast<float>(state.pos[2])};
	if (representative_cpu_map != nullptr) representative_cpu_map->SetCenter(center);
	return center;
}

void NeighborSetToPointVector(const batchlio::NeighborSet& source, PointVector& destination)
{
	destination.clear();
	destination.reserve(batchlio::kRepresentativeIvoxMaxNeighbors);
	for (int i = 0; i < source.count; ++i)
	{
		PointType point;
		point.x = source.points[i].x;
		point.y = source.points[i].y;
		point.z = source.points[i].z;
		destination.emplace_back(point);
	}
}

void QueryRepresentativeCpu(const PointType& query, PointVector& neighbors)
{
	const batchlio::Point3f input{query.x, query.y, query.z};
	batchlio::NeighborSet result = representative_cpu_map->Query(input);
	if (representative_verify_preexpanded &&
		representative_cpu_map->config().preexpand_neighborhoods)
	{
		const batchlio::NeighborSet direct = representative_cpu_map->QueryDirect(input);
		bool equal = result.count == direct.count;
		for (int i = 0; equal && i < result.count; ++i)
		{
			equal = result.points[i].x == direct.points[i].x &&
				result.points[i].y == direct.points[i].y &&
				result.points[i].z == direct.points[i].z &&
				result.squared_distances[i] == direct.squared_distances[i];
		}
		preexpanded_verified_queries.fetch_add(1U, std::memory_order_relaxed);
		if (!equal)
		{
			const std::uint64_t mismatch =
				preexpanded_query_mismatches.fetch_add(1U, std::memory_order_relaxed) + 1U;
			if (mismatch <= 5U)
			{
				#pragma omp critical(batch_lio_preexpanded_verify_log)
				std::cerr << "[batch-LIO PREEXPAND VERIFY] mismatch=" << mismatch
						  << " cached_count=" << result.count
						  << " direct_count=" << direct.count << std::endl;
			}
			// Verification mode prioritizes estimator safety while preserving a
			// visible mismatch counter for diagnosis.
			result = direct;
		}
	}
	NeighborSetToPointVector(result, neighbors);
}

void QueryActiveCpuBackend(const PointType& query, PointVector& neighbors)
{
	if (active_map_backend == ActiveMapBackend::ORIGINAL_CPU || representative_cpu_map == nullptr)
	{
		ivox_->GetClosestPoint(query, neighbors, NUM_MATCH_POINTS);
		return;
	}
	QueryRepresentativeCpu(query, neighbors);
}

bool ShouldParallelizeMeasurement(int point_count)
{
	if (!batch_omp || point_count < std::max(1, batch_omp_min_points)) return false;
	// Representative lookup is much cheaper than the original iVox scan; retain
	// its larger crossover so a small query never pays OpenMP wake-up overhead.
	return active_map_backend == ActiveMapBackend::ORIGINAL_CPU || point_count >= 64;
}

}  // namespace

bool InitializeMeasurementMapBackend()
{
	representative_cpu_map.reset();
	preexpanded_verified_queries.store(0U, std::memory_order_relaxed);
	preexpanded_query_mismatches.store(0U, std::memory_order_relaxed);
	gicp_matches = 0;
	representative_insert_batches = 0;
	representative_prune_events = 0;
	representative_pruned_voxels = 0;
	active_map_backend = ActiveMapBackend::ORIGINAL_CPU;
	map_backend_status = "original_cpu";
	try
	{
		adaptive_residual_model =
			batchlio::AdaptiveResidualThreshold(MakeAdaptiveResidualConfig());
	}
	catch (const std::exception& error)
	{
		map_backend_status = std::string("adaptive residual configuration error (") +
			error.what() + ")";
		return false;
	}

	if (map_backend == "original_cpu" || map_backend == "original")
	{
		return true;
	}
	if (map_backend != "representative_cpu" && map_backend != "representative_cuda")
	{
		map_backend_status = "invalid map_backend='" + map_backend + "'";
		return false;
	}

	try
	{
		const batchlio::RepresentativeIvoxConfig config = MakeRepresentativeConfig();
		representative_cpu_map.reset(new batchlio::RepresentativeIvox(config));
		active_map_backend = ActiveMapBackend::REPRESENTATIVE_CPU;
		map_backend_status = "representative_cpu";
		if (map_backend == "representative_cuda")
		{
#ifdef BATCH_LIO_ENABLE_CUDA
			if (batchlio::StartCudaMap(config)) map_backend_status = "representative_cuda";
#else
			std::cerr << "[Batch-LIO] CUDA not compiled. Using representative_cpu." << std::endl;
#endif
		}
		return true;
	}
	catch (const std::exception& error)
	{
		representative_cpu_map.reset();
		active_map_backend = ActiveMapBackend::ORIGINAL_CPU;
		map_backend_status = std::string("representative map configuration error (") +
			error.what() + ")";
		return false;
	}
}

void ResetMeasurementMapBackend()
{
#ifdef BATCH_LIO_ENABLE_CUDA
	batchlio::ResetCudaMap();
#endif
	if (representative_cpu_map != nullptr) representative_cpu_map->Reset();
	adaptive_residual_model.Reset();
	preexpanded_verified_queries.store(0U, std::memory_order_relaxed);
	preexpanded_query_mismatches.store(0U, std::memory_order_relaxed);
	gicp_matches = 0;
	representative_insert_batches = 0;
	representative_prune_events = 0;
	representative_pruned_voxels = 0;
}

void AddPointsToMapBackends(const PointVector& points)
{
	if (active_map_backend == ActiveMapBackend::ORIGINAL_CPU ||
		representative_cpu_map == nullptr)
	{
		ivox_->AddPoints(points);
		return;
	}
	if (points.empty()) return;
	batchlio::Point3f center;
	if (use_imu_as_input)
	{
		center = UpdateRepresentativeMapCenter(kf_input.x_);
	}
	else
	{
		center = UpdateRepresentativeMapCenter(kf_output.x_);
	}
	++representative_insert_batches;
	const bool periodic_prune = representative_insert_batches %
		static_cast<std::uint64_t>(representative_prune_interval) == 0U;
	const bool capacity_pressure = representative_cpu_map->NumVoxels() + points.size() >=
		representative_cpu_map->config().capacity;
	std::size_t removed = 0;
	if (representative_prune_radius > 0.0 && (periodic_prune || capacity_pressure))
	{
		removed = representative_cpu_map->PruneOutsideRadius(
			center, static_cast<float>(representative_prune_radius));
		++representative_prune_events;
		representative_pruned_voxels += static_cast<std::uint64_t>(removed);
	}

	representative_insert_buffer.resize(points.size());
	for (std::size_t i = 0; i < points.size(); ++i)
	{
		representative_insert_buffer[i] = batchlio::Point3f{points[i].x, points[i].y, points[i].z};
	}
	representative_cpu_map->AddPoints(representative_insert_buffer.data(),
									 representative_insert_buffer.size());
#ifdef BATCH_LIO_ENABLE_CUDA
	batchlio::SyncCudaMap(*representative_cpu_map, representative_insert_buffer, removed != 0);
#endif
}

std::string MeasurementMapBackendDescription()
{
	std::ostringstream description;
	description << map_backend_status;
	if (representative_cpu_map != nullptr)
	{
			description << " resolution=" << representative_map_resolution
					<< " K=" << representative_max_points_per_voxel
					<< " nearby=" << representative_nearby_type
					<< " capacity=" << representative_map_capacity
					<< " preexpanded="
						<< (representative_preexpand_neighborhoods ? "true" : "false");
			if (representative_prune_radius > 0.0)
			{
				description << " prune_radius=" << representative_prune_radius
					<< " prune_interval=" << representative_prune_interval;
			}
		if (representative_adaptive_density)
		{
			description << " adaptive_density=true density_K=["
				<< representative_min_points_per_voxel << ','
				<< representative_max_points_per_voxel << "] density_range=["
				<< representative_density_near_range << ','
				<< representative_density_far_range << ']';
		}
		if (representative_verify_preexpanded)
		{
			description << " verify_preexpanded=true";
		}
	}
	if (adaptive_residual_threshold_enabled)
	{
		description << " adaptive_residual_threshold="
			<< adaptive_residual_model.threshold();
	}
	if (robust_cauchy_scale > 0.0)
	{
		description << " cauchy_scale=" << robust_cauchy_scale;
	}
	return description.str();
}

std::string MeasurementMapBackendRuntimeStats()
{
	std::ostringstream description;
	if (sparse_gicp) description << " gicp_matches=" << gicp_matches << " ";
#ifdef BATCH_LIO_ENABLE_CUDA
	if (map_backend == "representative_cuda") description << batchlio::CudaMapReport() << " ";
#endif
	description << "backend=" << map_backend_status
					<< " original_voxels=" << (ivox_ ? ivox_->NumValidGrids() : 0U)
					<< " original_points=" << (ivox_ ? ivox_->NumPoints() : 0U)
					<< " original_capacity=" << ivox_capacity;
	if (representative_cpu_map != nullptr)
	{
			description << " cpu_voxels=" << representative_cpu_map->NumVoxels()
						<< " cpu_rejected_insertions="
						<< representative_cpu_map->RejectedInsertions()
						<< " cpu_evicted_voxels="
						<< representative_cpu_map->EvictedVoxels()
						<< " prune_events=" << representative_prune_events
						<< " pruned_voxels=" << representative_pruned_voxels
					<< " cached_query_voxels="
					<< representative_cpu_map->NumCachedQueryVoxels()
					<< " cached_voxel_refs="
					<< representative_cpu_map->CachedVoxelReferences()
					<< " cache_payload_mib="
					<< (representative_cpu_map->EstimatedNeighborhoodCachePayloadBytes() /
						(1024.0 * 1024.0));
	}
	if (representative_verify_preexpanded)
	{
		description << " preexpanded_verified_queries="
					<< preexpanded_verified_queries.load(std::memory_order_relaxed)
					<< " preexpanded_mismatches="
					<< preexpanded_query_mismatches.load(std::memory_order_relaxed);
	}
	if (adaptive_residual_threshold_enabled)
	{
		description << " adaptive_threshold=" << adaptive_residual_model.threshold()
					<< " adaptive_updates=" << adaptive_residual_model.updates();
	}
	return description.str();
}

Eigen::Matrix<double, 24, 24> process_noise_cov_input()
{
	Eigen::Matrix<double, 24, 24> cov;
	cov.setZero();
	cov.block<3, 3>(3, 3).diagonal() << gyr_cov_input, gyr_cov_input, gyr_cov_input;
	cov.block<3, 3>(12, 12).diagonal() << acc_cov_input, acc_cov_input, acc_cov_input;
	cov.block<3, 3>(15, 15).diagonal() << b_gyr_cov, b_gyr_cov, b_gyr_cov;
	cov.block<3, 3>(18, 18).diagonal() << b_acc_cov, b_acc_cov, b_acc_cov;
	// MTK::get_cov<process_noise_input>::type cov = MTK::get_cov<process_noise_input>::type::Zero();
	// MTK::setDiagonal<process_noise_input, vect3, 0>(cov, &process_noise_input::ng, gyr_cov_input);// 0.03
	// MTK::setDiagonal<process_noise_input, vect3, 3>(cov, &process_noise_input::na, acc_cov_input); // *dt 0.01 0.01 * dt * dt 0.05
	// MTK::setDiagonal<process_noise_input, vect3, 6>(cov, &process_noise_input::nbg, b_gyr_cov); // *dt 0.00001 0.00001 * dt *dt 0.3 //0.001 0.0001 0.01
	// MTK::setDiagonal<process_noise_input, vect3, 9>(cov, &process_noise_input::nba, b_acc_cov);   //0.001 0.05 0.0001/out 0.01
	return cov;
}

Eigen::Matrix<double, 30, 30> process_noise_cov_output()
{
	Eigen::Matrix<double, 30, 30> cov;
	cov.setZero();
	cov.block<3, 3>(12, 12).diagonal() << vel_cov, vel_cov, vel_cov;
	cov.block<3, 3>(15, 15).diagonal() << gyr_cov_output, gyr_cov_output, gyr_cov_output;
	cov.block<3, 3>(18, 18).diagonal() << acc_cov_output, acc_cov_output, acc_cov_output;
	cov.block<3, 3>(24, 24).diagonal() << b_gyr_cov, b_gyr_cov, b_gyr_cov;
	cov.block<3, 3>(27, 27).diagonal() << b_acc_cov, b_acc_cov, b_acc_cov;
	return cov;
}

Eigen::Matrix<double, 24, 1> get_f_input(state_input &s, const input_ikfom &in)
{
	Eigen::Matrix<double, 24, 1> res = Eigen::Matrix<double, 24, 1>::Zero();
	vect3 omega;
	in.gyro.boxminus(omega, s.bg);
	vect3 a_inertial = s.rot * (in.acc-s.ba); // .normalized()
	for(int i = 0; i < 3; i++ ){
		res(i) = s.vel[i];
		res(i + 3) = omega[i]; 
		res(i + 12) = a_inertial[i] + s.gravity[i]; 
	}
	return res;
}

Eigen::Matrix<double, 30, 1> get_f_output(state_output &s, const input_ikfom &in)
{
	Eigen::Matrix<double, 30, 1> res = Eigen::Matrix<double, 30, 1>::Zero();
	vect3 a_inertial = s.rot * s.acc; // .normalized()
	for(int i = 0; i < 3; i++ ){
		res(i) = s.vel[i];
		res(i + 3) = s.omg[i]; 
		res(i + 12) = a_inertial[i] + s.gravity[i]; 
	}
	return res;
}

Eigen::Matrix<double, 24, 24> df_dx_input(state_input &s, const input_ikfom &in)
{
	Eigen::Matrix<double, 24, 24> cov = Eigen::Matrix<double, 24, 24>::Zero();
	cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
	vect3 acc_;
	in.acc.boxminus(acc_, s.ba);
	vect3 omega;
	in.gyro.boxminus(omega, s.bg);
	cov.template block<3, 3>(12, 3) = -s.rot*MTK::hat(acc_); // .normalized().toRotationMatrix()
	cov.template block<3, 3>(12, 18) = -s.rot; //.normalized().toRotationMatrix();
	// Eigen::Matrix<state_ikfom::scalar, 2, 1> vec = Eigen::Matrix<state_ikfom::scalar, 2, 1>::Zero();
	// Eigen::Matrix<state_ikfom::scalar, 3, 2> grav_matrix;
	// s.S2_Mx(grav_matrix, vec, 21);
	cov.template block<3, 3>(12, 21) = Eigen::Matrix3d::Identity(); // grav_matrix; 
	cov.template block<3, 3>(3, 15) = -Eigen::Matrix3d::Identity(); 
	return cov;
}

Eigen::Matrix<double, 30, 30> df_dx_output(state_output &s, const input_ikfom &in)
{
	Eigen::Matrix<double, 30, 30> cov = Eigen::Matrix<double, 30, 30>::Zero();
	cov.template block<3, 3>(0, 12) = Eigen::Matrix3d::Identity();
	cov.template block<3, 3>(12, 3) = -s.rot*MTK::hat(s.acc); // .normalized().toRotationMatrix()
	cov.template block<3, 3>(12, 18) = s.rot; //.normalized().toRotationMatrix();
	// Eigen::Matrix<state_ikfom::scalar, 2, 1> vec = Eigen::Matrix<state_ikfom::scalar, 2, 1>::Zero();
	// Eigen::Matrix<state_ikfom::scalar, 3, 2> grav_matrix;
	// s.S2_Mx(grav_matrix, vec, 21);
	cov.template block<3, 3>(12, 21) = Eigen::Matrix3d::Identity(); // grav_matrix; 
	cov.template block<3, 3>(3, 15) = Eigen::Matrix3d::Identity(); 
	return cov;
}

// Bound source support to 25 consecutive returns in this same time window.
// Never read an unprocessed future window or a previous frame.
static bool SparseMatch(int j, const PointVector& neighbors, const M3D& rotation)
{
	const int first = idx + 1;
	const int index = first + j;
	V3D source[25], target[NUM_MATCH_POINTS];
	std::size_t count = 0;
	for (int h = std::max(0, j-12); h < std::min(time_seq[k], j+13); ++h)
	{
		const auto& sample = pbody_list[first+h];
		if ((sample - pbody_list[index]).squaredNorm() <= 1.5 * 1.5)
			source[count++] = sample;
	}
	for (std::size_t i = 0; i < neighbors.size(); ++i)
		target[i] = neighbors[i].getVector3fMap().cast<double>();
	const V3D world = feats_down_world->points[index].getVector3fMap().cast<double>();
	return batchlio::MakeSparseFactor(source, count, target, neighbors.size(), world,
	                                  rotation, sparse_gicp_max_distance, sparse_gicp_sigma,
	                                  sparse_factors[j]);
}

template <typename State>
static void BuildLidarMeasurement(State &s, esekfom::dyn_share_modified<double> &ekfom_data)
{
	batchlio::FrameAccumScope _hmodel_scope(profiling_enable, batchlio::g_frame_acc.measurement_build_ms);
#ifdef BATCH_LIO_ENABLE_CUDA
	if (map_backend == "representative_cuda" && batchlio::TryCudaMeasurement(
			s.rot, s.pos, extrinsic_est_en ? M3D(s.offset_R_L_I) : Lidar_R_wrt_IMU,
			extrinsic_est_en ? V3D(s.offset_T_L_I) : Lidar_T_wrt_IMU,
			adaptive_residual_model, ekfom_data)) return;
#endif
	normvec->resize(time_seq[k]);
	int effect_num_k = 0, sparse_count = 0;
	M3D lidar_to_world;
	if (sparse_gicp)
	{
		sparse_factors.resize(time_seq[k]);
		lidar_to_world = M3D(s.rot) * (extrinsic_est_en ? M3D(s.offset_R_L_I) : Lidar_R_wrt_IMU);
	}
	double residual_squared_sum = 0.0;
	int residual_sample_count = 0;
	if (robust_cauchy_scale > 0.0) measurement_robust_weights.resize(time_seq[k]);
	const double adaptive_gate = adaptive_residual_threshold_enabled ?
		adaptive_residual_model.threshold() : 0.0;
	UpdateRepresentativeMapCenter(s);
	// Parallelize the per-point KNN and plane fit. Each iteration writes only
	// j-indexed slots (point_selected_surf, normvec, Nearest_Points, feats_down_world), so there
	// are no cross-iteration write conflicts; pabcd is made loop-private (was shared above) and
	// effect_num_k is reduced. The Jacobian-assembly pass below stays serial (sequential row m).
	#pragma omp parallel for if(ShouldParallelizeMeasurement(time_seq[k])) schedule(dynamic) reduction(+:effect_num_k,sparse_count,residual_squared_sum,residual_sample_count)
	for (int j = 0; j < time_seq[k]; j++)
	{
		VF(4) pabcd;
		pabcd.setZero();
		PointType &point_body_j  = feats_down_body->points[idx+j+1];
		PointType &point_world_j = feats_down_world->points[idx+j+1];
		pointBodyToWorld(&point_body_j, &point_world_j);
		auto &points_near = Nearest_Points[idx+j+1];
		QueryActiveCpuBackend(point_world_j, points_near);
		point_selected_surf[idx+j+1] = false;
		if (points_near.size() < NUM_MATCH_POINTS)
		{
			if (!sparse_gicp || points_near.size() < 3 ||
			    !SparseMatch(j, points_near, lidar_to_world)) continue;
			const double distance = sparse_factors[j].innovation.norm();
			if (!(pbody_list[idx+j+1].norm() > match_s * distance * distance) ||
			    (adaptive_gate > 0.0 && distance > adaptive_gate)) continue;
			if (robust_cauchy_scale > 0.0)
				measurement_robust_weights[j] = batchlio::CauchyWeight(distance, robust_cauchy_scale);
			point_selected_surf[idx+j+1] = 3;
			++sparse_count;
			effect_num_k += 3;
			continue;
		}
		if (!esti_plane(pabcd, points_near, plane_thr)) continue;
		const float pd2 = std::abs(pabcd(0) * point_world_j.x + pabcd(1) * point_world_j.y +
		                           pabcd(2) * point_world_j.z + pabcd(3));
		if (!(pbody_list[idx+j+1].norm() > match_s * pd2 * pd2)) continue;
		if (adaptive_residual_threshold_enabled)
		{
			residual_squared_sum += static_cast<double>(pd2) * pd2;
			++residual_sample_count;
			if (pd2 > adaptive_gate) continue;
		}
		point_selected_surf[idx+j+1] = true;
		normvec->points[j].x = pabcd(0);
		normvec->points[j].y = pabcd(1);
		normvec->points[j].z = pabcd(2);
		normvec->points[j].intensity = pabcd(3);
		if (robust_cauchy_scale > 0.0)
			measurement_robust_weights[j] = batchlio::CauchyWeight(pd2, robust_cauchy_scale);
		++effect_num_k;
	}
	if (adaptive_residual_threshold_enabled)
	{
		adaptive_residual_model.Update(residual_squared_sum,
			static_cast<std::size_t>(residual_sample_count));
	}
	if (effect_num_k == 0) 
	{
		ekfom_data.valid = false;
		return;
	}
	ekfom_data.M_Noise = laser_point_cov;
	// Small updates are cheaper in measurement space. For larger batches
	// the optional fixed-size reduction avoids allocating a tall Jacobian.
	const bool reduce = batch_information_update && effect_num_k >= State::DOF;
	ekfom_data.information_valid = reduce;
	if (reduce)
	{
		ekfom_data.information_rows = effect_num_k;
		ekfom_data.hth.setZero();
		ekfom_data.htz.setZero();
	}
	else
	{
		ekfom_data.h_x.resize(effect_num_k, 12);
		ekfom_data.z.resize(effect_num_k);
	}
	int m = 0;
	for (int j = 0; j < time_seq[k]; j++)
	{
		// A plane contributes one scalar row and a sparse pair contributes three.
		const int rows = point_selected_surf[idx+j+1];
		for (int axis = 0; axis < rows; ++axis)
		{
			Eigen::Matrix<double, 1, 12> row;
			V3D norm_vec;
			if (rows == 3) norm_vec = sparse_factors[j].W.row(axis).transpose();
			else norm_vec = V3D(normvec->points[j].x, normvec->points[j].y, normvec->points[j].z);
			if (extrinsic_est_en)
			{
				V3D p_body = pbody_list[idx+j+1];
				M3D p_crossmat, p_imu_crossmat;
				p_crossmat << SKEW_SYM_MATRX(p_body);
				V3D point_imu = s.offset_R_L_I * p_body + s.offset_T_L_I;
				p_imu_crossmat << SKEW_SYM_MATRX(point_imu);
				V3D C(s.rot.transpose() * norm_vec);
				V3D A(p_imu_crossmat * C);
				V3D B(p_crossmat * s.offset_R_L_I.transpose() * C);
				row << norm_vec(0), norm_vec(1), norm_vec(2), VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
			}
			else
			{   
				M3D point_crossmat = crossmat_list[idx+j+1];
				V3D C(s.rot.transpose() * norm_vec); // conjugate().normalized()
				V3D A(point_crossmat * C);
				row << norm_vec(0), norm_vec(1), norm_vec(2), VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
			}
			double residual = rows == 3 ? sparse_factors[j].innovation(axis) :
				-norm_vec(0) * feats_down_world->points[idx+j+1].x -norm_vec(1) * feats_down_world->points[idx+j+1].y -norm_vec(2) * feats_down_world->points[idx+j+1].z-normvec->points[j].intensity;
			if (robust_cauchy_scale > 0.0)
			{
				const double square_root_weight = std::sqrt(measurement_robust_weights[j]);
				row *= square_root_weight;
				residual *= square_root_weight;
			}
			if (reduce)
			{
				ekfom_data.hth.noalias() += row.transpose() * row;
				ekfom_data.htz.noalias() += row.transpose() * residual;
			}
			else
			{
				ekfom_data.h_x.row(m) = row;
				ekfom_data.z(m) = residual;
			}
			
			m++;
		}
	}
	gicp_matches += sparse_count;
	effct_feat_num += effect_num_k;
}

void h_model_input(state_input &s, Eigen::Matrix3d, Eigen::Matrix3d,
                   esekfom::dyn_share_modified<double> &data)
{
    BuildLidarMeasurement(s, data);
}

void h_model_output(state_output &s, Eigen::Matrix3d, Eigen::Matrix3d,
                    esekfom::dyn_share_modified<double> &data)
{
    BuildLidarMeasurement(s, data);
}

void h_model_IMU_output(state_output &s, esekfom::dyn_share_modified<double> &ekfom_data)
{
    std::memset(ekfom_data.satu_check, false, 6);
	ekfom_data.z_IMU.block<3,1>(0, 0) = angvel_avr - s.omg - s.bg;
	ekfom_data.z_IMU.block<3,1>(3, 0) = acc_avr * G_m_s2 / acc_norm - s.acc - s.ba;
    ekfom_data.R_IMU << imu_meas_omg_cov, imu_meas_omg_cov, imu_meas_omg_cov, imu_meas_acc_cov, imu_meas_acc_cov, imu_meas_acc_cov;
	if(check_satu)
	{
		if(fabs(angvel_avr(0)) >= 0.99 * satu_gyro)
		{
			ekfom_data.satu_check[0] = true; 
			ekfom_data.z_IMU(0) = 0.0;
		}
		
		if(fabs(angvel_avr(1)) >= 0.99 * satu_gyro) 
		{
			ekfom_data.satu_check[1] = true;
			ekfom_data.z_IMU(1) = 0.0;
		}
		
		if(fabs(angvel_avr(2)) >= 0.99 * satu_gyro)
		{
			ekfom_data.satu_check[2] = true;
			ekfom_data.z_IMU(2) = 0.0;
		}
		
		if(fabs(acc_avr(0)) >= 0.99 * satu_acc)
		{
			ekfom_data.satu_check[3] = true;
			ekfom_data.z_IMU(3) = 0.0;
		}

		if(fabs(acc_avr(1)) >= 0.99 * satu_acc) 
		{
			ekfom_data.satu_check[4] = true;
			ekfom_data.z_IMU(4) = 0.0;
		}

		if(fabs(acc_avr(2)) >= 0.99 * satu_acc) 
		{
			ekfom_data.satu_check[5] = true;
			ekfom_data.z_IMU(5) = 0.0;
		}
	}
}

void pointBodyToWorld(PointType const * const pi, PointType * const po)
{    
    V3D p_body(pi->x, pi->y, pi->z);
    
    V3D p_global;
	if (extrinsic_est_en)
	{	
		if (!use_imu_as_input)
		{
			p_global = kf_output.x_.rot * (kf_output.x_.offset_R_L_I * p_body + kf_output.x_.offset_T_L_I) + kf_output.x_.pos;
		}
		else
		{
			p_global = kf_input.x_.rot * (kf_input.x_.offset_R_L_I * p_body + kf_input.x_.offset_T_L_I) + kf_input.x_.pos;
		}
	}
	else
	{
		if (!use_imu_as_input)
		{
			p_global = kf_output.x_.rot * (Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU) + kf_output.x_.pos; // .normalized()
		}
		else
		{
			p_global = kf_input.x_.rot * (Lidar_R_wrt_IMU * p_body + Lidar_T_wrt_IMU) + kf_input.x_.pos; // .normalized()
		}
	}

	    *po = *pi;
	    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

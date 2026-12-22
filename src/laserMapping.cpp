#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include "li_initialization.h"
#ifdef BATCH_LIO_ENABLE_CUDA
#include "cuda/measurement_bridge.h"
#endif
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <omp.h>
#include <sys/stat.h>
#include "deskew.h"
#include "stage_profiler.h"   // per-stage profiler

using namespace std;     

string root_dir = ROOT_DIR;

namespace
{
bool EnsureDirectory(const std::string& path, std::string& error)
{
    struct stat path_stat {};
    if (::stat(path.c_str(), &path_stat) == 0)
    {
        if (S_ISDIR(path_stat.st_mode)) return true;
        error = path + " exists but is not a directory";
        return false;
    }

    const int stat_error = errno;
    if (stat_error != ENOENT)
    {
        error = "cannot inspect " + path + ": " + std::strerror(stat_error);
        return false;
    }

    if (::mkdir(path.c_str(), 0755) == 0) return true;

    const int mkdir_error = errno;
    // Another process may have created the directory between stat() and mkdir().
    if (mkdir_error == EEXIST && ::stat(path.c_str(), &path_stat) == 0 &&
        S_ISDIR(path_stat.st_mode))
    {
        return true;
    }

    error = "cannot create " + path + ": " + std::strerror(mkdir_error);
    return false;
}
}  // namespace

bool init_map = false, flg_first_scan = true;

// Time Log Variables
double match_time = 0, solve_time = 0, propag_time = 0, update_time = 0;

bool  flg_reset = false;

//surf feature in map
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body_space(new PointCloudXYZI());
PointCloudXYZI::Ptr init_feats_world(new PointCloudXYZI());
pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

V3D euler_cur;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::PoseStamped msg_body_pose;
std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster;

inline void dump_lio_state_to_log(FILE *fp)  
{
    if (fp == nullptr) return;

    V3D rot_ang;
    if (!use_imu_as_input)
    {
        rot_ang = SO3ToEuler(kf_output.x_.rot);
    }
    else
    {
        rot_ang = SO3ToEuler(kf_input.x_.rot);
    }
    
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    if (use_imu_as_input)
    {
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.pos(0), kf_input.x_.pos(1), kf_input.x_.pos(2)); // Pos  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.vel(0), kf_input.x_.vel(1), kf_input.x_.vel(2)); // Vel  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.bg(0), kf_input.x_.bg(1), kf_input.x_.bg(2));    // Bias_g  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.ba(0), kf_input.x_.ba(1), kf_input.x_.ba(2));    // Bias_a  
        fprintf(fp, "%lf %lf %lf ", kf_input.x_.gravity(0), kf_input.x_.gravity(1), kf_input.x_.gravity(2)); // Bias_a  
    }
    else
    {
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.pos(0), kf_output.x_.pos(1), kf_output.x_.pos(2)); // Pos  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.vel(0), kf_output.x_.vel(1), kf_output.x_.vel(2)); // Vel  
        fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.bg(0), kf_output.x_.bg(1), kf_output.x_.bg(2));    // Bias_g  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.ba(0), kf_output.x_.ba(1), kf_output.x_.ba(2));    // Bias_a  
        fprintf(fp, "%lf %lf %lf ", kf_output.x_.gravity(0), kf_output.x_.gravity(1), kf_output.x_.gravity(2)); // Bias_a  
    }
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu;
    if (extrinsic_est_en)
    {
        if (!use_imu_as_input)
        {
            p_body_imu = kf_output.x_.offset_R_L_I * p_body_lidar + kf_output.x_.offset_T_L_I;
        }
        else
        {
            p_body_imu = kf_input.x_.offset_R_L_I * p_body_lidar + kf_input.x_.offset_T_L_I;
        }
    }
    else
    {
        p_body_imu = Lidar_R_wrt_IMU * p_body_lidar + Lidar_T_wrt_IMU;
    }
    *po = *pi;
    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void MapIncremental() {
    static PointVector points_to_add;
    points_to_add.clear();
    const std::size_t cur_pts = feats_down_world->size();
    if (points_to_add.capacity() < cur_pts) points_to_add.reserve(cur_pts);

    for (size_t i = 0; i < cur_pts; ++i) {
        /* decide if need add to map */
        PointType &point_world = feats_down_world->points[i];
#ifdef BATCH_LIO_ENABLE_CUDA
        bool insert;
        if (batchlio::CudaInsertionDecision(i, insert)) {
            if (insert) points_to_add.emplace_back(point_world);
            continue;
        }
#endif
        if (!Nearest_Points[i].empty()) {
            const PointVector &points_near = Nearest_Points[i];

            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min).array().floor() + 0.5) * filter_size_map_min;
            bool need_add = true;
            for (std::size_t readd_i = 0; readd_i < points_near.size(); ++readd_i) {
                Eigen::Vector3f dis_2_center = points_near[readd_i].getVector3fMap() - center;
                if (fabs(dis_2_center.x()) < 0.5 * filter_size_map_min &&
                    fabs(dis_2_center.y()) < 0.5 * filter_size_map_min &&
                    fabs(dis_2_center.z()) < 0.5 * filter_size_map_min) {
                    need_add = false;
                    break;
                }
            }
            if (need_add) {
                points_to_add.emplace_back(point_world);
            }
        } else {
            points_to_add.emplace_back(point_world);
        }
    }
    AddPointsToMapBackends(points_to_add);
}

void publish_init_map(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFullRes)
{
    sensor_msgs::msg::PointCloud2 laserCloudmsg;

    pcl::toROSMsg(*init_feats_world, laserCloudmsg);

    laserCloudmsg.header.stamp = stamp_from_sec(lidar_end_time);
    laserCloudmsg.header.frame_id = "camera_init";
    pubLaserCloudFullRes->publish(laserCloudmsg);
}

PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
PointCloudXYZI::Ptr publish_body_buffer(new PointCloudXYZI());
int pcd_scan_wait_num = 0;
std::uint64_t path_frame_counter = 0;
void publish_frame_world(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFullRes)
{
    if (scan_pub_en)
    {
        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*feats_down_world, laserCloudmsg);
        
        laserCloudmsg.header.stamp = stamp_from_sec(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFullRes->publish(laserCloudmsg);
        // publish_count -= PUBFRAME_PERIOD;
    }
    
    /**************** save map ****************/
    /* Make sure enough memory is available; PCD saving affects real-time performance. */
    if (pcd_save_en)
    {
        *pcl_wait_save += *feats_down_world;

        ++pcd_scan_wait_num;
        if (pcd_save_interval > 0 && pcl_wait_save->size() > 0 &&
            pcd_scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
            pcl_wait_save->clear();
            pcd_scan_wait_num = 0;
        }
    }
}

void publish_frame_body(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body)
{
    const std::size_t size = feats_undistort->points.size();
    publish_body_buffer->resize(size);

    for (std::size_t i = 0; i < size; ++i)
    {
        pointBodyLidarToIMU(&feats_undistort->points[i], \
                            &publish_body_buffer->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*publish_body_buffer, laserCloudmsg);
    laserCloudmsg.header.stamp = stamp_from_sec(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body->publish(laserCloudmsg);
    // publish_count -= PUBFRAME_PERIOD;
}

template<typename T>
void set_posestamp(T & out)
{
    if (!use_imu_as_input)
    {
        out.position.x = kf_output.x_.pos(0);
        out.position.y = kf_output.x_.pos(1);
        out.position.z = kf_output.x_.pos(2);
        Eigen::Quaterniond q(kf_output.x_.rot);
        out.orientation.x = q.coeffs()[0];
        out.orientation.y = q.coeffs()[1];
        out.orientation.z = q.coeffs()[2];
        out.orientation.w = q.coeffs()[3];
    }
    else
    {
        out.position.x = kf_input.x_.pos(0);
        out.position.y = kf_input.x_.pos(1);
        out.position.z = kf_input.x_.pos(2);
        Eigen::Quaterniond q(kf_input.x_.rot);
        out.orientation.x = q.coeffs()[0];
        out.orientation.y = q.coeffs()[1];
        out.orientation.z = q.coeffs()[2];
        out.orientation.w = q.coeffs()[3];
    }
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped)
{
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    if (publish_odometry_without_downsample)
    {
        odomAftMapped.header.stamp = stamp_from_sec(time_current);
    }
    else
    {
        odomAftMapped.header.stamp = stamp_from_sec(lidar_end_time);
    }
    set_posestamp(odomAftMapped.pose.pose);

    pubOdomAftMapped->publish(odomAftMapped);
    if (profiling_enable && !publish_odometry_without_downsample)
    {
        batchlio::g_profiler.add("lidar_to_odom", (omp_get_wtime() - Measures.callback_start) * 1e3);
    }

    geometry_msgs::msg::TransformStamped trans;
    trans.header.stamp = odomAftMapped.header.stamp;
    trans.header.frame_id = "camera_init";
    trans.child_frame_id = "body";
    trans.transform.translation.x = odomAftMapped.pose.pose.position.x;
    trans.transform.translation.y = odomAftMapped.pose.pose.position.y;
    trans.transform.translation.z = odomAftMapped.pose.pose.position.z;
    trans.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    trans.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    trans.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    trans.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    tf_broadcaster->sendTransform(trans);
}

void publish_path(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    ++path_frame_counter;
    if (path_frame_counter % static_cast<std::uint64_t>(path_publish_interval) != 0U) return;

    set_posestamp(msg_body_pose.pose);
    msg_body_pose.header.stamp = stamp_from_sec(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";
    path.header.stamp = msg_body_pose.header.stamp;
    if (path_max_poses > 0 && path.poses.size() >= static_cast<std::size_t>(path_max_poses)) {
        // Amortized half-trim keeps memory and serialization cost bounded
        // without paying an O(N) front erase on every update.
        const std::size_t trim = std::max<std::size_t>(1U, path.poses.size() / 2U);
        path.poses.erase(path.poses.begin(), path.poses.begin() + trim);
    }
    path.poses.emplace_back(msg_body_pose);
    pubPath->publish(path);
}        

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto nh = std::make_shared<rclcpp::Node>("laserMapping");
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(nh);
    try
    {
        readParameters(nh);
    }
    catch (const std::exception& error)
    {
        RCLCPP_FATAL(nh->get_logger(), "Invalid Batch-LIO configuration: %s", error.what());
        executor.remove_node(nh);
        rclcpp::shutdown();
        return 2;
    }
    tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(nh);
    const bool event_driven = nh->declare_parameter<bool>("event_driven", true);
    // Keep OpenMP controllable on shared/embedded CPUs. The former hard-coded
    // 16-thread team reduced latency but inflated total CPU for ~8-point batches.
    const int runtime_omp_limit = std::max(1, omp_get_max_threads());
    const int requested_omp_threads = batch_omp_threads <= 0 ?
        std::min(runtime_omp_limit, 16) : batch_omp_threads;
    const int effective_omp_threads = batch_omp ?
        std::max(1, std::min(runtime_omp_limit, requested_omp_threads)) : 1;
    omp_set_dynamic(0);
    omp_set_num_threads(effective_omp_threads);
    batch_omp_min_points = std::max(1, batch_omp_min_points);
    printf("[batch-LIO] batch_dt=%.5f s, batch_omp=%d, omp_threads=%d, omp_min_points=%d\n",
           batch_dt, (int)batch_omp, effective_omp_threads, batch_omp_min_points);
    batchlio::g_profiler.omp_threads = effective_omp_threads;
    cout<<"lidar_type: "<<lidar_type<<endl;
    ivox_ = std::make_shared<IVoxType>(ivox_options_);
    if (!InitializeMeasurementMapBackend())
    {
        RCLCPP_FATAL(nh->get_logger(), "%s", MeasurementMapBackendDescription().c_str());
        tf_broadcaster.reset();
        rclcpp::shutdown();
        return 2;
    }
    RCLCPP_INFO(nh->get_logger(), "measurement map backend: %s",
                MeasurementMapBackendDescription().c_str());
    
    path.header.stamp    = stamp_from_sec(lidar_end_time);
    path.header.frame_id ="camera_init";

    /*** variables definition for counting ***/
    int frame_num = 0;
    double aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0;
    double aver_time_solve = 0, aver_time_propag = 0;

    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    
        Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
        Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
    
    if (extrinsic_est_en)
    {
        if (!use_imu_as_input)
        {
            kf_output.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_output.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        }
        else
        {
            kf_input.x_.offset_R_L_I = Lidar_R_wrt_IMU;
            kf_input.x_.offset_T_L_I = Lidar_T_wrt_IMU;
        }
    }

    p_imu->lidar_type = p_pre->lidar_type = lidar_type;
    p_imu->imu_en = imu_en;

    kf_input.init_dyn_share_modified_2h(get_f_input, df_dx_input, h_model_input);
    kf_output.init_dyn_share_modified_3h(get_f_output, df_dx_output, h_model_output, h_model_IMU_output);
    Eigen::Matrix<double, 24, 24> P_init; // = MD(18, 18)::Identity() * 0.1;
    reset_cov(P_init);
    kf_input.change_P(P_init);
    Eigen::Matrix<double, 30, 30> P_init_output; // = MD(24, 24)::Identity() * 0.01;
    reset_cov_output(P_init_output);
    kf_output.change_P(P_init_output);
    Eigen::Matrix<double, 24, 24> Q_input = process_noise_cov_input();
    Eigen::Matrix<double, 30, 30> Q_output = process_noise_cov_output();
    /*** debug record ***/
    FILE *fp = nullptr;
    if (runtime_pos_log)
    {
        const auto log_dir = nh->declare_parameter<std::string>("log_directory", root_dir + "Log");
        string log_error;
        if (EnsureDirectory(log_dir, log_error))
        {
            const string pos_log_dir = log_dir + "/pos_log.txt";
            fp = fopen(pos_log_dir.c_str(), "w");
            if (fp == nullptr)
            {
                RCLCPP_WARN(nh->get_logger(), "Cannot open %s: %s; position log disabled",
                            pos_log_dir.c_str(), std::strerror(errno));
            }
            open_file(log_dir);
        }
        else
        {
            RCLCPP_WARN(nh->get_logger(), "%s; runtime file logging disabled", log_error.c_str());
        }
    }

    if (pcd_save_en)
    {
        string pcd_dir = root_dir;
        if (!pcd_dir.empty() && pcd_dir.back() != '/') pcd_dir.push_back('/');
        pcd_dir += "PCD";
        string pcd_error;
        if (!EnsureDirectory(pcd_dir, pcd_error))
        {
            RCLCPP_WARN(nh->get_logger(), "%s; PCD saving disabled", pcd_error.c_str());
            pcd_save_en = false;
        }
    }

    /*** ROS2 subscribe / publish initialization ***/
    // SensorDataQoS defaults to a history depth of only five. That is too
    // shallow when a large point-cloud callback or map update temporarily
    // occupies this single-threaded executor: IMU data (and, under sustained
    // load, LiDAR scans) can be discarded before their callbacks run. Keep
    // best-effort compatibility with hardware drivers, but use independently
    // bounded histories sized for each stream.
    auto lidar_qos = rclcpp::SensorDataQoS();
    lidar_qos.keep_last(static_cast<std::size_t>(lidar_qos_depth));
    auto imu_qos = rclcpp::SensorDataQoS();
    imu_qos.keep_last(static_cast<std::size_t>(imu_qos_depth));
    if (sensor_qos_reliable)
    {
        lidar_qos.reliable();
        imu_qos.reliable();
    }
    rclcpp::SubscriptionBase::SharedPtr sub_pcl;
    if (p_pre->lidar_type == AVIA)
        sub_pcl = nh->create_subscription<livox_ros_driver2::msg::CustomMsg>(lid_topic, lidar_qos, livox_pcl_cbk);
    else
        sub_pcl = nh->create_subscription<sensor_msgs::msg::PointCloud2>(lid_topic, lidar_qos, standard_pcl_cbk);
    auto sub_imu = nh->create_subscription<sensor_msgs::msg::Imu>(imu_topic, imu_qos, imu_cbk);
    (void)sub_pcl;
    (void)sub_imu;
    RCLCPP_INFO(nh->get_logger(), "sensor QoS: reliability=%s lidar_history=%d imu_history=%d",
                sensor_qos_reliable ? "reliable" : "best_effort",
                lidar_qos_depth, imu_qos_depth);

    // Bounded publisher histories prevent a slow subscriber from retaining
    // hundreds of large point clouds. Reliable delivery remains compatible
    // with the existing RViz/downstream subscriber defaults.
    const auto cloud_qos = rclcpp::QoS(rclcpp::KeepLast(5)).reliable();
    const auto state_qos = rclcpp::QoS(rclcpp::KeepLast(50)).reliable();
    auto pubLaserCloudFullRes      = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", cloud_qos);
    auto pubLaserCloudFullRes_body = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", cloud_qos);
    auto pubLaserCloudMap          = nh->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", cloud_qos);
    auto pubOdomAftMapped          = nh->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", state_qos);
    auto pubPath                   = nh->create_publisher<nav_msgs::msg::Path>("/path", 1);
//------------------------------------------------------------------------------------------------------
    while (rclcpp::ok())
    {
        executor.spin_some();
        if (!sync_packages(Measures))
        {
            // Block briefly for sensor work instead of polling at 500 Hz while
            // idle. A ready callback wakes the executor immediately; the
            // timeout only guarantees prompt shutdown on a quiet system.
            if (event_driven)
                executor.spin_once(std::chrono::milliseconds(2));
            else
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }
        {
            if (flg_reset)
            {
                RCLCPP_WARN(rclcpp::get_logger("batch_lio"), "reset when rosbag play back");
                p_imu->Reset();
                feats_undistort.reset(new PointCloudXYZI());
                feats_down_body.reset(new PointCloudXYZI());
                feats_down_world.reset(new PointCloudXYZI());
                init_feats_world.reset(new PointCloudXYZI());
                path.poses.clear();
                path_frame_counter = 0;
                pcl_wait_save->clear();
                pcd_scan_wait_num = 0;
                frame_num = 0;
                aver_time_consu = aver_time_icp = aver_time_match = 0.0;
                aver_time_solve = aver_time_propag = 0.0;
                batchlio::g_profiler.reset();
                if (use_imu_as_input)
                {
                    state_in = state_input();
                    if (extrinsic_est_en)
                    {
                        state_in.offset_R_L_I = Lidar_R_wrt_IMU;
                        state_in.offset_T_L_I = Lidar_T_wrt_IMU;
                    }
                    kf_input.change_x(state_in);
                    kf_input.change_P(P_init);
                }
                else
                {
                    state_out = state_output();
                    if (extrinsic_est_en)
                    {
                        state_out.offset_R_L_I = Lidar_R_wrt_IMU;
                        state_out.offset_T_L_I = Lidar_T_wrt_IMU;
                    }
                    kf_output.change_x(state_out);
                    kf_output.change_P(P_init_output);
                }
                flg_first_scan = true;
                is_first_frame = true;
                first_imu_time = 0.0;
                time_update_last = 0.0;
                time_current = 0.0;
                time_predict_last_const = 0.0;
                t_last = 0.0;
                flg_reset = false;
                init_map = false;
                
                {
                    ivox_.reset(new IVoxType(ivox_options_));
                    ResetMeasurementMapBackend();
                }
            }

            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                flg_first_scan = false;
                if (first_imu_time < 1)
                {
                    first_imu_time = stamp_to_sec(imu_next.header.stamp);
                    printf("first imu time: %f\n", first_imu_time);
                }
                time_current = 0.0;
                if(imu_en)
                {
                    // imu_next = *(imu_deque.front());
                    kf_input.x_.gravity << VEC_FROM_ARRAY(gravity);
                    kf_output.x_.gravity << VEC_FROM_ARRAY(gravity);
                    // kf_output.x_.acc << VEC_FROM_ARRAY(gravity);
                    // kf_output.x_.acc *= -1; 

                    {
                        while (Measures.lidar_beg_time > stamp_to_sec(imu_next.header.stamp)) // if it is needed for the new map?
                        {
                            imu_deque.pop_front();
                            if (imu_deque.empty())
                            {
                                break;
                            }
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                            // imu_deque.pop();
                        }
                    }
                }
                else
                {
                    kf_input.x_.gravity << VEC_FROM_ARRAY(gravity); // _init);
                    kf_output.x_.gravity << VEC_FROM_ARRAY(gravity); //_init);
                    kf_output.x_.acc << VEC_FROM_ARRAY(gravity); //_init);
                    kf_output.x_.acc *= -1; 
                    p_imu->imu_need_init_ = false;
                    // p_imu->after_imu_init_ = true;
                }     
                G_m_s2 = std::sqrt(gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2]);
            }

            double t0,t1,t2,t3,t5,solve_start;
            match_time = 0;
            solve_time = 0;
            propag_time = 0;
            update_time = 0;
            t0 = omp_get_wtime();
            if (profiling_enable) batchlio::g_frame_acc.reset();
            
            /*** downsample the feature points in a scan ***/
            t1 = omp_get_wtime();
            p_imu->Process(Measures, feats_undistort);
            if(space_down_sample)
            {
                downSizeFilterSurf.setInputCloud(feats_undistort);
                downSizeFilterSurf.filter(*feats_down_body);
                sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list); 
            }
            else
            {
                feats_down_body = Measures.lidar;
                sort(feats_down_body->points.begin(), feats_down_body->points.end(), time_list); 
            }
            {
                time_seq = time_compressing_batch<int>(feats_down_body, batch_dt * 1000.0);  // configured batch window (s -> ms)
                feats_down_size = feats_down_body->points.size();
            }
            if (profiling_enable) batchlio::g_profiler.add("preprocess_downsample_batch", (omp_get_wtime() - t1) * 1e3);

            if (!p_imu->after_imu_init_) // !p_imu->UseLIInit && 
            {
                if (!p_imu->imu_need_init_)
                { 
                    V3D tmp_gravity;
                    if (imu_en)
                    {
                        if (!batchlio::NormalizeToMagnitude(-p_imu->mean_acc, G_m_s2,
                                                            tmp_gravity))
                        {
                            RCLCPP_ERROR(nh->get_logger(),
                                         "IMU initialization rejected: acceleration mean is zero or non-finite; restarting initialization");
                            p_imu->Reset();
                            continue;
                        }
                    }
                    else
                    {tmp_gravity << VEC_FROM_ARRAY(gravity_init);
                    p_imu->after_imu_init_ = true;
                    }
                    // V3D tmp_gravity << VEC_FROM_ARRAY(gravity_init);
                    M3D rot_init;
                    if (!p_imu->Set_init(tmp_gravity, rot_init))
                    {
                        RCLCPP_ERROR(nh->get_logger(),
                                     "IMU initialization rejected: gravity alignment is invalid; restarting initialization");
                        p_imu->Reset();
                        continue;
                    }
                    kf_input.x_.rot = rot_init;
                    kf_output.x_.rot = rot_init;
                    // kf_input.x_.rot; //.normalize();
                    // kf_output.x_.rot; //.normalize();
                    kf_output.x_.acc = - rot_init.transpose() * kf_output.x_.gravity;
                }
                else{
                continue;}
            }
            /*** initialize the map ***/
            if(!init_map)
            {
                feats_down_world->resize(feats_undistort->size());
                for(std::size_t i = 0; i < feats_undistort->size(); ++i)
                {
                    {
                        pointBodyToWorld(&(feats_undistort->points[i]), &(feats_down_world->points[i]));
                    }
                }
                for (size_t i = 0; i < feats_down_world->size(); i++) 
                {
                    init_feats_world->points.emplace_back(feats_down_world->points[i]);
                }
                if(init_feats_world->size() < static_cast<std::size_t>(init_map_size))
                {init_map = false;}
                else
                {   
                    AddPointsToMapBackends(init_feats_world->points);
                    publish_init_map(pubLaserCloudMap); //(pubLaserCloudFullRes);
                    
                    init_feats_world.reset(new PointCloudXYZI());
                    init_map = true;
                }
                continue;
            }

            /*** ICP and Kalman filter update ***/
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            Nearest_Points.resize(feats_down_size);
#ifdef BATCH_LIO_ENABLE_CUDA
            batchlio::BeginCudaFrame(feats_down_size);
#endif
            point_selected_surf.assign(static_cast<std::size_t>(feats_down_size), 0U);

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            // operator[] below requires constructed elements. reserve() alone only
            // allocates storage and left both vectors at size zero, which made the
            // indexed writes undefined behaviour.
            crossmat_list.resize(feats_down_size);
            pbody_list.resize(feats_down_size);
            // pbody_ext_list.reserve(feats_down_size);
                          
            for (size_t i = 0; i < feats_down_body->size(); i++)
            {
                const V3D point_this(feats_down_body->points[i].x,
                            feats_down_body->points[i].y,
                            feats_down_body->points[i].z);
                pbody_list[i]=point_this;
                const V3D jacobian_point = deskew_rotation_jacobian_point(
                    point_this, extrinsic_est_en, Lidar_R_wrt_IMU, Lidar_T_wrt_IMU);
                M3D point_crossmat;
                point_crossmat << SKEW_SYM_MATRX(jacobian_point);
                crossmat_list[i]=point_crossmat;
            }
            if (!use_imu_as_input)
            {     
                bool imu_upda_cov = false;
                effct_feat_num = 0;
                /**** point by point update ****/
                if (time_seq.size() > 0)
                {
                double pcl_beg_time = Measures.lidar_beg_time;
                idx = -1;
                for (k = 0; k < static_cast<int>(time_seq.size()); ++k)
                {
                    PointType &point_body  = feats_down_body->points[idx+time_seq[k]];

                    time_current = point_body.curvature / 1000.0 + pcl_beg_time;

                    if (is_first_frame)
                    {
                        if(imu_en)
                        {
                            while (time_current > stamp_to_sec(imu_next.header.stamp))
                            {
                                imu_deque.pop_front();
                                if (imu_deque.empty()) break;
                                imu_last = imu_next;
                                imu_next = *(imu_deque.front());
                            }
                            angvel_avr<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                            acc_avr   <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                        }
                        is_first_frame = false;
                        imu_upda_cov = true;
                        time_update_last = time_current;
                        time_predict_last_const = time_current;
                    }
                    if(imu_en && !imu_deque.empty())
                    {
                        bool last_imu = stamp_to_sec(imu_next.header.stamp) == stamp_to_sec(imu_deque.front()->header.stamp);
                        while (stamp_to_sec(imu_next.header.stamp) < time_predict_last_const && !imu_deque.empty())
                        {
                            if (!last_imu)
                            {
                                imu_last = imu_next;
                                imu_next = *(imu_deque.front());
                                break;
                            }
                            else
                            {
                                imu_deque.pop_front();
                                if (imu_deque.empty()) break;
                                imu_last = imu_next;
                                imu_next = *(imu_deque.front());
                            }
                        }
                        bool imu_comes = time_current > stamp_to_sec(imu_next.header.stamp);
                        while (imu_comes) 
                        {
                            imu_upda_cov = true;
                            angvel_avr<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                            acc_avr   <<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z;

                            /*** covariance update ***/
                            double dt = stamp_to_sec(imu_next.header.stamp) - time_predict_last_const;
                            kf_output.predict(dt, Q_output, input_in, true, false);
                            time_predict_last_const = stamp_to_sec(imu_next.header.stamp); // big problem
                            
                            {
                                double dt_cov = stamp_to_sec(imu_next.header.stamp) - time_update_last; 

                                if (dt_cov > 0.0)
                                {
                                    time_update_last = stamp_to_sec(imu_next.header.stamp);
                                    double propag_imu_start = omp_get_wtime();

                                    kf_output.predict(dt_cov, Q_output, input_in, false, true);

                                    propag_time += omp_get_wtime() - propag_imu_start;
                                    double solve_imu_start = omp_get_wtime();
                                    kf_output.update_iterated_dyn_share_IMU();
                                    solve_time += omp_get_wtime() - solve_imu_start;
                                }
                            }
                            imu_deque.pop_front();
                            if (imu_deque.empty()) break;
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                            imu_comes = time_current > stamp_to_sec(imu_next.header.stamp);
                        }
                    }
                    if (flg_reset)
                    {
                        break;
                    }

                    double dt = time_current - time_predict_last_const;
                    double propag_state_start = omp_get_wtime();
                    if(!prop_at_freq_of_imu)
                    {
                        double dt_cov = time_current - time_update_last;
                        if (dt_cov > 0.0)
                        {
                            kf_output.predict(dt_cov, Q_output, input_in, false, true);
                            time_update_last = time_current;   
                        }
                    }
                    kf_output.predict(dt, Q_output, input_in, true, false);
                    propag_time += omp_get_wtime() - propag_state_start;
                    time_predict_last_const = time_current;
                    double t_update_start = omp_get_wtime();

                    // batch-LIO: de-skew every point in this window to the window reference
                    // time (its last point == time_current, to which the state was just propagated)
                    // using the state's body angular velocity and world linear velocity
                    // (eq 3.44-3.47). Refresh the three buffers h_model_output reads: the body
                    // point (-> world transform / KNN), pbody_list and crossmat_list (-> Jacobian).
                    // Skipped when batch_dt<=0 (point-wise mode stays bit-identical to Point-LIO).
                    if (batch_dt > 0.0 && batch_deskew && time_seq[k] > 1)
                    {
                        batchlio::FrameAccumScope _deskew_scope(profiling_enable, batchlio::g_frame_acc.deskew_ms);
                        const double t_last_ms = feats_down_body->points[idx + time_seq[k]].curvature;
                        const V3D omg_b = kf_output.x_.omg;   // I_omega (body frame)
                        const V3D vel_w = kf_output.x_.vel;   // G_v (world frame)
                        const Eigen::Matrix3d R_I = kf_output.x_.rot;  // G_R_I at time_current
                        for (int jj = 1; jj <= time_seq[k]; jj++)
                        {
                            PointType &pb = feats_down_body->points[idx + jj];
                            const double dt_j = (pb.curvature - t_last_ms) / 1000.0;  // seconds, <= 0
                            V3D pd = deskew_point(V3D(pb.x, pb.y, pb.z), dt_j, omg_b, vel_w, R_I);
                            pb.x = pd(0); pb.y = pd(1); pb.z = pd(2);
                            pbody_list[idx + jj] = pd;
                            const V3D jacobian_point = deskew_rotation_jacobian_point(
                                pd, extrinsic_est_en, Lidar_R_wrt_IMU, Lidar_T_wrt_IMU);
                            M3D pc; pc << SKEW_SYM_MATRX(jacobian_point);
                            crossmat_list[idx + jj] = pc;
                        }
                    }

                    if (feats_down_size < 1)
                    {
                        RCLCPP_WARN(rclcpp::get_logger("batch_lio"), "No point, skip this scan!");
                        idx += time_seq[k];
                        continue;
                    }
                    if (!kf_output.update_iterated_dyn_share_modified()) 
                    {
                        idx = idx+time_seq[k];
                        continue;
                    }
                    solve_start = omp_get_wtime();
                        
                    if (publish_odometry_without_downsample)
                    {
                        /******* Publish odometry *******/

                        publish_odometry(pubOdomAftMapped);
                        if (runtime_pos_log)
                        {
                            euler_cur = SO3ToEuler(kf_output.x_.rot);
                            fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_output.x_.pos.transpose() << " " << kf_output.x_.vel.transpose() \
                            <<" "<<kf_output.x_.omg.transpose()<<" "<<kf_output.x_.acc.transpose()<<" "<<kf_output.x_.gravity.transpose()<<" "<<kf_output.x_.bg.transpose()<<" "<<kf_output.x_.ba.transpose()<<" "<<feats_undistort->points.size()<<endl;
                        }
                    }

                    for (int j = 0; j < time_seq[k]; j++)
                    {
                        PointType &point_body_j  = feats_down_body->points[idx+j+1];
                        PointType &point_world_j = feats_down_world->points[idx+j+1];
                        pointBodyToWorld(&point_body_j, &point_world_j);
                    }
                
                    solve_time += omp_get_wtime() - solve_start;
    
                    update_time += omp_get_wtime() - t_update_start;
                    idx += time_seq[k];
                    // cout << "pbp output effect feat num:" << effct_feat_num << endl;
                }
                }
                else
                {
                    if (!imu_deque.empty())
                    { 
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());

                    while (stamp_to_sec(imu_next.header.stamp) > time_current && ((stamp_to_sec(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte )))
                    { // >= ?
                        if (is_first_frame)
                        {
                            {
                                {
                                    while (stamp_to_sec(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte)
                                    {
                                        // meas.imu.emplace_back(imu_deque.front()); should add to initialization
                                        imu_deque.pop_front();
                                        if(imu_deque.empty()) break;
                                        imu_last = imu_next;
                                        imu_next = *(imu_deque.front());
                                    }
                                }
                                break;
                            }
                            angvel_avr<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                                            
                            acc_avr   <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;

                            imu_upda_cov = true;
                            time_update_last = time_current;
                            time_predict_last_const = time_current;

                                is_first_frame = false;
                        }
                        time_current = stamp_to_sec(imu_next.header.stamp);

                        if (!is_first_frame)
                        {
                        double dt = time_current - time_predict_last_const;
                        {
                            double dt_cov = time_current - time_update_last;
                            if (dt_cov > 0.0)
                            {
                                kf_output.predict(dt_cov, Q_output, input_in, false, true);
                                time_update_last = time_current;
                            }
                            kf_output.predict(dt, Q_output, input_in, true, false);
                        }

                        time_predict_last_const = time_current;

                        angvel_avr<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                        acc_avr   <<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z; 
                        // acc_avr_norm = acc_avr * G_m_s2 / acc_norm;
                        kf_output.update_iterated_dyn_share_IMU();
                        imu_deque.pop_front();
                        if (imu_deque.empty()) break;
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                    }
                    else
                    {
                        imu_deque.pop_front();
                        if (imu_deque.empty()) break;
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                    }
                    }
                    }
                }
            }
            else
            {
                bool imu_prop_cov = false;
                effct_feat_num = 0;
                if (time_seq.size() > 0)
                {
                double pcl_beg_time = Measures.lidar_beg_time;
                idx = -1;
                for (k = 0; k < static_cast<int>(time_seq.size()); ++k)
                {
                    PointType &point_body  = feats_down_body->points[idx+time_seq[k]];
                    time_current = point_body.curvature / 1000.0 + pcl_beg_time;
                    if (is_first_frame)
                    {
                        while (time_current > stamp_to_sec(imu_next.header.stamp)) 
                        {
                            imu_deque.pop_front();
                            if (imu_deque.empty()) break;
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                        }
                        imu_prop_cov = true;

                        is_first_frame = false;
                        t_last = time_current;
                        time_update_last = time_current; 
                        {
                            input_in.gyro<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;                 
                            input_in.acc<<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                            input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                        }
                    }
                    
                    while (time_current > stamp_to_sec(imu_next.header.stamp)) // && !imu_deque.empty())
                    {
                        imu_deque.pop_front();
                        
                        input_in.gyro<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                        input_in.acc <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z; 
                        input_in.acc    = input_in.acc * G_m_s2 / acc_norm; 
                        double dt = stamp_to_sec(imu_last.header.stamp) - t_last;

                        double dt_cov = stamp_to_sec(imu_last.header.stamp) - time_update_last;
                        if (dt_cov > 0.0)
                        {
                            kf_input.predict(dt_cov, Q_input, input_in, false, true); 
                            time_update_last = stamp_to_sec(imu_last.header.stamp); //time_current;
                        }
                        kf_input.predict(dt, Q_input, input_in, true, false); 
                        t_last = stamp_to_sec(imu_last.header.stamp);
                        imu_prop_cov = true;

                        if (imu_deque.empty()) break;
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                        // imu_upda_cov = true;
                    }     
                    if (flg_reset)
                    {
                        break;
                    }     
                    double dt = time_current - t_last;
                    t_last = time_current;
                    double propag_start = omp_get_wtime();
                    
                    if(!prop_at_freq_of_imu)
                    {   
                        double dt_cov = time_current - time_update_last;
                        if (dt_cov > 0.0)
                        {    
                            kf_input.predict(dt_cov, Q_input, input_in, false, true); 
                            time_update_last = time_current; 
                        }
                    }
                    kf_input.predict(dt, Q_input, input_in, true, false); 

                    propag_time += omp_get_wtime() - propag_start;

                    double t_update_start = omp_get_wtime();
                    
                    if (feats_down_size < 1)
                    {
                        RCLCPP_WARN(rclcpp::get_logger("batch_lio"), "No point, skip this scan!");

                        idx += time_seq[k];
                        continue;
                    }
                    if (!kf_input.update_iterated_dyn_share_modified()) 
                    {
                        idx = idx+time_seq[k];
                        continue;
                    }

                    solve_start = omp_get_wtime();

                    if (publish_odometry_without_downsample)
                    {
                        /******* Publish odometry *******/

                        publish_odometry(pubOdomAftMapped);
                        if (runtime_pos_log)
                        {
                            euler_cur = SO3ToEuler(kf_input.x_.rot);
                            fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_input.x_.pos.transpose() << " " << kf_input.x_.vel.transpose() \
                            <<" "<<kf_input.x_.bg.transpose()<<" "<<kf_input.x_.ba.transpose()<<" "<<kf_input.x_.gravity.transpose()<<" "<<feats_undistort->points.size()<<endl;
                        }
                    }

                    for (int j = 0; j < time_seq[k]; j++)
                    {
                        PointType &point_body_j  = feats_down_body->points[idx+j+1];
                        PointType &point_world_j = feats_down_world->points[idx+j+1];
                        pointBodyToWorld(&point_body_j, &point_world_j); 
                    }
                    solve_time += omp_get_wtime() - solve_start;
                
                    update_time += omp_get_wtime() - t_update_start;
                    idx = idx + time_seq[k];
                }  
                }
                else
                {
                    if (!imu_deque.empty())
                    { 
                    imu_last = imu_next;
                    imu_next = *(imu_deque.front());
                    while (stamp_to_sec(imu_next.header.stamp) > time_current && ((stamp_to_sec(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte)))
                    { // >= ?
                        if (is_first_frame)
                        {
                            {
                                {
                                    while (stamp_to_sec(imu_next.header.stamp) < Measures.lidar_beg_time + lidar_time_inte)
                                    {
                                        imu_deque.pop_front();
                                        if(imu_deque.empty()) break;
                                        imu_last = imu_next;
                                        imu_next = *(imu_deque.front());
                                    }
                                }
                                
                                break;
                            }
                            imu_prop_cov = true;
                            
                            t_last = time_current;
                            time_update_last = time_current; 
                            input_in.gyro<<imu_last.angular_velocity.x, imu_last.angular_velocity.y, imu_last.angular_velocity.z;
                            input_in.acc   <<imu_last.linear_acceleration.x, imu_last.linear_acceleration.y, imu_last.linear_acceleration.z;
                            input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                            
                                is_first_frame = false;
                            
                        }
                        time_current = stamp_to_sec(imu_next.header.stamp);

                        if (!is_first_frame)
                        {
                        double dt_cov = time_current - time_update_last;
                        if (dt_cov > 0.0)
                        {        
                            // kf_input.predict(dt_cov, Q_input, input_in, false, true);
                            time_update_last = stamp_to_sec(imu_next.header.stamp); //time_current;
                        }
                        // kf_input.predict(dt, Q_input, input_in, true, false);

                        t_last = stamp_to_sec(imu_next.header.stamp);
                    
                        input_in.gyro<<imu_next.angular_velocity.x, imu_next.angular_velocity.y, imu_next.angular_velocity.z;
                        input_in.acc<<imu_next.linear_acceleration.x, imu_next.linear_acceleration.y, imu_next.linear_acceleration.z; 
                        input_in.acc = input_in.acc * G_m_s2 / acc_norm;
                        imu_deque.pop_front();
                        if (imu_deque.empty()) break;
                        imu_last = imu_next;
                        imu_next = *(imu_deque.front());
                        }
                        else
                        {
                            imu_deque.pop_front();
                            if (imu_deque.empty()) break;
                            imu_last = imu_next;
                            imu_next = *(imu_deque.front());
                        }
                    }
                    }
                }
            }
            // M3D rot_cur_lidar;
            // {
            //     rot_cur_lidar = state.rot_end;
            // }
            // euler_cur = RotMtoEuler(rot_cur_lidar);
            // geoQuat = tf::createQuaternionMsgFromRollPitchYaw
            //                     (euler_cur(0), euler_cur(1), euler_cur(2));
            /******* Publish odometry downsample *******/
            if (!publish_odometry_without_downsample)
            {
                publish_odometry(pubOdomAftMapped);
            }

            /*** add the feature points to map ***/
            t3 = omp_get_wtime();
            if (profiling_enable) batchlio::g_profiler.add("iterated_update", (t3 - t2) * 1e3);
            
            if(feats_down_size > 4)
            {
                MapIncremental();
            }

            t5 = omp_get_wtime();
            if (profiling_enable) batchlio::g_profiler.add("map_insert", (t5 - t3) * 1e3);
            /******* Publish points *******/
            {
                double t_pub0 = profiling_enable ? omp_get_wtime() : 0.0;
                if (path_en)                         publish_path(pubPath);
                if (scan_pub_en || pcd_save_en)      publish_frame_world(pubLaserCloudFullRes);
                if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFullRes_body);
                if (profiling_enable) {
                    batchlio::g_profiler.add("publish", (omp_get_wtime() - t_pub0) * 1e3);
                    batchlio::g_profiler.add("frame_total", (omp_get_wtime() - t0) * 1e3);
                    batchlio::g_profiler.add("measurement_build", batchlio::g_frame_acc.measurement_build_ms);
                    batchlio::g_profiler.add("deskew", batchlio::g_frame_acc.deskew_ms);
                    batchlio::g_profiler.add("serial_remainder", (t3 - t2) * 1e3 - batchlio::g_frame_acc.measurement_build_ms - batchlio::g_frame_acc.deskew_ms);
                    batchlio::g_profiler.count_frame(feats_down_size, static_cast<int>(time_seq.size()), effct_feat_num);
                    if (batchlio::g_profiler.frames % static_cast<std::uint64_t>(profiling_report_interval) == 0) {
                        char ptag[48];
                        std::snprintf(ptag, sizeof(ptag), "dt=%.4f", batch_dt);
                        batchlio::g_profiler.report(ptag);
                    }
                }
            }
            
            /*** Debug variables Logging ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                {aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + update_time/frame_num;}
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + solve_time/frame_num;
                aver_time_propag = aver_time_propag * (frame_num - 1)/frame_num + propag_time / frame_num;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f propogate: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu, aver_time_icp, aver_time_propag); 
                if (!publish_odometry_without_downsample)
                {
                    if (!use_imu_as_input)
                    {
                        euler_cur = SO3ToEuler(kf_output.x_.rot);
                        fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_output.x_.pos.transpose() << " " << kf_output.x_.vel.transpose() \
                        <<" "<<kf_output.x_.omg.transpose()<<" "<<kf_output.x_.acc.transpose()<<" "<<kf_output.x_.gravity.transpose()<<" "<<kf_output.x_.bg.transpose()<<" "<<kf_output.x_.ba.transpose()<<" "<<feats_undistort->points.size()<<endl;
                    }
                    else
                    {
                        euler_cur = SO3ToEuler(kf_input.x_.rot);
                        fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << kf_input.x_.pos.transpose() << " " << kf_input.x_.vel.transpose() \
                        <<" "<<kf_input.x_.bg.transpose()<<" "<<kf_input.x_.ba.transpose()<<" "<<kf_input.x_.gravity.transpose()<<" "<<feats_undistort->points.size()<<endl;
                    }
                }
                dump_lio_state_to_log(fp);
            }
        }
    }
    if (profiling_enable) batchlio::g_profiler.report("final");
    std::cout << "[batch-LIO map] " << MeasurementMapBackendRuntimeStats() << std::endl;
    // tf_broadcaster is global and would otherwise be destroyed after shutdown invalidates
    // the ROS context. Release its publisher while the context is still valid.
    tf_broadcaster.reset();
    rclcpp::shutdown();
    //--------------------------save map-----------------------------------
    /* Make sure enough memory is available; PCD saving affects real-time performance. */
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }
    if (fp != nullptr) fclose(fp);
    fout_out.close();
    fout_imu_pbp.close();
    return 0;
}

#include "li_initialization.h"

#include <algorithm>
#include <cmath>
#include <utility>
double imu_first_time = 0.0;
bool lose_lid = false;
double timediff_imu_wrt_lidar = 0.0;
sensor_msgs::msg::Imu imu_last, imu_next;
PointCloudXYZI::Ptr  ptr_con(new PointCloudXYZI());

int scan_count = 0;
int frame_ct = 0;
bool lidar_pushed = false;
std::deque<sensor_msgs::msg::Imu::SharedPtr> imu_deque;

namespace {

struct PendingScan {
    PointCloudXYZI::Ptr cloud;
    double timestamp;
    double callback_start;
};
std::deque<PendingScan> lidar_buffer;
double combined_start = 0.0;

constexpr double kTimeRollbackResetThresholdSeconds = 0.5;

void ResetSensorBuffersForTimeRollback() {
    lidar_buffer.clear();
    combined_start = 0.0;
    imu_deque.clear();
    Measures.imu.clear();
    ptr_con->clear();
    lidar_pushed = false;
    frame_ct = 0;
    scan_count = 0;
    last_timestamp_lidar = -1.0;
    last_timestamp_imu = -1.0;
    flg_reset = true;
}

void EnqueueProcessedCloud(const PointCloudXYZI::Ptr& cloud, double timestamp, double start) {
    if (!cloud || cloud->empty()) return;
    if (!con_frame) {
        lidar_buffer.push_back({cloud, timestamp, start});
        return;
    }

    if (frame_ct == 0) {
        time_con = timestamp;
        combined_start = start;
    }
    ptr_con->reserve(ptr_con->size() + cloud->size());
    for (const PointType& input : cloud->points) {
        PointType point = input;
        point.curvature += static_cast<float>((timestamp - time_con) * 1000.0);
        ptr_con->push_back(point);
    }
    ++frame_ct;
    if (frame_ct >= con_frame_num) {
        PointCloudXYZI::Ptr combined(new PointCloudXYZI());
        combined->swap(*ptr_con);
        lidar_buffer.push_back({std::move(combined), time_con, combined_start});
        frame_ct = 0;
    }
}

double MaximumPointOffsetMs(const PointCloudXYZI& cloud) {
    double end_time = 0.0;
    for (const PointType& point : cloud.points) {
        if (std::isfinite(point.curvature)) {
            end_time = std::max(end_time, static_cast<double>(point.curvature));
        }
    }
    return end_time;
}

}  // namespace

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg) 
{
    const double start = profiling_enable ? omp_get_wtime() : 0.0;
    scan_count ++;
    const double timestamp = stamp_to_sec(msg->header.stamp);
    if (timestamp < last_timestamp_lidar)
    {
        if (last_timestamp_lidar - timestamp < kTimeRollbackResetThresholdSeconds) {
            RCLCPP_WARN(rclcpp::get_logger("batch_lio"),
                        "dropping out-of-order LiDAR packet (%.6f < %.6f)",
                        timestamp, last_timestamp_lidar);
            return;
        }
        RCLCPP_WARN(rclcpp::get_logger("batch_lio"),
                    "LiDAR time rolled back; resetting sensor buffers and estimator");
        ResetSensorBuffersForTimeRollback();
    }

    last_timestamp_lidar = timestamp;
    if ((lidar_type == VELO16 || lidar_type == OUST64 || lidar_type == HESAIxt32) && cut_frame_init) {
        deque<PointCloudXYZI::Ptr> ptr;
        deque<double> timestamp_lidar;
        p_pre->process_cut_frame_pcl2(msg, ptr, timestamp_lidar, cut_frame_num, scan_count);
        while (!ptr.empty() && !timestamp_lidar.empty()) {
            lidar_buffer.push_back({ptr.front(), timestamp_lidar.front() / 1000., start});
            ptr.pop_front();
            timestamp_lidar.pop_front();
        }
    }
    else
    {
        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre->process(msg, ptr);
        EnqueueProcessedCloud(ptr, timestamp, start);
    }
}

void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg) 
{
    const double start = profiling_enable ? omp_get_wtime() : 0.0;
    scan_count ++;
    const double timestamp = stamp_to_sec(msg->header.stamp);
    if (timestamp < last_timestamp_lidar)
    {
        if (last_timestamp_lidar - timestamp < kTimeRollbackResetThresholdSeconds) {
            RCLCPP_WARN(rclcpp::get_logger("batch_lio"),
                        "dropping out-of-order LiDAR packet (%.6f < %.6f)",
                        timestamp, last_timestamp_lidar);
            return;
        }
        RCLCPP_WARN(rclcpp::get_logger("batch_lio"),
                    "LiDAR time rolled back; resetting sensor buffers and estimator");
        ResetSensorBuffersForTimeRollback();
    }

    last_timestamp_lidar = timestamp;
    if (cut_frame_init) {
        deque<PointCloudXYZI::Ptr> ptr;
        deque<double> timestamp_lidar;
        p_pre->process_cut_frame_livox(msg, ptr, timestamp_lidar, cut_frame_num, scan_count);

        while (!ptr.empty() && !timestamp_lidar.empty()) {
            lidar_buffer.push_back({ptr.front(), timestamp_lidar.front() / 1000., start});
            ptr.pop_front();
            timestamp_lidar.pop_front();
        }
    }
    else
    {
        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre->process(msg, ptr);
        EnqueueProcessedCloud(ptr, timestamp, start);
    }
}

void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr &msg_in) 
{
    sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));

    msg->header.stamp = stamp_from_sec(
        stamp_to_sec(msg->header.stamp) - timediff_imu_wrt_lidar);

    const double timestamp = stamp_to_sec(msg->header.stamp);

    const auto& acc = msg->linear_acceleration;
    const auto& gyr = msg->angular_velocity;
    if (!std::isfinite(timestamp) ||
        !std::isfinite(acc.x) || !std::isfinite(acc.y) || !std::isfinite(acc.z) ||
        !std::isfinite(gyr.x) || !std::isfinite(gyr.y) || !std::isfinite(gyr.z))
    {
        static std::uint64_t invalid_imu_count = 0;
        ++invalid_imu_count;
        if (invalid_imu_count == 1 || invalid_imu_count % 1000 == 0) {
            RCLCPP_WARN(rclcpp::get_logger("batch_lio"),
                        "dropping non-finite IMU sample (count=%llu)",
                        static_cast<unsigned long long>(invalid_imu_count));
        }
        return;
    }

    if (timestamp < last_timestamp_imu)
    {
        if (last_timestamp_imu - timestamp < kTimeRollbackResetThresholdSeconds) {
            RCLCPP_WARN(rclcpp::get_logger("batch_lio"),
                        "dropping out-of-order IMU packet (%.6f < %.6f)",
                        timestamp, last_timestamp_imu);
            return;
        }
        RCLCPP_WARN(rclcpp::get_logger("batch_lio"),
                    "IMU time rolled back; resetting sensor buffers and estimator");
        ResetSensorBuffersForTimeRollback();
    }
    imu_deque.emplace_back(msg);
    last_timestamp_imu = timestamp;
}

bool sync_packages(MeasureGroup &meas)
{
    {
    if (!imu_en)
    {
        if (!lidar_buffer.empty())
        {
            if (!lidar_pushed)
            {
                meas.lidar = lidar_buffer.front().cloud;
                meas.lidar_beg_time = lidar_buffer.front().timestamp;
                meas.callback_start = lidar_buffer.front().callback_start;
                meas.imu.clear();
                lose_lid = false;
                if(meas.lidar->points.size() < 1) 
                {
                    cout << "lose lidar" << std::endl;
                    // return false;
                    lose_lid = true;
                }
                else
                {
                    const double end_time = MaximumPointOffsetMs(*meas.lidar);
                    lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
                    meas.lidar_last_time = lidar_end_time;
                }
                lidar_pushed = true;
            }
            
            lidar_buffer.pop_front();
            lidar_pushed = false;
            if (!lose_lid)
            {
                return true;
            }
            else
            {
                return false;
            }
        }        
        return false;
    }

    if (lidar_buffer.empty() || imu_deque.empty())
    {
        return false;
    }
    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        lose_lid = false;
        meas.lidar = lidar_buffer.front().cloud;
        meas.lidar_beg_time = lidar_buffer.front().timestamp;
        meas.callback_start = lidar_buffer.front().callback_start;
        // MeasureGroup is reused globally. Keeping old IMU pointers here made
        // initialization reprocess every earlier sample and grow without bound.
        meas.imu.clear();
        if(meas.lidar->points.size() < 1) 
        {
            cout << "lose lidar" << endl;
            lose_lid = true;
            // lidar_buffer.pop_front();
            // return false;
        }
        else
        {
            const double end_time = MaximumPointOffsetMs(*meas.lidar);
            lidar_end_time = meas.lidar_beg_time + end_time / double(1000);
            // cout << "check time lidar:" << end_time << endl;
            meas.lidar_last_time = lidar_end_time;
        }
        lidar_pushed = true;
    }

    if (!lose_lid && (last_timestamp_imu < lidar_end_time))
    {
        return false;
    }
    if (lose_lid && last_timestamp_imu < meas.lidar_beg_time + lidar_time_inte)
    {
        return false;
    }

    if (!lose_lid)
    { 
        /*** push imu data, and pop from imu buffer ***/
        if (p_imu->imu_need_init_)
        {
            double imu_time = stamp_to_sec(imu_deque.front()->header.stamp);
            imu_next = *(imu_deque.front());
            while (imu_time < lidar_end_time)
            {
                meas.imu.emplace_back(imu_deque.front());
                imu_last = imu_next;
                imu_deque.pop_front();
                if(imu_deque.empty()) break;
                imu_time = stamp_to_sec(imu_deque.front()->header.stamp); // can be changed
                imu_next = *(imu_deque.front());
            }
        }
    }

    if (lose_lid)
    { 
        /*** push imu data, and pop from imu buffer ***/
        if (p_imu->imu_need_init_)
        {
            double imu_time = stamp_to_sec(imu_deque.front()->header.stamp);
            imu_next = *(imu_deque.front());
            while (imu_time < meas.lidar_beg_time + lidar_time_inte)
            {
                meas.imu.emplace_back(imu_deque.front());
                imu_last = imu_next;
                imu_deque.pop_front();
                if(imu_deque.empty()) break;
                imu_time = stamp_to_sec(imu_deque.front()->header.stamp); // can be changed
                imu_next = *(imu_deque.front());
            }
        }
    }

    lidar_buffer.pop_front();
    lidar_pushed = false;
    return true;
    }
}

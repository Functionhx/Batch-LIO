#pragma once

#include <common_lib.h>
#include "Estimator.h"
extern double timediff_imu_wrt_lidar;
extern int scan_count;
extern int frame_ct;
extern std::deque<PointCloudXYZI::Ptr>  lidar_buffer;
extern std::deque<double>               time_buffer;
extern std::deque<sensor_msgs::msg::Imu::SharedPtr> imu_deque;
extern bool lidar_pushed;
extern bool flg_reset;
extern double imu_first_time;
extern bool lose_lid;
extern sensor_msgs::msg::Imu imu_last, imu_next;
extern PointCloudXYZI::Ptr  ptr_con;

// extern sensor_msgs::Imu::ConstPtr imu_last_ptr;

void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg);
void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg);
void imu_cbk(const sensor_msgs::msg::Imu::ConstSharedPtr &msg_in);
bool sync_packages(MeasureGroup &meas);

// #endif

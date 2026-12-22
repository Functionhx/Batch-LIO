#include "IMU_Processing.h"

bool time_list(const PointType &x, const PointType &y) {return x.curvature < y.curvature;}

void ImuProcess::set_gyr_cov(const V3D &scaler)
{
  cov_gyr_scale = scaler;
}

void ImuProcess::set_acc_cov(const V3D &scaler)
{
  cov_vel_scale = scaler;
}

ImuProcess::ImuProcess()
{
  imu_en = true;
  init_iter_num = 0;
  mean_acc      = V3D(0, 0, 0.0);
  mean_gyr      = V3D(0, 0, 0);
  after_imu_init_ = false;
  state_cov.setIdentity();
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset() 
{
  RCLCPP_WARN(rclcpp::get_logger("batch_lio"), "Reset ImuProcess");
  mean_acc      = V3D(0, 0, 0.0);
  mean_gyr      = V3D(0, 0, 0);
  imu_need_init_    = true;
  init_iter_num     = 0;
  after_imu_init_   = false;
  b_first_frame_    = true;
  
  time_last_scan = 0.0;
}

bool ImuProcess::Set_init(const Eigen::Vector3d &tmp_gravity, Eigen::Matrix3d &rot) const
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  // V3D tmp_gravity = - mean_acc / mean_acc.norm() * G_m_s2; // state_gravity;
  return batchlio::GravityAlignmentRotation(tmp_gravity, gravity_, rot);
}

void ImuProcess::IMU_init(const MeasureGroup &meas, int &N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  RCLCPP_INFO(rclcpp::get_logger("batch_lio"), "IMU Initializing: %.1f %%",
              std::min(100.0, double(N) / MAX_INI_COUNT * 100.0));
  V3D cur_acc, cur_gyr;
  
  if (b_first_frame_)
  {
    mean_acc.setZero();
    mean_gyr.setZero();
    N = 0;
    b_first_frame_ = false;
  }

  for (const auto &imu : meas.imu)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    ++N;
    mean_acc += (cur_acc - mean_acc) / static_cast<double>(N);
    mean_gyr += (cur_gyr - mean_gyr) / static_cast<double>(N);
  }
}

void ImuProcess::Process(const MeasureGroup &meas, PointCloudXYZI::Ptr cur_pcl_un_)
{  
  if (imu_en)
  {
    if (imu_need_init_)
    {
      if (meas.imu.empty()) return;
      
      {
        /// The very first lidar frame
        IMU_init(meas, init_iter_num);

        imu_need_init_ = true;

        if (init_iter_num >= MAX_INI_COUNT)
        {
          RCLCPP_INFO(rclcpp::get_logger("batch_lio"), "IMU Initializing: %.1f %%", 100.0);
          imu_need_init_ = false;
          *cur_pcl_un_ = *(meas.lidar);
        }
        // *cur_pcl_un_ = *(meas.lidar);
      }
      return;
    }
    if (!after_imu_init_) after_imu_init_ = true;
    *cur_pcl_un_ = *(meas.lidar);
    return;
  }
  else
  {
    *cur_pcl_un_ = *(meas.lidar);
    return;
  }
}

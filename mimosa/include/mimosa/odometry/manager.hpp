// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#pragma once

// mimosa
#include "mimosa/odometry/utils.hpp"
#include "mimosa/sensor_manager_base.hpp"

namespace mimosa
{
namespace odometry
{
struct ManagerConfig
{
  SensorManagerBaseConfig base;

  // Odometry-specific fields
  float d_opt_thresh = 1;
  float sigma_rot_deg = 1.0;
  float sigma_trans_m = 0.5;
  // Use the twist covariance of the message for the factor noise (instead of the fixed sigmas above)
  bool use_msg_covariance = false;
  float cov_inflation = 1.0;       // scale k on the std dev (covariance is scaled by k^2)
  float sigma_rot_min_deg = 0.01;  // floors, so a very confident filter cannot lock the graph
  float sigma_trans_min_m = 0.0001;
  // Absolute tilt from the odometry (off by default). For an odometry whose world frame is gravity aligned (z up), e.g. a VIO:
  // a unary Pose3AttitudeFactor makes the down direction in the body equal to the odometry's, so roll/pitch follow the odometry
  // while yaw and position stay free. Needs a z-up map (gravity_aligned_initialization, gravity held along map z).
  bool attitude_enabled = false;
  // Defaults as tested on the galene pool bags (2026-12-22): 10 Hz, 0.2 deg, no Huber
  float attitude_rate = 10.0;         // Hz (0 = every message)
  float attitude_sigma_deg = 0.2;     // per factor, both tilt axes
  bool attitude_use_huber = false;
  float attitude_huber_threshold = 1.345;  // sigmas, if attitude_use_huber
};

void declare_config(ManagerConfig & config);

class Manager : public SensorManagerBase<ManagerConfig, nav_msgs::Odometry>
{
private:
  gtsam::Key prev_key_;
  gtsam::Pose3 T_Ow_Skm1_;
  double ts_Skm1_ = 0.0;  // corrected timestamp of the previous accepted message
  double ts_last_attitude_ = 0.0;
  gtsam::SharedNoiseModel attitude_noise_;

public:
  Manager(
    ros::NodeHandle & pnh, mimosa::imu::Manager::Ptr imu_manager,
    mimosa::graph::Manager::Ptr graph_manager);
  void callback(const nav_msgs::Odometry::ConstPtr & msg) override;
};

}  // namespace odometry
}  // namespace mimosa

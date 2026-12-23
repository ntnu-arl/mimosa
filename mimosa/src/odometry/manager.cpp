// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#include "mimosa/odometry/manager.hpp"

// GTSAM
#include <gtsam/navigation/AttitudeFactor.h>

namespace mimosa
{
namespace odometry
{
Manager::Manager(
  ros::NodeHandle & pnh, mimosa::imu::Manager::Ptr imu_manager,
  mimosa::graph::Manager::Ptr graph_manager)
: SensorManagerBase<ManagerConfig, nav_msgs::Odometry>(
    config::checkValid(config::fromRos<ManagerConfig>(pnh)), imu_manager, graph_manager, "odometry")
{
  if (config_.attitude_enabled) {
    gtsam::SharedNoiseModel gaussian =
      gtsam::noiseModel::Isotropic::Sigma(2, deg2rad(config_.attitude_sigma_deg));
    attitude_noise_ = config_.attitude_use_huber
                        ? gtsam::noiseModel::Robust::Create(
                            gtsam::noiseModel::mEstimator::Huber::Create(config_.attitude_huber_threshold), gaussian)
                        : gaussian;
    logger_->info(
      "Odometry attitude (tilt) factor on: {} Hz, sigma {} deg, huber {}", config_.attitude_rate,
      config_.attitude_sigma_deg, config_.attitude_use_huber);
  }
  subscribeIfEnabled(pnh);
}

void Manager::callback(const nav_msgs::Odometry::ConstPtr & msg)
{
  Stopwatch sw;
  if (!passesCommonValidations(msg)) {
    return;
  }
  corrected_ts_ = msg->header.stamp.toSec() + config_.base.ts_offset;

  MXD cov;
  convert(msg->pose.covariance, cov);
  // Calculate D optimality Metric
  double d_opt = calcDoptimality(cov);

  logger_->debug("d opt value {}", d_opt);

  // Threshold d_optimality
  if (d_opt > config_.d_opt_thresh) {
    logger_->error("D opt value {} is higher than threshold {}", d_opt, config_.d_opt_thresh);
    return;
  }

  gtsam::NonlinearFactorGraph new_factors;
  gtsam::Pose3 T_Ow_Sk = toGtsam(msg->pose.pose);
  if (initialized_) {
    gtsam::Pose3 T_Bkm1_Bk =
      config_.base.T_B_S * T_Ow_Skm1_.inverse() * T_Ow_Sk * config_.base.T_B_S.inverse();
    gtsam::SharedNoiseModel noise_model;
    if (config_.use_msg_covariance) {
      // Relative-motion noise from the twist covariance: Sigma_rel ~ Sigma_twist * dt^2 * k^2
      const double dt = corrected_ts_ - ts_Skm1_;
      MXD twist_cov;
      convert(msg->twist.covariance, twist_cov);  // [linear(3), angular(3)] in the child frame
      // Reorder to GTSAM's tangent order [rotation(3), translation(3)]
      Eigen::Matrix<double, 6, 6> cov_S;
      cov_S << twist_cov.block<3, 3>(3, 3), twist_cov.block<3, 3>(3, 0),
        twist_cov.block<3, 3>(0, 3), twist_cov.block<3, 3>(0, 0);
      cov_S *= dt * dt * config_.cov_inflation * config_.cov_inflation;
      // Express in the body frame (conjugation by T_B_S), symmetrize, add the floors
      const Eigen::Matrix<double, 6, 6> Ad = config_.base.T_B_S.AdjointMap();
      Eigen::Matrix<double, 6, 6> cov_B = Ad * cov_S * Ad.transpose();
      cov_B = 0.5 * (cov_B + cov_B.transpose());
      const double rot_floor = deg2rad(config_.sigma_rot_min_deg);
      for (int i = 0; i < 3; ++i) {
        cov_B(i, i) += rot_floor * rot_floor;
        cov_B(i + 3, i + 3) += config_.sigma_trans_min_m * config_.sigma_trans_min_m;
      }
      noise_model = gtsam::noiseModel::Gaussian::Covariance(cov_B);
    } else {
      noise_model = gtsam::noiseModel::Diagonal::Sigmas(
        (gtsam::Vector(6) << deg2rad(config_.sigma_rot_deg), deg2rad(config_.sigma_rot_deg),
         deg2rad(config_.sigma_rot_deg), config_.sigma_trans_m, config_.sigma_trans_m,
         config_.sigma_trans_m)
          .finished());
    }
    // The 0 key is a special key that gets mapped to the value of new_key_ in graph_manager_->declare()
    new_factors.add(gtsam::BetweenFactor<gtsam::Pose3>(X(prev_key_), X(0), T_Bkm1_Bk, noise_model));
  }

  // Absolute tilt: the odometry's down direction in the body frame (its world is z up), as a unary factor on this state
  bool attitude_added = false;
  if (
    config_.attitude_enabled && initialized_ &&
    (config_.attitude_rate <= 0 || corrected_ts_ - ts_last_attitude_ >= 1.0 / config_.attitude_rate)) {
    const gtsam::Rot3 R_B_S = config_.base.T_B_S.rotation();
    const gtsam::Point3 down_S = T_Ow_Sk.rotation().unrotate(gtsam::Point3(0, 0, -1));
    new_factors.add(gtsam::Pose3AttitudeFactor(
      X(0), gtsam::Unit3(0, 0, -1), attitude_noise_, gtsam::Unit3(R_B_S.rotate(down_S))));
    attitude_added = true;
  }

  graph::Manager::DeclarationResult dr =
    graph_manager_->declare(corrected_ts_, new_key_, config_.base.use_to_init, new_factors);

  if (!handleDeclarationResult(dr)) {
    return;
  }
  if (attitude_added) {
    ts_last_attitude_ = corrected_ts_;
  }

  // A message less than ~2 IMU samples after the previous one is merged into the previous state (same key). Its factor then
  // links that state to itself and carries no information. Keep the reference at the message that created the state:
  // moving it to the merged message would make the next factor span (merged msg -> next) while the states span
  // (state -> next), dropping the motion in between (~1 % of all rotation with ReAqROVIO at 40 Hz, 2026-11-24).
  if (initialized_ && dr == graph::Manager::DeclarationResult::SUCCESS_SAME_KEY && new_key_ == prev_key_) {
    logger_->debug("Merged into the previous state (key {}); keeping the odometry reference", gdkf(new_key_));
    return;
  }

  T_Ow_Skm1_ = T_Ow_Sk;
  ts_Skm1_ = corrected_ts_;
  prev_key_ = new_key_;
  initialized_ = true;
}

void declare_config(ManagerConfig & config)
{
  using namespace config;
  name("Odometry Manager Config");

  // Declare common sensor manager config fields
  declare_sensor_manager_config_base(config.base, "odometry");

  // Declare odometry-specific fields
  {
    NameSpace ns("odometry");
    {
      NameSpace ns("manager");
      field(config.d_opt_thresh, "d_opt_thresh", "D-optimality threshold");
      field(config.sigma_rot_deg, "sigma_rot_deg", "deg");
      field(config.sigma_trans_m, "sigma_trans_m", "m");
      field(config.use_msg_covariance, "use_msg_covariance", "");
      field(config.cov_inflation, "cov_inflation", "");
      field(config.sigma_rot_min_deg, "sigma_rot_min_deg", "deg");
      field(config.sigma_trans_min_m, "sigma_trans_min_m", "m");
      field(config.attitude_enabled, "attitude_enabled", "bool");
      field(config.attitude_rate, "attitude_rate", "Hz");
      field(config.attitude_sigma_deg, "attitude_sigma_deg", "deg");
      field(config.attitude_use_huber, "attitude_use_huber", "bool");
      field(config.attitude_huber_threshold, "attitude_huber_threshold", "sigmas");
    }
  }
}

}  // namespace odometry
}  // namespace mimosa

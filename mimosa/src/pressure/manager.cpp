// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#include "mimosa/pressure/manager.hpp"

// C++
#include <cmath>
#include <memory>

namespace mimosa
{
namespace pressure
{
Manager::Manager(
  ros::NodeHandle & pnh, mimosa::imu::Manager::Ptr imu_manager,
  mimosa::graph::Manager::Ptr graph_manager)
: SensorManagerBase<ManagerConfig, sensor_msgs::FluidPressure>(
    config::checkValid(config::fromRos<ManagerConfig>(pnh)), imu_manager, graph_manager, "pressure")
{
  // Robots without a pressure sensor have no ~pressure params. Since the base config defaults to
  // enabled, require the namespace to exist so that their configs keep working unchanged.
  if (!pnh.hasParam("pressure")) {
    logger_->info("No ~pressure parameters found. Pressure manager disabled.");
    return;
  }
  if (!isEnabled()) {
    logger_->info("Pressure manager disabled.");
    return;
  }
  if (config_.base.use_to_init) {
    logCriticalException<std::runtime_error>(
      logger_, "pressure/manager/use_to_init must be false: depth alone cannot initialise the graph.");
  }

  gtsam::SharedNoiseModel gaussian = gtsam::noiseModel::Isotropic::Sigma(1, config_.sigma);
  if (config_.use_huber) {
    noise_model_ = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(config_.huber_threshold), gaussian);
  } else {
    noise_model_ = gaussian;
  }

  pub_debug_ = pnh.advertise<mimosa_msgs::PressureManagerDebug>("pressure/manager/debug", 10);
  subscribeIfEnabled(pnh);
}

void Manager::callback(const sensor_msgs::FluidPressure::ConstPtr & msg)
{
  if (!passesCommonValidations(msg)) {
    return;
  }
  if (!std::isfinite(msg->fluid_pressure)) {
    logger_->warn("Non-finite pressure. Skipping this message");
    return;
  }
  corrected_ts_ = header_ts_ + config_.base.ts_offset;

  // Rate limit: every depth factor declares a state
  if (config_.rate > 0 && last_used_ts_ > 0 && corrected_ts_ - last_used_ts_ < 1.0 / config_.rate) {
    return;
  }

  // Water column above the sensor incl. the air pressure; only changes are used
  const double depth = msg->fluid_pressure / (config_.water_density * config_.gravity);
  const gtsam::Point3 p_B = config_.base.T_B_S.translation();

  debug_msg_.header.stamp.fromSec(corrected_ts_);
  debug_msg_.depth = depth;

  if (!anchored_) {
    // Anchor to the latest state once the graph is running (state ts 0 before initialisation)
    State state;
    graph_manager_->getCurrentState(state);
    if (state.ts() <= 0.0 || std::abs(state.ts() - corrected_ts_) > config_.max_anchor_gap) {
      logger_->debug(
        "Not anchored yet (latest state ts: {}, pressure ts: {})", state.ts(), corrected_ts_);
      return;
    }
    z_anchor_ = state.navState().pose().transformFrom(p_B).z();
    depth_anchor_ = depth;
    anchored_ = true;
    last_used_ts_ = corrected_ts_;
    logger_->info(
      "Anchored: depth {} m at map height {} m (state ts {}, pressure ts {})", depth_anchor_, z_anchor_,
      state.ts(), corrected_ts_);
    return;
  }

  const double z_target = z_anchor_ - (depth - depth_anchor_);
  gtsam::NonlinearFactorGraph one_step_factors;
  // The 0 key is a special key that gets mapped to the value of new_key_ in graph_manager_->declare()
  one_step_factors.add(std::make_shared<DepthFactor>(X(0), z_target, p_B, noise_model_));

  const graph::Manager::DeclarationResult dr =
    graph_manager_->declare(corrected_ts_, new_key_, false, one_step_factors);
  debug_msg_.depth_change = depth - depth_anchor_;
  debug_msg_.z_target = z_target;
  debug_msg_.declaration_result = static_cast<int32_t>(dr);
  pub_debug_.publish(debug_msg_);
  if (!handleDeclarationResult(dr)) {
    return;
  }

  if (!static_tf_broadcasted_) {
    broadcastStaticTransform(corrected_ts_);
    static_tf_broadcasted_ = true;
  }
  last_used_ts_ = corrected_ts_;
  logger_->debug("Depth factor at ts {} key {}: z_target {}", corrected_ts_, gdkf(new_key_), z_target);
}

void declare_config(ManagerConfig & config)
{
  using namespace config;
  name("Pressure Manager Config");

  // Declare common sensor manager config fields
  declare_sensor_manager_config_base(config.base, "pressure");

  {
    NameSpace ns("pressure/manager");
    field(config.rate, "rate", "Hz");
    field(config.sigma, "sigma", "m");
    field(config.use_huber, "use_huber", "bool");
    field(config.huber_threshold, "huber_threshold", "sigmas");
    field(config.water_density, "water_density", "kg/m^3");
    field(config.gravity, "gravity", "m/s^2");
    field(config.max_anchor_gap, "max_anchor_gap", "s");
  }

  check(config.rate, GE, 0.0, "rate");
  check(config.sigma, GT, 0.0, "sigma");
  check(config.huber_threshold, GT, 0.0, "huber_threshold");
  check(config.water_density, GT, 0.0, "water_density");
  check(config.gravity, GT, 0.0, "gravity");
  check(config.max_anchor_gap, GT, 0.0, "max_anchor_gap");
}

}  // namespace pressure
}  // namespace mimosa

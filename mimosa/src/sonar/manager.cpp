// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#include "mimosa/sonar/manager.hpp"

// C++
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace mimosa
{
namespace sonar
{
Manager::Manager(
  ros::NodeHandle & pnh, mimosa::imu::Manager::Ptr imu_manager,
  mimosa::graph::Manager::Ptr graph_manager)
: SensorManagerBase<ManagerConfig, sensor_msgs::PointCloud2>(
    config::checkValid(config::fromRos<ManagerConfig>(pnh)), imu_manager, graph_manager, "sonar"),
  range_min_sq_(config_.range_min * config_.range_min),
  range_max_sq_(config_.range_max * config_.range_max)
{
  // Robots without a sonar have no ~sonar params. Since the base config defaults to enabled, require
  // the namespace to exist so that their configs keep working unchanged.
  if (!pnh.hasParam("sonar")) {
    logger_->info("No ~sonar parameters found. Sonar manager disabled.");
    return;
  }
  if (!isEnabled()) {
    logger_->info("Sonar manager disabled.");
    return;
  }

  ros::NodeHandle pnh_sonar(pnh, "sonar");
  geometric_ = std::make_unique<lidar::Geometric>(pnh_sonar);
  checkGeometricConfig();

  debug_msg_.initialized = initialized_;

  pub_points_ = pnh.advertise<sensor_msgs::PointCloud2>("sonar/manager/points", 1);
  pub_debug_ = pnh.advertise<mimosa_msgs::SonarManagerDebug>("sonar/manager/debug", 1);

  // Setup trajectory logger
  trajectory_logger_ = createLogger(
    config_.base.logs_directory + "sonar_manager_odometry.log", "sonar::Manager::odometry", "trace",
    false);
  trajectory_logger_->set_pattern("%v");

  if (config_.surface_filter) {
    sub_pressure_ = pnh.subscribe<sensor_msgs::FluidPressure>(
      "sonar/manager/pressure_in", 20, &Manager::pressureCallback, this);
  }

  subscribeIfEnabled(pnh);
}

void Manager::pressureCallback(const sensor_msgs::FluidPressure::ConstPtr & msg)
{
  if (!std::isfinite(msg->fluid_pressure)) return;
  std::lock_guard<std::mutex> lock(pressure_mutex_);
  pressure_ts_ = msg->header.stamp.toSec();
  pressure_pa_ = msg->fluid_pressure;
}

void Manager::applySurfaceFilter(const gtsam::Pose3 & T_W_B)
{
  debug_msg_.n_points_surface = 0;
  debug_msg_.sonar_depth = std::numeric_limits<float>::quiet_NaN();
  if (!config_.surface_filter) return;

  double p_ts, p_pa;
  {
    std::lock_guard<std::mutex> lock(pressure_mutex_);
    p_ts = pressure_ts_;
    p_pa = pressure_pa_;
  }
  if (p_ts < 0 || std::abs(corrected_ts_ - p_ts) > config_.pressure_max_age) {
    logger_->warn(
      "No pressure within {} s of the ping (last: {}). Surface filter skipped for this ping",
      config_.pressure_max_age, p_ts);
    return;
  }

  const double depth = (p_pa - config_.surface_pressure) / (config_.water_density * 9.81) +
                       config_.pressure_to_sonar_dz;
  debug_msg_.sonar_depth = depth;
  const float h_max = depth - config_.surface_margin;

  // Height of a point above the sonar = z component (z-up map) of R_W_S * p_S
  const Eigen::RowVector3f r_z =
    (T_W_B.rotation() * config_.base.T_B_S.rotation()).matrix().row(2).cast<float>();

  size_t n_kept = 0;
  for (const size_t idx : geometric_point_idxs_) {
    if (r_z.dot(points_[idx].getVector3fMap()) <= h_max) {
      geometric_point_idxs_[n_kept++] = idx;
    }
  }
  debug_msg_.n_points_surface = geometric_point_idxs_.size() - n_kept;
  geometric_point_idxs_.resize(n_kept);
  debug_msg_.n_points_valid = n_kept;
}

void Manager::applyGhostFilter()
{
  debug_msg_.n_points_ghost = 0;
  if (!config_.ghost_filter || geometric_point_idxs_.empty()) return;

  // Cell of each point (sensor frame): azimuth bin, and elevation bin unless whole columns. Bins are
  // centred on 0 deg (bin k covers [(k - 0.5) * cell, (k + 0.5) * cell)), so a symmetric fan splits into equal cells.
  constexpr float kRadToDeg = 180.0f / static_cast<float>(M_PI);
  const bool use_elevation = config_.ghost_cell_elevation > 0.0f;
  const size_t n = geometric_point_idxs_.size();
  std::vector<std::pair<int64_t, size_t>> cells(n);  // (cell, position in geometric_point_idxs_)
  for (size_t k = 0; k < n; ++k) {
    const auto & p = points_[geometric_point_idxs_[k]];
    const float az = std::atan2(p.y, p.x) * kRadToDeg;  // [-180, 180]
    int64_t cell = static_cast<int64_t>(std::floor(az / config_.ghost_cell_azimuth + 0.5f)) * 100000;
    if (use_elevation) {
      const float el = std::atan2(p.z, std::hypot(p.x, p.y)) * kRadToDeg;  // [-90, 90]
      cell += static_cast<int64_t>(std::floor(el / config_.ghost_cell_elevation + 0.5f)) + 50000;
    }
    cells[k] = {cell, k};
  }
  std::sort(cells.begin(), cells.end());

  std::vector<char> keep(n, 1);
  std::vector<float> ranges;
  for (size_t begin = 0; begin < n;) {
    size_t end = begin;
    while (end < n && cells[end].first == cells[begin].first) ++end;
    const size_t m = end - begin;
    if (m >= static_cast<size_t>(config_.ghost_min_cell_points)) {
      ranges.resize(m);
      for (size_t j = 0; j < m; ++j) ranges[j] = points_[geometric_point_idxs_[cells[begin + j].second]].range;
      // Percentile with linear interpolation (as numpy.percentile)
      std::sort(ranges.begin(), ranges.end());
      const float pos = config_.ghost_percentile / 100.0f * (m - 1);
      const size_t lo = static_cast<size_t>(std::floor(pos));
      const size_t hi = std::min(lo + 1, m - 1);
      const float near = ranges[lo] + (pos - lo) * (ranges[hi] - ranges[lo]);
      const float r_max = near + config_.ghost_margin;
      for (size_t j = begin; j < end; ++j) {
        if (points_[geometric_point_idxs_[cells[j].second]].range > r_max) keep[cells[j].second] = 0;
      }
    }
    begin = end;
  }

  size_t n_kept = 0;
  for (size_t k = 0; k < n; ++k) {
    if (keep[k]) geometric_point_idxs_[n_kept++] = geometric_point_idxs_[k];
  }
  debug_msg_.n_points_ghost = n - n_kept;
  geometric_point_idxs_.resize(n_kept);
  debug_msg_.n_points_valid = n_kept;
}

void Manager::checkGeometricConfig() const
{
  // lidar::Geometric reads its own copy of the extrinsic and frames. They must match the manager's.
  const auto & gc = geometric_->config;
  if (!gc.enabled) {
    logCriticalException<std::runtime_error>(
      logger_, "sonar/lidar/geometric/enabled is false but the sonar manager is enabled.");
  }
  if (!gc.T_B_L.equals(config_.base.T_B_S, 1e-6)) {
    logCriticalException<std::runtime_error>(
      logger_, "sonar/T_B_S and sonar/lidar/T_B_S differ. Set both to the sonar extrinsic.");
  }
  if (gc.sensor_frame != config_.base.sensor_frame) {
    logCriticalException<std::runtime_error>(
      logger_, fmt::format(
                 "sonar/sensor_frame ({}) and sonar/lidar/sensor_frame ({}) differ.",
                 config_.base.sensor_frame, gc.sensor_frame));
  }
  if (gc.map_frame != config_.base.map_frame || gc.body_frame != config_.base.body_frame) {
    logCriticalException<std::runtime_error>(
      logger_, fmt::format(
                 "sonar/map_frame, sonar/body_frame ({}, {}) must equal map_frame, body_frame ({}, "
                 "{}).",
                 gc.map_frame, gc.body_frame, config_.base.map_frame, config_.base.body_frame));
  }
}

void Manager::callback(const sensor_msgs::PointCloud2::ConstPtr & msg)
{
  Stopwatch sw;
  if (!passesCommonValidations(msg)) {
    return;
  }

  // A ping is one instant at the header stamp
  corrected_ts_ = header_ts_ + config_.base.ts_offset;

  if (!prepareInput(*msg)) {
    return;
  }
  if (debug_msg_.n_points_valid < config_.min_points) {
    logger_->debug(
      "Only {} valid points (min_points: {}). Skipping this ping", debug_msg_.n_points_valid,
      config_.min_points);
    return;
  }

  // Declare a state at the ping time. On success, the graph already holds X(new_key_) with the
  // IMU-propagated pose, which is used as the initial guess for the registration.
  logger_->debug("Declaring (ts: {})", corrected_ts_);
  Stopwatch sw_step;
  const graph::Manager::DeclarationResult dr =
    graph_manager_->declare(corrected_ts_, new_key_, config_.base.use_to_init);
  if (!handleDeclarationResult(dr)) {
    return;
  }
  debug_msg_.t_declare = sw_step.tickMs();
  logger_->debug("Declaration done for ts: {} assigned key: {}", corrected_ts_, gdkf(new_key_));

  if (!static_tf_broadcasted_) {
    broadcastStaticTransform(corrected_ts_);
    static_tf_broadcasted_ = true;
  }

  const gtsam::Key key = X(new_key_);
  // All current values: the ICP factor also reads the gravity direction G(0) (reg_4_dof)
  gtsam::Values initial_values;
  {
    gtsam::Values current_values = graph_manager_->getCurrentOptimizedValues();
    if (current_values.exists(key) && current_values.exists(G(0))) {
      initial_values = std::move(current_values);
    } else {
      logger_->warn("Key {} not in the optimized values. No sonar factor this ping", gdkf(new_key_));
    }
  }

  // Surface filter needs the attitude at the ping, so it runs after the declaration. The ghost
  // filter runs after it (surface echoes would otherwise count as the near range of their column).
  if (!initial_values.empty()) {
    applySurfaceFilter(initial_values.at<gtsam::Pose3>(key));
    applyGhostFilter();
    if (debug_msg_.n_points_valid < config_.min_points) {
      logger_->debug(
        "Only {} points left after the surface and ghost filters. No sonar factor this ping",
        debug_msg_.n_points_valid);
      initial_values.clear();
    }
  }

  // Registration against the sonar map
  gtsam::NonlinearFactorGraph new_factors;
  if (!initial_values.empty()) {
    geometric_->preprocess(points_, geometric_point_idxs_, corrected_ts_);
    if (map_initialized_ && n_map_pings_ >= config_.warmup_pings) {
      geometric_->getFactors(
        key, initial_values, new_factors, geometric_eigenvectors_block_matrix_,
        geometric_degen_directions_);
    }
  }
  debug_msg_.t_geometric = sw_step.tickMs();

  // Close the declaration (also with no factors, so that the graph publishes the new state)
  gtsam::Values optimized_values;
  if (dr == graph::Manager::DeclarationResult::SUCCESS_INITIALIZED) {
    optimized_values = graph_manager_->getCurrentOptimizedValues();
  } else {
    logger_->debug("Defining with {} new factors for key: {}", new_factors.size(), gdkf(new_key_));
    graph_manager_->define(new_factors, optimized_values, dr);
  }
  debug_msg_.t_define = sw_step.tickMs();

  if (initial_values.empty() || !optimized_values.exists(key)) {
    debug_msg_.t_update_map = 0;
    debug_msg_.t_publish_results = 0;
  } else {
    geometric_->updateMap(key, optimized_values);
    if (++n_map_pings_ == config_.warmup_pings) {
      logger_->info("Warm-up done ({} pings in the map): registration factors from the next ping", n_map_pings_);
    }
    if (!map_initialized_) {
      map_initialized_ = true;
      initialized_ = true;
      debug_msg_.initialized = initialized_;
      logger_->info("Initialized: first ping inserted into the sonar map");
    }
    debug_msg_.t_update_map = sw_step.tickMs();

    publishResults(optimized_values.at<gtsam::Pose3>(key));
    debug_msg_.t_publish_results = sw_step.tickMs();
  }

  debug_msg_.header.stamp.fromSec(corrected_ts_);
  debug_msg_.t_full = sw.elapsedMs();
  logger_->debug(
    "Callback complete for key {}. Full processing time: {} ms", gdkf(new_key_), debug_msg_.t_full);
  pub_debug_.publish(debug_msg_);
}

bool Manager::prepareInput(const sensor_msgs::PointCloud2 & msg)
{
  Stopwatch sw;

  bool has_x = false, has_y = false, has_z = false, has_intensity = false;
  for (const auto & f : msg.fields) {
    has_x |= f.name == "x" && f.datatype == sensor_msgs::PointField::FLOAT32;
    has_y |= f.name == "y" && f.datatype == sensor_msgs::PointField::FLOAT32;
    has_z |= f.name == "z" && f.datatype == sensor_msgs::PointField::FLOAT32;
    has_intensity |= f.name == "intensity" && f.datatype == sensor_msgs::PointField::FLOAT32;
  }
  if (!has_x || !has_y || !has_z) {
    logger_->error("Sonar cloud needs float32 x, y, z fields. Skipping this ping");
    return false;
  }

  const size_t n_in = static_cast<size_t>(msg.width) * msg.height;
  const bool use_exclusion = config_.exclude_range_max > config_.exclude_range_min;
  const size_t skip_divisor = std::max(1, geometric_->config.point_skip_divisor);

  points_.clear();
  points_.reserve(n_in);
  geometric_point_idxs_.clear();
  geometric_point_idxs_.reserve(n_in / skip_divisor + 1);

  int n_out_of_range = 0, n_excluded = 0, n_low_intensity = 0;

  sensor_msgs::PointCloud2ConstIterator<float> it_x(msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> it_y(msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> it_z(msg, "z");
  std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> it_i;
  if (has_intensity) {
    it_i = std::make_unique<sensor_msgs::PointCloud2ConstIterator<float>>(msg, "intensity");
  }

  for (size_t i = 0; i < n_in; ++i, ++it_x, ++it_y, ++it_z) {
    const float x = *it_x, y = *it_y, z = *it_z;
    float intensity = 0.0f;
    if (it_i) {
      intensity = **it_i;
      ++(*it_i);
    }

    // Range filter (NaN points fail it too)
    const float range_sq = x * x + y * y + z * z;
    if (!(range_sq >= range_min_sq_ && range_sq <= range_max_sq_)) {
      ++n_out_of_range;
      continue;
    }
    const float range = std::sqrt(range_sq);

    // Excluded range window
    if (use_exclusion && range > config_.exclude_range_min && range < config_.exclude_range_max) {
      ++n_excluded;
      continue;
    }

    // Intensity filter
    if (has_intensity && !(intensity >= config_.intensity_min)) {
      ++n_low_intensity;
      continue;
    }

    points_.points.emplace_back(x, y, z, intensity, 0, i, range);
    if ((points_.size() - 1) % skip_divisor == 0) {
      geometric_point_idxs_.push_back(points_.size() - 1);
    }
  }
  points_.width = points_.size();
  points_.height = 1;

  debug_msg_.n_points_in = n_in;
  debug_msg_.n_points_out_of_range = n_out_of_range;
  debug_msg_.n_points_excluded = n_excluded;
  debug_msg_.n_points_low_intensity = n_low_intensity;
  debug_msg_.n_points_valid = geometric_point_idxs_.size();
  debug_msg_.n_points_surface = 0;  // set by applySurfaceFilter
  debug_msg_.n_points_ghost = 0;    // set by applyGhostFilter
  debug_msg_.sonar_depth = std::numeric_limits<float>::quiet_NaN();
  debug_msg_.t_preprocess = sw.elapsedMs();

  logger_->debug(
    "Filtering done, ts: {}, in: {}, out of range: {}, excluded: {}, low intensity: {}, valid: {}",
    corrected_ts_, n_in, n_out_of_range, n_excluded, n_low_intensity, debug_msg_.n_points_valid);
  return true;
}

void Manager::publishResults(const gtsam::Pose3 & T_W_Bk_opt)
{
  if (pub_points_.getNumSubscribers()) {
    // The points passed to the registration (after all filters), in the sonar frame
    pcl::PointCloud<lidar::Point> used;
    used.reserve(geometric_point_idxs_.size());
    for (const size_t idx : geometric_point_idxs_) used.push_back(points_[idx]);
    publishCloud(pub_points_, used, config_.base.sensor_frame, corrected_ts_);
  }

  // timestamp tx ty tz qx qy qz qw
  const gtsam::Quaternion q = T_W_Bk_opt.rotation().toQuaternion();
  trajectory_logger_->info(
    "{} {} {} {} {} {} {} {}", corrected_ts_, T_W_Bk_opt.translation().x(),
    T_W_Bk_opt.translation().y(), T_W_Bk_opt.translation().z(), q.x(), q.y(), q.z(), q.w());

  geometric_->publishDebug();
}

void declare_config(ManagerConfig & config)
{
  using namespace config;
  name("Sonar Manager Config");

  // Declare common sensor manager config fields
  declare_sensor_manager_config_base(config.base, "sonar");

  // Declare sonar-specific fields
  {
    NameSpace ns("sonar/manager");
    field(config.range_min, "range_min", "m");
    field(config.range_max, "range_max", "m");
    field(config.exclude_range_min, "exclude_range_min", "m");
    field(config.exclude_range_max, "exclude_range_max", "m");
    field(config.intensity_min, "intensity_min", "float");
    field(config.min_points, "min_points", "int");
    field(config.warmup_pings, "warmup_pings", "int");
    field(config.surface_filter, "surface_filter", "bool");
    field(config.surface_margin, "surface_margin", "m");
    field(config.surface_pressure, "surface_pressure", "Pa");
    field(config.water_density, "water_density", "kg/m^3");
    field(config.pressure_to_sonar_dz, "pressure_to_sonar_dz", "m");
    field(config.pressure_max_age, "pressure_max_age", "s");
    field(config.ghost_filter, "ghost_filter", "bool");
    field(config.ghost_cell_azimuth, "ghost_cell_azimuth", "deg");
    field(config.ghost_cell_elevation, "ghost_cell_elevation", "deg");
    field(config.ghost_margin, "ghost_margin", "m");
    field(config.ghost_percentile, "ghost_percentile", "%");
    field(config.ghost_min_cell_points, "ghost_min_cell_points", "int");
  }

  // Sonar-specific validation
  check(config.range_min, GE, 0.0, "range_min");
  check(config.range_max, GT, config.range_min, "range_max");
  check(config.exclude_range_min, GE, 0.0, "exclude_range_min");
  check(config.exclude_range_max, GE, 0.0, "exclude_range_max");
  check(config.min_points, GE, 1, "min_points");
  check(config.warmup_pings, GE, 0, "warmup_pings");
  check(config.water_density, GT, 0.0, "water_density");
  check(config.pressure_max_age, GT, 0.0, "pressure_max_age");
  check(config.ghost_cell_azimuth, GT, 0.0, "ghost_cell_azimuth");
  check(config.ghost_cell_elevation, GE, 0.0, "ghost_cell_elevation");
  check(config.ghost_margin, GE, 0.0, "ghost_margin");
  check(config.ghost_percentile, GE, 0.0, "ghost_percentile");
  check(config.ghost_percentile, LE, 100.0, "ghost_percentile");
  check(config.ghost_min_cell_points, GE, 1, "ghost_min_cell_points");
}

}  // namespace sonar
}  // namespace mimosa

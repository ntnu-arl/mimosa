// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#pragma once

// mimosa
#include "mimosa/lidar/geometric.hpp"
#include "mimosa/sensor_manager_base.hpp"
#include "mimosa_msgs/SonarManagerDebug.h"

// ROS
#include <sensor_msgs/FluidPressure.h>
#include <sensor_msgs/point_cloud2_iterator.h>

// C++
#include <mutex>

namespace mimosa
{
namespace sonar
{
// Scan-to-map registration of a 3D imaging sonar (e.g. Water Linked Sonar 3D-15) by reusing
// lidar::Geometric. Every sonar parameter lives under ~sonar/: the manager reads ~sonar/T_B_S,
// ~sonar/sensor_frame and ~sonar/manager/..., while the Geometric instance is built with
// NodeHandle(pnh, "sonar") and reads ~sonar/logs_directory, ~sonar/map_frame, ~sonar/body_frame,
// ~sonar/lidar/T_B_S, ~sonar/lidar/sensor_frame and ~sonar/lidar/geometric/...
// A ping is treated as one instant (no deskewing).
struct ManagerConfig
{
  SensorManagerBaseConfig base;

  // Sonar-specific fields
  float range_min = 0.6;
  float range_max = 5.0;
  // Points with exclude_range_min < range < exclude_range_max are dropped (e.g. a sensor-fixed
  // artefact at a constant range). Disabled when exclude_range_max <= exclude_range_min.
  float exclude_range_min = 0.0;
  float exclude_range_max = 0.0;
  // Only applied if the cloud has an "intensity" field
  float intensity_min = 0.0;
  // Pings with fewer valid points are dropped before declaring a state
  int min_points = 10;
  // The first warmup_pings pings that reach the map only build it (no registration factors): the first
  // matches against a map of 1-5 smeared pings can kick the attitude and the gravity estimate by >10 deg.
  int warmup_pings = 0;

  // Water-surface filter: drop echoes whose height above the sonar (gravity frame, from the IMU-propagated
  // attitude) is above (sonar depth - surface_margin). Sonar depth from a FluidPressure topic
  // (~sonar/manager/pressure_in). Removes the surface echo arc at the top of the fan and the echoes that the
  // vertical smearing puts above the surface. Requires a z-up map (gravity_aligned_initialization).
  bool surface_filter = false;
  float surface_margin = 0.2;           // m
  float surface_pressure = 101325.0;    // Pa, air pressure at the water surface
  float water_density = 1000.0;         // kg/m^3
  float pressure_to_sonar_dz = 0.0;     // m, sonar depth minus pressure-sensor depth
  float pressure_max_age = 0.5;         // s, max |ping ts - pressure ts|; otherwise no filtering

  // Ghost filter (coarse first hit): the sonar gives one range per beam, and a multipath echo (ghost wall
  // behind a real wall) replaces the wall in some beams with a longer range than their neighbours. Beams are
  // grouped into coarse cells (ghost_cell_azimuth x ghost_cell_elevation, sensor frame, cells centred on 0 deg so
  // that e.g. 6 deg x 13.33 deg tiles the Sonar 3D-15 fan of 90 x 40 deg into 15 x 3 equal cells; elevation 0 = whole
  // azimuth columns) and a point is kept if its range is <= the cell's ghost_percentile range + ghost_margin.
  // Height bands keep an object at one height from removing a wall behind it at another height.
  // Runs after the surface filter (a surface echo in a column would otherwise hide the wall behind it).
  bool ghost_filter = false;
  float ghost_cell_azimuth = 6.0;       // deg
  float ghost_cell_elevation = 13.33;   // deg, 0 = whole azimuth column
  float ghost_margin = 0.5;             // m
  float ghost_percentile = 10.0;        // %, "near" range of a cell (not the minimum: robust to one stray point)
  int ghost_min_cell_points = 3;        // cells with fewer points are kept as they are
};

void declare_config(ManagerConfig & config);

class Manager : public SensorManagerBase<ManagerConfig, sensor_msgs::PointCloud2>
{
private:
  std::unique_ptr<spdlog::logger> trajectory_logger_;
  std::unique_ptr<lidar::Geometric> geometric_;

  // Filtered points in the sensor frame, and the indices passed to Geometric
  pcl::PointCloud<lidar::Point> points_;
  std::vector<size_t> geometric_point_idxs_;

  const float range_min_sq_;
  const float range_max_sq_;
  bool static_tf_broadcasted_ = false;
  bool map_initialized_ = false;
  int n_map_pings_ = 0;  // pings inserted into the map so far (for warmup_pings)

  M66 geometric_eigenvectors_block_matrix_ = M66::Identity();
  V6D geometric_degen_directions_ = V6D::Ones();
  mimosa_msgs::SonarManagerDebug debug_msg_;

  // Latest pressure (written by the pressure callback, read in the sonar callback)
  ros::Subscriber sub_pressure_;
  std::mutex pressure_mutex_;
  double pressure_ts_ = -1.0;
  double pressure_pa_ = 0.0;

  // Outputs
  ros::Publisher pub_points_;
  ros::Publisher pub_debug_;

public:
  Manager(
    ros::NodeHandle & pnh, mimosa::imu::Manager::Ptr imu_manager,
    mimosa::graph::Manager::Ptr graph_manager);
  void callback(const sensor_msgs::PointCloud2::ConstPtr & msg) override;

private:
  bool prepareInput(const sensor_msgs::PointCloud2 & msg);
  void pressureCallback(const sensor_msgs::FluidPressure::ConstPtr & msg);
  void applySurfaceFilter(const gtsam::Pose3 & T_W_B);
  void applyGhostFilter();
  void checkGeometricConfig() const;
  void publishResults(const gtsam::Pose3 & T_W_Bk_opt);
};

}  // namespace sonar
}  // namespace mimosa

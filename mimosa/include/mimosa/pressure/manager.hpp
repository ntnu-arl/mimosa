// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#pragma once

// mimosa
#include "mimosa/pressure/depth_factor.hpp"
#include "mimosa/sensor_manager_base.hpp"
#include "mimosa_msgs/PressureManagerDebug.h"

// ROS
#include <sensor_msgs/FluidPressure.h>

namespace mimosa
{
namespace pressure
{
// Depth from a pressure sensor (e.g. Blue Robotics Bar30 via the autopilot, /mavros/imu/static_pressure) as a
// unary height factor on the state at the pressure timestamp. Reads ~pressure/T_B_S (only its translation is
// used: the sensor position in the body), ~pressure/sensor_frame and ~pressure/manager/...; subscribes to
// ~pressure/manager/pressure_in. Requires a z-up map (gravity_aligned_initialization).
// Depth changes only: the first message after the graph is initialised (within max_anchor_gap of the
// latest state) anchors the sensor's map height at that time to its depth; afterwards
// z_W(sensor) = z_anchor - (depth - depth_anchor). Does not initialise the graph (use_to_init must be false).
struct ManagerConfig
{
  SensorManagerBaseConfig base;

  float rate = 5.0;              // Hz, max rate of depth factors (each one is a state); 0 = every message
  float sigma = 0.03;            // m, depth noise (sensor ~3 mm; thrusters, waves, timing)
  bool use_huber = true;
  float huber_threshold = 1.345;  // in sigmas
  float water_density = 1000.0;  // kg/m^3 (fresh water; sea water ~1025)
  float gravity = 9.81;          // m/s^2
  float max_anchor_gap = 0.25;   // s, max |pressure ts - latest state ts| to anchor
};

void declare_config(ManagerConfig & config);

class Manager : public SensorManagerBase<ManagerConfig, sensor_msgs::FluidPressure>
{
private:
  gtsam::SharedNoiseModel noise_model_;
  bool anchored_ = false;
  double z_anchor_ = 0.0;      // m, map height of the sensor at the anchor
  double depth_anchor_ = 0.0;  // m, depth at the anchor
  double last_used_ts_ = -1.0;
  bool static_tf_broadcasted_ = false;
  mimosa_msgs::PressureManagerDebug debug_msg_;
  ros::Publisher pub_debug_;

public:
  Manager(
    ros::NodeHandle & pnh, mimosa::imu::Manager::Ptr imu_manager,
    mimosa::graph::Manager::Ptr graph_manager);
  void callback(const sensor_msgs::FluidPressure::ConstPtr & msg) override;
};

}  // namespace pressure
}  // namespace mimosa

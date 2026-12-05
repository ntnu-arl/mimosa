// Copyright (c) 2025, Autonomous Robots Lab, Norwegian University of Science and Technology
// All rights reserved.

// This source code is licensed under the BSD-style license found in the
// LICENSE file in the root directory of this source tree.

#pragma once

// GTSAM
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

// C++
#include <memory>

namespace mimosa
{
namespace pressure
{
// Unary factor on a body pose: the map-frame height (z, z-up map) of a point fixed in the body
// (the pressure sensor, p_B) equals a measured height z. Error = (T_W_B * p_B).z - z.
class DepthFactor : public gtsam::NoiseModelFactorN<gtsam::Pose3>
{
private:
  double z_;
  gtsam::Point3 p_B_;

public:
  using Base = gtsam::NoiseModelFactorN<gtsam::Pose3>;
  using Base::evaluateError;

  DepthFactor(
    const gtsam::Key key, const double z, const gtsam::Point3 & p_B,
    const gtsam::SharedNoiseModel & noise_model)
  : Base(noise_model, key), z_(z), p_B_(p_B)
  {
  }

  // Needed by rekey() (the graph manager maps the placeholder key X(0) to the new state)
  gtsam::NonlinearFactor::shared_ptr clone() const override
  {
    return std::make_shared<DepthFactor>(*this);
  }

  gtsam::Vector evaluateError(const gtsam::Pose3 & T_W_B, gtsam::OptionalMatrixType H) const override
  {
    gtsam::Matrix36 H_p;
    const gtsam::Point3 p_W = T_W_B.transformFrom(p_B_, H ? &H_p : nullptr);
    if (H) *H = H_p.row(2);
    return gtsam::Vector1(p_W.z() - z_);
  }

  double measured() const { return z_; }
};

}  // namespace pressure
}  // namespace mimosa

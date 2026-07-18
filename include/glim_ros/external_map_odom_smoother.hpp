#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Geometry>

namespace glim {

class ExternalMapOdomSmoother {
public:
  explicit ExternalMapOdomSmoother(double time_constant = 2.0)
  : time_constant_(time_constant), active_(false), last_stamp_(0.0),
    current_(Eigen::Isometry3d::Identity()), target_(Eigen::Isometry3d::Identity()) {}

  bool active() const { return active_; }
  const Eigen::Isometry3d& current() const { return current_; }

  void reset(double stamp, const Eigen::Isometry3d& T_map_odom) {
    active_ = true;
    last_stamp_ = stamp;
    current_ = T_map_odom;
    target_ = T_map_odom;
  }

  void set_target(double stamp, const Eigen::Isometry3d& T_map_odom) {
    if (!active_) {
      reset(stamp, T_map_odom);
      return;
    }

    target_.translation() = T_map_odom.translation();
    target_.linear() = current_.linear();
  }

  const Eigen::Isometry3d& advance(double stamp) {
    if (!active_ || stamp <= last_stamp_) {
      return current_;
    }

    const double dt = stamp - last_stamp_;
    const double alpha = time_constant_ <= 0.0 ?
      1.0 : 1.0 - std::exp(-dt / time_constant_);
    current_.translation() += std::clamp(alpha, 0.0, 1.0) *
      (target_.translation() - current_.translation());
    last_stamp_ = stamp;
    return current_;
  }

private:
  double time_constant_;
  bool active_;
  double last_stamp_;
  Eigen::Isometry3d current_;
  Eigen::Isometry3d target_;
};

}  // namespace glim

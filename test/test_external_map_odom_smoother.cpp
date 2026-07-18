#include <glim_ros/external_map_odom_smoother.hpp>

#include <cassert>
#include <cmath>

int main() {
  glim::ExternalMapOdomSmoother smoother(2.0);
  Eigen::Isometry3d initial = Eigen::Isometry3d::Identity();
  initial.translation() = Eigen::Vector3d(1.0, 2.0, 3.0);
  initial.linear() = Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  smoother.reset(10.0, initial);
  assert(smoother.active());
  assert(smoother.current().matrix().isApprox(initial.matrix()));

  Eigen::Isometry3d target = Eigen::Isometry3d::Identity();
  target.translation() = Eigen::Vector3d(11.0, 2.0, 3.0);
  target.linear() = Eigen::AngleAxisd(-1.2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  smoother.set_target(10.5, target);

  const auto after_two_seconds = smoother.advance(12.0);
  const double expected_x = 1.0 + (1.0 - std::exp(-1.0)) * 10.0;
  assert(std::abs(after_two_seconds.translation().x() - expected_x) < 1.0e-12);
  assert(after_two_seconds.linear().isApprox(initial.linear()));
  assert(smoother.advance(11.0).matrix().isApprox(after_two_seconds.matrix()));

  glim::ExternalMapOdomSmoother immediate(0.0);
  immediate.reset(1.0, initial);
  immediate.set_target(1.0, target);
  assert(immediate.advance(1.1).translation().isApprox(target.translation()));
  assert(immediate.current().linear().isApprox(initial.linear()));
  return 0;
}

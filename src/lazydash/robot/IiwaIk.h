#pragma once

#include <Eigen/Geometry>
#include <vector>

namespace lazydash {

/// Analytic inverse kinematics of a KUKA LBR iiwa 14 (7 joints). For a flange pose the
/// elbow can still turn about the line from shoulder to wrist: `elbow` is its angle
/// (rad), zero at the highest point. For each angle there are up to 8 configurations.
std::vector<std::vector<double>> iiwaIk(const Eigen::Isometry3d &base_T_flange, double elbow);

/// Flange pose in the base frame (for tests; the planners use the robot model).
Eigen::Isometry3d iiwaForward(const std::vector<double> &q);

} // namespace lazydash

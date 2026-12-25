// A pose as the controller writes it: x, y, z in mm and rx, ry, rz in rad, with R = Rz Ry Rx. See
// docs/controller.md.
#pragma once

#include <Eigen/Geometry>

namespace ec {

using PoseNumbers = Eigen::Vector<double, 6>;

Eigen::Isometry3d to_pose(const PoseNumbers& numbers);
PoseNumbers to_numbers(const Eigen::Isometry3d& pose);

}  // namespace ec

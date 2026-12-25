// The arm as geometry: from the joints to the flange, and back. Metres and radians, in the frame of the base.
#pragma once

#include <Eigen/Geometry>

#include <numbers>
#include <vector>

namespace ec {

// The units of the controller and of people. Everything else here is in metres, radians and seconds.
inline constexpr double kDegree = std::numbers::pi / 180;  ///< rad
inline constexpr double kMillimetre = 1e-3;                ///< m

using Joints = Eigen::Vector<double, 6>;  ///< rad, J1 first

/// The lengths of an EC66: three parallel axes, then two at right angles (user manual 3.1.2.2).
/// They differ from arm to arm by up to a millimetre. The controller knows those of its own.
struct Geometry {
    double d1, a2, a3, d4, d5, d6;  ///< m
};

Eigen::Isometry3d forward(const Geometry& arm, const Joints& joints);

/// Every way to put the flange there, with angles in [-pi, pi]: eight, fewer near the edge of what
/// the arm reaches, none beyond it. With J5 at 0 the axes of J4 and J6 are parallel, and only the
/// sum of the two is determined.
std::vector<Joints> inverse(const Geometry& arm, const Eigen::Isometry3d& flange);

}  // namespace ec

// The arm as geometry: from the joints to the flange. Metres and radians, in the frame of the base.
#pragma once

#include <Eigen/Geometry>

namespace ec {

using Joints = Eigen::Vector<double, 6>;  ///< rad, J1 first

/// The lengths of an EC66: three parallel axes, then two at right angles (user manual 3.1.2.2).
/// They differ from arm to arm by up to a millimetre. The controller knows those of its own.
struct Geometry {
    double d1, a2, a3, d4, d5, d6;  ///< m
};

Eigen::Isometry3d forward(const Geometry& arm, const Joints& joints);

}  // namespace ec

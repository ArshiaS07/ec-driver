// A pose as the files write it: a place in metres and a unit quaternion.
#pragma once

#include <Eigen/Geometry>

#include <cmath>
#include <optional>

namespace ec {

/// Nothing if `turn` is not a unit quaternion.
inline std::optional<Eigen::Isometry3d> to_pose(const Eigen::Vector3d& place,
                                                const Eigen::Quaterniond& turn) {
    // Four numbers with four decimals each are off by 5e-5 at most, so the length of the quaternion
    // is off by 1e-4 at most. Ten times that is a mistake in the file.
    constexpr double kLengthTolerance = 1e-3;
    if (std::abs(turn.norm() - 1) <= kLengthTolerance) {
        return Eigen::Translation3d(place) * turn.normalized();
    }
    return std::nullopt;
}

}  // namespace ec

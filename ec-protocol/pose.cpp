#include <ec-arm/arm.hpp>
#include <ec-protocol/pose.hpp>

namespace ec {

Eigen::Isometry3d to_pose(const PoseNumbers& numbers) {
    using Eigen::AngleAxisd, Eigen::Vector3d;
    return Eigen::Translation3d(kMillimetre * numbers.head<3>()) *
           AngleAxisd(numbers[5], Vector3d::UnitZ()) * AngleAxisd(numbers[4], Vector3d::UnitY()) *
           AngleAxisd(numbers[3], Vector3d::UnitX());
}

PoseNumbers to_numbers(const Eigen::Isometry3d& pose) {
    const Eigen::Vector3d zyx = pose.linear().canonicalEulerAngles(2, 1, 0);
    return (PoseNumbers() << pose.translation() / kMillimetre, zyx[2], zyx[1], zyx[0]).finished();
}

}  // namespace ec

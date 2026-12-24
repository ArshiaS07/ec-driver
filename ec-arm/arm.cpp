#include <ec-arm/arm.hpp>

#include <algorithm>
#include <array>
#include <numbers>
#include <ranges>

namespace ec {
namespace {

using std::numbers::pi;
using Vector = Eigen::Vector3d;

/// One row of the table of Denavit and Hartenberg: Rz(joint) Tz(along) Tx(across) Rx(twist).
struct Link {
    double along, across;  // m
    double twist;          // rad
};

constexpr std::array<Link, 6> links(const Geometry& arm) {
    return {{{arm.d1, 0, -pi / 2},
             {0, arm.a2, 0},
             {0, arm.a3, 0},
             {arm.d4, 0, -pi / 2},
             {arm.d5, 0, -pi / 2},
             {arm.d6, 0, 0}}};
}

}  // namespace

Eigen::Isometry3d forward(const Geometry& arm, const Joints& joints) {
    return std::ranges::fold_left(
        std::views::zip(links(arm), joints), Eigen::Isometry3d::Identity(),
        [](const Eigen::Isometry3d& pose, const auto& step) -> Eigen::Isometry3d {
            const auto& [link, angle] = step;
            return pose * Eigen::AngleAxisd(angle, Vector::UnitZ()) *
                   Eigen::Translation3d(link.across, 0, link.along) *
                   Eigen::AngleAxisd(link.twist, Vector::UnitX());
        });
}

}  // namespace ec

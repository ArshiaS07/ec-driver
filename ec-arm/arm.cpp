#include <ec-arm/arm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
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

// The three middle axes stay parallel to `normal`, which J1 alone turns. So the wrist's centre
// gives J1, the last axis J5, the flange's own axes J6, and a triangle of two links the rest.
std::vector<Joints> inverse(const Geometry& arm, const Eigen::Isometry3d& flange) {
    constexpr std::array kBothWays{1.0, -1.0};
    const Eigen::Matrix3d axes = flange.rotation();
    const Vector x6 = axes.col(0), y6 = axes.col(1), z6 = axes.col(2);
    const Vector centre = flange.translation() - arm.d6 * z6;
    const double azimuth = std::atan2(centre.y(), centre.x());
    const double aside = std::asin(arm.d4 / std::hypot(centre.x(), centre.y()));

    std::vector<Joints> answers;
    for (const auto [shoulder, wrist, elbow] :
         std::views::cartesian_product(kBothWays, kBothWays, kBothWays)) {
        const double q1 = shoulder > 0 ? azimuth - aside : azimuth + aside - pi;
        const Vector ahead(std::cos(q1), std::sin(q1), 0);
        const Vector normal(-std::sin(q1), std::cos(q1), 0);

        const double q5 = wrist * std::acos(std::clamp(-z6.dot(normal), -1.0, 1.0));
        const double q6 = std::atan2(wrist * y6.dot(normal), -wrist * x6.dot(normal));
        const Vector x5 = std::cos(q6) * x6 - std::sin(q6) * y6;
        const Vector z4 = -std::sin(q6) * x6 - std::cos(q6) * y6;
        const Vector x4 = std::cos(q5) * x5 - std::sin(q5) * z6;
        const double sum = std::atan2(-x4.z(), x4.dot(ahead));  // J2 + J3 + J4

        const Vector reach = centre - arm.d5 * z4;  // its part along `normal` is d4
        const double u = reach.dot(ahead);
        const double v = arm.d1 - reach.z();
        const double q3 = elbow * std::acos((u * u + v * v - arm.a2 * arm.a2 - arm.a3 * arm.a3) /
                                            (2 * arm.a2 * arm.a3));
        const double q2 =
            std::atan2(v, u) - std::atan2(arm.a3 * std::sin(q3), arm.a2 + arm.a3 * std::cos(q3));

        const Joints joints{q1, q2, q3, sum - q2 - q3, q5, q6};
        if (joints.allFinite()) {  // the arcs above are not a number out of reach
            answers.emplace_back(
                joints.unaryExpr([](double angle) { return std::remainder(angle, 2 * pi); }));
        }
    }
    return answers;
}

}  // namespace ec

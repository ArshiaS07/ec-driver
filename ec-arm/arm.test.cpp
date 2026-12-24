#include <ec-arm/arm.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <numbers>
#include <random>
#include <ranges>
#include <vector>

using namespace ec;
using testing::IsEmpty;
using testing::Not;
using testing::SizeIs;

namespace {

using std::numbers::pi;
using Six = Eigen::Vector<double, 6>;

constexpr double kDegree = pi / 180;

/// Those of one real arm, fitted to what its controller says about itself.
constexpr Geometry kArm{0.095431, 0.418604, 0.399137, 0.122387, 0.097806, 0.088343};

/// x, y, z in mm and rx, ry, rz in rad, as the controller gives a pose.
Eigen::Isometry3d pose_of(const Six& numbers) {
    using Eigen::AngleAxisd, Eigen::Vector3d;
    return Eigen::Translation3d(1e-3 * numbers.head<3>()) *
           AngleAxisd(numbers[5], Vector3d::UnitZ()) * AngleAxisd(numbers[4], Vector3d::UnitY()) *
           AngleAxisd(numbers[3], Vector3d::UnitX());
}

double distance(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
    return (a.translation() - b.translation()).norm();
}

double angle(const Eigen::Isometry3d& a, const Eigen::Isometry3d& b) {
    return Eigen::Quaterniond(a.linear()).angularDistance(Eigen::Quaterniond(b.linear()));
}

/// The largest difference between two positions of the arm, rad. Whole turns do not count.
double apart(const Joints& a, const Joints& b) {
    return (a - b)
        .unaryExpr([](double difference) { return std::abs(std::remainder(difference, 2 * pi)); })
        .maxCoeff();
}

/// How far the nearest of these ways is from the joints.
double nearest(const std::vector<Joints>& ways, const Joints& joints) {
    return std::ranges::min(
        ways | std::views::transform([&](const Joints& way) { return apart(way, joints); }));
}

/// How far the flange is from where it should be, at worst: m, and rad as if they were m.
double worst(const std::vector<Joints>& ways, const Eigen::Isometry3d& flange) {
    return std::ranges::max(ways | std::views::transform([&](const Joints& way) {
                                const Eigen::Isometry3d there = forward(kArm, way);
                                return std::max(distance(there, flange), angle(there, flange));
                            }));
}

struct Pose {
    Six joints;  // deg
    Six flange;  // mm and rad
};

// NOLINTBEGIN(modernize-use-std-numbers): some of these angles are close to pi, but they are data
/// Said by the controller of this arm, at rest: six positions that differ much.
const std::vector<Pose> kSaid{
    {{-192.65702479338842, -99.93672520661157, 109.2237004950495, -99.28703703703704, 90,
      -102.65895061728395},
     {-436.0999851531619, -27.49945821101402, 355.00007205976186, 3.141592417411241,
      -1.0515190241390508e-06, -3.141559041621882}},
    {{184.26136363636365, -102.48424586776859, 109.79455445544555, -97.31018518518519, 90,
      4.261188271604938},
     {-392.99953272548146, -152.00956724981842, 365.0066838245501, 3.1415905057637143,
      -1.6003277819083234e-07, 1.570799387487507}},
    {{165.94705578512398, -96.97520661157024, 95.76547029702971, -84.74729938271605,
      134.8568672839506, -185.7222222222222},
     {-472.99929111981606, -72.00060875013523, 449.99981741054637, -3.1415898742364687,
      -0.7853978964983898, -1.7453309963385228}},
    {{-186.16580578512395, -94.60201446280992, 90.91646039603961, -86.31442901234568, 90,
      83.83564814814814},
     {-473.00071028451583, -72.00037843703512, 449.99922296037477, 3.1415926218775416,
      -2.9361755460238884e-07, -2.537592270760338e-05}},
    {{175.73321280991735, -81.2135847107438, 70.9065594059406, -35.59066358024692, 79.9645061728395,
      169.8070987654321},
     {-472.9998113426477, -72.00055664394687, 450.0016410334029, -2.3562009057703097,
      3.7830734989176315e-06, -1.3962644442713472}},
    {{172.40470041322314, -92.19395661157024, 113.44678217821782, -191.16628086419752,
      97.47916666666667, 148.67361111111111},
     {-472.99985043615794, -71.99912987829612, 450.0013478163173, 1.771652531655084,
      0.514849280852971, -1.4708774811682201}},
};
// NOLINTEND(modernize-use-std-numbers)

/// The same ones every time.
std::vector<Joints> some_joints(int count) {
    std::mt19937 random(1);
    std::uniform_real_distribution<double> angles(-pi, pi);
    std::vector<Joints> all;
    std::generate_n(std::back_inserter(all), count, [&] {
        return Joints::NullaryExpr([&](Eigen::Index) { return angles(random); });
    });
    return all;
}

TEST(Forward, AgreesWithTheController) {
    for (const auto& [joints, flange] : kSaid) {
        const Eigen::Isometry3d here = forward(kArm, kDegree * joints);
        EXPECT_LT(distance(here, pose_of(flange)), 1e-7);
        EXPECT_LT(angle(here, pose_of(flange)), 1e-6);
    }
}

TEST(Inverse, FindsTheJointsOfTheController) {
    for (const auto& [joints, flange] : kSaid) {
        const auto ways = inverse(kArm, pose_of(flange));
        ASSERT_THAT(ways, SizeIs(8));
        EXPECT_LT(nearest(ways, kDegree * joints), 1e-5);
    }
}

TEST(Inverse, FindsEveryPositionAgain) {
    for (const Joints& joints : some_joints(1000)) {
        const Eigen::Isometry3d flange = forward(kArm, joints);
        const auto ways = inverse(kArm, flange);
        ASSERT_THAT(ways, Not(IsEmpty()));
        EXPECT_LT(nearest(ways, joints), 1e-6);
        EXPECT_LT(worst(ways, flange), 1e-6);
        EXPECT_LE(std::ranges::max(ways | std::views::transform([](const Joints& way) {
                                       return way.cwiseAbs().maxCoeff();
                                   })),
                  pi);
    }
}

TEST(Inverse, HasFewerWaysNearTheEdge) {
    const Joints stretched = kDegree * Joints{20, -30, 5, -60, 90, 0};
    const auto ways = inverse(kArm, forward(kArm, stretched));
    EXPECT_THAT(ways, SizeIs(4));
    EXPECT_LT(nearest(ways, stretched), 1e-6);
}

TEST(Inverse, HasNoWayOutOfReach) {
    const Eigen::Isometry3d upright = Eigen::Isometry3d::Identity();
    EXPECT_THAT(inverse(kArm, Eigen::Translation3d(1.2, 0, 0.1) * upright), IsEmpty());
    // The wrist cannot come nearer to the axis of J1 than d4.
    EXPECT_THAT(inverse(kArm, Eigen::Translation3d(0.1, 0, 0.8) * upright), IsEmpty());
}

TEST(Inverse, LeadsToTheFlangeWithTheWristInLine) {
    const Joints in_line = kDegree * Joints{20, -80, 100, -40, 0, 30};
    const Eigen::Isometry3d flange = forward(kArm, in_line);
    const auto ways = inverse(kArm, flange);
    ASSERT_THAT(ways, SizeIs(8));
    EXPECT_LT(worst(ways, flange), 1e-6);
}

}  // namespace

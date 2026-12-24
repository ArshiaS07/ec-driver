#include <ec-protocol/calls.hpp>
#include <ec-protocol/motion.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <chrono>
#include <cstddef>
#include <numbers>
#include <vector>

using namespace ec;
using namespace std::chrono_literals;
using testing::ElementsAre;
using testing::SizeIs;

namespace {

constexpr double kDegree = std::numbers::pi / 180;  // rad

const Joints kHome = kDegree * Joints{174, -95, 91, -86, 90, -6};

/// 10 mm down in one second.
Trajectory down() {
    const Joints speed = kDegree * Joints{150, 150, 190, 260, 260, 260};
    const Arm arm{.geometry = {0.095431, 0.418604, 0.399137, 0.122387, 0.097806, 0.088343},
                  .limits = {.lowest = Joints::Constant(-2 * std::numbers::pi),
                             .highest = Joints::Constant(2 * std::numbers::pi),
                             .speed = speed,
                             .acceleration = 2 * speed}};
    const Eigen::Isometry3d start = forward(arm.geometry, kHome);
    const std::vector<Waypoint> path{{0s, start}, {1s, Eigen::Translation3d(0, 0, -0.01) * start}};
    return plan(arm, path, kHome).value();
}

TEST(Motion, OfTheJointsIsOneCommand) {
    const Motion motion = JointMove{kHome, 0.1};
    EXPECT_THAT(commands(motion), ElementsAre(calls::move_joints(kHome, 0.1)));
    EXPECT_EQ(stop(motion), calls::stop());
}

TEST(Motion, AlongAPathIsUploadedCheckedAndStarted) {
    const Trajectory trajectory = down();
    const auto points = trajectory.points();
    const auto all = commands(trajectory);

    ASSERT_THAT(all, SizeIs(points.size() + 4));
    EXPECT_EQ(all.front(), calls::start_upload(points.size(), points.front().joints));
    for (std::size_t i = 0; i < points.size(); ++i) {
        EXPECT_EQ(all[1 + i], calls::add_point(points[i]));
    }
    EXPECT_THAT(std::vector(all.end() - 3, all.end()),
                ElementsAre(calls::end_upload(), calls::check_upload(), calls::start_trajectory()));
    EXPECT_EQ(stop(trajectory), calls::stop_trajectory());
}

}  // namespace

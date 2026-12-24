#include <ec-arm/path_file.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <chrono>
#include <cmath>
#include <numbers>
#include <string>
#include <string_view>

using namespace ec;
using namespace std::chrono_literals;
using Eigen::AngleAxisd;
using Eigen::Vector3d;
using testing::IsEmpty;
using testing::SizeIs;

namespace {

using std::numbers::pi;

/// The example of docs/path-file.md: 10 cm to one side, two seconds of rest, and back.
constexpr std::string_view kExample = R"(# time x y z qx qy qz qw
0 -0.35 -0.086 0.436 0 1 0 0
4 -0.25 -0.086 0.436 0 1 0 0
6 -0.25 -0.086 0.436 0 1 0 0
10 -0.35 -0.086 0.436 0 1 0 0
)";

std::string mistake_in(std::string_view text) {
    const auto path = parse_path(text);
    EXPECT_FALSE(path.has_value()) << text;
    return path.error_or("");
}

TEST(PathFile, HoldsTimePlaceAndDirection) {
    const auto path = parse_path(kExample);

    ASSERT_TRUE(path.has_value()) << path.error();
    ASSERT_THAT(*path, SizeIs(4));
    const auto& [time, flange] = (*path)[1];
    EXPECT_EQ(time, 4s);
    EXPECT_EQ(Vector3d(flange.translation()), Vector3d(-0.25, -0.086, 0.436));
    EXPECT_TRUE(flange.linear().isApprox(AngleAxisd(pi, Vector3d::UnitY()).matrix()));
    EXPECT_EQ(path->back().time, 10s);
}

TEST(PathFile, HoldsAPathThatTheArmCanFollow) {
    const double degree = pi / 180;
    const Joints speed = degree * Joints{150, 150, 190, 260, 260, 260};
    const Arm arm{.geometry = {0.095431, 0.418604, 0.399137, 0.122387, 0.097806, 0.088343},
                  .limits = {.lowest = Joints::Constant(-2 * pi),
                             .highest = Joints::Constant(2 * pi),
                             .speed = speed,
                             .acceleration = 2 * speed}};
    const Joints home = degree * Joints{174, -95, 91, -86, 90, -6};

    const auto path = parse_path(kExample);

    ASSERT_TRUE(path.has_value()) << path.error();
    EXPECT_TRUE(plan(arm, *path, home).has_value());
}

TEST(PathFile, HasTheScalarOfTheQuaternionLast) {
    const auto path = parse_path("0 0 0 0 0.1 0.2 0.3 0.927362");

    ASSERT_TRUE(path.has_value()) << path.error();
    const Vector3d axis = Vector3d(1, 2, 3).normalized();
    const double turn = 2 * std::acos(0.927362);
    EXPECT_TRUE(path->front().flange.linear().isApprox(AngleAxisd(turn, axis).matrix(), 1e-6));
}

TEST(PathFile, MayRoundAQuaternionToFourDecimals) {
    const auto path = parse_path("0 0 0 0 0.7071 0 0 0.7071");  // 7e-6 too short

    ASSERT_TRUE(path.has_value()) << path.error();
    const auto turn = path->front().flange.linear();
    EXPECT_TRUE(turn.isApprox(AngleAxisd(pi / 2, Vector3d::UnitX()).matrix(), 1e-12));
}

TEST(PathFile, MayHoldCommentsEmptyLinesAndAnyBlanks) {
    const auto path = parse_path("# by hand\n\n  # and more\n \t\r\n"
                                 "\t0  -0.35 -0.086\t0.436 0 1 0 0 \r\n"
                                 "2.5e0 -0.35 -0.086 0.436 0 1 0 0");  // no end of the line

    ASSERT_TRUE(path.has_value()) << path.error();
    ASSERT_THAT(*path, SizeIs(2));
    EXPECT_EQ(path->front().flange.translation().z(), 0.436);
    EXPECT_EQ(path->back().time, 2500ms);
}

TEST(PathFile, MayBeEmpty) {
    const auto path = parse_path("");

    ASSERT_TRUE(path.has_value()) << path.error();
    EXPECT_THAT(*path, IsEmpty());
}

TEST(PathFile, TellsTheLineOfAMistake) {
    EXPECT_EQ(mistake_in("# time\n0 0 0 0 0 0 0 1\n\n1 0 0 0 0 0 1\n"),
              "line 4: 7 numbers instead of 8");
    EXPECT_EQ(mistake_in("0 0 0 0 0 0 0 1 0"), "line 1: 9 numbers instead of 8");
    EXPECT_EQ(mistake_in("0 0 0 0 0 0 0,1 0"), "line 1: \"0,1\" is not a number");
    EXPECT_EQ(mistake_in("0 0 0 x 0 0 0 1"), "line 1: \"x\" is not a number");
    EXPECT_EQ(mistake_in("0 0 0 nan 0 0 0 1"), "line 1: \"nan\" is not a number");
    EXPECT_EQ(mistake_in("0 0 0 1e999 0 0 0 1"), "line 1: \"1e999\" is not a number");
    EXPECT_EQ(mistake_in("0 0 0 0 0 0 0 0"),
              "line 1: the last four numbers are not a unit quaternion");
    EXPECT_EQ(mistake_in("0 0 0 0 0 0 0 1.002"),
              "line 1: the last four numbers are not a unit quaternion");
    EXPECT_EQ(mistake_in("0 0 0 0 0 0 0 0.998"),
              "line 1: the last four numbers are not a unit quaternion");
}

}  // namespace

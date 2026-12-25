#include <ec-protocol/pose.hpp>

#include <gtest/gtest.h>

#include <numbers>

using namespace ec;
using Eigen::Vector3d;

namespace {

TEST(APose, IsInMillimetresAndTurnsAboutZThenYThenX) {
    constexpr double kQuarter = std::numbers::pi / 2;
    const Eigen::Isometry3d pose = to_pose({100, 200, -50, kQuarter, 0, kQuarter});
    EXPECT_TRUE(pose.translation().isApprox(Vector3d(0.1, 0.2, -0.05)));
    // First about its own z axis, and then about its own new x axis
    EXPECT_TRUE((pose.linear() * Vector3d::UnitX()).isApprox(Vector3d::UnitY()));
    EXPECT_TRUE((pose.linear() * Vector3d::UnitY()).isApprox(Vector3d::UnitZ()));
}

TEST(APose, IsWrittenAsItWasRead) {
    for (const PoseNumbers& numbers :
         {PoseNumbers{0, 0, 0, 0, 0, 0}, PoseNumbers{1, -2, 3000, 0.1, -0.2, 3},
          PoseNumbers{-500, 20, 0.5, -3.1, 1.5, -0.7}}) {
        EXPECT_TRUE(to_numbers(to_pose(numbers)).isApprox(numbers, 1e-12)) << numbers.transpose();
    }
}

// What an EA66 said at rest, on whose pendant somebody had entered a tool of 10, 20, 30 mm and 10, 20,
// 30 degrees, and a user frame of 100, 200, 50 mm and the same angles.
TEST(APose, IsWhatTheControllerMeans) {
    constexpr double kDegree = std::numbers::pi / 180;
    const PoseNumbers tool{10, 20, 30, 10 * kDegree, 20 * kDegree, 30 * kDegree};
    const PoseNumbers frame{100, 200, 50, 10 * kDegree, 20 * kDegree, 30 * kDegree};
    const PoseNumbers flange{-94.5053993794616,   424.3639466075084,      543.4999237735533,
                             -3.1177765868827643, -2.735332403917071e-06, -0.06528007660271458};
    const PoseNumbers tool_in_base{-85.78431661714237, 404.4727561768433,   513.0321824935734,
                                   -2.945203340319859, -0.3370839335252911, -0.5962313586878443};
    const PoseNumbers flange_in_frame{-221.6583851864375,   364.31383886390114,
                                      387.1132815835076,    -3.0716869108729696,
                                      -0.38606129977831816, -0.5670385623362945};
    EXPECT_TRUE((to_pose(flange) * to_pose(tool)).isApprox(to_pose(tool_in_base), 1e-12));
    EXPECT_TRUE((to_pose(frame) * to_pose(flange_in_frame)).isApprox(to_pose(flange), 1e-12));
}

}  // namespace

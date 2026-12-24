#include <ec-arm/trajectory.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <numbers>
#include <ranges>
#include <span>
#include <type_traits>
#include <vector>

using namespace ec;
using namespace std::chrono_literals;
using Eigen::Vector3d;
using Reason = PlanError::Reason;
using Path = std::vector<Waypoint>;
using testing::SizeIs;

namespace {

using std::numbers::pi;

constexpr double kDegree = pi / 180;

/// One real arm.
constexpr Geometry kArm{0.095431, 0.418604, 0.399137, 0.122387, 0.097806, 0.088343};

/// The flange looks down, in front of the arm.
const Joints kHome = kDegree * Joints{174, -95, 91, -86, 90, -6};
const Eigen::Isometry3d kStart = forward(kArm, kHome);

Eigen::Isometry3d moved(double x, double y, double z) {
    return Eigen::Translation3d(x, y, z) * kStart;
}

/// The trajectory along a path that the arm can follow.
Trajectory planned(const Path& path, const Joints& near = kHome) {
    auto trajectory = plan(kArm, path, near);
    EXPECT_TRUE(trajectory.has_value())
        << "refused for reason " << static_cast<int>(trajectory.error().reason) << " at "
        << trajectory.error().at.count() << " s";
    return std::move(trajectory).value();
}

/// Why it cannot follow this one.
PlanError refused(const Path& path) {
    const auto trajectory = plan(kArm, path, kHome);
    EXPECT_FALSE(trajectory.has_value());
    return trajectory.error_or(PlanError{Reason::too_short});
}

double farthest(const Joints& a, const Joints& b) {
    return (a - b).cwiseAbs().maxCoeff();
}

const JointPoint& at(const Trajectory& trajectory, Seconds time) {
    return *std::ranges::min_element(trajectory.points(), {}, [&](const JointPoint& point) {
        return std::abs((point.time - time).count());
    });
}

static_assert(!std::is_constructible_v<Trajectory, std::vector<JointPoint>>);

TEST(Plan, GoesStraightAndTurnsEvenly) {
    const Vector3d way(0.12, -0.05, 0.04);
    const double turn = 0.6;
    const Vector3d axis = Vector3d(1, 2, 3).normalized();
    const Eigen::Isometry3d end = moved(way.x(), way.y(), way.z()) * Eigen::AngleAxisd(turn, axis);
    const auto trajectory = planned({{0s, kStart}, {4s, end}});

    for (const auto& [time, joints] : trajectory.points()) {
        const Eigen::Isometry3d flange = forward(kArm, joints);
        const Vector3d gone = flange.translation() - kStart.translation();
        const double share = gone.dot(way) / way.squaredNorm();
        EXPECT_LT((gone - share * way).norm(), 2e-6);

        const Eigen::AngleAxisd turned(kStart.linear().transpose() * flange.linear());
        EXPECT_NEAR(turned.angle(), share * turn, 1e-4);
        if (time > 0.2s && time < 3.8s) {  // it has to gain its speed first
            EXPECT_NEAR(share, time / 4s, 1e-4);
        }
    }
}

TEST(Plan, TurnsInPlace) {
    const Eigen::Isometry3d turned = kStart * Eigen::AngleAxisd(0.6, Vector3d::UnitX());
    for (const auto& [time, joints] : planned({{0s, kStart}, {3s, turned}}).points()) {
        const Eigen::Isometry3d flange = forward(kArm, joints);
        EXPECT_LT((flange.translation() - kStart.translation()).norm(), 1e-5);
    }
}

TEST(Plan, PassesEveryWaypointInTime) {
    const Path path{{0s, kStart},
                    {1s, moved(0.02, 0, 0)},
                    {2s, moved(0.05, 0.03, 0)},
                    {4s, moved(0, 0.06, -0.05)}};
    const auto trajectory = planned(path);
    for (const auto& [time, flange] : path) {
        const auto& [then, joints] = at(trajectory, time);
        EXPECT_NEAR(then.count(), time.count(), 1e-9);
        EXPECT_LT((forward(kArm, joints).translation() - flange.translation()).norm(), 1e-9);
    }
}

TEST(Plan, DoesNotStopAtAWaypointOnTheWay) {
    const auto without = planned({{0s, kStart}, {2s, moved(0.1, 0, 0)}});
    const auto with = planned({{0s, kStart}, {1s, moved(0.05, 0, 0)}, {2s, moved(0.1, 0, 0)}});
    ASSERT_THAT(with.points(), SizeIs(without.points().size()));
    for (const auto& [a, b] : std::views::zip(with.points(), without.points())) {
        EXPECT_LT(farthest(a.joints, b.joints), 1e-9);
    }
}

TEST(Plan, DoesNotSwingPastAWaypoint) {
    // Quickly down, slowly on, and the same way back.
    const Path path{{0s, kStart},
                    {2s, moved(0, 0, -0.100)},
                    {3s, moved(0, 0, -0.101)},
                    {4s, moved(0, 0, -0.100)},
                    {6s, kStart}};
    for (const auto& [time, joints] : planned(path).points()) {
        const double height = forward(kArm, joints).translation().z();
        EXPECT_GT(height, kStart.translation().z() - 0.101 - 2e-6) << time.count() << " s";
        if (time >= 2s && time <= 4s) {
            EXPECT_LT(height, kStart.translation().z() - 0.100 + 2e-6) << time.count() << " s";
        }
    }
}

TEST(Plan, IsExactWhereAJointSpeedsUpEvenly) {
    const auto joints = [](Seconds time) {  // 0.04 rad/s^2, small enough to add no waypoints
        return Joints(kHome + 0.02 * time.count() * time.count() * Joints::Unit(0));
    };
    Path path;
    for (const Seconds time :
         {0ms, 100ms, 250ms, 300ms, 450ms, 600ms, 640ms, 760ms, 900ms, 1000ms}) {
        path.push_back({time, forward(kArm, joints(time))});
    }
    for (const auto& [time, planned] : planned(path).points()) {
        if (time <= 900ms) {  // then it comes to rest
            EXPECT_LT(farthest(planned, joints(time)), 1e-9) << time.count() << " s";
        }
    }
}

TEST(Plan, RestsAtBothEndsAndAtAPause) {
    const Eigen::Isometry3d there = moved(0.1, 0, 0);
    const auto trajectory = planned({{0s, kStart}, {2s, there}, {3s, there}, {5s, kStart}});
    const auto step = [&](Seconds time) {  // from the point at this time to the next one
        return farthest(at(trajectory, time).joints, at(trajectory, time + 20ms).joints);
    };
    const double steady = step(1s);
    EXPECT_GT(steady, 0.1 * kDegree);
    // It gains its speed over 3 mm, which are 60 ms here. A cubic from rest has gone 0.56 of a steady
    // step after the first 20 of them.
    EXPECT_LT(step(0s), 0.6 * steady);
    EXPECT_LT(step(1980ms), 0.6 * steady);
    for (Seconds time = 2s; time < 2990ms; time += 20ms) {
        EXPECT_LT(step(time), 1e-9);
    }
    EXPECT_LT(step(3s), 0.6 * steady);
    EXPECT_LT(step(4980ms), 0.6 * steady);
}

TEST(Plan, HasAPointEvery20ms) {
    const auto trajectory = planned({{0s, kStart}, {2015ms, moved(0.1, 0, 0)}});
    EXPECT_THAT(trajectory.points(), SizeIs(102));
    EXPECT_EQ(trajectory.points().front().time, 0s);
    EXPECT_EQ(trajectory.duration(), Seconds(2015ms));
    for (const auto& [from, to] : trajectory.points() | std::views::adjacent<2>) {
        EXPECT_NEAR((to.time - from.time).count(), 2.015 / 101, 1e-9);
    }
}

TEST(Plan, HasThreePointsAtLeast) {  // the controller wants them (2.2.9.1)
    EXPECT_THAT(planned({{0s, kStart}, {10ms, kStart}}).points(), SizeIs(3));
}

TEST(Plan, StartsInTheNearestPosture) {
    const auto ways = inverse(kArm, kStart);
    ASSERT_THAT(ways, SizeIs(8));
    for (const Joints& way : ways) {
        const Joints near = way + Joints::Constant(0.1);
        const auto trajectory = planned({{0s, kStart}, {1s, moved(0, 0, 0.01)}}, near);
        EXPECT_LT(farthest(trajectory.start(), way), 1e-9);
    }
}

TEST(Plan, TakesARoughGuessOfTheJoints) {
    const auto trajectory = planned({{0s, kStart}, {1s, moved(0, 0, 0.01)}}, Joints::Zero());
    EXPECT_TRUE(forward(kArm, trajectory.start()).isApprox(kStart, 1e-9));
    EXPECT_LE(farthest(trajectory.start(), Joints::Zero()), pi);
}

TEST(Plan, StaysOnTheTurnOfEveryJoint) {
    const Joints turned = kHome + 2 * pi * Joints::Unit(5);
    const auto trajectory = planned({{0s, kStart}, {1s, moved(0.05, 0, 0)}}, turned);
    EXPECT_LT(farthest(trajectory.start(), turned), 1e-9);
    EXPECT_LT(farthest(trajectory.points().back().joints, turned), 0.5);
}

TEST(Plan, RefusesWhatIsNoPath) {
    EXPECT_EQ(refused({}).reason, Reason::too_short);
    EXPECT_EQ(refused({{0s, kStart}}).reason, Reason::too_short);
    EXPECT_EQ(refused({{1s, kStart}, {2s, kStart}}).reason, Reason::out_of_order);

    const auto twice = refused({{0s, kStart}, {1s, kStart}, {1s, kStart}, {2s, kStart}});
    EXPECT_EQ(twice.reason, Reason::out_of_order);
    EXPECT_EQ(twice.at, 1s);
}

TEST(Plan, RefusesWhatIsOutOfReach) {
    const auto error = refused({{0s, kStart}, {10s, moved(-1, 0, 0)}});
    EXPECT_EQ(error.reason, Reason::out_of_reach);
    EXPECT_GT(error.at, 3s);  // it can go some way
    EXPECT_LT(error.at, 9s);
}

TEST(Plan, RefusesToFoldOver) {
    Joints before = kHome, after = kHome;
    before[4] = 15 * kDegree;
    after[4] = -15 * kDegree;
    after[0] += 5 * kDegree;
    const auto trajectory =
        plan(kArm, Path{{0s, forward(kArm, before)}, {10s, forward(kArm, after)}}, before);
    ASSERT_FALSE(trajectory.has_value());
    EXPECT_EQ(trajectory.error().reason, Reason::other_posture);
    EXPECT_NEAR(trajectory.error().at.count(), 5, 0.5);
}

}  // namespace

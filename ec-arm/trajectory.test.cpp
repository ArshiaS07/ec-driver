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

/// One real arm. The speeds and the ends of the joints are those of the data sheet.
const Joints kSpeed = kDegree * Joints{150, 150, 190, 260, 260, 260};
const Arm kArm{.geometry = {0.095431, 0.418604, 0.399137, 0.122387, 0.097806, 0.088343},
               .limits = {.lowest = Joints::Constant(-2 * pi),
                          .highest = Joints::Constant(2 * pi),
                          .speed = kSpeed,
                          .acceleration = 2 * kSpeed}};

/// The flange looks down, in front of the arm.
const Joints kHome = kDegree * Joints{174, -95, 91, -86, 90, -6};
const Eigen::Isometry3d kStart = forward(kArm.geometry, kHome);

Eigen::Isometry3d moved(double x, double y, double z) {
    return Eigen::Translation3d(x, y, z) * kStart;
}

/// The trajectory along a path that the arm can follow.
Trajectory planned(const Path& path, const Joints& from = kHome) {
    auto trajectory = plan(kArm, path, from);
    EXPECT_TRUE(trajectory.has_value())
        << "refused for reason " << static_cast<int>(trajectory.error().reason) << " at "
        << trajectory.error().at.count() << " s, joint " << trajectory.error().joint;
    return std::move(trajectory).value();
}

/// Why it cannot follow this one.
PlanError refused(const Path& path, const Arm& arm = kArm) {
    const auto trajectory = plan(arm, path, kHome);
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
        const Eigen::Isometry3d flange = forward(kArm.geometry, joints);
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
        const Eigen::Isometry3d flange = forward(kArm.geometry, joints);
        EXPECT_LT((flange.translation() - kStart.translation()).norm(), 1e-5);
    }
}

/// A rod with something at its end that looks to the side, over a table that stands askew.
const Frames kRod{.tool = Eigen::Translation3d(0.04, -0.01, 0.28) *
                          Eigen::AngleAxisd(0.7, Vector3d(1, 2, -1).normalized()),
                  .work = Eigen::Translation3d(-0.45, 0.1, 0.05) *
                          Eigen::AngleAxisd(1.2, Vector3d(0.1, -0.2, 1).normalized())};

TEST(Plan, MovesTheToolInTheWorkFrame) {
    // From where the tool is when the arm is at home
    const Eigen::Isometry3d start = kRod.work.inverse() * kStart * kRod.tool;
    const Vector3d way(0.06, -0.05, 0.03);
    const double turn = 0.6;
    const Eigen::Isometry3d end =
        Eigen::Translation3d(way) * start * Eigen::AngleAxisd(turn, Vector3d(3, 1, 2).normalized());
    const Path path{{0s, start}, {6s, end}};
    const auto trajectory = plan(kArm, path, kHome, kRod);
    ASSERT_TRUE(trajectory.has_value()) << describe(trajectory.error());
    EXPECT_LT(farthest(trajectory->start(), kHome), 1e-9);
    EXPECT_TRUE((forward(kArm.geometry, trajectory->points().back().joints) * kRod.tool)
                    .isApprox(kRod.work * end, 1e-9));

    double off = 0;
    for (const auto& [time, joints] : trajectory->points()) {
        const Eigen::Isometry3d tool =
            kRod.work.inverse() * forward(kArm.geometry, joints) * kRod.tool;
        const Vector3d gone = tool.translation() - start.translation();
        const double share = gone.dot(way) / way.squaredNorm();
        off = std::max(off, (gone - share * way).norm());
        const Eigen::AngleAxisd turned(start.linear().transpose() * tool.linear());
        EXPECT_NEAR(turned.angle(), share * turn, 1e-4);
    }
    EXPECT_LT(off, 1e-5);
}

TEST(Plan, PassesEveryWaypointInTime) {
    const Path path{{0s, kStart},
                    {1s, moved(0.02, 0, 0)},
                    {2s, moved(0.05, 0.03, 0)},
                    {4s, moved(0, 0.06, -0.05)}};
    const auto trajectory = planned(path);
    for (const auto& [time, pose] : path) {
        const auto& [then, joints] = at(trajectory, time);
        EXPECT_NEAR(then.count(), time.count(), 1e-9);
        EXPECT_LT((forward(kArm.geometry, joints).translation() - pose.translation()).norm(), 1e-9);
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
        const double height = forward(kArm.geometry, joints).translation().z();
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
        path.push_back({time, forward(kArm.geometry, joints(time))});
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
    const auto ways = inverse(kArm.geometry, kStart);
    ASSERT_THAT(ways, SizeIs(8));
    for (const Joints& way : ways) {
        const Joints beside = way + Joints::Constant(0.1);
        const auto trajectory = planned({{0s, kStart}, {1s, moved(0, 0, 0.01)}}, beside);
        EXPECT_LT(farthest(trajectory.start(), way), 1e-9);
    }
}

TEST(Plan, TakesARoughGuessOfTheJoints) {
    const auto trajectory = planned({{0s, kStart}, {1s, moved(0, 0, 0.01)}}, Joints::Zero());
    EXPECT_TRUE(forward(kArm.geometry, trajectory.start()).isApprox(kStart, 1e-9));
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
        plan(kArm, Path{{0s, forward(kArm.geometry, before)}, {10s, forward(kArm.geometry, after)}},
             before);
    ASSERT_FALSE(trajectory.has_value());
    EXPECT_EQ(trajectory.error().reason, Reason::other_posture);
    EXPECT_NEAR(trajectory.error().at.count(), 5, 0.5);
}

TEST(Plan, RefusesToGoBeyondTheEndOfAJoint) {
    Arm arm = kArm;
    const Path path{{0s, kStart}, {4s, moved(0, 0.2, 0)}};
    const double end = planned(path).points().back().joints[0];
    ASSERT_LT(end, kHome[0]);
    arm.limits.lowest[0] = (kHome[0] + end) / 2;
    const auto error = refused(path, arm);
    EXPECT_EQ(error.reason, Reason::joint_limit);
    EXPECT_EQ(error.joint, 0);
    EXPECT_NEAR(error.at.count(), 2, 0.3);

    arm = kArm;
    arm.limits.highest[2] = kHome[2] - 0.1;
    EXPECT_EQ(refused(path, arm).reason, Reason::joint_limit);
    EXPECT_EQ(refused(path, arm).joint, 2);
}

/// The largest speed of this joint between two points of the trajectory, rad/s.
double top_speed(const Trajectory& trajectory, Eigen::Index joint) {
    return std::ranges::max(
        trajectory.points() | std::views::adjacent_transform<2>([&](const auto& a, const auto& b) {
            return std::abs(b.joints[joint] - a.joints[joint]) / (b.time - a.time).count();
        }));
}

/// The largest acceleration of this joint, rad/s^2. The arm rests before it starts and after it ends.
double top_acceleration(const Trajectory& trajectory, Eigen::Index joint) {
    const double step = (trajectory.points()[1].time - trajectory.points()[0].time).count();
    std::vector<double> angles{trajectory.start()[joint]};
    for (const auto& point : trajectory.points()) {
        angles.push_back(point.joints[joint]);
    }
    angles.push_back(angles.back());
    return std::ranges::max(angles |
                            std::views::adjacent_transform<3>([&](double a, double b, double c) {
                                return std::abs(c - 2 * b + a) / (step * step);
                            }));
}

TEST(Plan, HoldsTheLimitsOfEveryJoint) {
    // It moves from 2 s to 4 s.
    const Eigen::Isometry3d end =
        moved(0.03, 0.08, 0.06) * Eigen::AngleAxisd(0.4, Vector3d::UnitX());
    const Path path{{0s, kStart}, {2s, kStart}, {4s, end}, {6s, end}};
    const auto trajectory = planned(path);
    for (std::size_t joint = 0; joint < 6; ++joint) {
        const auto j = static_cast<Eigen::Index>(joint);
        Arm arm = kArm;
        arm.limits.speed[j] = 1.01 * top_speed(trajectory, j);
        arm.limits.acceleration[j] = 1.01 * top_acceleration(trajectory, j);
        EXPECT_TRUE(plan(arm, path, kHome).has_value()) << "joint " << joint;

        arm.limits.speed[j] = 0.99 * top_speed(trajectory, j);
        const auto fast = refused(path, arm);
        EXPECT_EQ(fast.reason, Reason::too_fast);
        EXPECT_EQ(fast.joint, joint);
        EXPECT_NEAR(fast.at.count(), 3, 1);

        arm.limits.speed = kArm.limits.speed;
        arm.limits.acceleration[j] = 0.99 * top_acceleration(trajectory, j);
        const auto sudden = refused(path, arm);
        EXPECT_EQ(sudden.reason, Reason::too_sudden);
        EXPECT_EQ(sudden.joint, joint);
        EXPECT_NEAR(sudden.at.count(), 3, 1);
    }
}

TEST(Plan, RefusesToStartOrToStopTooSuddenly) {
    const auto start = refused({{0s, kStart}, {1s, moved(0, 0.1, 0)}, {3s, moved(0, 0.2, 0)}});
    EXPECT_EQ(start.reason, Reason::too_sudden);
    EXPECT_EQ(start.at, 0s);
    const auto stop = refused({{0s, kStart}, {2s, moved(0, 0.1, 0)}, {3s, moved(0, 0.2, 0)}});
    EXPECT_EQ(stop.reason, Reason::too_sudden);
    EXPECT_EQ(stop.at, 3s);
}

TEST(APlanError, IsPutInWords) {
    using enum Reason;
    EXPECT_EQ(describe({too_short}), "there have to be two waypoints at least");
    EXPECT_EQ(describe({out_of_order, 3s}),
              "at 3.00 s the times stop to increase, or they do not begin at 0");
    EXPECT_EQ(describe({out_of_reach, 82.957s}), "at 82.96 s it is out of reach");
    EXPECT_EQ(describe({other_posture, 1s}),
              "at 1.00 s the arm would have to fold over into another posture");
    EXPECT_EQ(describe({joint_limit, 1s, 2}), "at 1.00 s J3 would go beyond its end");
    EXPECT_EQ(describe({too_fast, 1s, 5}), "at 1.00 s J6 would have to turn faster than it can");
    EXPECT_EQ(describe({too_sudden, 8.42s, 1}),
              "at 8.42 s J2 would have to change its speed too suddenly");
}

TEST(Ec66, IsNearlyTheRealArm) {
    const auto [geometry, limits] = ec66();
    EXPECT_NEAR(geometry.d1, kArm.geometry.d1, 1.2e-3);
    EXPECT_NEAR(geometry.a2, kArm.geometry.a2, 1.2e-3);
    EXPECT_NEAR(geometry.a3, kArm.geometry.a3, 1.2e-3);
    EXPECT_NEAR(geometry.d4, kArm.geometry.d4, 1.2e-3);
    EXPECT_NEAR(geometry.d5, kArm.geometry.d5, 1.2e-3);
    EXPECT_NEAR(geometry.d6, kArm.geometry.d6, 1.2e-3);
    EXPECT_TRUE(limits.speed.isApprox(kSpeed));
    EXPECT_TRUE(limits.highest.isApprox(kDegree * Joints{360, 360, 160, 360, 360, 360}));
    EXPECT_TRUE(limits.lowest.isApprox(-limits.highest));
    EXPECT_TRUE(limits.acceleration.isApprox(2 * kSpeed));
}

}  // namespace

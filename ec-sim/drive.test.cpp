#include <ec-sim/drive.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <vector>

using namespace ec;
using namespace ec::sim;
using namespace std::chrono_literals;
using testing::DoubleNear;

namespace {

constexpr Time kBegin{100s};

const Limits kLimits = ec66().limits;
const Joints kFrom = kDegree * Joints{0, -90, 0, -90, 90, 0};
const Joints kTo = kDegree * Joints{30, -80, 45, -90, 91, -60};

double farthest(const Joints& a, const Joints& b) {
    return (a - b).cwiseAbs().maxCoeff();
}

/// The first time at which it no longer moves.
Time end_of(const Drive& drive, Time from = kBegin) {
    while (drive.moving(from)) {
        from += 1ms;
    }
    return from;
}

/// How far it is from the first joint's beginning, as a part of the first joint's way.
double part(const Drive& drive, Time now) {
    return (drive.joints(now)[0] - kFrom[0]) / (kTo[0] - kFrom[0]);
}

TEST(JointMove, GoesFromRestToRestAsQuicklyAsItsShareAllows) {
    for (const double share : {0.01, 0.2, 1.0}) {
        const Drive drive = joint_move(kFrom, kTo, share, kLimits, kBegin);
        const Time end = end_of(drive);

        EXPECT_FALSE(drive.moving(kBegin - 1ms));
        EXPECT_TRUE(drive.moving(kBegin));
        EXPECT_LT(farthest(drive.joints(kBegin - 1h), kFrom), 1e-12);
        EXPECT_LT(farthest(drive.joints(end), kTo), 1e-12);
        EXPECT_LT(farthest(drive.joints(end + 1h), kTo), 1e-12);

        // Of all the joints' speeds and accelerations the largest is what `share` allows.
        const auto step = (end - kBegin) / 1000;
        double speed = 0, acceleration = 0;
        for (Time t = kBegin + step; t < end - step; t += step) {
            const Joints way = drive.joints(t + step) - drive.joints(t - step);
            const Joints bend =
                drive.joints(t + step) - 2 * drive.joints(t) + drive.joints(t - step);
            const double h = Seconds(step).count();
            speed =
                std::max(speed, (way.cwiseAbs() / (2 * h)).cwiseQuotient(kLimits.speed).maxCoeff());
            acceleration = std::max(
                acceleration,
                (bend.cwiseAbs() / (h * h)).cwiseQuotient(kLimits.acceleration).maxCoeff());
        }
        EXPECT_THAT(std::max(speed, acceleration), DoubleNear(share, 0.01 * share));
    }
}

TEST(JointMove, IsOverAtOnceIfTheArmIsThere) {
    const Drive drive = joint_move(kFrom, kFrom, 1, kLimits, kBegin);

    EXPECT_FALSE(drive.moving(kBegin));
    EXPECT_FALSE(drive.moving(kBegin + 1ms));
    EXPECT_EQ(drive.joints(kBegin + 1ms), kFrom);
}

TEST(Along, PassesEveryPointInItsTime) {
    const Joints between = kDegree * Joints{10, -90, 10, -90, 90, 0};
    const std::vector<JointPoint> points{{0s, kFrom}, {0.1s, between}, {0.4s, kTo}};
    for (const double rate : {1.0, 0.5}) {
        const Drive drive = along(points, rate, kBegin);
        const auto after = [&](Seconds time) {
            return drive.joints(kBegin + std::chrono::round<Time::duration>(time / rate));
        };

        for (const auto& [time, joints] : points) {
            EXPECT_LT(farthest(after(time), joints), 1e-9);
        }
        EXPECT_LT(farthest(after(0.05s), (kFrom + between) / 2), 1e-9);
        EXPECT_LT(farthest(after(0.3s), between + (kTo - between) * 2 / 3), 1e-9);
        EXPECT_LT(farthest(after(1h), kTo), 1e-12);
        EXPECT_THAT(Seconds(end_of(drive) - kBegin).count(), DoubleNear(0.4 / rate, 0.0011));
    }
}

/// From kFrom to kTo in 10 s, at a steady speed.
Drive steady() {
    return along({{0s, kFrom}, {10s, kTo}}, 1, kBegin);
}

constexpr Braking kBraking{.lag = 50ms, .ramp = 100ms};

TEST(Drive, BrakesOnItsWay) {
    Drive drive = steady();
    drive.brake(kBegin + 5s, kBraking);
    drive.brake(kBegin + 5050ms, {});  // the second one changes nothing

    EXPECT_DOUBLE_EQ(part(drive, kBegin + 4s), 0.4);
    EXPECT_NEAR(part(drive, kBegin + 5050ms), 0.505, 1e-9) << "as fast as before";
    EXPECT_NEAR(part(drive, kBegin + 5100ms), 0.505 + 0.01 * 3 / 8, 1e-9) << "half way down";
    EXPECT_TRUE(drive.moving(kBegin + 5149ms));
    EXPECT_FALSE(drive.moving(kBegin + 5150ms));
    EXPECT_NEAR(part(drive, kBegin + 5150ms), 0.51, 1e-9);
    EXPECT_NEAR(part(drive, kBegin + 1h), 0.51, 1e-9);
}

TEST(Drive, StandsAtOnceWithoutARamp) {
    Drive drive = steady();
    drive.brake(kBegin + 5s, {});
    EXPECT_TRUE(drive.moving(kBegin + 4999ms));
    EXPECT_FALSE(drive.moving(kBegin + 5s));
    EXPECT_NEAR(part(drive, kBegin + 1h), 0.5, 1e-9);
}

TEST(Drive, NeverBeginsIfItBrakesBefore) {
    Drive drive = steady();
    drive.brake(kBegin - 1ms, kBraking);

    EXPECT_FALSE(drive.moving(kBegin + 1ms));
    EXPECT_EQ(part(drive, kBegin + 1h), 0);
}

TEST(Drive, GoesOnFromWhereItStands) {
    Drive drive = steady();
    drive.brake(kBegin + 5s, kBraking);
    drive.go_on(kBegin + 1min);

    EXPECT_NEAR(part(drive, kBegin + 1min), 0.51, 1e-9);
    EXPECT_NEAR(part(drive, kBegin + 1min + 1s), 0.61, 1e-9);
    EXPECT_TRUE(drive.moving(kBegin + 1min + 4899ms));
    EXPECT_FALSE(drive.moving(kBegin + 1min + 4900ms));
    EXPECT_LT(farthest(drive.joints(kBegin + 1h), kTo), 1e-12);
}

}  // namespace

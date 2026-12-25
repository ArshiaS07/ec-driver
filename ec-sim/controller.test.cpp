#include <ec-sim/controller.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <chrono>
#include <functional>
#include <ostream>
#include <ranges>
#include <string>
#include <vector>

using namespace ec;
using namespace ec::sim;
using namespace std::chrono_literals;

namespace {

const Joints kHome = kDegree * Joints{0, -90, 0, -90, 90, 0};
const Joints kAway = kDegree * Joints{40, -70, 30, -60, 60, -100};

double farthest(const Joints& a, const Joints& b) {
    return (a - b).cwiseAbs().maxCoeff();
}

/// A controller and its time. The servos are on.
struct TheController : testing::Test {
    TheController() {
        EXPECT_TRUE(it.switch_servos(true, now));
        now += 1s;
    }

    State state() const { return it.state(now); }
    Activity activity() const { return state().activity; }
    Joints joints() const { return state().commanded; }

    void upload(const std::vector<JointPoint>& points) {
        EXPECT_TRUE(it.start_upload(points.size(), now));
        for (const JointPoint& point : points) {
            EXPECT_TRUE(it.add_point(point));
        }
    }

    Done move() { return it.move_joints(kAway, 0.1, now); }

    Controller it;
    Time now{100s};
};

const std::vector<JointPoint> kPath{{0s, kHome}, {2s, (kHome + kAway) / 2}, {4s, kAway}};

TEST(ANewController, WaitsWithItsServosOff) {
    const Controller it;
    const State state = it.state(Time{100s});

    EXPECT_EQ(state.activity, Activity::still);
    EXPECT_EQ(state.key, Key::remote);
    EXPECT_FALSE(state.servos_on);
    EXPECT_TRUE(state.synchronised);
    EXPECT_EQ(state.commanded, kHome);
    EXPECT_TRUE(state.flange.isApprox(forward(ec66().geometry, kHome)));
    EXPECT_EQ(state.speed, Joints::Zero());
}

TEST(ANewController, NeedsAMomentToSwitchTheServos) {
    Controller it;
    const Time now{100s};
    EXPECT_FALSE(it.move_joints(kAway, 1, now));

    EXPECT_TRUE(it.switch_servos(true, now));
    EXPECT_FALSE(it.state(now).servos_on);
    EXPECT_FALSE(it.move_joints(kAway, 1, now));
    EXPECT_FALSE(it.state(now + 100ms).servos_on);
    EXPECT_TRUE(it.state(now + 1s).servos_on);

    EXPECT_TRUE(it.switch_servos(false, now + 1s));
    EXPECT_TRUE(it.state(now + 1s).servos_on);
    EXPECT_FALSE(it.state(now + 1s + 10ms).servos_on);

    EXPECT_TRUE(it.switch_servos(true, now + 3s));
    EXPECT_TRUE(it.switch_servos(false, now + 3s));
    EXPECT_FALSE(it.state(now + 3s).servos_on) << "they have not been on in between";
}

TEST(ANewController, HasTheArmThatItIsGiven) {
    Arm longer = ec66();
    longer.geometry.a2 += 0.1;
    const Controller it(longer, kAway);
    const State state = it.state(Time{100s});
    EXPECT_EQ(state.commanded, kAway);
    EXPECT_TRUE(state.flange.isApprox(forward(longer.geometry, kAway)));
}

TEST_F(TheController, MovesTheJoints) {
    EXPECT_TRUE(move());
    now += 500ms;
    EXPECT_EQ(activity(), Activity::moving);
    EXPECT_FALSE(move()) << "it moves already";
    now += 1min;
    EXPECT_EQ(activity(), Activity::still);
    EXPECT_LT(farthest(joints(), kAway), 1e-12);
    EXPECT_TRUE(state().flange.isApprox(forward(ec66().geometry, kAway)));
}

TEST_F(TheController, GoesOnWhenItIsToldWhatIsSoAlready) {
    EXPECT_TRUE(move());
    now += 500ms;
    EXPECT_TRUE(it.switch_servos(true, now));
    EXPECT_TRUE(it.synchronise(now));
    it.turn_key(Key::remote, now);
    EXPECT_TRUE(state().synchronised);
    now += 1s;
    EXPECT_EQ(activity(), Activity::moving);
}

TEST_F(TheController, SwitchesItsServosOffButNotOnWhileSomethingIsWrong) {
    it.collide(now);
    EXPECT_TRUE(it.switch_servos(false, now));
    now += 1s;
    EXPECT_FALSE(state().servos_on);
    EXPECT_FALSE(it.switch_servos(true, now));
    now += 1s;
    EXPECT_FALSE(state().servos_on);
}

TEST_F(TheController, DoesNothingToItsServosInAnAlarm) {
    it.raise_alarm(now);
    EXPECT_FALSE(state().servos_on);
    EXPECT_FALSE(it.switch_servos(false, now)) << "although they are off";
    EXPECT_FALSE(it.switch_servos(true, now));
    EXPECT_TRUE(it.clear_alarm(now));
    EXPECT_TRUE(it.switch_servos(true, now));
}

TEST_F(TheController, HasMotorsThatFollowTheCommand) {
    upload({{0s, kHome}, {10s, kHome - Joints::Constant(1)}});
    ASSERT_TRUE(it.start_trajectory(1, now));
    while (joints() == kHome) {
        now += 1ms;
    }

    now += 21ms;
    EXPECT_EQ(state().speed, Joints::Zero());
    now += 2ms;
    EXPECT_LT(farthest(state().speed, Joints::Constant(0.1)), 1e-9);  // rad/s
}

TEST_F(TheController, FollowsAnUploadedPath) {
    upload(kPath);
    EXPECT_EQ(it.check_upload(now), Upload::good);
    EXPECT_TRUE(it.start_trajectory(1, now));
    now += 2s + 10ms + 3 * 55us;  // so long it takes to begin
    EXPECT_EQ(activity(), Activity::moving);
    EXPECT_LT(farthest(joints(), kPath[1].joints), 1e-9);
    EXPECT_FALSE(it.start_upload(3, now)) << "it is on the last one";
    now += 2s;
    EXPECT_EQ(activity(), Activity::still);
    EXPECT_LT(farthest(joints(), kAway), 1e-12);
    EXPECT_FALSE(it.start_trajectory(1, now)) << "it is not at the beginning";
}

TEST_F(TheController, NeedsLongerToBeginALongPath) {
    upload(std::views::iota(0, 2001) | std::views::transform([](int i) {
               return JointPoint{i * 20ms, kHome - Joints::Constant(1e-4 * i)};
           }) |
           std::ranges::to<std::vector>());
    EXPECT_TRUE(it.start_trajectory(1, now));
    now += 100ms;
    EXPECT_EQ(joints(), kHome);
    now += 40ms;
    EXPECT_NE(joints(), kHome);
}

TEST_F(TheController, StartsAPathOnlyFromItsFirstPointAndIfNothingIsInTheWay) {
    const auto beside = [](double degrees) -> Joints {
        return kHome + Joints{0, 0, 0, 0, 0, -degrees * kDegree};
    };
    upload({{0s, beside(0.0046)}, {2s, kHome}, {4s, kAway}});
    EXPECT_FALSE(it.start_trajectory(1, now));
    upload({{0s, beside(0.0004)}, {2s, kHome}, {4s, kAway}});
    EXPECT_TRUE(it.start_trajectory(1, now));
    it.stop_trajectory(now);
    now += 1s;

    upload(kPath);
    it.collide(now);
    EXPECT_FALSE(it.start_trajectory(1, now));
    it.clear_collision();
    EXPECT_TRUE(it.switch_servos(false, now));
    now += 1s;
    EXPECT_FALSE(it.start_trajectory(1, now));
    EXPECT_FALSE(it.check_upload(now));
    EXPECT_FALSE(it.start_upload(3, now));
}

TEST_F(TheController, FindsMistakesInAnUpload) {
    EXPECT_EQ(it.check_upload(now), Upload::wrong_count) << "there is none";
    EXPECT_FALSE(it.add_point({0s, kHome}));
    EXPECT_FALSE(it.end_upload());

    upload(kPath);
    EXPECT_TRUE(it.add_point({5s, kAway}));
    EXPECT_TRUE(it.end_upload()) << "that does not count them";
    EXPECT_EQ(it.check_upload(now), Upload::wrong_count);

    upload({{0s, kHome}, {2s, kHome}, {2s, kAway}});
    EXPECT_EQ(it.check_upload(now), Upload::wrong_times);
    EXPECT_FALSE(it.start_trajectory(1, now));

    upload({{1s, kHome}, {2s, kHome}, {3s, kAway}});
    EXPECT_EQ(it.check_upload(now), Upload::wrong_times) << "the first one is not at 0";

    upload(kPath);
    EXPECT_EQ(it.check_upload(now), Upload::good) << "the last upload counts";
}

TEST_F(TheController, StopsEachKindOfMotionByItsOwnCall) {
    EXPECT_TRUE(move());
    now += 500ms;
    it.stop_trajectory(now);
    now += 1s;
    EXPECT_EQ(activity(), Activity::moving);
    it.stop(now);
    now += 1s;
    EXPECT_EQ(activity(), Activity::still);
    EXPECT_GT(farthest(joints(), kAway), 0.01);

    const Joints here = joints();
    upload({{0s, here}, {5s, kAway}, {10s, here}});
    ASSERT_TRUE(it.start_trajectory(1, now));
    now += 1s;
    it.stop(now);
    now += 1s;
    EXPECT_EQ(activity(), Activity::moving);
    it.stop_trajectory(now);
    now += 1s;
    EXPECT_EQ(activity(), Activity::still);
}

TEST_F(TheController, NeedsSomeWayToStop) {
    upload({{0s, kHome}, {10s, kAway}});
    ASSERT_TRUE(it.start_trajectory(1, now));
    now += 5s;
    const Joints here = joints();
    it.stop_trajectory(now);
    now += 1s;
    // 35 ms as fast as before, then 200 ms at half of that on average
    EXPECT_LT(farthest(joints(), here + (kAway - kHome) * 0.0135), 1e-9);
}

TEST_F(TheController, NeverBeginsIfTheStopComesFirst) {
    EXPECT_TRUE(move());
    now += 260ms;
    EXPECT_EQ(activity(), Activity::still) << "so long it takes to begin";
    it.stop(now);
    now += 1min;
    EXPECT_EQ(joints(), kHome);
}

TEST_F(TheController, GoesOnForAMomentWithoutItsKey) {
    upload({{0s, kHome}, {10s, kAway}});
    ASSERT_TRUE(it.start_trajectory(1, now));
    now += 5s;
    const Joints here = joints();
    it.turn_key(Key::teach, now);
    now += 99ms;
    EXPECT_TRUE(state().servos_on);
    EXPECT_LT(farthest(joints(), here + (kAway - kHome) * 0.0099), 1e-9) << "as fast as before";
    now += 1ms;
    EXPECT_FALSE(state().servos_on);
    EXPECT_EQ(activity(), Activity::moving);
    now += 40ms;
    EXPECT_EQ(activity(), Activity::still);
}

TEST_F(TheController, PausesAndGoesOn) {
    it.pause(now);
    EXPECT_EQ(activity(), Activity::still) << "there is nothing to pause";
    EXPECT_TRUE(move());
    now += 500ms;
    it.pause(now);
    EXPECT_EQ(activity(), Activity::paused) << "it stands at once";
    EXPECT_FALSE(move());
    const Joints here = joints();
    now += 1min;
    EXPECT_EQ(joints(), here);
    it.go_on(now);
    now += 1ms;
    EXPECT_EQ(activity(), Activity::moving);
    now += 1min;
    EXPECT_EQ(activity(), Activity::still);
    EXPECT_LT(farthest(joints(), kAway), 1e-12);
}

TEST_F(TheController, ForgetsAPauseWithoutItsServos) {
    EXPECT_TRUE(move());
    now += 500ms;
    it.pause(now);
    EXPECT_TRUE(it.switch_servos(false, now));
    now += 1s;
    EXPECT_EQ(activity(), Activity::still);
}

struct Fault {
    std::string name;
    std::function<void(Controller&, Time)> happens;
    Activity activity;
    bool servos_stay_on;

    friend std::ostream& operator<<(std::ostream& out, const Fault& it) { return out << it.name; }
};

class AFault : public TheController, public testing::WithParamInterface<Fault> {};

TEST_P(AFault, EndsTheMotion) {
    EXPECT_TRUE(move());
    now += 500ms;
    GetParam().happens(it, now);
    now += 1s;
    const Joints here = joints();
    EXPECT_EQ(activity(), GetParam().activity);
    EXPECT_EQ(state().servos_on, GetParam().servos_stay_on);
    EXPECT_GT(farthest(here, kAway), 0.01);
    EXPECT_FALSE(move());
    now += 1min;
    EXPECT_EQ(joints(), here);
}

INSTANTIATE_TEST_SUITE_P(
    All, AFault,
    testing::Values(
        Fault{"Key", [](Controller& it, Time when) { it.turn_key(Key::teach, when); },
              Activity::still, false},
        Fault{"Servos",
              [](Controller& it, Time when) { EXPECT_TRUE(it.switch_servos(false, when)); },
              Activity::still, false},
        Fault{"Collision", [](Controller& it, Time when) { it.collide(when); }, Activity::collision,
              true},
        Fault{"Alarm", [](Controller& it, Time when) { it.raise_alarm(when); }, Activity::alarm,
              false},
        Fault{"EmergencyStop", [](Controller& it, Time when) { it.press_emergency_stop(when); },
              Activity::emergency_stop, false}),
    [](const auto& fault) { return fault.param.name; });

TEST_F(TheController, MovesAgainWhenACollisionIsCleared) {
    it.collide(now);
    now += 1s;
    it.clear_collision();
    EXPECT_TRUE(move());
}

TEST_F(TheController, WantsItsOrderAfterAnEmergencyStop) {
    it.press_emergency_stop(now);
    now += 1s;
    EXPECT_FALSE(state().synchronised);
    EXPECT_FALSE(it.clear_alarm(now)) << "the button is still pressed";
    EXPECT_FALSE(it.synchronise(now));

    it.release_emergency_stop();
    EXPECT_EQ(activity(), Activity::alarm);
    EXPECT_FALSE(it.switch_servos(true, now));
    EXPECT_FALSE(it.synchronise(now));
    EXPECT_FALSE(it.brakes_open(now));
    EXPECT_TRUE(it.clear_alarm(now));
    EXPECT_EQ(activity(), Activity::still);
    EXPECT_FALSE(it.switch_servos(true, now)) << "it is not synchronised";
    now += 4s;
    EXPECT_TRUE(it.clear_alarm(now)) << "once more changes nothing";
    EXPECT_FALSE(it.brakes_open(now));
    EXPECT_FALSE(it.synchronise(now)) << "the brakes are still closed";
    now += 200ms;
    EXPECT_TRUE(it.brakes_open(now));
    EXPECT_TRUE(it.synchronise(now));
    EXPECT_FALSE(state().synchronised) << "that takes a moment";
    now += 1s;
    EXPECT_TRUE(state().synchronised);
    EXPECT_TRUE(it.switch_servos(true, now));
    now += 1s;
    EXPECT_TRUE(move());
}

}  // namespace

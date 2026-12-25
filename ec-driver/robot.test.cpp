#include <ec-driver/robot.hpp>

#include <ec-protocol/calls.hpp>
#include <ec-sim/answer.hpp>
#include <ec-sim/server.hpp>
#include <ec-sim/simulator.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <ostream>
#include <ranges>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

using namespace ec;
using namespace ec::sim;
using namespace std::chrono_literals;
using testing::Contains;
using testing::ElementsAre;
using testing::HasSubstr;
using testing::IsEmpty;
using testing::Not;
using testing::StartsWith;
using Clock = std::chrono::steady_clock;

namespace {

/// The flange looks down, in front of the arm.
const Joints kHome = kDegree * Joints{174, -95, 91, -86, 90, -6};
const Joints kNear = kHome + Joints::Constant(3 * kDegree);
const Joints kFar = kDegree * Joints{74, -65, 131, -86, 60, 90};

template <class C>
concept CanBeAsked = requires(Robot robot, C call) { robot.ask(call); };
static_assert(CanBeAsked<Question<double>>);
static_assert(!CanBeAsked<Command>);

double farthest(const Joints& a, const Joints& b) {
    return (a - b).cwiseAbs().maxCoeff();
}

/// Down by so many metres and back up, in so many seconds.
Trajectory there_and_back(double way, Seconds duration) {
    const Arm arm = ec66();
    const int points = static_cast<int>(duration / Seconds(0.02));
    std::vector<Waypoint> path;
    for (int i = 0; i <= points; ++i) {
        const double part = static_cast<double>(i) / points;
        const double down = way * (1 - std::cos(2 * std::numbers::pi * part)) / 2;
        path.push_back(
            {part * duration, Eigen::Translation3d(0, 0, -down) * forward(arm.geometry, kHome)});
    }
    return plan(arm, path, kHome).value();
}

/// A driver and a simulated arm.
struct AnArm : testing::Test {
    void put_home() {
        simulator.with([](Controller& it, Time) { it = Controller(ec66(), kHome); });
    }

    Robot robot(std::chrono::milliseconds settle = 5ms, std::chrono::milliseconds patience = 10s) {
        return Robot::connect("127.0.0.1",
                              {.calls = {.port = simulator.calls(), .answer_within = 300ms},
                               .states = {.port = simulator.states(), .silence = 300ms},
                               .settle = settle,
                               .patience = patience})
            .value();
    }
    PoweredRobot powered() { return robot().power_up({}).value(); }

    State state() {
        return simulator.with([](Controller& it, Time now) { return it.state(now); });
    }
    void let(const std::function<void(Controller&, Time)>& happen) { simulator.with(happen); }

    /// Lets something happen as soon as the arm has turned a joint by a degree.
    std::jthread on_the_way(std::function<void()> happen) {
        return std::jthread([this, happen = std::move(happen)](const std::stop_token& enough) {
            while (!enough.stop_requested() && farthest(state().commanded, kHome) < kDegree) {
                std::this_thread::sleep_for(1ms);
            }
            happen();
        });
    }

    /// The names of the calls that came.
    std::vector<std::string> heard() {
        const std::scoped_lock lock(mutex);
        return calls;
    }

    /// The same without those that only ask.
    std::vector<std::string> changes() {
        return heard() | std::views::filter(std::not_fn(only_asks)) |
               std::ranges::to<std::vector>();
    }

    void listen(std::string_view line, Reply& reply) {
        const auto begin = line.find(R"("method":")") + 10;
        const std::string name(line.substr(begin, line.find('"', begin) - begin));
        const std::scoped_lock lock(mutex);
        calls.push_back(name);
        if (change) {
            change(name, reply);
        }
    }

    std::mutex mutex;
    std::vector<std::string> calls;
    std::function<void(const std::string& call, Reply& reply)> change;  ///< of an answer
    Simulator simulator{[this](std::string_view line, Reply& reply) { listen(line, reply); },
                        {},
                        Controller(ec66(), kHome)};
};

/// The emergency stop, and only the button is put right after it.
void press_and_release(Controller& it, Time now) {
    it.press_emergency_stop(now);
    it.release_emergency_stop();
}

void expect_error(const auto& result, Error::Kind kind, const std::string& words) {
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().kind, kind) << result.error().message;
    EXPECT_THAT(result.error().message, HasSubstr(words));
}

// ---------------------------------------------------------------------------------- without servos

TEST_F(AnArm, CanBeAsked) {
    EXPECT_NEAR(robot().ask(calls::length(0)).value(), 0.096, 1e-12);
    expect_error(robot().ask(calls::length(12)), Error::Kind::refused, "getDH: ");
}

TEST_F(AnArm, KnowsItsLengths) {
    Robot it = robot();
    const Geometry arm = it.geometry().value();
    const Geometry real = ec66().geometry;
    const auto six = [](const Geometry& g) { return Joints{g.d1, g.a2, g.a3, g.d4, g.d5, g.d6}; };
    EXPECT_TRUE(six(arm).isApprox(six(real), 1e-12));

    simulator.hang_up();
    EXPECT_FALSE(it.geometry().has_value());
}

TEST_F(AnArm, HasToBeThere) {
    expect_error(
        Robot::connect("127.0.0.1", {.calls = {.port = simulator.calls()}, .states = {.port = 1}}),
        Error::Kind::connection, "port 1: ");
    expect_error(
        Robot::connect("127.0.0.1", {.calls = {.port = 1}, .states = {.port = simulator.states()}}),
        Error::Kind::connection, "port 1: ");
}

// ------------------------------------------------------------------------------- the servos go on

TEST_F(AnArm, IsPoweredAsLongAsAProgramHoldsIt) {
    std::optional<PoweredRobot> arm = powered();
    EXPECT_TRUE(state().servos_on);
    EXPECT_THAT(heard(), ElementsAre("set_servo_status"));
    const PoweredRobot copy = *arm;
    arm.reset();
    EXPECT_TRUE(state().servos_on);
}

TEST_F(AnArm, IsWithoutPowerAfterwards) {
    powered();
    EXPECT_FALSE(state().servos_on);
}

TEST_F(AnArm, IsPoweredByTheProgramThatFindsItSo) {
    let([](Controller& it, Time now) { EXPECT_TRUE(it.switch_servos(true, now)); });
    std::this_thread::sleep_for(150ms);
    powered();
    EXPECT_FALSE(state().servos_on) << "they go off with the program, as always";
    EXPECT_THAT(heard(), ElementsAre("set_servo_status"));
}

TEST_F(AnArm, IsPutInOrderFirst) {
    let(press_and_release);
    const PoweredRobot arm = powered();
    EXPECT_TRUE(state().servos_on);
    EXPECT_THAT(changes(), ElementsAre("clearAlarm", "syncMotorStatus", "set_servo_status"));
    EXPECT_THAT(heard(), Contains("get_servo_brake_off_status").Times(testing::Ge(30)));
}

TEST_F(AnArm, GetsAStopRequestWhileItsBrakesAreClosed) {
    let(press_and_release);
    std::stop_source stop;
    std::jthread asking;
    change = [&](const std::string& call, const Reply&) {
        if (call == "get_servo_brake_off_status") {
            asking = std::jthread([&] { stop.request_stop(); });
        }
    };
    const auto begin = Clock::now();
    expect_error(robot().power_up(stop.get_token()), Error::Kind::stopped, "asked to stop");
    EXPECT_LT(Clock::now() - begin, 1s);
    EXPECT_THAT(changes(), ElementsAre("clearAlarm"));
}

TEST_F(AnArm, MayHaveBrakesThatDoNotOpen) {
    let(press_and_release);
    change = [&](const std::string& call, Reply& reply) {
        if (call == "get_servo_brake_off_status") {
            reply.line.replace(reply.line.find('['), 13, "[1,1,1,1,1,0]");
        }
    };
    expect_error(robot(5ms, 300ms).power_up({}), Error::Kind::timeout,
                 "the servos are not synchronised, and its remedy: the brakes are not open after ");
    EXPECT_THAT(changes(), ElementsAre("clearAlarm"));
    EXPECT_THAT(heard(), Contains("get_servo_brake_off_status").Times(testing::Ge(2)));
}

TEST_F(AnArm, MayNotSayWhetherItsBrakesAreOpen) {
    let(press_and_release);
    change = [&](const std::string& call, Reply& reply) {
        if (call == "get_servo_brake_off_status") {
            reply.line.clear();
        }
    };
    expect_error(robot().power_up({}), Error::Kind::timeout,
                 "the servos are not synchronised, and its remedy: "
                 "get_servo_brake_off_status: no answer");
    EXPECT_THAT(changes(), ElementsAre("clearAlarm"));
}

TEST_F(AnArm, IsFreedFromACollision) {
    let([](Controller& it, Time now) { it.collide(now); });
    const PoweredRobot arm = powered();
    EXPECT_THAT(heard(), ElementsAre("resetCollisionState", "set_servo_status"));
}

TEST_F(AnArm, NeedsAPersonForSomeThings) {
    let([](Controller& it, Time now) {
        it.press_emergency_stop(now);
        it.turn_key(Key::teach, now);
    });
    expect_error(robot().power_up({}), Error::Kind::not_ready,
                 "the emergency stop is pressed, the key is not at remote, "
                 "the servos are not synchronised, the servos are off");
    EXPECT_THAT(heard(), IsEmpty());
}

TEST_F(AnArm, MayHaveAnAlarmThatComesBack) {
    let([](Controller& it, Time now) { it.raise_alarm(now); });
    change = [&](const std::string& call, const Reply&) {
        if (call == "set_servo_status") {
            let([](Controller& it, Time now) { it.raise_alarm(now); });
        }
    };
    expect_error(robot().power_up({}), Error::Kind::not_ready, "the controller has an alarm again");
    EXPECT_THAT(heard(), ElementsAre("clearAlarm", "set_servo_status", "set_servo_status"));
    EXPECT_FALSE(state().servos_on);
}

TEST_F(AnArm, MayRefuseARemedy) {
    let([](Controller& it, Time now) { it.raise_alarm(now); });
    change = [](const std::string&, Reply& reply) {
        reply.line = R"({"jsonrpc":"2.0","result":"false","id":1})"
                     "\n";
    };
    expect_error(robot().power_up({}), Error::Kind::refused,
                 "the controller has an alarm, and its remedy: ");
}

TEST_F(AnArm, IsNotPoweredAfterAStopRequest) {
    std::stop_source stop;
    stop.request_stop();
    expect_error(robot().power_up(stop.get_token()), Error::Kind::stopped, "asked to stop");
    EXPECT_THAT(heard(), IsEmpty());
}

TEST_F(AnArm, GetsAStopRequestWhileItsServosGoOn) {
    std::stop_source stop;
    change = [&](const std::string&, const Reply&) {  // they never do
        let([](Controller& it, Time now) { EXPECT_TRUE(it.switch_servos(false, now)); });
        stop.request_stop();
    };
    const auto begin = Clock::now();
    expect_error(robot().power_up(stop.get_token()), Error::Kind::stopped, "asked to stop");
    EXPECT_LT(Clock::now() - begin, 1s);
    EXPECT_FALSE(state().servos_on);
    EXPECT_THAT(heard(), ElementsAre("set_servo_status", "set_servo_status"));
}

TEST_F(AnArm, GetsAStopRequestInTheRestAfterItsServos) {
    std::stop_source stop;
    const std::jthread asking([&] {
        while (!state().servos_on) {
            std::this_thread::sleep_for(1ms);
        }
        std::this_thread::sleep_for(20ms);
        stop.request_stop();
    });
    const auto begin = Clock::now();
    expect_error(robot(10s).power_up(stop.get_token()), Error::Kind::stopped, "asked to stop");
    EXPECT_LT(Clock::now() - begin, 1s);
    EXPECT_FALSE(state().servos_on);
}

// ------------------------------------------------------------------------------------- it moves

TEST_F(AnArm, MovesToAPlace) {
    PoweredRobot arm = powered();
    EXPECT_TRUE(arm.move(JointMove{kNear, 1}, {}).has_value());
    EXPECT_LT(farthest(state().commanded, kNear), 1e-9);
    EXPECT_TRUE(arm.move(JointMove{kHome, 1}, {}).has_value());
    EXPECT_LT(farthest(state().commanded, kHome), 1e-9);
    EXPECT_THAT(heard(), ElementsAre("set_servo_status", "moveByJoint", "moveByJoint"))
        << "no stop for a motion that has come to its end";
}

TEST_F(AnArm, DoesNotMoveToWhereItIs) {
    PoweredRobot arm = powered();
    const Joints here = kHome + Joints::Constant(0.0004 * kDegree);
    EXPECT_TRUE(arm.move(JointMove{here, 1}, {}).has_value());
    EXPECT_THAT(heard(), ElementsAre("set_servo_status"));
}

TEST_F(AnArm, MovesAsNearToAPathAsTheControllerWantsIt) {
    // The joints change by so much when the servos go on.
    let([](Controller& it, Time) {
        it = Controller(ec66(), kHome + Joints{0, 0, 0, 0, 0, 0.0046 * kDegree});
    });
    PoweredRobot arm = powered();
    const Trajectory path = there_and_back(0.01, 400ms);
    expect_error(arm.start(path, {}), Error::Kind::not_ready, "not at the start of the path");
    EXPECT_TRUE(arm.move(JointMove{path.start(), 0.1}, {}).has_value());
    EXPECT_TRUE(arm.move(path, {}).has_value());
}

TEST_F(AnArm, MayArriveBeforeAnybodySeesItMove) {
    simulator.with([](Controller& it, Time) {
        Arm quick = ec66();
        quick.limits.speed *= 1e6;
        quick.limits.acceleration *= 1e6;
        it = Controller(quick, kHome);
    });
    PoweredRobot arm = powered();
    EXPECT_TRUE(arm.move(JointMove{kNear, 1}, {}).has_value());
}

TEST_F(AnArm, FollowsAPathThatEndsWhereItBegins) {
    PoweredRobot arm = powered();
    const Trajectory path = there_and_back(0.01, 400ms);
    const auto begin = Clock::now();
    auto run = arm.start(path, {});
    ASSERT_TRUE(run.has_value());
    EXPECT_EQ(state().activity, Activity::moving);
    EXPECT_TRUE(run->wait({}).has_value());
    EXPECT_GE(Clock::now() - begin, 400ms) << "it may not take the beginning for the end";
    EXPECT_EQ(state().activity, Activity::still);
    EXPECT_EQ(std::ranges::count(heard(), "push_pos"), std::ssize(path.points()));
    EXPECT_THAT(heard(), Not(Contains("stop_trajectory")));
    EXPECT_TRUE(run->wait({}).has_value()) << "it is still at the end";
}

TEST_F(AnArm, HasToBeAtTheStartOfAPath) {
    PoweredRobot arm = powered();
    ASSERT_TRUE(arm.move(JointMove{kNear, 1}, {}).has_value());
    expect_error(arm.move(there_and_back(0.01, 400ms), {}), Error::Kind::not_ready,
                 "the arm is not at the start of the path");
    EXPECT_THAT(heard(), ElementsAre("set_servo_status", "moveByJoint"));
}

TEST_F(AnArm, DoesOneMotionAtATime) {
    PoweredRobot arm = powered();
    const auto run = arm.start(JointMove{kFar, 0.1}, {});
    expect_error(arm.start(JointMove{kNear, 0.1}, {}), Error::Kind::not_ready,
                 "the arm is on another motion");
}

TEST_F(AnArm, MayPauseOnItsWay) {
    PoweredRobot arm = powered();
    const auto pause = on_the_way([&] {
        let([](Controller& it, Time now) { it.pause(now); });
        std::this_thread::sleep_for(200ms);
        EXPECT_EQ(state().activity, Activity::paused);
        let([](Controller& it, Time now) { it.go_on(now); });
    });
    EXPECT_TRUE(arm.move(JointMove{kNear, 0.2}, {}).has_value());
    EXPECT_LT(farthest(state().commanded, kNear), 1e-9);
}

TEST_F(AnArm, MayRefuseAPath) {
    PoweredRobot arm = powered();
    change = [](const std::string& call, Reply& reply) {
        if (call == "check_trajectory") {
            reply.line.replace(reply.line.find(R"("0")"), 3, R"("-3")");
        }
    };
    expect_error(arm.move(there_and_back(0.01, 400ms), {}), Error::Kind::refused,
                 "check_trajectory");
    EXPECT_THAT(heard(), Not(Contains("start_trajectory")));
}

// ------------------------------------------------------------------------------------ it is stopped

TEST_F(AnArm, StopsOnRequest) {
    for (const Motion& motion : {Motion(JointMove{kFar, 0.2}), Motion(there_and_back(0.2, 3s))}) {
        std::stop_source stop;
        {
            PoweredRobot arm = powered();
            auto run = arm.start(motion, stop.get_token());
            ASSERT_TRUE(run.has_value());
            std::this_thread::sleep_for(100ms);
            stop.request_stop();
            expect_error(run->wait(stop.get_token()), Error::Kind::stopped, "asked to stop");
            EXPECT_EQ(state().activity, Activity::still);
            EXPECT_TRUE(state().servos_on) << "it stands by its servos";
            EXPECT_THAT(heard(), Contains(std::string(ec::stop(motion).request.method)));
        }
        EXPECT_FALSE(state().servos_on);
        EXPECT_EQ(std::ranges::count(heard(), ec::stop(motion).request.method), 1);
        put_home();
        std::this_thread::sleep_for(50ms);
    }
}

TEST_F(AnArm, StopsWhenNobodyHoldsItsMotion) {
    PoweredRobot arm = powered();
    {
        const auto run = arm.start(JointMove{kFar, 0.1}, {});
        ASSERT_TRUE(run.has_value());
        EXPECT_EQ(state().activity, Activity::moving);
    }
    EXPECT_EQ(state().activity, Activity::still);
    EXPECT_GT(farthest(state().commanded, kFar), kDegree);
}

TEST_F(AnArm, StopsBeforeItsServosGoOff) {
    std::optional<PoweredRobot> arm = powered();
    std::optional<ec::Run> run = arm->start(JointMove{kFar, 0.1}, {}).value();
    arm.reset();
    EXPECT_EQ(state().activity, Activity::moving) << "its motion is still held";
    run.reset();
    EXPECT_FALSE(state().servos_on);
    EXPECT_THAT(heard(),
                ElementsAre("set_servo_status", "moveByJoint", "stop", "set_servo_status"));
}

TEST_F(AnArm, DoesNotStartAfterAStopRequest) {
    std::stop_source stop;
    change = [&](const std::string& call, const Reply&) {
        if (call == "check_trajectory") {
            stop.request_stop();
        }
    };
    PoweredRobot arm = powered();
    expect_error(arm.move(there_and_back(0.01, 400ms), stop.get_token()), Error::Kind::stopped,
                 "asked to stop");
    EXPECT_THAT(heard(), Not(Contains("start_trajectory")));
}

TEST_F(AnArm, IsNotUploadedToAfterAStopRequest) {
    std::stop_source stop;
    change = [&](const std::string& call, const Reply&) {
        if (call == "push_pos") {
            stop.request_stop();
        }
    };
    PoweredRobot arm = powered();
    expect_error(arm.move(there_and_back(0.01, 400ms), stop.get_token()), Error::Kind::stopped,
                 "asked to stop");
    EXPECT_THAT(heard(), ElementsAre("set_servo_status", "start_push_pos", "push_pos"));
}

TEST_F(AnArm, HearsAStopWhileItsStartHasNoAnswer) {
    std::stop_source stop;
    std::atomic<bool> told_before = false;
    std::optional<Clock::time_point> answer;
    change = [&](const std::string& call, Reply& reply) {
        if (call == "start_trajectory") {
            reply.after = 280ms;
            answer = Clock::now() + reply.after;
        } else if (call == "stop_trajectory" && !told_before) {
            told_before = Clock::now() < answer;
        }
    };
    PoweredRobot arm = powered();
    const auto asking = std::jthread([&] {
        while (state().activity != Activity::moving) {
            std::this_thread::sleep_for(1ms);
        }
        stop.request_stop();
    });
    expect_error(arm.move(there_and_back(0.2, 3s), stop.get_token()), Error::Kind::stopped,
                 "asked to stop");
    EXPECT_TRUE(told_before);
    EXPECT_EQ(state().activity, Activity::still);
}

TEST_F(AnArm, IsStoppedAgainIfItBeginsAfterAll) {
    // A stop comes before the arm has begun to move, and the controller forgets it.
    std::stop_source stop;
    std::jthread asking;  // it waits for the answer to the stop, so it cannot be the simulator's
    int stops = 0;
    change = [&](const std::string& call, const Reply&) {
        if (call == "moveByJoint") {
            asking = std::jthread([&] { stop.request_stop(); });
        }
        if (call == "stop" && ++stops <= 2) {
            let([](Controller& it, Time now) {
                EXPECT_TRUE(it.move_joints(kFar, 0.1, now + 50ms));
            });
        }
    };
    PoweredRobot arm = powered();
    expect_error(arm.move(JointMove{kFar, 0.1}, stop.get_token()), Error::Kind::stopped,
                 "asked to stop");
    EXPECT_EQ(stops, 3);
    EXPECT_EQ(state().activity, Activity::still);
}

TEST_F(AnArm, MayNotBeginToMove) {
    // It says yes, and does nothing.
    change = [&](const std::string& call, const Reply&) {
        if (call == "moveByJoint") {
            let([](Controller& it, Time now) { it.stop(now); });
        }
    };
    PoweredRobot arm = powered();
    expect_error(arm.move(JointMove{kFar, 0.1}, {}), Error::Kind::timeout,
                 "did not come within 5000ms");
    EXPECT_THAT(heard(), Contains("stop"));
}

TEST_F(AnArm, MayNotAnswerAStartAndIsStopped) {
    change = [&](const std::string& call, Reply& reply) {
        if (call == "moveByJoint") {
            reply.line.clear();
        }
    };
    PoweredRobot arm = powered();
    expect_error(arm.move(JointMove{kFar, 0.1}, {}), Error::Kind::timeout,
                 "moveByJoint: no answer");
    EXPECT_EQ(state().activity, Activity::still);
    EXPECT_THAT(heard(), Contains("stop"));
}

TEST_F(AnArm, GetsAStopRequestBeforeItBeginsToMove) {
    std::stop_source stop;
    std::jthread asking;
    change = [&](const std::string& call, const Reply&) {
        if (call == "moveByJoint") {  // it says yes, and does nothing
            let([](Controller& it, Time now) { it.stop(now); });
            asking = std::jthread([&] {
                std::this_thread::sleep_for(50ms);
                stop.request_stop();
            });
        }
    };
    PoweredRobot arm = powered();
    const auto begin = Clock::now();
    expect_error(arm.move(JointMove{kFar, 0.1}, stop.get_token()), Error::Kind::stopped,
                 "asked to stop");
    EXPECT_LT(Clock::now() - begin, 2s);
}

TEST_F(AnArm, MayBeLostWhenItStarts) {
    change = [&](const std::string& call, const Reply&) {
        if (call == "moveByJoint") {
            simulator.hang_up();
        }
    };
    PoweredRobot arm = powered();
    expect_error(arm.start(JointMove{kFar, 0.1}, {}), Error::Kind::connection,
                 "; and the arm may still move: ");
}

// --------------------------------------------------------------------------- something happens to it

struct Mishap {
    std::string name;
    std::function<void(Simulator&)> happens;
    Error::Kind kind;
    std::string words;

    friend std::ostream& operator<<(std::ostream& out, const Mishap& it) { return out << it.name; }
};

class AMishap : public AnArm, public testing::WithParamInterface<Mishap> {};

std::function<void(Simulator&)> with(void (*what)(Controller&, Time)) {
    return [what](Simulator& simulator) { simulator.with(what); };
}

TEST_P(AMishap, EndsTheMotionWithTheServosOff) {
    {
        PoweredRobot arm = powered();
        const auto mishap = on_the_way([&] { GetParam().happens(simulator); });
        expect_error(arm.move(there_and_back(0.2, 3s), {}), GetParam().kind, GetParam().words);
        EXPECT_NE(state().activity, Activity::moving);
    }
    EXPECT_FALSE(state().servos_on);
}

INSTANTIATE_TEST_SUITE_P(
    All, AMishap,
    testing::Values(
        Mishap{"EmergencyStop",
               with([](Controller& it, Time now) { it.press_emergency_stop(now); }),
               Error::Kind::fault, "the emergency stop is pressed"},
        Mishap{"Collision", with([](Controller& it, Time now) { it.collide(now); }),
               Error::Kind::fault, "the arm has touched something"},
        Mishap{"Alarm", with([](Controller& it, Time now) { it.raise_alarm(now); }),
               Error::Kind::fault, "the controller has an alarm"},
        Mishap{"Key", with([](Controller& it, Time now) { it.turn_key(Key::teach, now); }),
               Error::Kind::stopped, "not by this program: the key is not at remote"},
        Mishap{"AnotherStop", with([](Controller& it, Time now) { it.stop_trajectory(now); }),
               Error::Kind::stopped, "stopped before the end, and not by this program"},
        Mishap{"ServosOff",
               with([](Controller& it, Time now) { EXPECT_TRUE(it.switch_servos(false, now)); }),
               Error::Kind::stopped, "the servos are off"}),
    [](const auto& mishap) { return mishap.param.name; });

TEST_F(AnArm, IsToldToStopWhenItCanNoLongerBeSeen) {
    // Only the states go: the simulated controller hangs up both, so a second one takes the calls.
    std::vector<std::string> told;
    std::mutex telling;
    const Server silent(
        [&](std::string_view line) {
            const std::scoped_lock lock(telling);
            told.emplace_back(line);
            return Reply{
                simulator.with([&](Controller& it, Time now) { return answer(it, line, now); })};
        },
        [] { return std::vector<std::byte>(); });
    Robot robot = Robot::connect("127.0.0.1", {.calls = {.port = silent.calls()},
                                               .states = {.port = simulator.states()},
                                               .settle = 5ms})
                      .value();
    PoweredRobot arm = robot.power_up({}).value();
    const auto cut = on_the_way([&] { simulator.hang_up(); });

    const auto moved = arm.move(JointMove{kFar, 0.1}, {});

    ASSERT_FALSE(moved);
    EXPECT_EQ(moved.error().kind, Error::Kind::connection);
    EXPECT_EQ(moved.error().message,
              "the controller closed the connection; and the arm may still move");
    EXPECT_THAT(told, Contains(HasSubstr(R"("stop")")).Times(1)) << "again would not help";
    std::this_thread::sleep_for(300ms);
    EXPECT_EQ(state().activity, Activity::still);
}

TEST_F(AnArm, IsLostWithBothConnections) {
    PoweredRobot arm = powered();
    const auto cut = on_the_way([&] { simulator.hang_up(); });
    expect_error(arm.move(JointMove{kFar, 0.1}, {}), Error::Kind::connection,
                 "; and the arm may still move");
}

}  // namespace

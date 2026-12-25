#include "running.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <functional>
#include <ostream>
#include <string>
#include <thread>

using namespace ec;
using namespace ec::apps;
using namespace std::chrono_literals;
using testing::AllOf;
using testing::ElementsAre;
using testing::HasSubstr;
using testing::IsEmpty;
using testing::Not;

namespace {

struct EcMove : ArmTest {
    Running move(Texts arguments, Console console = Console::script) {
        arguments.insert(arguments.begin(), address);
        return Running("ec-move", std::move(arguments), folder, console);
    }

    /// Whether the arm has turned J1 by a degree, some time.
    bool is_on_its_way() {
        for (int i = 0; i < 10'000 && state().commanded[0] > kHome[0] - kDegree; ++i) {
            std::this_thread::sleep_for(1ms);
        }
        return state().activity == Activity::moving;
    }

    void expect_at(const Joints& place) {
        EXPECT_LT((state().commanded - place).cwiseAbs().maxCoeff(), 1e-4 * kDegree)
            << state().commanded.transpose() / kDegree;
        EXPECT_EQ(state().activity, Activity::still);
        EXPECT_FALSE(state().servos_on);
    }
};

TEST_F(EcMove, TurnsOneJoint) {
    Running program = move({"--joint", "6", "--by", "-2.5", "--yes"});
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    Joints there = kHome;
    there[5] -= 2.5 * kDegree;
    expect_at(there);
    EXPECT_THAT(program.output(), AllOf(HasSubstr("J6    -6.00° to   -8.50°"),
                                        HasSubstr("at 10 % of"), HasSubstr("servos on\n"),
                                        HasSubstr("arrived after"), HasSubstr("servos off\n")));
    EXPECT_THAT(program.output(), Not(HasSubstr("on the pendant")));
    EXPECT_THAT(changes(), ElementsAre("set_servo_status", "moveByJoint", "set_servo_status"));
}

TEST_F(EcMove, SaysThatThePendantSlowsTheArmDown) {
    simulator.with([](sim::Controller& it, sim::Time) { it.set_speed(0.4); });
    Running program = move({"--joint", "6", "--by", "1", "--yes"});
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_THAT(program.output(),
                HasSubstr("on the pendant is at 40 %, so the arm takes 2.5 times"));
}

TEST_F(EcMove, TurnsAllJoints) {
    Running program =
        move({"--to", "172", "-94", "92", "-85", "91.5", "-7", "--speed", "50", "--yes"});
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    expect_at(kDegree * Joints{172, -94, 92, -85, 91.5, -7});
}

TEST_F(EcMove, DoesNotTurnAJointBeyondItsEnd) {
    Running program = move({"--joint", "3", "--by", "70", "--yes"});
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr("J3 cannot turn to 161.0°"));
    EXPECT_THAT(changes(), IsEmpty());
}

TEST_F(EcMove, AsksThePerson) {
    Running agreed = move({"--joint", "6", "--by", "1"}, Console::person);
    ASSERT_TRUE(agreed.says("emergency stop? [y/N] "));
    EXPECT_THAT(changes(), IsEmpty());
    agreed.type("y\n");
    EXPECT_EQ(agreed.exit_code(), 0) << agreed.output();
    EXPECT_THAT(changes(), Not(IsEmpty()));
}

struct Refused {
    std::string name, keys;
    friend std::ostream& operator<<(std::ostream& out, const Refused& it) { return out << it.name; }
};
struct EcMoveRefused : EcMove, testing::WithParamInterface<Refused> {};

TEST_P(EcMoveRefused, SendsNothing) {
    Running program = move({"--joint", "6", "--by", "1"}, Console::person);
    ASSERT_TRUE(program.says("[y/N] "));
    program.type(GetParam().keys);
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.output(), HasSubstr("nothing was sent"));
    EXPECT_THAT(changes(), IsEmpty());
}

INSTANTIATE_TEST_SUITE_P(, EcMoveRefused,
                         testing::Values(Refused{"No", "n\n"}, Refused{"OnlyEnter", "\n"},
                                         Refused{"Yesterday", "yesterday\n"},
                                         Refused{"NoInput", "\x04"}),
                         [](const auto& test) { return test.param.name; });

TEST_F(EcMove, SendsNothingWithoutAPerson) {
    Running program = move({"--joint", "6", "--by", "1"});
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.output(), HasSubstr("With --yes it goes on"));
    EXPECT_THAT(changes(), IsEmpty());
}

TEST_F(EcMove, SendsNothingWhenItTakesAPersonFirst) {
    simulator.with([](sim::Controller& it, sim::Time now) { it.turn_key(Key::teach, now); });
    Running program = move({"--joint", "6", "--by", "1", "--yes"});
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr("the key is not at remote, so nothing was sent"));
    EXPECT_THAT(changes(), IsEmpty());
}

TEST_F(EcMove, SaysWhatItPutsRightFirst) {
    simulator.with([](sim::Controller& it, sim::Time now) { it.raise_alarm(now); });
    Running program = move({"--joint", "6", "--by", "1"}, Console::person);
    ASSERT_TRUE(program.says("[y/N] "));
    EXPECT_THAT(program.output(), HasSubstr("the controller has an alarm, so that is put right"));
    EXPECT_THAT(program.output(), Not(HasSubstr("the servos are off")));
    program.type("y\n");
    EXPECT_EQ(program.exit_code(), 0) << program.output();
}

TEST_F(EcMove, SaysThatTheArmPausesAndGoesOn) {
    Running program = move({"--joint", "1", "--by", "-5", "--yes"});
    ASSERT_TRUE(is_on_its_way());
    simulator.with([](sim::Controller& it, sim::Time now) { it.pause(now); });
    EXPECT_TRUE(program.says("The arm pauses."));
    EXPECT_THAT(program.errors(), Not(HasSubstr("The arm goes on.")));
    simulator.with([](sim::Controller& it, sim::Time now) { it.go_on(now); });
    EXPECT_TRUE(program.says("The arm goes on."));
    EXPECT_EQ(program.exit_code(), 0) << program.errors();
}

struct Interruption {
    std::string name;
    std::function<void(Running&)> happens;
    friend std::ostream& operator<<(std::ostream& out, const Interruption& it) {
        return out << it.name;
    }
};
struct EcMoveInterrupted : EcMove, testing::WithParamInterface<Interruption> {};

TEST_P(EcMoveInterrupted, StopsTheArm) {
    Running program = move({"--joint", "1", "--by", "-90", "--yes"}, Console::person);
    ASSERT_TRUE(is_on_its_way());
    GetParam().happens(program);
    EXPECT_EQ(program.exit_code(), 1);
    const Joints there = state().commanded;
    EXPECT_GT(there[0], kHome[0] - 45 * kDegree);
    expect_at(there);
}

INSTANTIATE_TEST_SUITE_P(
    , EcMoveInterrupted,
    testing::Values(Interruption{"CtrlC", [](Running& it) { it.type("\x03"); }},
                    Interruption{"CtrlCAgainAndAgain",
                                 [](Running& it) { it.type("\x03\x03\x03"); }},
                    Interruption{"CtrlBackslash", [](Running& it) { it.type("\x1c"); }},
                    Interruption{"CtrlZ", [](Running& it) { it.type("\x1a"); }},
                    Interruption{"ClosedWindow", [](Running& it) { it.close_terminal(); }},
                    Interruption{"SigTerm", [](Running& it) { it.send_signal(SIGTERM); }}),
    [](const auto& test) { return test.param.name; });

TEST_F(EcMove, SaysWhenNobodyCanSeeTheServosAnyMore) {
    Running program = move({"--joint", "1", "--by", "-20", "--yes"});
    ASSERT_TRUE(is_on_its_way());
    simulator.hang_up();
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.output(), HasSubstr("nobody can see whether the servos are off"));
}

TEST_F(EcMove, WarnsAtOnceWhenTheArmIsOutOfSight) {
    Running program = move({"--joint", "1", "--by", "-20", "--yes"});
    ASSERT_TRUE(is_on_its_way());
    std::atomic<bool> hangs = true;
    const std::jthread controller([&] {
        simulator.with([](sim::Controller&, sim::Time) { std::this_thread::sleep_for(4s); });
        hangs = false;
    });
    EXPECT_TRUE(program.says("If it moves, press the emergency stop"));
    EXPECT_TRUE(hangs);
    EXPECT_EQ(program.exit_code(), 1);
}

}  // namespace

#include <ec-sim/answer.hpp>

#include <ec-protocol/call.hpp>
#include <ec-protocol/calls.hpp>
#include <ec-protocol/motion.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

using namespace ec;
using namespace ec::sim;
using namespace std::chrono_literals;
using testing::EndsWith;
using testing::HasSubstr;
using testing::StartsWith;

namespace {

const Joints kHome = kDegree * Joints{0, -90, 0, -90, 90, 0};
const Joints kNear = kDegree * Joints{5, -90, 2, -90, 90, -5};

/// A controller with its servos on.
struct Asked : testing::Test {
    Asked() {
        EXPECT_TRUE(it.switch_servos(true, now));
        now += 1s;
    }

    std::string line(std::string_view asked) { return answer(it, asked, now); }

    /// The result of a call of ours.
    Result<std::string> to(const Request& request) {
        return to_answer(line(to_line(request, 7))).value().result;
    }
    bool does(const Command& command) {
        return to(command.request)
            .and_then([&](const std::string& result) { return confirm(command, result); })
            .has_value();
    }

    Controller it;
    Time now{100s};
};

// The lines as the manual shows them (2 and 2.1)
TEST_F(Asked, AnswersALineWithALine) {
    EXPECT_EQ(line(R"({"jsonrpc":"2.0","method":"getServoStatus","id":3})"
                   "\n"),
              R"({"jsonrpc":"2.0","result":"true","id":3})"
              "\n");
    EXPECT_EQ(line(R"({"method":"getRobotState","params":[],"jsonrpc":"2.0","id":1})"
                   "\n"),
              R"({"jsonrpc":"2.0","result":"0","id":1})"
              "\n");
    EXPECT_EQ(line(R"({"jsonrpc":"2.0","method":"set_servo_status","params":{"status":0},"id":4})"),
              R"({"jsonrpc":"2.0","result":"true","id":4})"
              "\n");
    now += 1s;
    EXPECT_FALSE(it.state(now).servos_on);
}

TEST_F(Asked, SaysWhatItCannotDo) {
    EXPECT_THAT(line(R"({"jsonrpc":"2.0","method":"make_coffee","id":1})"),
                StartsWith(R"({"jsonrpc":"2.0","error":{"code":-32601,)"));
    EXPECT_THAT(line(R"({"jsonrpc":"2.0","method":"getDH","id":1})"),
                StartsWith(R"({"jsonrpc":"2.0","error":{"code":-32693,)"));
    EXPECT_THAT(line("make coffee\n"), StartsWith(R"({"jsonrpc":"2.0","error":{"code":-32700,)"));
    EXPECT_THAT(line("make coffee\n"), HasSubstr(R"("id":null)"));
    for (const auto* asked : {"make coffee\n", R"({"method":"make_coffee"})"}) {
        EXPECT_THAT(line(asked), EndsWith("}\n"));
    }
}

// What the real one was heard to say
TEST_F(Asked, RefusesInItsOwnWords) {
    const auto refuses = [&](const Command& command, const std::string& why) {
        const auto result = to(command.request);
        ASSERT_FALSE(result.has_value()) << why;
        EXPECT_EQ(result.error().message, why + " (-32693)");
    };
    refuses(calls::add_point({0s, kHome}), "Current status not allowed push_pos");
    refuses(calls::end_upload(), "execute start_push_pos first and give correct data");
    EXPECT_TRUE(does(calls::start_upload(3, kNear)));
    for (const Seconds time : {0s, 1s, 2s}) {
        EXPECT_TRUE(does(calls::add_point({time, kNear})));
    }
    refuses(calls::start_trajectory(3),
            "current position does not coincide with the track start point");

    EXPECT_TRUE(does(calls::switch_servos(false)));
    now += 1s;
    refuses(calls::start_upload(3, kHome), "Current status not allowed start_push_pos");
    refuses(calls::check_upload(), "Current status not allowed check trajectory");

    it.press_emergency_stop(now);
    refuses(calls::switch_servos(false),
            "Failed to set servo state value, robot is not in stop state.");
    it.release_emergency_stop();
    EXPECT_TRUE(does(calls::clear_alarm()));
    refuses(calls::switch_servos(true),
            "Failed to set servo state value, robot is not sync, please sync first.");
    refuses(calls::synchronise(), "Failed to sync motor status, the brake of robot is not opened.");

    it.turn_key(Key::teach, now);
    refuses(calls::clear_alarm(), "Can't operate, robot must be in remote mode.");
}

TEST_F(Asked, WantsItsParametersAsInTheManual) {
    const auto refuses = [&](const Request& request) {
        const auto result = to(request);
        return !result && result.error().message.contains("-32693");
    };
    EXPECT_TRUE(refuses({"set_servo_status", R"({"status":-1})"}));
    EXPECT_TRUE(refuses({"set_servo_status", R"({"status":2})"}));
    EXPECT_TRUE(refuses({"moveByJoint", R"({"targetPos":[0,-90,0,-90,90,0],"speed":0})"}));
    EXPECT_TRUE(refuses({"moveByJoint", R"({"targetPos":[0,-90,0,-90,90,0,0],"speed":1})"}));
    EXPECT_THAT(to({"start_trajectory", R"({"speed_percent":0})"}).error().message,
                HasSubstr("speed_percent is out of range"));
    EXPECT_TRUE(refuses({"push_pos", R"({"timestamp":-1,"pos":[0,-90,0,-90,90,0]})"}));

    const Request upload = calls::start_upload(3, kHome).request;
    EXPECT_TRUE(to(upload).has_value());
    for (const auto& [good, bad] : std::vector<std::pair<std::string, std::string>>{
             {R"("path_lenth":3)", R"("path_lenth":2)"},
             {R"("pos_type":0)", R"("pos_type":1)"},
             {R"("ret_flag":1)", R"("ret_flag":0)"},
             {R"("ref_frame":[0,0,0,0,0,0])", R"("ref_frame":0)"},
             {R"("ref_joint_pos":[)", R"("ref_joint_pos":[1,)"}}) {
        Request other = upload;
        ASSERT_THAT(other.parameters, HasSubstr(good));
        other.parameters.replace(other.parameters.find(good), good.size(), bad);
        EXPECT_TRUE(refuses(other)) << bad;
    }
}

TEST_F(Asked, TellsHowItIsDoing) {
    EXPECT_EQ(to({"getServoStatus"}), "true");
    EXPECT_EQ(to({"getMotorStatus"}), "true");
    EXPECT_TRUE(it.switch_servos(false, now));
    now += 1s;
    EXPECT_EQ(to({"getServoStatus"}), "false");
    EXPECT_EQ(to({"getMotorStatus"}), "true");
    EXPECT_EQ(to({"getRobotState"}), "0");
    EXPECT_EQ(to({"getRobotMode"}), "2");
    EXPECT_EQ(to({"getAlarmNum"}), "[],[],[],[],[]");
    EXPECT_EQ(to({"getSpeed"}), "100");
    EXPECT_EQ(to({"getSoftVersion"}), R"("simulated")");
    EXPECT_THAT(to({"get_joint_pos"}).value(), HasSubstr("-90,"));

    it.collide(now);
    it.turn_key(Key::teach, now);
    EXPECT_EQ(to({"getRobotState"}), "5");
    EXPECT_EQ(to({"getRobotMode"}), "0");
}

TEST_F(Asked, HasAToolAndAUserFrameUnderTheNumberOne) {
    const auto pose = [&](const auto& question) {
        return to(question.request).and_then(question.read).value();
    };
    for (const auto ask : {calls::tool, calls::user_frame}) {
        EXPECT_FALSE(pose(ask(1)).isApprox(Eigen::Isometry3d::Identity()));
        EXPECT_TRUE(pose(ask(0)).isApprox(Eigen::Isometry3d::Identity()));
        EXPECT_TRUE(pose(ask(7)).isApprox(Eigen::Isometry3d::Identity()));
        EXPECT_FALSE(to(ask(8).request).has_value());
    }
    EXPECT_FALSE(pose(calls::tool(1)).isApprox(pose(calls::user_frame(1))));
    EXPECT_FALSE(to({"getTcpPos", R"({"tool_num":1,"unit_type":0})"}).has_value());
}

TEST_F(Asked, KnowsItsLengths) {
    // User manual, figure 12-13, in millimetres
    const std::vector<double> drawn{96, 138, 418, 114, 398, 98, 98, 89, 0, 0, 0, 0};
    for (int index = 0; index < std::ssize(drawn); ++index) {
        const Question<double> length = calls::length(index);
        const auto metres = to(length.request).and_then(length.read);
        EXPECT_NEAR(metres.value(), 1e-3 * drawn.at(static_cast<std::size_t>(index)), 1e-12);
    }
    EXPECT_FALSE(to(calls::length(12).request).has_value());
}

TEST_F(Asked, MovesTheJoints) {
    EXPECT_TRUE(does(calls::move_joints(kNear, 0.01)));
    now += 2s;  // J1 may turn by 1.5 degrees a second, and has 5 to go
    EXPECT_FALSE(it.state(now).commanded.isApprox(kNear, 1e-3));
    now += 1min;
    EXPECT_TRUE(it.state(now).commanded.isApprox(kNear, 1e-12));

    EXPECT_FALSE(does(calls::move_joints(kNear, 1.01)));
    EXPECT_FALSE(does(calls::move_joints(Joints::Constant(7), 1)));
    EXPECT_THAT(to({"moveByJoint", R"({"targetPos":[1,2,3],"speed":1})"}).error().message,
                HasSubstr("targetPos has 3 numbers"));
    EXPECT_THAT(to({"moveByJoint", R"({"targetPos":[1,2,3,4,5,"six"],"speed":1})"}).error().kind,
                Error::Kind::refused);
}

TEST_F(Asked, MovesTheJointsMoreSlowlyIfItIsToldTo) {
    EXPECT_TRUE(does({{"setSpeed", R"({"value":50})"}}));
    EXPECT_EQ(to({"getSpeed"}), "50");
    EXPECT_TRUE(does(calls::move_joints(kNear, 0.01)));
    now += 9s;  // at full speed it takes 5 s
    EXPECT_EQ(to({"getRobotState"}), "3");
    now += 2s;
    EXPECT_EQ(to({"getRobotState"}), "0");
    EXPECT_FALSE(does({{"setSpeed", R"({"value":101})"}}));
}

TEST_F(Asked, FollowsAPath) {
    const std::vector<JointPoint> path{{0s, kHome}, {0.5s, (kHome + kNear) / 2}, {1s, kNear}};
    const auto upload = [&](std::size_t announced) {
        EXPECT_TRUE(does(calls::start_upload(announced, kHome)));
        for (const JointPoint& point : path) {
            EXPECT_TRUE(does(calls::add_point(point)));
        }
    };
    upload(4);
    EXPECT_TRUE(does(calls::end_upload()));
    EXPECT_EQ(to(calls::check_upload().request), "-1");
    EXPECT_FALSE(does(calls::start_trajectory(3)));

    upload(3);
    EXPECT_TRUE(does(calls::end_upload()));
    EXPECT_TRUE(does(calls::check_upload()));
    EXPECT_TRUE(does(calls::start_trajectory(3)));
    now += 500ms + 10ms + 3 * 55us;  // the last two until it begins
    EXPECT_EQ(to({"getRobotState"}), "3");
    EXPECT_TRUE(it.state(now).commanded.isApprox(path[1].joints, 1e-9));
    it.pause(now);
    EXPECT_EQ(to({"getRobotState"}), "1");
    EXPECT_TRUE(does({{"resume_trajectory"}}));
    now += 1ms;
    EXPECT_EQ(to({"getRobotState"}), "3");
    EXPECT_TRUE(does(calls::stop_trajectory()));
    now += 1min;
    EXPECT_EQ(to({"getRobotState"}), "0");
    EXPECT_FALSE(it.state(now).commanded.isApprox(kNear, 1e-3));
}

TEST_F(Asked, DrivesAPathAtAnotherRate) {
    for (const JointPoint& point : {JointPoint{0s, kHome}, {0.5s, kHome}, {1s, kNear}}) {
        if (point.time == 0s) {
            EXPECT_TRUE(does(calls::start_upload(3, kHome)));
        }
        EXPECT_TRUE(does(calls::add_point(point)));
    }
    EXPECT_TRUE(does({{"setSpeed", R"({"value":40})"}}));
    EXPECT_TRUE(does({{"start_trajectory", R"({"speed_percent":50})"}}));
    now += 4900ms;  // both numbers count
    EXPECT_EQ(to({"getRobotState"}), "3");
    now += 200ms;
    EXPECT_EQ(to({"getRobotState"}), "0");
}

TEST_F(Asked, StopsAJointMove) {
    EXPECT_TRUE(does(calls::move_joints(kNear, 0.01)));
    now += 100ms;
    EXPECT_TRUE(does(calls::stop()));
    now += 1s;
    EXPECT_EQ(to({"getRobotState"}), "0");
    EXPECT_FALSE(it.state(now).commanded.isApprox(kNear, 1e-3));
}

TEST_F(Asked, IsPutInOrderAfterAnEmergencyStop) {
    it.press_emergency_stop(now);
    EXPECT_FALSE(does(calls::clear_alarm()));
    it.release_emergency_stop();
    EXPECT_TRUE(does(calls::clear_alarm()));
    EXPECT_EQ(to(calls::brakes_open().request), "[0,0,0,0,0,0]");
    now += 5s;
    EXPECT_EQ(to(calls::brakes_open().request), "[1,1,1,1,1,1]");
    EXPECT_TRUE(does(calls::synchronise()));
    now += 1s;
    EXPECT_TRUE(does(calls::switch_servos(true)));
    now += 1s;
    EXPECT_TRUE(does(calls::move_joints(kNear, 1)));
    it.collide(now);
    EXPECT_TRUE(does(calls::clear_collision()));
    EXPECT_EQ(to({"getRobotState"}), "0");
}

TEST_F(Asked, ChangesNothingUnlessTheKeyIsAtRemote) {
    it.turn_key(Key::teach, now);
    for (const Command& command :
         {calls::switch_servos(false), calls::synchronise(), calls::clear_alarm(),
          calls::clear_collision(), calls::move_joints(kNear, 1), calls::stop(),
          calls::start_upload(3, kHome), calls::add_point({0s, kHome}), calls::end_upload(),
          calls::start_trajectory(3), calls::stop_trajectory(), Command{{"resume_trajectory"}},
          Command{{"setSpeed", R"({"value":50})"}}}) {
        const auto result = to(command.request);
        ASSERT_FALSE(result.has_value()) << command.request.method;
        EXPECT_THAT(result.error().message, HasSubstr("remote mode"));
    }
    EXPECT_EQ(to({"getRobotMode"}), "0");
    EXPECT_EQ(to(calls::check_upload().request), "-1");
}

}  // namespace

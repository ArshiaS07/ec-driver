// Every call against the line that the SDK manual gives for it.

#include <ec-protocol/calls.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <numbers>
#include <string>

using namespace ec;
using testing::HasSubstr;

namespace {

constexpr double kDegree = std::numbers::pi / 180;  // rad

std::string line(const Request& request) {
    std::string text = to_line(request, 1);
    text.pop_back();
    return text;
}

std::string line(const Command& command) {
    return line(command.request);
}

TEST(Calls, AreTheLinesOfTheManual) {
    EXPECT_EQ(line(calls::switch_servos(true)),
              R"({"jsonrpc":"2.0","method":"set_servo_status","params":{"status":1},"id":1})");
    EXPECT_EQ(line(calls::switch_servos(false)),
              R"({"jsonrpc":"2.0","method":"set_servo_status","params":{"status":0},"id":1})");
    EXPECT_EQ(line(calls::synchronise()), R"({"jsonrpc":"2.0","method":"syncMotorStatus","id":1})");
    EXPECT_EQ(line(calls::clear_alarm()), R"({"jsonrpc":"2.0","method":"clearAlarm","id":1})");
    EXPECT_EQ(line(calls::length(3).request),
              R"({"jsonrpc":"2.0","method":"getDH","params":{"index":3},"id":1})");
    EXPECT_EQ(line(calls::clear_collision()),
              R"({"jsonrpc":"2.0","method":"resetCollisionState","id":1})");
    EXPECT_EQ(line(calls::stop()), R"({"jsonrpc":"2.0","method":"stop","id":1})");
    EXPECT_EQ(line(calls::end_upload()), R"({"jsonrpc":"2.0","method":"stop_push_pos","id":1})");
    EXPECT_EQ(line(calls::check_upload()),
              R"({"jsonrpc":"2.0","method":"check_trajectory","id":1})");
    EXPECT_EQ(
        line(calls::start_trajectory()),
        R"({"jsonrpc":"2.0","method":"start_trajectory","params":{"speed_percent":100},"id":1})");
    EXPECT_EQ(line(calls::stop_trajectory()),
              R"({"jsonrpc":"2.0","method":"stop_trajectory","id":1})");
}

// The posture and the numbers are those of the manual's examples in 2.2.9.
TEST(Calls, TakeRadiansAndSeconds) {
    const Joints joints = kDegree * Joints{0, -90, 0, -90, 90, 1.5};
    EXPECT_EQ(
        line(calls::move_joints(joints, 0.5)),
        R"({"jsonrpc":"2.0","method":"moveByJoint","params":{"targetPos":[0,-90,0,-90,90,1.5],"speed":50},"id":1})");
    EXPECT_EQ(
        line(calls::start_upload(10, joints)),
        R"({"jsonrpc":"2.0","method":"start_push_pos","params":{"path_lenth":10,"pos_type":0,"ref_joint_pos":[0,-90,0,-90,90,1.5],"ref_frame":[0,0,0,0,0,0],"ret_flag":1},"id":1})");
    EXPECT_EQ(
        line(calls::add_point({Seconds(0.002), joints})),
        R"({"jsonrpc":"2.0","method":"push_pos","params":{"timestamp":0.002,"pos":[0,-90,0,-90,90,1.5]},"id":1})");
}

TEST(Calls, GiveMetres) {
    const auto question = calls::length(0);
    EXPECT_DOUBLE_EQ(question.read("95.431").value(), 0.095431);  // the answer of an EA66

    const auto wrong = question.read("true");
    ASSERT_FALSE(wrong.has_value());
    EXPECT_EQ(wrong.error().kind, Error::Kind::unexpected);
    EXPECT_THAT(wrong.error().message, HasSubstr("true"));
}

TEST(Calls, KnowTheirAnswer) {
    EXPECT_TRUE(confirm(calls::start_trajectory(), "true").has_value());
    EXPECT_FALSE(confirm(calls::start_trajectory(), "0").has_value());
    // 2.2.9.4: 0 is good. -1 stands for a wrong number of points
    EXPECT_TRUE(confirm(calls::check_upload(), "0").has_value());
    EXPECT_FALSE(confirm(calls::check_upload(), "-1").has_value());
}

}  // namespace

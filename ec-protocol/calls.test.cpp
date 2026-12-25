// Every call against the line that the SDK manual gives for it.

#include <ec-protocol/calls.hpp>
#include <ec-protocol/pose.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <string>

using namespace ec;
using namespace std::chrono_literals;
using testing::HasSubstr;

namespace {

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
    EXPECT_EQ(
        line(calls::user_frame(1).request),
        R"({"jsonrpc":"2.0","method":"getUserFrame","params":{"user_num":1,"unit_type":1},"id":1})");
    EXPECT_EQ(
        line(calls::tool(2).request),
        R"({"jsonrpc":"2.0","method":"getTcpPos","params":{"tool_num":2,"unit_type":1},"id":1})");
    EXPECT_EQ(line(calls::length(3).request),
              R"({"jsonrpc":"2.0","method":"getDH","params":{"index":3},"id":1})");
    EXPECT_EQ(line(calls::speed_override().request),
              R"({"jsonrpc":"2.0","method":"getSpeed","id":1})");
    EXPECT_EQ(line(calls::last_alarms().request),
              R"({"jsonrpc":"2.0","method":"getAlarmNum","id":1})");
    EXPECT_EQ(line(calls::version().request),
              R"({"jsonrpc":"2.0","method":"getSoftVersion","id":1})");
    EXPECT_EQ(line(calls::brakes_open().request),
              R"({"jsonrpc":"2.0","method":"get_servo_brake_off_status","id":1})");
    EXPECT_EQ(line(calls::clear_collision()),
              R"({"jsonrpc":"2.0","method":"resetCollisionState","id":1})");
    EXPECT_EQ(line(calls::stop()), R"({"jsonrpc":"2.0","method":"stop","id":1})");
    EXPECT_EQ(line(calls::end_upload()), R"({"jsonrpc":"2.0","method":"stop_push_pos","id":1})");
    EXPECT_EQ(line(calls::check_upload()),
              R"({"jsonrpc":"2.0","method":"check_trajectory","id":1})");
    EXPECT_EQ(
        line(calls::start_trajectory(3)),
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

TEST(Calls, SayWhatIsALotOfWork) {
    EXPECT_EQ(calls::move_joints(Joints::Zero(), 1).request.work, 0ms);
    EXPECT_EQ(calls::start_trajectory(3).request.work, 1ms);
    EXPECT_EQ(calls::start_trajectory(60'001).request.work, 12'001ms);
}

TEST(Calls, GiveMetres) {
    const auto question = calls::length(0);
    EXPECT_DOUBLE_EQ(question.read("95.431").value(), 0.095431);  // the answer of an EA66

    const auto wrong = question.read("true");
    ASSERT_FALSE(wrong.has_value());
    EXPECT_EQ(wrong.error().kind, Error::Kind::unexpected);
    EXPECT_THAT(wrong.error().message, HasSubstr("true"));
}

TEST(Calls, GivePoses) {
    const PoseNumbers numbers{10, 20, 30, 0.1, 0.2, 0.3};
    for (const auto& question : {calls::tool(7), calls::user_frame(7)}) {
        const auto pose = question.read("[10,20,30,0.1,0.2,0.3]");
        ASSERT_TRUE(pose.has_value()) << pose.error().message;
        EXPECT_TRUE(pose->isApprox(to_pose(numbers), 1e-12));
        EXPECT_FALSE(question.read("[10,20,30]").has_value());
        EXPECT_FALSE(question.read("[10,20,30,0.1,0.2,0.3,0.4]").has_value());
        EXPECT_FALSE(question.read("false").has_value());
    }
}

TEST(Calls, ReadTheOtherAnswers) {
    EXPECT_DOUBLE_EQ(calls::speed_override().read("50").value(), 0.5);
    EXPECT_EQ(calls::version().read(R"("V3.15.3")").value(), R"("V3.15.3")");
    EXPECT_EQ(calls::last_alarms().read("[1,2]").value(), "[1,2]");
}

TEST(TheBrakes, AreOpenWhenAllOfThemAre) {
    const auto question = calls::brakes_open();
    EXPECT_TRUE(question.read("[1,1,1,1,1,1]").value());
    EXPECT_FALSE(question.read("[1,1,0,1,1,1]").value()) << "they open one after the other";
    EXPECT_FALSE(question.read("[0,0,0,0,0,0]").value());
    EXPECT_FALSE(question.read("[]").value());
    EXPECT_FALSE(question.read("1").has_value());
}

TEST(TheLengths, MakeAnArm) {
    const Geometry arm = to_geometry({96, 138, 418, 114, 398, 98, 98.5, 89});  // as they are drawn
    EXPECT_EQ(arm.d1, 96);
    EXPECT_EQ(arm.a2, 418);
    EXPECT_EQ(arm.a3, 398);
    EXPECT_EQ(arm.d4, 122);
    EXPECT_EQ(arm.d5, 98.5);
    EXPECT_EQ(arm.d6, 89);
}

TEST(TheNameOfACall, TellsWhetherItOnlyAsks) {
    for (const auto* asks : {"getDH", "get_estop_status", "checkJbiExist", "check_trajectory",
                             "convertPoseFromCartToUser", "inverseKinematicAll",
                             "positiveKinematic", "poseMul", "poseInv"}) {
        EXPECT_TRUE(only_asks(asks)) << asks;
    }
    for (const auto* changes :
         {"set_servo_status", "clearAlarm", "moveByJoint", "stop", "jog", "start_trajectory",
          "calibrate_encoder_zero_position", "forget", ""}) {
        EXPECT_FALSE(only_asks(changes)) << changes;
    }
}

TEST(Calls, KnowTheirAnswer) {
    EXPECT_TRUE(confirm(calls::start_trajectory(3), "true").has_value());
    EXPECT_FALSE(confirm(calls::start_trajectory(3), "0").has_value());
    // 2.2.9.4: 0 is good. -1 stands for a wrong number of points
    EXPECT_TRUE(confirm(calls::check_upload(), "0").has_value());
    EXPECT_FALSE(confirm(calls::check_upload(), "-1").has_value());
}

}  // namespace

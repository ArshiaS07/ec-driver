#include <ec-protocol/call.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

using namespace ec;
using testing::HasSubstr;

namespace {

// The first two examples of the SDK manual, section 2.
TEST(Request, BecomesALine) {
    EXPECT_EQ(to_line({"checkJbiExist", R"({"filename":"123123"})"}, 1),
              R"({"jsonrpc":"2.0","method":"checkJbiExist","params":{"filename":"123123"},"id":1})"
              "\n");
    EXPECT_EQ(to_line({"syncMotorStatus"}, 12),
              R"({"jsonrpc":"2.0","method":"syncMotorStatus","id":12})"
              "\n");
}

TEST(Answer, HoldsTheResultAndTheNumberOfTheRequest) {  // answers of an EA66
    const Answer version = to_answer(R"({"jsonrpc":"2.0","result":"\"V3.15.3\"","id":1})"
                                     "\n")
                               .value();
    EXPECT_EQ(version.id, 1);
    EXPECT_EQ(version.result.value(), R"("V3.15.3")");

    const Answer state = to_answer(R"({"jsonrpc":"2.0","result":"0","id":4})").value();
    EXPECT_EQ(state.id, 4);
    EXPECT_EQ(state.result.value(), "0");
}

TEST(Answer, SaysWhatTheControllerHadAgainstTheRequest) {
    const Answer refused =
        to_answer(
            R"({"jsonrpc":"2.0","error":{"code":-32601,"message":"Method notfound."},"id":5})")
            .value();
    EXPECT_EQ(refused.id, 5);
    ASSERT_FALSE(refused.result.has_value());
    EXPECT_EQ(refused.result.error().kind, Error::Kind::refused);
    EXPECT_EQ(refused.result.error().message, "Method notfound. (-32601)");
}

TEST(Answer, HasNoNumberWhenTheRequestCouldNotBeRead) {  // JSON-RPC 2.0, section 5
    const Answer unread =
        to_answer(R"({"jsonrpc":"2.0","error":{"code":-32700,"message":"Parse error"},"id":null})")
            .value();
    EXPECT_EQ(unread.id, std::nullopt);
    EXPECT_FALSE(unread.result.has_value());
}

TEST(Answer, IsNothingElse) {
    for (const char* line : {"", "\n", "garbage", "[1,2]", R"({"jsonrpc":"2.0","id":4})",
                             R"({"jsonrpc":"2.0","result":"0","id":4)"}) {
        EXPECT_FALSE(to_answer(line).has_value()) << line;
    }
}

TEST(Command, IsDoneWhenTheControllerSaysSo) {
    const Command servos{{"set_servo_status", R"({"status":1})"}};
    EXPECT_TRUE(confirm(servos, "true").has_value());

    const auto refused = confirm(servos, "false");
    ASSERT_FALSE(refused.has_value());
    EXPECT_EQ(refused.error().kind, Error::Kind::refused);
    EXPECT_THAT(refused.error().message, HasSubstr("false to set_servo_status"));
}

}  // namespace

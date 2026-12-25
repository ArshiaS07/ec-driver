#include "running.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

using namespace ec;
using namespace ec::apps;
using testing::AllOf;
using testing::ElementsAre;
using testing::HasSubstr;
using testing::IsEmpty;

namespace {

struct EcCall : ArmTest {
    Running call(Texts arguments) {
        arguments.insert(arguments.begin(), address);
        return Running("ec-call", std::move(arguments), folder);
    }
};

TEST_F(EcCall, ShowsTheAnswer) {
    Running program = call({"getDH", R"({"index": 0})"});
    EXPECT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_EQ(program.output(), "96\n");
    EXPECT_THAT(program.errors(), HasSubstr(" ms\n"));
}

TEST_F(EcCall, SaysWhatTheControllerDoesNotDo) {
    Running program = call({"getTea"});
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), AllOf(HasSubstr("ec-call: getTea: "), HasSubstr("not found")));
    EXPECT_EQ(program.output(), "");
}

TEST_F(EcCall, ChangesSomethingOnlyWhenThatIsMeant) {
    const Texts servos_on{"set_servo_status", R"({"status": 1})"};
    Running careless = call(servos_on);
    EXPECT_EQ(careless.exit_code(), 1);
    EXPECT_THAT(careless.errors(), HasSubstr("--changes allows it"));
    EXPECT_THAT(changes(), IsEmpty());

    Running meant = call({servos_on[0], servos_on[1], "--changes"});
    EXPECT_EQ(meant.exit_code(), 0) << meant.errors();
    EXPECT_EQ(meant.output(), "true\n");
    EXPECT_THAT(changes(), ElementsAre("set_servo_status"));
}

TEST_F(EcCall, WritesAJournal) {
    Running program = call({"getRobotState", "--journal", folder / "calls.jsonl"});
    EXPECT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_THAT(text(folder / "calls.jsonl"),
                AllOf(HasSubstr("ec-driver calls"), HasSubstr(R"("method":"getRobotState")")));
}

TEST_F(ProgramTest, ACallToNobodyIsAnError) {
    Running program("ec-call", {address, "getDH"}, folder);
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr(address + ", port 8055: Connection refused"));
}

TEST_F(ProgramTest, ACallNeedsAMethod) {
    Running program("ec-call", {address}, folder);
    EXPECT_EQ(program.exit_code(), 2);
    EXPECT_THAT(program.errors(), HasSubstr("METHOD is required"));
}

}  // namespace

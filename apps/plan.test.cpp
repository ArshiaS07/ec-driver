#include "running.hpp"

#include <ec-arm/arm_file.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <format>
#include <fstream>
#include <string>
#include <string_view>

using namespace ec;
using namespace ec::apps;
using testing::AllOf;
using testing::HasSubstr;

namespace {

struct EcPlan : ProgramTest {
    EcPlan() { std::ofstream(arm) << to_text(ec66()); }

    /// 10 cm to the side and back, in so many seconds. The flange looks down.
    void write_path(double seconds) {
        std::ofstream(path) << std::format("0 -0.45 -0.086 0.436 0 1 0 0\n"
                                           "{} -0.4 -0.086 0.436 0 1 0 0\n"
                                           "{} -0.35 -0.086 0.436 0 1 0 0\n",
                                           seconds / 2, seconds);
    }

    Running plan() {
        return Running("ec-plan",
                       {path, "--arm", arm, "--from", "174", "-95", "91", "-86", "90", "-6"},
                       folder);
    }

    std::string path = folder / "path.txt", arm = folder / "arm.yaml";
};

TEST_F(EcPlan, ShowsHowTheJointsTurn) {
    write_path(4);
    Running program = plan();
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_THAT(program.output(), AllOf(HasSubstr("3 points, 0.10 m in 4.0 s"),
                                        HasSubstr("can follow it"), HasSubstr("J6 ")));
}

TEST_F(EcPlan, SaysHowSlowlyItWouldDo) {
    write_path(0.2);
    Running program = plan();
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr("the arm cannot follow the path, at "));
    EXPECT_THAT(program.errors(), HasSubstr(" % of its speed it could"));
}

TEST_F(EcPlan, SaysWhatIsWrongWithItsFiles) {
    std::ofstream(path) << "0 1 2 3\n";
    Running wrong = plan();
    EXPECT_EQ(wrong.exit_code(), 1);
    EXPECT_THAT(wrong.errors(), HasSubstr(path + ": "));

    std::filesystem::remove(path);
    Running missing = plan();
    EXPECT_EQ(missing.exit_code(), 1);
    EXPECT_THAT(missing.errors(), HasSubstr(path + " cannot be read"));
}

}  // namespace

#include "running.hpp"

#include <ec-arm/arm_file.hpp>
#include <ec-arm/frames_file.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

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

    Running plan(const Texts& more = {}) {
        Texts all{path, "--arm", arm, "--from", "174", "-95", "91", "-86", "90", "-6"};
        all.append_range(more);
        return Running("ec-plan", all, folder);
    }

    std::string path = in_folder("path.txt"), arm = in_folder("arm.yaml");
};

TEST_F(EcPlan, ShowsHowTheJointsTurn) {
    write_path(4);
    Running program = plan();
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_THAT(program.output(), AllOf(HasSubstr("3 points, 0.10 m in 4.0 s"),
                                        HasSubstr("can follow it"), HasSubstr("J6 ")));
}

TEST_F(EcPlan, MovesAToolInTheWorkFrame) {
    const auto table = [](Running& program) {
        const std::string all = program.exit_code() == 0 ? program.output() : program.errors();
        return all.substr(all.find("the arm can"));
    };
    write_path(4);
    Running flange = plan();
    const std::string joints = table(flange);

    // The same way of the flange, for a tool 10 cm below it
    const std::string frames = in_folder("frames.yaml");
    std::ofstream(frames) << to_text(
        Frames{.tool = Eigen::Isometry3d(Eigen::Translation3d(0, 0, 0.1)),
               .work = Eigen::Isometry3d(Eigen::Translation3d(-0.4, -0.086, 0.3))});
    std::ofstream(path) << "0 -0.05 0 0.036 0 1 0 0\n"
                           "2  0    0 0.036 0 1 0 0\n"
                           "4  0.05 0 0.036 0 1 0 0\n";
    Running tool = plan({"--frames", frames});
    EXPECT_EQ(table(tool), joints);
    EXPECT_THAT(tool.output(),
                HasSubstr("between x -450 and -350, y -86 and -86, z 336 and 336 mm"));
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

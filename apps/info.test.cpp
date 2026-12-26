#include "running.hpp"

#include <ec-arm/arm_file.hpp>
#include <ec-arm/frames_file.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <Eigen/Geometry>

#include <fstream>

using namespace ec;
using namespace ec::apps;
using testing::AllOf;
using testing::HasSubstr;
using testing::IsEmpty;

namespace {

struct EcInfo : ArmTest {
    std::string arm = in_folder("arm.yaml"), frames = in_folder("frames.yaml");
};

TEST_F(EcInfo, TellsAboutTheControllerAndItsArm) {
    Running program("ec-info", {address, "--save", arm}, folder);
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_THAT(program.output(),
                AllOf(HasSubstr(R"("simulated")"), HasSubstr("d1 96.000, a2 418.000, a3 398.000"),
                      HasSubstr("100 % at play and remote"), HasSubstr("the servos are off")));

    const auto saved = parse_arm(text(arm));
    ASSERT_TRUE(saved.has_value()) << saved.error();
    EXPECT_NEAR(saved->geometry.a2, ec66().geometry.a2, 1e-9);
    EXPECT_NEAR(saved->geometry.d4, ec66().geometry.d4, 1e-9);
    EXPECT_TRUE(saved->limits.speed.isApprox(ec66().limits.speed, 1e-4));

    EXPECT_THAT(changes(), IsEmpty());
}

TEST_F(EcInfo, CopiesToolAndUserFrame) {
    using Eigen::AngleAxisd, Eigen::Translation3d, Eigen::Vector3d;
    Running program("ec-info", {address, "--save-frames", frames, "--tool", "1", "--user", "1"},
                    folder);
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_THAT(program.output(),
                AllOf(HasSubstr("tool 1       0.000, 50.000, 120.000 mm, "), HasSubstr(", 28.648°"),
                      HasSubstr("user frame 1 -400.000, -100.000, 30.000 mm")));
    const auto saved = parse_frames(text(frames));
    ASSERT_TRUE(saved.has_value()) << saved.error();
    EXPECT_TRUE(saved->tool.isApprox(
        Translation3d(0, 0.05, 0.12) * AngleAxisd(0.5, Vector3d::UnitZ()), 1e-6));
    EXPECT_TRUE(saved->work.isApprox(
        Translation3d(-0.4, -0.1, 0.03) * AngleAxisd(1.5, Vector3d::UnitZ()), 1e-6));
    EXPECT_THAT(changes(), IsEmpty());
}

TEST_F(EcInfo, TakesFlangeAndBaseForWhatIsNotGiven) {
    Running program("ec-info", {address, "--save-frames", frames}, folder);
    ASSERT_EQ(program.exit_code(), 0) << program.errors();
    const auto saved = parse_frames(text(frames));
    ASSERT_TRUE(saved.has_value()) << saved.error();
    EXPECT_TRUE(saved->tool.isApprox(Eigen::Isometry3d::Identity()));
    EXPECT_TRUE(saved->work.isApprox(Eigen::Isometry3d::Identity()));
}

TEST_F(EcInfo, KnowsNoNinthTool) {
    Running program("ec-info", {address, "--save-frames", frames, "--tool", "8"}, folder);
    EXPECT_EQ(program.exit_code(), 2);
    Running alone("ec-info", {address, "--tool", "1"}, folder);
    EXPECT_EQ(alone.exit_code(), 2);
    EXPECT_THAT(alone.errors(), HasSubstr("--save-frames"));
}

TEST_F(EcInfo, KeepsAFileThatIsThere) {
    for (const auto& [option, file] : {std::pair{"--save", arm}, {"--save-frames", frames}}) {
        std::ofstream(file) << "precious";
        Running program("ec-info", {address, option, file}, folder);
        EXPECT_EQ(program.exit_code(), 1);
        EXPECT_THAT(program.errors(), HasSubstr(file + " is there already"));
        EXPECT_EQ(text(file), "precious");
    }
}

}  // namespace

#include "running.hpp"

#include <ec-arm/arm_file.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <fstream>

using namespace ec;
using namespace ec::apps;
using testing::AllOf;
using testing::HasSubstr;
using testing::IsEmpty;

namespace {

struct EcInfo : ArmTest {
    std::string arm = folder / "arm.yaml";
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

TEST_F(EcInfo, KeepsAFileThatIsThere) {
    std::ofstream(arm) << "precious";
    Running program("ec-info", {address, "--save", arm}, folder);
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr("arm.yaml is there already"));
    EXPECT_EQ(text(arm), "precious");
}

}  // namespace

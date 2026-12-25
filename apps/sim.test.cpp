#include "running.hpp"

#include <ec-driver/robot.hpp>
#include <ec-protocol/calls.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <csignal>
#include <thread>

using namespace ec;
using namespace ec::apps;
using namespace std::chrono_literals;

namespace {

using EcSim = ProgramTest;

TEST_F(EcSim, IsAnArmToWhichThingsHappen) {
    Running program("ec-sim",
                    {"--address", address, "--from", "174", "-95", "91", "-86", "90", "-6"}, folder,
                    Console::person);
    ASSERT_TRUE(program.says("raises an alarm")) << program.output();

    Robot robot = Robot::connect(address).value();
    EXPECT_TRUE(robot.monitor().latest()->commanded.isApprox(kHome, 1e-6));
    EXPECT_TRUE(robot.ask(calls::version()).has_value());
    EXPECT_TRUE(program.says(R"("method":"getSoftVersion")"));

    const auto becomes = [&](Activity activity) {
        const auto is_so = [&](const State& state) { return state.activity == activity; };
        return robot.monitor().wait_for(is_so, {}, 5s).has_value();
    };
    program.type("stop\n");
    EXPECT_TRUE(becomes(Activity::emergency_stop));
    program.type("release\n");
    EXPECT_TRUE(becomes(Activity::alarm));
    program.type("dance\n");
    EXPECT_TRUE(program.says(R"("dance" is none of these words)"));
}

TEST_F(EcSim, GoesOnWithoutInput) {
    Running program("ec-sim", {"--address", address}, folder);
    ASSERT_TRUE(program.says("raises an alarm")) << program.errors();
    std::this_thread::sleep_for(50ms);
    EXPECT_TRUE(Monitor::connect(address).has_value());
    program.send_signal(SIGTERM);
    EXPECT_EQ(program.exit_code(), -1);  // the signal has ended it
}

TEST_F(EcSim, SaysWhenItCannotHaveThePorts) {
    Running first("ec-sim", {"--address", address}, folder);
    ASSERT_TRUE(first.says("raises an alarm"));
    Running second("ec-sim", {"--address", address}, folder);
    EXPECT_EQ(second.exit_code(), 1);
    EXPECT_THAT(second.errors(), testing::HasSubstr("Address already in use"));
}

}  // namespace

#include "running.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <csignal>

using namespace ec;
using namespace ec::apps;
using testing::HasSubstr;
using testing::Not;

namespace {

using EcMonitor = ArmTest;

TEST_F(EcMonitor, ShowsWhatChanges) {
    Running program("ec-monitor", {address}, folder);
    EXPECT_TRUE(program.says("still           remote  off     yes\n"));

    simulator.with([](sim::Controller& it, sim::Time now) { it.turn_key(Key::teach, now); });
    EXPECT_TRUE(program.says("still           teach   off     yes\n"));
    simulator.with([](sim::Controller& it, sim::Time now) { it.press_emergency_stop(now); });
    EXPECT_TRUE(program.says("emergency stop  teach   off     no\n"));

    program.send_signal(SIGINT);
    EXPECT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_EQ(std::ranges::count(program.output(), '\n'), 5) << program.output();
}

TEST_F(EcMonitor, ShowsAPersonWhereTheArmIs) {
    Running program("ec-monitor", {address}, folder, Console::person);
    EXPECT_TRUE(program.says("J 174.00 -95.00 91.00 -86.00 90.00 -6.00 °"));
    program.type("\x03");
    EXPECT_EQ(program.exit_code(), 0);
}

TEST_F(EcMonitor, SaysWhenItSeesNothingAnyMore) {
    Running program("ec-monitor", {address}, folder);
    ASSERT_TRUE(program.says("still"));
    simulator.hang_up();
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr("the controller closed the connection"));
}

}  // namespace

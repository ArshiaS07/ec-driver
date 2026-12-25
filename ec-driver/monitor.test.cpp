#include <ec-driver/monitor.hpp>

#include <ec-protocol/state_decoder.hpp>
#include <ec-sim/server.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <fstream>
#include <future>
#include <iterator>
#include <optional>
#include <ranges>
#include <stop_token>
#include <string>
#include <thread>
#include <vector>

using namespace ec;
using namespace ec::sim;
using namespace std::chrono_literals;
using testing::HasSubstr;
using testing::StartsWith;
using Bytes = std::vector<std::byte>;
using Clock = std::chrono::steady_clock;

namespace {

Bytes to_bytes(const State& state) {
    return to_frame(state) | std::ranges::to<std::vector>();
}

/// The first of three states of a real arm: it moves.
State real_state() {
    std::ifstream file(TESTDATA "frames.bin", std::ios::binary);
    const std::string content(std::istreambuf_iterator<char>(file), {});
    return StateDecoder().decode(std::as_bytes(std::span(content)).first(1024)).at(0);
}

bool any(const State&) {
    return true;
}
bool never(const State&) {
    return false;
}

/// An arm whose state changes when a test says so.
struct AWatchedArm : testing::Test {
    AWatchedArm() { next_one.time = ControllerTime(1ms); }

    MonitorSettings settings() const { return {.port = server.states(), .silence = 100ms}; }
    Monitor monitor() const { return Monitor::connect("127.0.0.1", settings()).value(); }

    /// Every state has a time of its own: 1 ms, 2 ms, 3 ms ...
    Bytes next() {
        if (silent) {
            return {};
        }
        next_one.activity = activity;
        const Bytes bytes = to_bytes(next_one);
        next_one.time += 1ms;
        return bytes;
    }

    State next_one = real_state();
    std::atomic<Activity> activity = Activity::still;
    std::atomic<bool> silent = false;
    Server server{[](std::string_view) { return Reply{}; }, [this] { return next(); }};
};

TEST_F(AWatchedArm, IsWatched) {
    const Monitor it = monitor();

    const State first = it.latest().value();
    EXPECT_EQ(first.time, ControllerTime(1ms));
    EXPECT_TRUE(first.commanded.isApprox(real_state().commanded, 1e-12));
    EXPECT_EQ(first.activity, Activity::still);

    const auto later = [&](const State& now) { return now.time > first.time; };
    EXPECT_GT(it.wait_for(later, {}).value().time, first.time);
    EXPECT_GT(it.latest().value().time, first.time);
}

TEST_F(AWatchedArm, IsAsItIsNowBeforeAnybodyWaits) {
    const Monitor it = monitor();
    silent = true;
    const State now = it.latest().value();
    EXPECT_EQ(it.wait_for(any, {}).value().time, now.time);
}

TEST_F(AWatchedArm, IsWaitedForWithPatience) {
    const Monitor it = monitor();

    const auto begin = Clock::now();
    const auto state = it.wait_for(never, {}, 50ms);
    ASSERT_FALSE(state.has_value());
    EXPECT_EQ(state.error().kind, Error::Kind::timeout);
    EXPECT_THAT(state.error().message, HasSubstr("within 50ms"));
    EXPECT_GE(Clock::now() - begin, 50ms);

    EXPECT_TRUE(it.wait_for(any, {}, 0ms).has_value());
}

TEST_F(AWatchedArm, IsNoLongerWaitedForAfterAStopRequest) {
    const Monitor it = monitor();
    std::stop_source stop;
    auto waiting =
        std::async(std::launch::async, [&] { return it.wait_for(never, stop.get_token()); });
    EXPECT_EQ(waiting.wait_for(30ms), std::future_status::timeout);

    stop.request_stop();
    const auto state = waiting.get();
    ASSERT_FALSE(state.has_value());
    EXPECT_EQ(state.error().kind, Error::Kind::stopped);
    EXPECT_EQ(state.error().message, "asked to stop");
    EXPECT_FALSE(it.wait_for(never, stop.get_token()).has_value());
    EXPECT_TRUE(it.wait_for(any, stop.get_token()).has_value()) << "it is there already";
}

TEST_F(AWatchedArm, IsWatchedBySeveralThreads) {
    std::optional<Monitor> first = monitor();
    std::array<std::future<Result<State>>, 4> waiting;
    for (auto& state : waiting) {
        state = std::async(std::launch::async, [it = *first] {
            return it.wait_for([](const State& now) { return now.activity == Activity::moving; },
                               {});
        });
    }
    first.reset();  // the copies hold the connection

    std::this_thread::sleep_for(20ms);
    activity = Activity::moving;
    for (auto& state : waiting) {
        EXPECT_EQ(state.get().value().activity, Activity::moving);
    }
}

TEST_F(AWatchedArm, IsLostWhenTheControllerClosesTheConnection) {
    const Monitor it = monitor();
    std::array<std::future<Result<State>>, 4> waiting;
    for (auto& state : waiting) {
        state = std::async(std::launch::async, [&] { return it.wait_for(never, {}); });
    }
    std::this_thread::sleep_for(20ms);

    server.hang_up();

    for (auto& each : waiting) {
        const auto state = each.get();
        ASSERT_FALSE(state.has_value());
        EXPECT_EQ(state.error().kind, Error::Kind::connection);
        EXPECT_EQ(state.error().message, "the controller closed the connection");
    }
    EXPECT_FALSE(it.latest().has_value()) << "an old state would be a lie";
    EXPECT_FALSE(it.wait_for(any, {}).has_value());
    EXPECT_TRUE(monitor().latest().has_value()) << "a new connection";
}

TEST_F(AWatchedArm, IsLostWhenItSaysNothing) {
    const Monitor it = monitor();
    silent = true;
    const auto begin = Clock::now();

    const auto state = it.wait_for(never, {});

    ASSERT_FALSE(state.has_value());
    EXPECT_EQ(state.error().kind, Error::Kind::connection);
    EXPECT_EQ(state.error().message, "nothing came for too long");
    EXPECT_LT(Clock::now() - begin, 1s);
}

TEST(NoArm, IsWaitedForWithoutEnd) {
    // A port that takes connections, and what comes from it is no state of an arm.
    for (const Bytes& bytes : {Bytes{}, Bytes(1024)}) {
        const Server server([](std::string_view) { return Reply{}; }, [&] { return bytes; });

        const auto it = Monitor::connect("127.0.0.1", {.port = server.states(), .silence = 50ms});

        ASSERT_FALSE(it.has_value());
        EXPECT_EQ(it.error().kind, Error::Kind::connection);
        EXPECT_THAT(it.error().message, StartsWith("127.0.0.1, port "));
        EXPECT_THAT(it.error().message, HasSubstr(": nothing came for too long"));
    }
}

TEST(NoArm, IsAtAClosedPort) {
    const auto it = Monitor::connect("127.0.0.1", {.port = 1});
    ASSERT_FALSE(it.has_value());
    EXPECT_EQ(it.error().message, "127.0.0.1, port 1: Connection refused");
}

}  // namespace

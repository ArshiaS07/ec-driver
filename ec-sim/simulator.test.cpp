#include <ec-sim/simulator.hpp>

#include <ec-protocol/call.hpp>
#include <ec-protocol/calls.hpp>
#include <ec-protocol/state_decoder.hpp>

#include <asio.hpp>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <functional>
#include <span>
#include <string>
#include <vector>

using namespace ec;
using namespace ec::sim;
using namespace std::chrono_literals;
using asio::ip::tcp;
using testing::ElementsAre;
using testing::HasSubstr;

namespace {

/// A program at both ports, without any of the driver.
struct Visitor {
    explicit Visitor(const Simulator& simulator) {
        calls.connect({asio::ip::address_v4::loopback(), simulator.calls()});
        states.connect({asio::ip::address_v4::loopback(), simulator.states()});
    }

    std::string ask(const Request& request) {
        asio::write(calls, asio::buffer(to_line(request, 1)));
        std::string line;
        asio::read_until(calls, asio::dynamic_buffer(line), '\n');
        return line;
    }

    State next_state() {
        std::array<std::byte, 1024> bytes;
        asio::read(states, asio::buffer(bytes));
        return decoder.decode(bytes).at(0);
    }

    State wait_for(const std::function<bool(const State&)>& wanted) {
        for (;;) {
            if (const State state = next_state(); wanted(state)) {
                return state;
            }
        }
    }

    asio::io_context io;
    tcp::socket calls{io}, states{io};
    StateDecoder decoder;
};

TEST(TheSimulator, DoesWhatItIsToldAndShowsIt) {
    Simulator simulator;
    Visitor visitor(simulator);
    EXPECT_FALSE(visitor.next_state().servos_on);

    EXPECT_THAT(visitor.ask(calls::switch_servos(true).request), HasSubstr(R"("result":"true")"));
    const State home = visitor.wait_for([](const State& state) { return state.servos_on; });
    const Joints there = home.commanded + Joints::Constant(0.01);
    EXPECT_THAT(visitor.ask(calls::move_joints(there, 1).request),
                HasSubstr(R"("result":"true")"));
    visitor.wait_for([](const State& state) { return state.activity == Activity::moving; });
    const State end =
        visitor.wait_for([](const State& state) { return state.activity == Activity::still; });
    EXPECT_TRUE(end.commanded.isApprox(there, 1e-9));
}

TEST(TheSimulator, ShowsItsOwnArmAsItIsNow) {
    Arm longer = ec66();
    longer.geometry.d1 += 1;
    const Simulator simulator({}, {}, Controller(longer));
    Visitor visitor(simulator);

    const State state = visitor.next_state();

    EXPECT_TRUE(state.flange.isApprox(forward(longer.geometry, state.commanded), 1e-9));
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    EXPECT_LT(now - state.time.time_since_epoch(), 500ms);
}

TEST(TheSimulator, LetsThingsHappenToTheArm) {
    Simulator simulator;
    Visitor visitor(simulator);

    simulator.with([](Controller& it, Time now) { it.press_emergency_stop(now); });
    visitor.wait_for([](const State& state) { return state.activity == Activity::emergency_stop; });
    EXPECT_FALSE(
        simulator.with([](Controller& it, Time now) { return it.state(now).synchronised; }));
}

TEST(TheSimulator, LetsAListenerChangeAnAnswer) {
    std::vector<std::string> heard;
    Simulator simulator([&](std::string_view call, Reply& reply) {
        heard.emplace_back(call);
        reply.line = "another one\n";
    });
    Visitor visitor(simulator);

    EXPECT_EQ(visitor.ask({"getRobotMode"}), "another one\n");
    EXPECT_THAT(heard, ElementsAre(HasSubstr("getRobotMode")));
}

TEST(TheSimulator, HangsUp) {
    Simulator simulator;
    Visitor visitor(simulator);
    visitor.next_state();
    simulator.hang_up();
    EXPECT_THROW(for (;;) { visitor.next_state(); }, std::system_error);
}

}  // namespace

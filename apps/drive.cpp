#include "drive.hpp"

#include "program.hpp"

#include <ec-protocol/obstacle.hpp>

#include <chrono>
#include <format>
#include <iostream>
#include <print>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <thread>
#include <variant>

namespace ec::apps {
namespace {

using Clock = std::chrono::steady_clock;

std::string name_of(const Motion& motion) {
    if (const auto* path = std::get_if<Trajectory>(&motion)) {
        return std::format("on the path, which takes {:.1f} s", path->duration().count());
    }
    return "on the joint move";
}

/// Says it at once when the arm can no longer be seen. Whoever has a hand at the emergency stop must
/// not wait for what the library still tries.
std::jthread lookout(const Monitor& monitor) {
    return std::jthread([monitor](const std::stop_token& over) {
        const auto never = [](const State&) { return false; };
        if (monitor.wait_for(never, over).error().kind == Error::Kind::connection) {
            std::cerr << "The arm is out of sight. If it moves, press the emergency stop.\n";
        }
    });
}

/// The servos are off when it returns, unless the state says something else.
Result<void> move(Robot& robot, const std::vector<Motion>& motions, const std::stop_token& stop) {
    auto arm = robot.power_up(stop);
    if (!arm) {
        return std::unexpected(arm.error());
    }
    std::println("servos on");
    for (const Motion& motion : motions) {
        auto run = arm->start(motion, stop);
        if (!run) {
            return std::unexpected(run.error());
        }
        std::println("{}", name_of(motion));
        const auto begin = Clock::now();
        if (const auto arrived = run->wait(stop); !arrived) {
            return arrived;
        }
        std::println("arrived after {:.1f} s", Seconds(Clock::now() - begin).count());
    }
    return {};
}

}  // namespace

void drive(Robot& robot, const std::vector<Motion>& motions, bool yes) {
    const State before = or_throw(robot.monitor().latest());
    for (const Obstacle obstacle : obstacles(before)) {
        if (!remedy(obstacle)) {
            throw std::runtime_error(std::format("{}, so nothing was sent", describe(obstacle)));
        }
    }
    if (!yes && !agreed("Move the arm, with a hand at the emergency stop?")) {
        throw std::runtime_error("nothing was sent");
    }

    const StopSignals signals;
    const std::jthread watch = lookout(robot.monitor());
    const auto moved = move(robot, motions, signals.token());
    const auto after = robot.monitor().latest();
    std::println("{}", !after             ? "nobody can see whether the servos are off"
                       : after->servos_on ? "the servos are STILL ON"
                                          : "servos off");
    or_throw(moved);
}

}  // namespace ec::apps

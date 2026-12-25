#include "drive.hpp"

#include "program.hpp"

#include <ec-protocol/calls.hpp>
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

std::string name_of(const Motion& motion, double speed) {
    if (const auto* path = std::get_if<Trajectory>(&motion)) {
        return std::format("on the path, which takes {:.1f} s", path->duration().count() / speed);
    }
    return "on the joint move";
}

/// Says at once that the arm pauses, that it goes on, or that it can no longer be seen. Whoever has a
/// hand at the emergency stop must not wait for what the library still tries.
std::jthread lookout(const Monitor& monitor) {
    return std::jthread([monitor](const std::stop_token& over) {
        for (Activity before = Activity::still;;) {
            const auto changes = [&](const State& now) { return now.activity != before; };
            const auto now = monitor.wait_for(changes, over);
            if (!now) {
                if (now.error().kind == Error::Kind::connection) {
                    std::cerr
                        << "The arm is out of sight. If it moves, press the emergency stop.\n";
                }
                return;
            }
            if (now->activity == Activity::paused) {
                std::cerr << "The arm pauses. On a path the call resume_trajectory lets it go on. "
                             "Ctrl-C ends the motion.\n";
            } else if (before == Activity::paused && now->activity == Activity::moving) {
                std::cerr << "The arm goes on.\n";
            }
            before = now->activity;
        }
    });
}

/// The servos are off when it returns, unless the state says something else.
Result<void> move(Robot& robot, const std::vector<Motion>& motions, double speed,
                  const std::stop_token& stop) {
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
        std::println("{}", name_of(motion, speed));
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
        if (obstacle != Obstacle::servos_off) {
            std::println("{}, so that is put right first", describe(obstacle));
        }
    }
    const double speed = or_throw(robot.ask(calls::speed_override()));
    if (speed < 1) {
        std::println(
            "The speed on the pendant is at {:g} %, so the arm takes {:.1f} times as long.",
            100 * speed, 1 / speed);
    }
    if (!yes && !agreed("Move the arm, with a hand at the emergency stop?")) {
        throw std::runtime_error("nothing was sent");
    }

    const StopSignals signals;
    const std::jthread watch = lookout(robot.monitor());
    const auto moved = move(robot, motions, speed, signals.token());
    const auto after = robot.monitor().latest();
    std::println("{}", !after             ? "nobody can see whether the servos are off"
                       : after->servos_on ? "the servos are STILL ON"
                                          : "servos off");
    or_throw(moved);
}

}  // namespace ec::apps

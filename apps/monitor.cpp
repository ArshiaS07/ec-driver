// ec-monitor: what the arm is doing, for as long as somebody watches.

#include "program.hpp"

#include <ec-driver/monitor.hpp>
#include <ec-protocol/state.hpp>

#include <unistd.h>

#include <chrono>
#include <format>
#include <iostream>
#include <print>
#include <string>
#include <string_view>
#include <utility>

using namespace ec;
using namespace ec::apps;
using namespace std::chrono_literals;

namespace {

constexpr std::string_view kClearLine = "\r\033[K";  // ECMA-48: EL, erase in line

std::string_view name_of(Activity activity) {
    switch (activity) {
    case Activity::still:
        return "still";
    case Activity::paused:
        return "paused";
    case Activity::emergency_stop:
        return "emergency stop";
    case Activity::moving:
        return "moving";
    case Activity::alarm:
        return "alarm";
    case Activity::collision:
        return "collision";
    }
    std::unreachable();
}

std::string_view name_of(Key key) {
    switch (key) {
    case Key::teach:
        return "teach";
    case Key::play:
        return "play";
    case Key::remote:
        return "remote";
    }
    std::unreachable();
}

/// A row of the table: what changes now and then.
std::string row(const State& state) {
    return std::format("{:16}{:8}{:8}{}", name_of(state.activity), name_of(state.key),
                       state.servos_on ? "on" : "off", state.synchronised ? "yes" : "no");
}

/// What changes all the time.
std::string places(const State& state) {
    const Joints joints = state.commanded / kDegree;
    const Eigen::Vector3d flange = state.flange.translation() / kMillimetre;
    return std::format(
        "J {:.2f} {:.2f} {:.2f} {:.2f} {:.2f} {:.2f} °   x {:.1f} y {:.1f} z {:.1f} mm", joints[0],
        joints[1], joints[2], joints[3], joints[4], joints[5], flange.x(), flange.y(), flange.z());
}

void watch(const std::string& address) {
    const Monitor monitor = or_throw(Monitor::connect(address));
    const StopSignals signals;
    const auto begin = std::chrono::steady_clock::now();
    const bool on_a_screen = ::isatty(STDOUT_FILENO) != 0;

    std::println("{:>9}  {:16}{:8}{:8}{}", "time", "doing", "key", "servos", "synchronised");
    for (std::string shown;;) {
        const auto differs = [&](const State& now) { return row(now) != shown; };
        const auto state = monitor.wait_for(differs, signals.token(), 100ms);
        if (state) {
            shown = row(*state);
            const Seconds time = std::chrono::steady_clock::now() - begin;
            std::println("{}{:7.2f} s  {}", on_a_screen ? kClearLine : "", time.count(), shown);
        } else if (state.error().kind != Error::Kind::timeout) {
            std::println("");
            if (state.error().kind == Error::Kind::stopped) {
                return;
            }
            throw std::runtime_error(state.error().message);
        } else if (on_a_screen) {
            std::cout << kClearLine << places(or_throw(monitor.latest())) << std::flush;
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Shows what the arm is doing until Ctrl-C. It only listens.", "ec-monitor"};
    std::string address;
    add_address(app, address);
    return run(app, argc, argv, [&] { watch(address); });
}

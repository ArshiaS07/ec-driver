#include "files.hpp"

#include "program.hpp"

#include <ec-arm/arm_file.hpp>
#include <ec-arm/path_file.hpp>

#include <algorithm>
#include <format>
#include <fstream>
#include <iterator>
#include <optional>
#include <ranges>
#include <stdexcept>

namespace ec::apps {
namespace {

/// What `parse` makes of the text of the file.
auto read(const std::string& file, const auto& parse) {
    std::ifstream stream(file);
    if (!stream) {
        throw std::runtime_error(std::format("{} cannot be read", file));
    }
    const std::string text(std::istreambuf_iterator<char>(stream), {});
    return or_throw(parse(text).transform_error(
        [&](const std::string& why) { return std::format("{}: {}", file, why); }));
}

/// The path at so many percent of its speed.
std::vector<Waypoint> slowed(std::span<const Waypoint> path, int percent) {
    std::vector<Waypoint> all(path.begin(), path.end());
    for (Waypoint& waypoint : all) {
        waypoint.time *= 100.0 / percent;
    }
    return all;
}

}  // namespace

std::vector<Waypoint> read_path(const std::string& file) {
    return read(file, parse_path);
}

Arm read_arm(const std::string& file) {
    return read(file, parse_arm);
}

std::string summary(std::span<const Waypoint> path) {
    double length = 0;
    for (const auto& [from, to] : path | std::views::adjacent<2>) {
        length += (to.flange.translation() - from.flange.translation()).norm();
    }
    return std::format("{} points, {:.2f} m in {:.1f} s", path.size(), length,
                       path.empty() ? 0 : path.back().time.count());
}

std::string table(const Trajectory& trajectory, const Limits& limits) {
    Joints lowest = trajectory.start(), highest = lowest, fastest = Joints::Zero();
    for (const auto& [last, next] : trajectory.points() | std::views::adjacent<2>) {
        lowest = lowest.cwiseMin(next.joints);
        highest = highest.cwiseMax(next.joints);
        fastest = fastest.cwiseMax((next.joints - last.joints).cwiseAbs() /
                                   Seconds(next.time - last.time).count());
    }
    std::string text = "      lowest   highest   fastest   can do\n";
    for (int i = 0; i < 6; ++i) {
        text += std::format("J{}  {:7.1f}°  {:7.1f}°  {:5.1f}°/s  {:3.0f}°/s\n", i + 1,
                            lowest[i] / kDegree, highest[i] / kDegree, fastest[i] / kDegree,
                            limits.speed[i] / kDegree);
    }
    return text;
}

Trajectory planned(const Arm& arm, std::span<const Waypoint> path, const Joints& near) {
    auto trajectory = plan(arm, path, near);
    if (trajectory) {
        return *std::move(trajectory);
    }
    std::string why = "the arm cannot follow the path, " + describe(trajectory.error());
    const auto fits = [&](int percent) {
        return plan(arm, slowed(path, percent), near).has_value();
    };
    const auto speeds = std::views::iota(1, 20) | std::views::reverse |
                        std::views::transform([](int i) { return 5 * i; });
    if (const auto speed = std::ranges::find_if(speeds, fits); speed != speeds.end()) {
        why += std::format(". At {} % of its speed it could", *speed);
    }
    throw std::runtime_error(why);
}

}  // namespace ec::apps

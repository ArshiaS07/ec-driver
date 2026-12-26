#include "files.hpp"

#include "program.hpp"

#include <ec-arm/arm_file.hpp>
#include <ec-arm/frames_file.hpp>
#include <ec-arm/path_file.hpp>

#include <Eigen/Geometry>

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

Frames read_frames(const std::string& file) {
    return file.empty() ? Frames{} : read(file, parse_frames);
}

std::string summary(std::span<const Waypoint> path, const Frames& frames) {
    if (path.empty()) {
        return "0 points";
    }
    double length = 0;
    for (const auto& [from, to] : path | std::views::adjacent<2>) {
        length += (to.pose.translation() - from.pose.translation()).norm();
    }
    Eigen::AlignedBox3d room;
    for (const Waypoint& waypoint : path) {
        room.extend(frames.work * waypoint.pose.translation());
    }
    const Eigen::Vector3d lowest = room.min() / kMillimetre, highest = room.max() / kMillimetre;
    return std::format("{} points, {:.2f} m in {:.1f} s\n"
                       "between x {:.0f} and {:.0f}, y {:.0f} and {:.0f}, z {:.0f} and {:.0f} mm, "
                       "seen from the base",
                       path.size(), length, path.back().time.count(), lowest.x(), highest.x(),
                       lowest.y(), highest.y(), lowest.z(), highest.z());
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

Trajectory planned(const Arm& arm, std::span<const Waypoint> path, const Joints& from,
                   const Frames& frames) {
    auto trajectory = plan(arm, path, from, frames);
    if (trajectory) {
        return *std::move(trajectory);
    }
    std::string why = "the arm cannot follow the path, " + describe(trajectory.error());
    const auto fits = [&](int percent) {
        return plan(arm, slowed(path, percent), from, frames).has_value();
    };
    const auto speeds = std::views::iota(1, 20) | std::views::reverse |
                        std::views::transform([](int i) { return 5 * i; });
    if (const auto speed = std::ranges::find_if(speeds, fits); speed != speeds.end()) {
        why += std::format(". At {} % of its speed it could", *speed);
    }
    throw std::runtime_error(why);
}

}  // namespace ec::apps

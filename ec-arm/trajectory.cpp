#include <ec-arm/trajectory.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <functional>
#include <numbers>
#include <optional>
#include <ranges>

namespace ec {
namespace {

using Reason = PlanError::Reason;

// Joints that move evenly move the tool on an arc. On an arm of 0.8 m, a step of 3 mm keeps it
// within 0.002 mm of the straight line (chord^2 / 8 r).
constexpr double kStep = 0.003;        // m
constexpr double kTurn = 1 * kDegree;  // rad

// In one such step a joint turns by a degree or two. Only where the arm has to fold over, or passes
// the wrist in line, does one turn this far.
constexpr double kFold = 10 * kDegree;  // rad

constexpr Seconds kPeriod{0.02};  // between two points of a trajectory

std::optional<PlanError> first_mistake(std::span<const Waypoint> path) {
    if (path.size() < 2) {
        return PlanError{Reason::too_short};
    }
    if (path.front().time != Seconds::zero()) {
        return PlanError{Reason::out_of_order};
    }
    const auto unordered =
        std::ranges::adjacent_find(path, std::ranges::greater_equal{}, &Waypoint::time);
    if (unordered != path.end()) {
        return PlanError{Reason::out_of_order, unordered->time};
    }
    return std::nullopt;
}

/// The path with waypoints added between those that are more than a step apart. Its own stay as they
/// are, so a pause is still the same pose twice.
std::vector<Waypoint> filled(std::span<const Waypoint> path, const Eigen::Isometry3d& tool) {
    // When the tool turns, the flange at its other end goes around it, and no farther than a step.
    const double turn = std::min(kTurn, kStep / tool.translation().norm());
    std::vector<Waypoint> all{path.front()};
    for (const auto& [from, to] : path | std::views::adjacent<2>) {
        const Eigen::Vector3d way = to.pose.translation() - from.pose.translation();
        const Eigen::Quaterniond begin(from.pose.linear()), end(to.pose.linear());
        const double steps = std::max(way.norm() / kStep, begin.angularDistance(end) / turn);
        for (int i = 1; i < steps; ++i) {
            const double share = i / std::ceil(steps);
            all.push_back({from.time + share * (to.time - from.time),
                           Eigen::Translation3d(from.pose.translation() + share * way) *
                               begin.slerp(share, end)});
        }
        all.push_back(to);
    }
    return all;
}

/// Where the flange is while the tool is on the path, seen from the base. Between two waypoints it
/// goes on a curve when the tool goes straight and turns, so they have to be close together already.
std::vector<Waypoint> of_the_flange(std::vector<Waypoint> path, const Frames& frames) {
    const Eigen::Isometry3d flange = frames.tool.inverse();  // seen from the tool
    for (Waypoint& waypoint : path) {
        waypoint.pose = frames.work * waypoint.pose * flange;
    }
    return path;
}

/// The same position of the arm, with every joint on the turn that is nearest to `reference`.
Joints nearest_turn(const Joints& joints, const Joints& reference) {
    constexpr double kWholeTurn = 2 * std::numbers::pi;
    return joints + kWholeTurn * ((reference - joints) / kWholeTurn).array().round().matrix();
}

double farthest_joint(const Joints& from, const Joints& to) {
    return (to - from).cwiseAbs().maxCoeff();
}

std::expected<std::vector<JointPoint>, PlanError>
solved(const Geometry& geometry, std::span<const Waypoint> path, const Joints& from) {
    std::vector<JointPoint> points;
    points.reserve(path.size());
    for (const auto& [time, flange] : path) {
        const Joints& last = points.empty() ? from : points.back().joints;
        auto postures = inverse(geometry, flange);
        if (postures.empty()) {
            return std::unexpected(PlanError{Reason::out_of_reach, time});
        }
        std::ranges::for_each(postures, [&](Joints& way) { way = nearest_turn(way, last); });
        const Joints next = std::ranges::min(postures, {}, std::bind_front(farthest_joint, last));
        if (!points.empty() && farthest_joint(last, next) > kFold) {
            return std::unexpected(PlanError{Reason::other_posture, time});
        }
        points.push_back({time, next});
    }
    return points;
}

Joints mean_speed(const JointPoint& from, const JointPoint& to) {
    return (to.joints - from.joints) / (to.time - from.time).count();
}

/// `speed` on the side of `mean` and at most three times it. Where this holds at both ends of a
/// piece, the cubic between them stays between them (Fritsch and Carlson 1980).
Joints calmed(const Joints& speed, const Joints& mean) {
    return speed.cwiseMin(3 * mean.cwiseMax(0)).cwiseMax(3 * mean.cwiseMin(0));
}

/// The speeds at the points: those of the parabola through a point and its two neighbours, calmed.
/// So a joint never swings past a point, not even where a slow piece follows a quick one, and it
/// rests at a pause. The arm also rests at both ends.
std::vector<Joints> speeds(std::span<const JointPoint> points) {
    std::vector<Joints> speed(points.size(), Joints::Zero());
    for (std::size_t i = 1; i + 1 < points.size(); ++i) {
        const Joints before = mean_speed(points[i - 1], points[i]);
        const Joints after = mean_speed(points[i], points[i + 1]);
        const double share =
            (points[i].time - points[i - 1].time) / (points[i + 1].time - points[i - 1].time);
        speed[i] = calmed(calmed((1 - share) * before + share * after, before), after);
    }
    return speed;
}

/// The joints every 20 ms, on cubic pieces through all points (Hermite).
std::vector<JointPoint> sampled(std::span<const JointPoint> points) {
    const auto speed = speeds(points);
    const Seconds end = points.back().time;
    const int steps = std::max(2, static_cast<int>(std::round(end / kPeriod)));
    std::vector<JointPoint> samples;
    samples.reserve(static_cast<std::size_t>(steps) + 1);
    std::size_t i = 0;
    for (int k = 0; k <= steps; ++k) {
        const Seconds time = k == steps ? end : end * k / steps;
        while (i + 2 < points.size() && points[i + 1].time <= time) {
            ++i;
        }
        const JointPoint& from = points[i];
        const JointPoint& to = points[i + 1];
        const Seconds piece = to.time - from.time;
        const double u = (time - from.time) / piece, v = 1 - u, h = piece.count();
        samples.push_back({time, v * v * (1 + 2 * u) * from.joints +
                                     u * u * (1 + 2 * v) * to.joints +
                                     h * u * v * (v * speed[i] - u * speed[i + 1])});
    }
    return samples;
}

/// The first joint for which `broken` says yes.
std::optional<std::size_t> which_joint(std::predicate<Eigen::Index> auto broken) {
    const auto all = std::views::iota(Eigen::Index{0}, Joints::RowsAtCompileTime);
    const auto found = std::ranges::find_if(all, broken);
    return found == all.end() ? std::nullopt : std::optional<std::size_t>(*found);
}

std::expected<std::vector<JointPoint>, PlanError> checked(const Limits& limits,
                                                          std::vector<JointPoint> points) {
    const auto above = [](const Joints& value, const Joints& limit) {
        return which_joint([&](Eigen::Index j) { return std::abs(value[j]) > limit[j]; });
    };
    for (const auto& [time, joints] : points) {
        const auto outside = which_joint([&](Eigen::Index j) {
            return joints[j] < limits.lowest[j] || joints[j] > limits.highest[j];
        });
        if (outside) {
            return std::unexpected(PlanError{Reason::joint_limit, time, *outside});
        }
    }
    for (const auto& [from, to] : points | std::views::adjacent<2>) {
        if (const auto joint = above(mean_speed(from, to), limits.speed)) {
            return std::unexpected(PlanError{Reason::too_fast, from.time, *joint});
        }
    }
    const Seconds step = points[1].time - points[0].time;
    std::vector<JointPoint> resting{{-step, points.front().joints}};  // as before it starts
    resting.append_range(points);
    resting.push_back({points.back().time + step, points.back().joints});  // and after it ends
    for (const auto& [before, now, after] : resting | std::views::adjacent<3>) {
        const Joints change = mean_speed(now, after) - mean_speed(before, now);
        const double time = (after.time - before.time).count() / 2;
        if (const auto joint = above(change / time, limits.acceleration)) {
            return std::unexpected(PlanError{Reason::too_sudden, now.time, *joint});
        }
    }
    return points;
}

}  // namespace

std::string describe(const PlanError& error) {
    const std::string when = std::format("at {:.2f} s ", error.at.count());
    const std::string joint = std::format("J{} ", error.joint + 1);
    switch (error.reason) {
    case Reason::too_short:
        return "there have to be two waypoints at least";
    case Reason::out_of_order:
        return when + "the times stop to increase, or they do not begin at 0";
    case Reason::out_of_reach:
        return when + "it is out of reach";
    case Reason::other_posture:
        return when + "the arm would have to fold over into another posture";
    case Reason::joint_limit:
        return when + joint + "would go beyond its end";
    case Reason::too_fast:
        return when + joint + "would have to turn faster than it can";
    case Reason::too_sudden:
        return when + joint + "would have to change its speed too suddenly";
    }
    std::unreachable();
}

Arm ec66() {
    const Joints speed = kDegree * Joints{150, 150, 190, 260, 260, 260};
    const Joints turn = kDegree * Joints{360, 360, 160, 360, 360, 360};
    return {.geometry = {0.096, 0.418, 0.398, 0.122, 0.098, 0.089},
            .limits = {.lowest = -turn,
                       .highest = turn,
                       .speed = speed,
                       .acceleration = speed / Seconds(0.5).count()}};
}

std::expected<Trajectory, PlanError> plan(const Arm& arm, std::span<const Waypoint> path,
                                          const Joints& from, const Frames& frames) {
    if (const auto mistake = first_mistake(path)) {
        return std::unexpected(*mistake);
    }
    return solved(arm.geometry, of_the_flange(filled(path, frames.tool), frames), from)
        .transform(sampled)
        .and_then([&](auto points) { return checked(arm.limits, std::move(points)); })
        .transform([](auto points) { return Trajectory(std::move(points)); });
}

}  // namespace ec

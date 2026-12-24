// From a path of the flange to the joints that follow it.
#pragma once

#include <ec-arm/arm.hpp>

#include <Eigen/Geometry>

#include <chrono>
#include <cstdint>
#include <expected>
#include <span>
#include <utility>
#include <vector>

namespace ec {

using Seconds = std::chrono::duration<double>;

/// Where the flange is to be, and when. Between two of them it goes straight and turns evenly. The
/// same pose twice is a pause.
struct Waypoint {
    Seconds time;  ///< since the start
    Eigen::Isometry3d flange;
};

struct JointPoint {
    Seconds time;
    Joints joints;
};

/// Why the arm cannot follow a path.
struct PlanError {
    enum class Reason : std::uint8_t {
        too_short,      ///< fewer than two waypoints
        out_of_order,   ///< the times do not begin at 0, or do not increase
        out_of_reach,   ///< no joints put the flange there
        other_posture,  ///< the arm would have to fold over to go on
    };

    Reason reason;
    Seconds at{};  ///< where on the path
};

/// The joints every 20 ms, from rest to rest. Only plan() makes one.
class Trajectory {
public:
    std::span<const JointPoint> points() const { return points_; }  ///< at least three
    Seconds duration() const { return points_.back().time; }
    const Joints& start() const { return points_.front().joints; }

private:
    explicit Trajectory(std::vector<JointPoint> points) : points_(std::move(points)) {}

    friend std::expected<Trajectory, PlanError>
    plan(const Geometry& arm, std::span<const Waypoint> path, const Joints& near);

    std::vector<JointPoint> points_;
};

/// The way along the path. The flange passes every waypoint in time, at a steady speed in between,
/// and rests at both ends and at every pause. No joint swings past a waypoint. Of the postures that
/// are possible at the start it takes the one nearest to `near`, and stays in it.
std::expected<Trajectory, PlanError> plan(const Geometry& arm, std::span<const Waypoint> path,
                                          const Joints& near);

}  // namespace ec

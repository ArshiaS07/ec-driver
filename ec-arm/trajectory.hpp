// From a path of the tool to the joints that follow it, checked before anything moves.
#pragma once

#include <ec-arm/arm.hpp>

#include <Eigen/Geometry>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <span>
#include <string>
#include <utility>
#include <vector>

namespace ec {

using Seconds = std::chrono::duration<double>;

/// What the joints may do. The room around the arm may ask for less than the arm is built for.
struct Limits {
    Joints lowest, highest;  ///< rad
    Joints speed;            ///< rad/s
    Joints acceleration;     ///< rad/s^2
};

/// All that planning has to know of an arm.
struct Arm {
    Geometry geometry;
    Limits limits;
};

/// An EC66 as it is drawn (user manual 3.1.2.2), with the speeds of its data sheet. A real arm is off
/// by up to a millimetre per length. The joints turn once around in each direction, but J3 by 160
/// degrees as in the maker's own model for ROS. Nobody says how quickly a joint may change its
/// speed: here it takes half a second to the highest.
Arm ec66();

/// Which thing a path moves, and from where it is seen. Without them it is the flange, seen from the
/// base of the arm.
struct Frames {
    Eigen::Isometry3d tool = Eigen::Isometry3d::Identity();  ///< seen from the flange
    Eigen::Isometry3d work = Eigen::Isometry3d::Identity();  ///< seen from the base
};

/// Where the tool is to be, and when. Between two of them it goes straight and turns evenly. The same
/// pose twice is a pause.
struct Waypoint {
    Seconds time;            ///< since the start
    Eigen::Isometry3d pose;  ///< of the tool, seen from the work frame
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
        out_of_reach,   ///< no joints put the tool there
        other_posture,  ///< the arm would have to fold over to go on
        joint_limit,    ///< a joint would go beyond its end
        too_fast,       ///< a joint would have to turn faster than it can
        too_sudden,     ///< a joint would have to change its speed faster than it may
    };

    Reason reason;
    Seconds at{};           ///< where on the path
    std::size_t joint = 0;  ///< which one, for the last three reasons; 0 is J1
};

/// In words for a person, such as "at 8.42 s J2 would have to turn faster than it can".
std::string describe(const PlanError& error);

/// The joints every 20 ms, from rest to rest, within the limits of the arm. Only plan() makes one, so
/// whoever holds a trajectory holds a checked one.
class Trajectory {
public:
    std::span<const JointPoint> points() const { return points_; }  ///< at least three
    Seconds duration() const { return points_.back().time; }
    const Joints& start() const { return points_.front().joints; }

private:
    explicit Trajectory(std::vector<JointPoint> points) : points_(std::move(points)) {}

    friend std::expected<Trajectory, PlanError> plan(const Arm& arm, std::span<const Waypoint> path,
                                                     const Joints& from, const Frames& frames);

    std::vector<JointPoint> points_;
};

/// The way along the path. The tool passes every waypoint in time, at a steady speed in between,
/// and rests at both ends and at every pause. No joint swings past a waypoint. Of the postures that
/// are possible at the start it takes the one nearest to `from`, and stays in it.
std::expected<Trajectory, PlanError> plan(const Arm& arm, std::span<const Waypoint> path,
                                          const Joints& from, const Frames& frames = {});

}  // namespace ec

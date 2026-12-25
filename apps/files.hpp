// The files that a person gives to ec-plan and ec-play, and what their plan looks like.
#pragma once

#include <ec-arm/trajectory.hpp>

#include <span>
#include <string>
#include <vector>

namespace ec::apps {

// An exception with the name of the file if it cannot be read, or if something in it is wrong.
std::vector<Waypoint> read_path(const std::string& file);
Arm read_arm(const std::string& file);
Frames read_frames(const std::string& file);  ///< without a name the flange, seen from the base

/// How long the path is, and between which places the tool goes, seen from the base.
std::string summary(std::span<const Waypoint> path, const Frames& frames);

/// A line for every joint: between which angles it turns, how fast at most, and how fast it could.
std::string table(const Trajectory& trajectory, const Limits& limits);

/// The trajectory. If there is none, an exception says why, and at which speed there would be one.
Trajectory planned(const Arm& arm, std::span<const Waypoint> path, const Joints& near,
                   const Frames& frames);

}  // namespace ec::apps

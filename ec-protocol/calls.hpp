// The calls that this repository needs, with their sections in the SDK manual, Ver3.11.2.
//
// They take and give metres, radians and seconds. The controller's millimetres, degrees and percent
// stay inside.
#pragma once

#include <ec-arm/arm.hpp>
#include <ec-arm/trajectory.hpp>
#include <ec-protocol/call.hpp>

#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <string>
#include <string_view>

namespace ec::calls {

/// 2.2.1.2: on opens the brakes, off closes them.
Command switch_servos(bool on);

/// 2.2.1.3: the servos take over the positions of the encoders. All brakes have to be open.
Command synchronise();

/// 2.2.1.4
Command clear_alarm();

/// 2.2.2.22: a user frame of the pendant, seen from the base. Its number is 0 to 7.
Question<Eigen::Isometry3d> user_frame(int number);

/// 2.2.2.25: a tool of the pendant, seen from the flange. Its number is 0 to 7.
Question<Eigen::Isometry3d> tool(int number);

/// 2.2.2.29: a length of this very arm. `index` 0 to 7 is d1 to d8 of the user manual's figure 12-13.
Question<double> length(int index);

/// 2.2.2.34: how fast the arm moves when a program drives it, as a part of the whole. The slider on
/// the pendant sets it at play and remote. The one at teach is another.
Question<double> speed_override();

/// 2.2.2.35
Command clear_collision();

/// 2.2.2.56: the numbers of the last five alarms, as the controller writes them.
Question<std::string> last_alarms();

/// 2.2.8.1: the version of the controller's software, such as "V3.15.3" with its quotation marks.
Question<std::string> version();

/// 2.2.11.1: whether all brakes are open. They close in an emergency stop.
Question<bool> brakes_open();

/// 2.2.3.1: every joint turns by its own way, and all arrive together. `speed` is a part of the
/// highest, from 0.0001 to 1.
Command move_joints(const Joints& to, double speed);

/// 2.2.3.9: ends what move_joints() began.
Command stop();

/// 2.2.9.1: announces a path of so many points, three at least.
Command start_upload(std::size_t points, const Joints& first);

/// 2.2.9.2: the next point. The first one is at 0 s, and the times increase.
Command add_point(const JointPoint& point);

/// 2.2.9.3
Command end_upload();

/// 2.2.9.4: whether as many points have come as announced, all of them good.
Command check_upload();

/// 2.2.9.5: drives along the uploaded path of so many points, at its own pace. The arm has to be at the
/// first one.
Command start_trajectory(std::size_t points);

/// 2.2.9.8: ends what start_trajectory() began.
Command stop_trajectory();

}  // namespace ec::calls

namespace ec {

/// The arm that calls::length(0) to calls::length(7) belong to.
Geometry to_geometry(const std::array<double, 8>& lengths);

/// Whether a call of the manual changes nothing. Its name tells. Every other one changes something, or
/// moves the arm.
bool only_asks(std::string_view method);

}  // namespace ec

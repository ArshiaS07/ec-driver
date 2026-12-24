// The calls that this repository needs, with their sections in the SDK manual, Ver3.11.2.
//
// They take and give metres, radians and seconds. The controller's millimetres, degrees and percent
// stay inside.
#pragma once

#include <ec-arm/arm.hpp>
#include <ec-arm/trajectory.hpp>
#include <ec-protocol/call.hpp>

#include <cstddef>

namespace ec::calls {

/// 2.2.1.2: on opens the brakes, off closes them.
Command switch_servos(bool on);

/// 2.2.1.3: the servos take over the positions of the encoders.
Command synchronise();

/// 2.2.1.4
Command clear_alarm();

/// 2.2.2.29: a length of this very arm, `index` from 0 to 11. 0 is d1 of Geometry. The manual does
/// not say what the others are.
Question<double> length(int index);

/// 2.2.2.35
Command clear_collision();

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

/// 2.2.9.5: drives along the uploaded path, at its own pace. The arm has to be at its first point.
Command start_trajectory();

/// 2.2.9.8: ends what start_trajectory() began.
Command stop_trajectory();

}  // namespace ec::calls

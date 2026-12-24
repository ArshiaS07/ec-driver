// A motion as a value, and what has to be sent for it.
#pragma once

#include <ec-arm/arm.hpp>
#include <ec-arm/trajectory.hpp>
#include <ec-protocol/call.hpp>

#include <variant>
#include <vector>

namespace ec {

/// Every joint turns by its own way, and all arrive together. For the way to the start of a path:
/// nobody has checked where the flange passes.
struct JointMove {
    Joints to;
    double speed;  ///< a part of the joints' highest, from 0.0001 to 1
};

/// A motion that ends by itself.
using Motion = std::variant<JointMove, Trajectory>;

/// What starts the motion, in this order. The controller has to confirm each one before the next
/// goes out: once a burst jammed it until its power was switched off.
std::vector<Command> commands(const Motion& motion);

/// What ends it before its time.
Command stop(const Motion& motion);

}  // namespace ec

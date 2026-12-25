// What the controller tells about the arm, 118 times a second.
//
// docs/controller.md says what its numbers turned out to be.
#pragma once

#include <ec-arm/arm.hpp>

#include <Eigen/Geometry>

#include <chrono>
#include <cstdint>

namespace ec {

/// The controller's own clock, hours away from the time of day. As std::chrono::local_t it only keeps
/// its times apart from those of other clocks. Nobody can ask it for the time.
struct ControllerClock {};

using ControllerTime = std::chrono::time_point<ControllerClock, std::chrono::milliseconds>;

/// What the arm is doing. The numbers are the controller's (2.2.2.1).
enum class Activity : std::uint8_t { still, paused, emergency_stop, moving, alarm, collision };

/// The key switch on the pendant. A program can move the arm only in `remote`.
enum class Key : std::uint8_t { teach, play, remote };

struct State {
    ControllerTime time;

    Joints commanded;          ///< rad, where the controller wants the joints. No measurement
    Eigen::Isometry3d flange;  ///< m, in the frame of the base. At most 1 ms off `commanded`
    Joints speed;              ///< rad/s, of the motors, about 22 ms after the command, no sign

    Activity activity;
    Key key;
    bool servos_on;     ///< the brakes are released
    bool synchronised;  ///< the servos have the positions of the encoders
};

}  // namespace ec

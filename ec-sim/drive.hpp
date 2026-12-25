// The simulated arm on its way: where its joints are at any moment.
#pragma once

#include <ec-arm/arm.hpp>
#include <ec-arm/trajectory.hpp>

#include <chrono>
#include <functional>
#include <optional>
#include <vector>

namespace ec::sim {

using Time = std::chrono::steady_clock::time_point;

/// How the arm comes to a stand: first it goes on as before, and then the speed goes down evenly.
struct Braking {
    std::chrono::milliseconds lag{}, ramp{};
};

/// The way is fixed. Braking changes only how fast the arm goes along it.
class Drive {
public:
    using Way = std::function<Joints(Seconds)>;  ///< the joints after so much of the way

    Drive(Way way, Seconds length, Time begin);

    Joints joints(Time now) const;  ///< also before the beginning and after the end
    bool moving(Time now) const;

    /// An arm that has not begun never does. While it brakes, or stands, this changes nothing.
    void brake(Time now, const Braking& how);
    void go_on(Time now);  ///< from where it stands

private:
    Seconds covered(Time now) const;

    Way way_;
    Seconds length_;
    Seconds before_{};  ///< covered before begin_
    Time begin_;
    std::optional<Time> brake_;  ///< when the speed begins to go down
    Seconds ramp_{};
};

/// The way from rest to rest with all joints arriving together. None turns faster, or changes its
/// speed faster, than `share` of what the limits allow.
Drive joint_move(const Joints& from, const Joints& to, double share, const Limits& limits,
                 Time begin);

/// The way through these points, straight from one to the next, at `rate` times their pace.
Drive along(std::vector<JointPoint> points, double rate, Time begin);

}  // namespace ec::sim

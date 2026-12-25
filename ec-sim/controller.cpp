#include <ec-sim/controller.hpp>

#include <algorithm>
#include <functional>
#include <utility>

namespace ec::sim {
namespace {

using namespace std::chrono_literals;

/// How long after the command the motors turn (docs/controller.md).
constexpr auto kMotorDelay = 21ms;

/// From clearing the alarm of an emergency stop until all brakes are open: 4.0 to 4.2 s once, and 4.0
/// to 4.5 s another time.
constexpr auto kOpening = 4200ms;

// Nobody has measured these on the real one. A program must not count on them being 0.
constexpr auto kSwitching = 100ms;  // from the call until the state shows the servos on, or off
constexpr auto kStarting = 20ms;    // from the call until the arm moves

/// How near each joint has to be to the first point of a path. The real one took 0.0004 degrees and
/// refused 0.0046.
constexpr double kThere = 0.0005 * kDegree;

}  // namespace

Joints Controller::upright() {
    return kDegree * Joints{0, -90, 0, -90, 90, 0};
}

Controller::Controller(Arm arm, const Joints& joints)
    : arm_(std::move(arm)), drive_([joints](Seconds) { return joints; }, Seconds(0), Time{}) {
}

State Controller::state(Time now) const {
    const Joints commanded = drive_.joints(now);
    const Joints before = drive_.joints(now - kMotorDelay - 1ms);
    const Joints after = drive_.joints(now - kMotorDelay);
    return {
        .time =
            ControllerTime(std::chrono::floor<std::chrono::milliseconds>(now.time_since_epoch())),
        .commanded = commanded,
        .flange = forward(arm_.geometry, commanded),
        .speed = (after - before).cwiseAbs() / Seconds(1ms).count(),
        .activity = activity(now),
        .key = key_,
        .servos_on = servos_.at(now),
        .synchronised = synchronised_.at(now),
    };
}

Activity Controller::activity(Time now) const {
    if (emergency_stop_) {
        return Activity::emergency_stop;
    }
    if (collision_) {
        return Activity::collision;
    }
    if (alarm_) {
        return Activity::alarm;
    }
    if (drive_.moving(now)) {
        return Activity::moving;
    }
    return paused_ ? Activity::paused : Activity::still;
}

bool Controller::ready(Time now) const {
    return key_ == Key::remote && servos_.at(now) && activity(now) == Activity::still;
}

Done Controller::switch_servos(bool on, Time now) {
    if (emergency_stop_ || alarm_ || (on && collision_)) {
        return std::unexpected("Failed to set servo state value, robot is not in stop state.");
    }
    if (on && !synchronised_.at(now)) {
        return std::unexpected(
            "Failed to set servo state value, robot is not sync, please sync first.");
    }
    if (servos_.wanted() != on) {
        servos_.turn(on, now, kSwitching);
        drive_.brake(now);
        paused_ = false;
    }
    return {};
}

Done Controller::synchronise(Time now) {
    if (emergency_stop_ || alarm_ || !brakes_open(now)) {
        return std::unexpected("Failed to sync motor status, the brake of robot is not opened.");
    }
    synchronised_.turn(true, now, kSwitching);
    return {};
}

Done Controller::clear_alarm(Time now) {
    if (emergency_stop_) {
        return std::unexpected("Failed to clear alarm, the emergency stop is pressed.");
    }
    alarm_ = false;
    if (!brakes_open_.wanted()) {
        brakes_open_.turn(true, now, kOpening);
    }
    return {};
}

void Controller::start(Drive drive, bool trajectory) {
    drive_ = std::move(drive);
    on_trajectory_ = trajectory;
}

Done Controller::move_joints(const Joints& to, double speed, Time now) {
    if (!ready(now)) {
        return std::unexpected("Current status not allowed moveByJoint");
    }
    start(joint_move(drive_.joints(now), to, speed, arm_.limits, now + kStarting), false);
    return {};
}

void Controller::stop(Time now) {
    if (!on_trajectory_) {
        drive_.brake(now);
        paused_ = false;
    }
}

Done Controller::start_upload(std::size_t points, Time now) {
    if (!ready(now)) {
        return std::unexpected("Current status not allowed start_push_pos");
    }
    announced_ = points;
    points_.clear();
    return {};
}

Done Controller::add_point(const JointPoint& point) {
    if (announced_ == 0) {
        return std::unexpected("Current status not allowed push_pos");
    }
    points_.push_back(point);
    return {};
}

Done Controller::end_upload() const {
    if (announced_ == 0) {
        return std::unexpected("execute start_push_pos first and give correct data");
    }
    return {};
}

std::expected<Upload, std::string_view> Controller::check_upload(Time now) const {
    if (!servos_.at(now)) {
        return std::unexpected("Current status not allowed check trajectory");
    }
    if (points_.empty() || points_.size() != announced_) {
        return Upload::wrong_count;
    }
    const bool in_order = std::ranges::adjacent_find(points_, std::ranges::greater_equal{},
                                                     &JointPoint::time) == points_.end();
    return points_.front().time == Seconds(0) && in_order ? Upload::good : Upload::wrong_times;
}

Done Controller::start_trajectory(double rate, Time now) {
    if (!ready(now) || check_upload(now) != Upload::good) {
        return std::unexpected("Current status not allowed start_trajectory");
    }
    if ((points_.front().joints - drive_.joints(now)).cwiseAbs().maxCoeff() > kThere) {
        return std::unexpected("current position does not coincide with the track start point");
    }
    start(along(points_, rate, now + kStarting), true);
    return {};
}

void Controller::stop_trajectory(Time now) {
    if (on_trajectory_) {
        drive_.brake(now);
        paused_ = false;
    }
}

void Controller::turn_key(Key key, Time now) {
    key_ = key;
    if (key != Key::remote) {
        drive_.brake(now);
        paused_ = false;
    }
}

void Controller::pause(Time now) {
    if (drive_.moving(now)) {
        drive_.brake(now);
        paused_ = true;
    }
}

void Controller::go_on(Time now) {
    if (std::exchange(paused_, false)) {
        drive_.go_on(now);
    }
}

void Controller::press_emergency_stop(Time now) {
    raise_alarm(now);
    emergency_stop_ = true;
    synchronised_.turn(false, now);
    brakes_open_.turn(false, now);
}

void Controller::release_emergency_stop() {
    emergency_stop_ = false;
}

void Controller::collide(Time now) {
    drive_.brake(now);
    paused_ = false;
    collision_ = true;
}

void Controller::raise_alarm(Time now) {
    drive_.brake(now);
    paused_ = false;
    alarm_ = true;
    servos_.turn(false, now);
}

}  // namespace ec::sim

#include <ec-sim/controller.hpp>

#include <algorithm>
#include <functional>
#include <utility>

namespace ec::sim {
namespace {

using namespace std::chrono_literals;

// From a call until the state shows what it does, as it was with the real one (docs/controller.md).
// There the answer comes at about the same time, here it comes at once. So a program that counts on
// the answer alone fails.
constexpr auto kServosOn = 110ms;      // 35 to 180 ms
constexpr auto kServosOff = 10ms;      // 9 ms most often, 106 ms once
constexpr auto kSynchronising = 40ms;  // measured once
constexpr auto kOpening = 4200ms;      // of all brakes after an emergency stop: 4.0 to 4.5 s
constexpr auto kJointMoveAfter = 270ms;
constexpr auto kPathAfter = 10ms;  // and so much for each of its points:
constexpr auto kPathPoint = 55us;

/// How long after the command the motors turn: 22.3 to 22.9 ms.
constexpr auto kMotorDelay = 22ms;

// How the real arm came to a stand
constexpr Braking kStopping{.lag = 35ms, .ramp = 200ms};    // after 0.10 to 0.16 s of its way
constexpr Braking kWithoutKey{.lag = 100ms, .ramp = 40ms};  // its servos go off after the lag
constexpr Braking kAtOnce{};  // in a pause and in an emergency stop, seen only at 3 mm/s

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
        const auto after = on ? kServosOn : kServosOff;
        servos_.turn(on, now, after);
        drive_.brake(now, {.lag = after});  // the brakes stop it when they are off
        paused_ = false;
    }
    return {};
}

Done Controller::synchronise(Time now) {
    if (emergency_stop_ || alarm_ || !brakes_open(now)) {
        return std::unexpected("Failed to sync motor status, the brake of robot is not opened.");
    }
    synchronised_.turn(true, now, kSynchronising);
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
    start(joint_move(drive_.joints(now), to, speed * speed_, arm_.limits, now + kJointMoveAfter),
          false);
    return {};
}

void Controller::stop(Time now) {
    if (!on_trajectory_) {
        drive_.brake(now, kStopping);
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
    const auto begin = now + kPathAfter + points_.size() * kPathPoint;
    start(along(points_, rate * speed_, begin), true);
    return {};
}

void Controller::stop_trajectory(Time now) {
    if (on_trajectory_) {
        drive_.brake(now, kStopping);
        paused_ = false;
    }
}

void Controller::turn_key(Key key, Time now) {
    key_ = key;
    if (key != Key::remote) {
        drive_.brake(now, kWithoutKey);
        paused_ = false;
        servos_.turn(false, now, kWithoutKey.lag);
    }
}

void Controller::pause(Time now) {
    if (drive_.moving(now)) {
        drive_.brake(now, kAtOnce);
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
    drive_.brake(now, kAtOnce);
    paused_ = false;
    collision_ = true;
}

void Controller::raise_alarm(Time now) {
    drive_.brake(now, kAtOnce);
    paused_ = false;
    alarm_ = true;
    servos_.turn(false, now);
}

}  // namespace ec::sim

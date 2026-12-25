// A simulated controller and its arm: what it does when it is told something, and how the arm is
// doing. It knows neither the network nor a clock, the time comes with every question.
//
// It behaves as the SDK manual says and as the real one was seen to do (docs/controller.md). Where
// neither tells it does the simplest.
#pragma once

#include <ec-arm/arm.hpp>
#include <ec-arm/trajectory.hpp>
#include <ec-protocol/state.hpp>
#include <ec-sim/drive.hpp>

#include <cstddef>
#include <cstdint>
#include <expected>
#include <string_view>
#include <vector>

namespace ec::sim {

/// Nothing if the controller does what it is told, or else why not. These are the words of the real
/// one where it was heard to refuse something, and made after them elsewhere.
using Done = std::expected<void, std::string_view>;

/// What the controller found when it looked at an uploaded path. The numbers are its own (2.2.9.4).
enum class Upload : std::int8_t { good = 0, wrong_count = -1, wrong_times = -3 };

class Controller {
public:
    /// At first the servos are off, the key is at remote, and nothing is wrong.
    explicit Controller(Arm arm = ec66(), const Joints& joints = upright());

    const Arm& arm() const { return arm_; }
    State state(Time now) const;

    // What a program can tell it, or ask. That the key is at remote has been looked at before
    Done switch_servos(bool on, Time now);
    bool brakes_open(Time now) const { return brakes_open_.at(now); }
    Done synchronise(Time now);
    Done clear_alarm(Time now);
    void clear_collision() { collision_ = false; }
    double speed() const { return speed_; }
    void set_speed(double part) { speed_ = part; }  ///< of the speed of the next motions
    Done move_joints(const Joints& to, double speed, Time now);
    void stop(Time now);  ///< a joint move
    Done start_upload(std::size_t points, Time now);
    Done add_point(const JointPoint& point);
    Done end_upload() const;  ///< says nothing about mistakes in it
    std::expected<Upload, std::string_view> check_upload(Time now) const;
    Done start_trajectory(double rate, Time now);  ///< the arm has to be at its first point
    void stop_trajectory(Time now);

    // What people do, and what happens
    void turn_key(Key key, Time now);
    void pause(Time now);
    void go_on(Time now);
    void press_emergency_stop(Time now);
    void release_emergency_stop();
    void collide(Time now);
    void raise_alarm(Time now);

private:
    /// Something that may take a moment to change.
    class Switch {
    public:
        explicit Switch(bool on) : before_(on), on_(on) {}

        bool at(Time now) const { return now >= from_ ? on_ : before_; }
        bool wanted() const { return on_; }

        void turn(bool on, Time now, std::chrono::milliseconds after = {}) {
            before_ = at(now);
            on_ = on;
            from_ = now + after;
        }

    private:
        bool before_, on_;
        Time from_{};  ///< when it is as `on_` says
    };

    static Joints upright();

    Activity activity(Time now) const;
    bool ready(Time now) const;
    void start(Drive drive, bool trajectory);

    Arm arm_;
    Key key_ = Key::remote;
    Switch servos_{false}, synchronised_{true}, brakes_open_{true};
    bool emergency_stop_ = false, collision_ = false, alarm_ = false;
    bool paused_ = false;
    double speed_ = 1;

    Drive drive_;  ///< the last one, perhaps long over
    bool on_trajectory_ = false;
    std::size_t announced_ = 0;  ///< points of the last upload. 0 before the first one
    std::vector<JointPoint> points_;
};

}  // namespace ec::sim

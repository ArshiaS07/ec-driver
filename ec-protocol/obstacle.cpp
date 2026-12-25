#include <ec-protocol/calls.hpp>
#include <ec-protocol/obstacle.hpp>

#include <utility>

namespace ec {

std::vector<Obstacle> obstacles(const State& state) {
    using enum Obstacle;
    std::vector<Obstacle> all;
    const auto add_if = [&all](bool there, Obstacle obstacle) {
        if (there) {
            all.push_back(obstacle);
        }
    };
    const Activity activity = state.activity;
    add_if(activity == Activity::emergency_stop, emergency_stop);
    add_if(state.key != Key::remote, key);
    add_if(activity == Activity::moving || activity == Activity::paused, other_motion);
    add_if(activity == Activity::collision, collision);
    add_if(activity == Activity::alarm, alarm);
    add_if(!state.synchronised, not_synchronised);
    add_if(!state.servos_on, servos_off);
    return all;
}

std::optional<Command> remedy(Obstacle obstacle) {
    switch (obstacle) {
    case Obstacle::emergency_stop:
    case Obstacle::key:
    case Obstacle::other_motion:
        return std::nullopt;
    case Obstacle::collision:
        return calls::clear_collision();
    case Obstacle::alarm:
        return calls::clear_alarm();
    case Obstacle::not_synchronised:
        return calls::synchronise();
    case Obstacle::servos_off:
        return calls::switch_servos(true);
    }
    std::unreachable();
}

std::string_view describe(Obstacle obstacle) {
    switch (obstacle) {
    case Obstacle::emergency_stop:
        return "the emergency stop is pressed";
    case Obstacle::key:
        return "the key is not at remote";
    case Obstacle::other_motion:
        return "the arm is on another motion";
    case Obstacle::collision:
        return "the arm has touched something";
    case Obstacle::alarm:
        return "the controller has an alarm";
    case Obstacle::not_synchronised:
        return "the servos are not synchronised";
    case Obstacle::servos_off:
        return "the servos are off";
    }
    std::unreachable();
}

}  // namespace ec

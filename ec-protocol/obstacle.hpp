// What keeps the arm from moving, and what removes it.
#pragma once

#include <ec-protocol/call.hpp>
#include <ec-protocol/state.hpp>

#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

namespace ec {

/// In the order in which they have to go.
enum class Obstacle : std::uint8_t {
    emergency_stop,  ///< the button is pressed
    key,             ///< the key on the pendant is not at remote
    other_motion,    ///< the arm is on its way already, or pauses on it
    collision,
    alarm,
    not_synchronised,
    servos_off,
};

/// All that is in the way now, in their order. None when the arm can move.
std::vector<Obstacle> obstacles(const State& state);

/// The command that removes it. None if that takes a person.
std::optional<Command> remedy(Obstacle obstacle);

/// In words for a person, such as "the key is not at remote".
std::string_view describe(Obstacle obstacle);

}  // namespace ec

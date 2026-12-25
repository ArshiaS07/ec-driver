// What can go wrong between the PC and the arm.
#pragma once

#include <cstdint>
#include <expected>
#include <string>

namespace ec {

struct Error {
    enum class Kind : std::uint8_t {
        refused,     ///< the controller did not do what it was asked
        unexpected,  ///< an answer that is not what the manual describes
        connection,  ///< there is none, or it broke
        timeout,     ///< no answer in time, or the awaited state did not come
        not_ready,   ///< something keeps the arm from moving
        stopped,     ///< somebody asked for it
        fault,       ///< the controller stopped the arm: alarm, collision or emergency stop
    };

    Kind kind;
    std::string message;  ///< for a person
};

template <class T>
using Result = std::expected<T, Error>;

}  // namespace ec

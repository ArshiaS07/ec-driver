// What can go wrong between the PC and the controller.
#pragma once

#include <cstdint>
#include <expected>
#include <string>

namespace ec {

struct Error {
    enum class Kind : std::uint8_t {
        refused,     ///< the controller did not do what it was asked
        unexpected,  ///< an answer that is not what the manual describes
    };

    Kind kind;
    std::string message;  ///< for a person
};

template <class T>
using Result = std::expected<T, Error>;

}  // namespace ec

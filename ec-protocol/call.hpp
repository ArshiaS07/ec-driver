// A call to the controller: a line of JSON-RPC 2.0 goes out, and a line comes back (SDK manual 2).
//
// calls.hpp has the calls themselves.
#pragma once

#include <ec-protocol/error.hpp>

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace ec {

struct Request {
    std::string_view method;            ///< the controller's name for it
    std::string parameters = {};        ///< a JSON object, or empty if there are none
    std::chrono::milliseconds work{0};  ///< that the controller may need for it, if it is a lot

    bool operator==(const Request&) const = default;
};

/// Asks for a T, and changes nothing.
template <class T>
struct Question {
    Request request;
    Result<T> (*read)(const std::string& result);  ///< the T in the controller's answer
};

/// Changes something, or moves the arm.
struct Command {
    Request request;
    std::string_view done = "true";  ///< what the controller answers when it has done it

    bool operator==(const Command&) const = default;
};

/// The line to send, with its newline.
std::string to_line(const Request& request, std::int64_t id);

struct Answer {
    std::optional<std::int64_t> id;  ///< of the request. None if the controller could not read it
    Result<std::string> result;      ///< as JSON, or what the controller had against the request
};

/// Nothing if the line is no answer at all.
std::optional<Answer> to_answer(std::string_view line);

/// An error if the controller has not done it.
Result<void> confirm(const Command& command, const std::string& result);

}  // namespace ec

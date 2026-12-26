// Calls to the controller, on the connection for them.
#pragma once

#include <ec-protocol/call.hpp>
#include <ec-protocol/error.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>

namespace ec {

/// A call that is over.
struct Exchange {
    Request request;
    std::chrono::steady_clock::time_point sent, answered;  ///< or given up
    Result<std::string> result;
};

struct ClientSettings {
    std::uint16_t port = 8055;
    /// A lost packet is sent again after 1 s, and Windows tries a closed port for 2 s.
    std::chrono::milliseconds connect_within{3'000};
    std::chrono::milliseconds answer_within{5'000};  ///< besides Request::work. 0.27 s so far
    std::chrono::milliseconds overtake_after{10};    ///< an answer usually takes 1 ms

    /// Hears of every call, in the thread of the connection. It must not throw. Meant for a journal.
    std::function<void(const Exchange&)> listener = {};
};

/// Sends any call, also one that moves the arm. Robot lets a program do only what is safe to do.
/// Copies share one connection, which ends with the last of them. They can be used from several
/// threads.
class Client {
public:
    static Result<Client> connect(const std::string& host, const ClientSettings& settings = {});

    /// Waits for its turn, sends the call and waits for the answer. There is never more than one:
    /// a burst of them has jammed the controller until its power was switched off.
    Result<std::string> call(const Request& request);

    /// The same, but it waits only as long as `overtake_after` for its turn. Then it goes out although
    /// another call has no answer yet. For a stop.
    Result<std::string> interrupt(const Request& request);

private:
    class Connection;
    explicit Client(std::shared_ptr<Connection> connection) : connection_(std::move(connection)) {}

    std::shared_ptr<Connection> connection_;
};

}  // namespace ec

// The state of the arm as the controller tells it, all the time, to everybody who listens.
#pragma once

#include <ec-protocol/error.hpp>
#include <ec-protocol/state.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stop_token>
#include <string>
#include <utility>

namespace ec {

struct MonitorSettings {
    std::uint16_t port = 8056;
    /// A lost packet is sent again after 1 s, and Windows tries a closed port for 2 s.
    std::chrono::milliseconds connect_within{3'000};

    /// After so long without a state the connection counts as lost. In 4.4 hours of recordings the
    /// longest break was 0.2 s.
    std::chrono::milliseconds silence{1'000};
};

/// Watches the arm, and can do nothing else. Copies share one connection, which ends with the last of
/// them. They can be used from several threads.
class Monitor {
public:
    /// Returns with the first state in hand.
    static Result<Monitor> connect(const std::string& host, const MonitorSettings& settings = {});

    /// The newest state. An error once the connection is lost, for good.
    Result<State> latest() const;

    /// The first state that is as `wanted`, beginning with the newest one. A stop request ends the
    /// wait at once, and so does a lost connection. Without `patience` nothing else does.
    Result<State> wait_for(const std::function<bool(const State&)>& wanted,
                           const std::stop_token& stop,
                           std::optional<std::chrono::milliseconds> patience = {}) const;

private:
    class Stream;
    explicit Monitor(std::shared_ptr<const Stream> stream) : stream_(std::move(stream)) {}

    std::shared_ptr<const Stream> stream_;
};

}  // namespace ec

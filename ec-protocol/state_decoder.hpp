// Bytes to states: what the controller sends to everybody who connects to its port 8056.
#pragma once

#include <ec-protocol/state.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ec {

/// What came over the connection, and what of it was of no use.
struct StreamReport {
    std::uint64_t bytes = 0;
    std::uint64_t states = 0;
    std::uint64_t skipped_bytes = 0;  ///< that belong to no whole frame, as after a new connection
};

/// Takes a stream in pieces of any size, from anywhere in it.
class StateDecoder {
public:
    /// The states that these bytes complete, in the order of the stream.
    std::vector<State> decode(std::span<const std::byte> bytes);

    const StreamReport& report() const { return report_; }

private:
    std::vector<std::byte> pending_;  // less than a frame
    StreamReport report_;
};

/// The other way round, for a simulated controller. What State does not have is 0 in the frame, and
/// all four poses are that of the flange, as without a tool and a frame of the user's own.
std::array<std::byte, 1024> to_frame(const State& state);

}  // namespace ec

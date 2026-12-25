// The two ports of a controller: a line in and a line out on the one, states on the other. What they
// say is up to others, a simulated controller or a test.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace ec::sim {

struct ServerSettings {
    std::string address = "127.0.0.1";
    std::uint16_t calls = 0, states = 0;  ///< ports. With 0 it takes a free one
};

struct Reply {
    std::string line;                    ///< with its newline. Nothing is sent if it is empty
    std::chrono::milliseconds after{0};  ///< so much later. Calls that come meanwhile do not wait
};

class Server {
public:
    using Answer = std::function<Reply(std::string_view line)>;
    using NextState = std::function<std::vector<std::byte>()>;  ///< any bytes, or none

    /// Both functions run in the thread of the server, one at a time: `next_state` every 8 ms for
    /// each listener. Throws std::system_error if it cannot have the ports.
    Server(Answer answer, NextState next_state, const ServerSettings& settings = {});
    ~Server();

    Server(const Server&) = delete;
    Server& operator=(const Server&) = delete;

    std::uint16_t calls() const;  ///< the port
    std::uint16_t states() const;

    /// Closes every connection. New ones are welcome.
    void hang_up();

private:
    struct Network;
    std::unique_ptr<Network> network_;
};

}  // namespace ec::sim

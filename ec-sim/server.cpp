#include <ec-sim/server.hpp>

#include <asio.hpp>

#include <list>
#include <system_error>
#include <tuple>
#include <utility>

namespace ec::sim {

using asio::awaitable;
using asio::ip::tcp;
using namespace std::chrono_literals;

namespace {

/// SO_REUSEADDR. On POSIX systems it lets a port be opened again while an old connection of it still
/// fades out. On Windows it would let two programs have the same port at a time.
#ifdef _WIN32
constexpr bool kReuseAddress = false;
#else
constexpr bool kReuseAddress = true;
#endif

}  // namespace

struct Server::Network {
    Network(Answer of_calls, NextState of_arm, const ServerSettings& settings)
        : answer(std::move(of_calls)), next_state(std::move(of_arm)),
          calls(io, {asio::ip::make_address(settings.address), settings.calls}, kReuseAddress),
          states(io, {asio::ip::make_address(settings.address), settings.states}, kReuseAddress) {
        asio::co_spawn(io, welcome(calls, &Network::talk), asio::detached);
        asio::co_spawn(io, welcome(states, &Network::tell), asio::detached);
    }
    ~Network() {
        io.stop();
        io.join();
    }

    using Connection = std::shared_ptr<tcp::socket>;

    awaitable<void> welcome(tcp::acceptor& port, awaitable<void> (Network::*serve)(Connection)) {
        for (;;) {
            const auto socket = std::make_shared<tcp::socket>(co_await port.async_accept());
            socket->set_option(tcp::no_delay(true));
            open.remove_if([](const auto& other) { return other.expired(); });
            open.push_back(socket);
            asio::co_spawn(io, (this->*serve)(socket), asio::detached);
        }
    }

    awaitable<void> talk(Connection socket) {
        for (std::string received;;) {
            const auto size =
                co_await asio::async_read_until(*socket, asio::dynamic_buffer(received), '\n');
            Reply reply = answer(std::string_view(received).substr(0, size));
            received.erase(0, size);
            asio::co_spawn(io, say(socket, std::move(reply)), asio::detached);
        }
    }

    awaitable<void> say(Connection socket, Reply reply) {
        if (reply.after > 0ms) {
            co_await asio::steady_timer(io, reply.after).async_wait();
        }
        asio::write(*socket, asio::buffer(reply.line));
    }

    awaitable<void> tell(Connection socket) {
        for (asio::steady_timer next(io, asio::steady_timer::clock_type::now());;) {
            const auto bytes = next_state();
            co_await asio::async_write(*socket, asio::buffer(bytes));
            next.expires_at(next.expiry() + 8ms);
            co_await next.async_wait();
        }
    }

    Answer answer;
    NextState next_state;
    asio::thread_pool io{1};
    tcp::acceptor calls, states;
    std::list<std::weak_ptr<tcp::socket>> open;  // only the thread of the pool touches it
};

Server::Server(Answer answer, NextState next_state, const ServerSettings& settings)
    : network_(std::make_unique<Network>(std::move(answer), std::move(next_state), settings)) {
}

Server::~Server() = default;

std::uint16_t Server::calls() const {
    return network_->calls.local_endpoint().port();
}

std::uint16_t Server::states() const {
    return network_->states.local_endpoint().port();
}

void Server::hang_up() {
    asio::dispatch(network_->io, asio::use_future([this] {
                       for (const auto& connection : network_->open) {
                           if (const auto socket = connection.lock()) {
                               std::error_code ignored;  // the other side may have gone first
                               std::ignore = socket->shutdown(tcp::socket::shutdown_both, ignored);
                               socket->close();
                           }
                       }
                   }))
        .get();
}

}  // namespace ec::sim

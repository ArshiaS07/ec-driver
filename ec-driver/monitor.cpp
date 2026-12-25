#include <ec-driver/connection.hpp>
#include <ec-driver/monitor.hpp>
#include <ec-protocol/state_decoder.hpp>

#include <array>
#include <condition_variable>
#include <cstddef>
#include <format>
#include <functional>
#include <mutex>
#include <span>

namespace ec {

using asio::ip::tcp;

/// The connection, and the thread that reads it.
class Monitor::Stream {
public:
    Result<void> open(const std::string& host, const MonitorSettings& settings) {
        tcp::socket socket(io_);
        return ec::open(socket, host, settings.port, settings.connect_within).transform([&] {
            asio::co_spawn(
                io_, read(std::move(socket), settings.silence),
                [this](std::exception_ptr why) { publish(std::unexpected(lost(std::move(why)))); });
        });
    }

    Result<State> latest() const {
        const std::scoped_lock lock(mutex_);
        return newest_.value();
    }

    Result<State> wait_for(const std::function<bool(const State&)>& wanted,
                           const std::stop_token& stop,
                           std::optional<std::chrono::milliseconds> patience) const {
        const auto over = [&] { return newest_ && (!*newest_ || wanted(**newest_)); };
        std::unique_lock lock(mutex_);
        const bool came = patience ? changed_.wait_for(lock, stop, *patience, over)
                                   : changed_.wait(lock, stop, over);
        if (came) {
            return newest_.value();
        }
        if (stop.stop_requested()) {
            return std::unexpected(Error{Error::Kind::stopped, "asked to stop"});
        }
        return std::unexpected(
            Error{Error::Kind::timeout,
                  std::format("the awaited state did not come within {}", patience.value())});
    }

private:
    asio::awaitable<void> read(tcp::socket socket, std::chrono::milliseconds silence) {
        StateDecoder decoder;
        auto last = std::chrono::steady_clock::now();
        for (std::array<std::byte, 4096> bytes;;) {
            const auto size = co_await socket.async_read_some(asio::buffer(bytes),
                                                              asio::cancel_at(last + silence));
            for (const State& state : decoder.decode(std::span(bytes).first(size))) {
                publish(state);
                last = std::chrono::steady_clock::now();
            }
        }
    }

    void publish(Result<State> state) {
        {
            const std::scoped_lock lock(mutex_);
            newest_ = std::move(state);
        }
        changed_.notify_all();
    }

    mutable std::mutex mutex_;
    mutable std::condition_variable_any changed_;
    std::optional<Result<State>> newest_;  ///< or why no more will come. Nothing before the first
    asio::thread_pool io_{1};              // the last member: its thread uses the others
};

Result<Monitor> Monitor::connect(const std::string& host, const MonitorSettings& settings) {
    const auto stream = std::make_shared<Stream>();
    const auto any = [](const State&) { return true; };
    return stream->open(host, settings)
        .and_then([&] { return stream->wait_for(any, {}, {}); })
        .transform([&](const State&) { return Monitor(stream); })
        .transform_error(std::bind_front(at, host, settings.port));
}

Result<State> Monitor::latest() const {
    return stream_->latest();
}

Result<State> Monitor::wait_for(const std::function<bool(const State&)>& wanted,
                                const std::stop_token& stop,
                                std::optional<std::chrono::milliseconds> patience) const {
    return stream_->wait_for(wanted, stop, patience);
}

}  // namespace ec

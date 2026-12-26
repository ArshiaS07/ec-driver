#include <ec-driver/client.hpp>
#include <ec-driver/connection.hpp>

#include <format>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string_view>
#include <tuple>

namespace ec {

using asio::awaitable;
using asio::ip::tcp;

/// The connection and its thread. Only this thread touches the members, but for `turn_`.
class Client::Connection {
public:
    explicit Connection(ClientSettings settings) : settings_(std::move(settings)) {}
    ~Connection() {
        io_.stop();
        io_.join();
        // Or else Windows breaks the connection off. It may be lost already.
        std::error_code ignored;
        std::ignore = socket_.shutdown(tcp::socket::shutdown_both, ignored);
    }

    Connection(const Connection&) = delete;
    Connection& operator=(const Connection&) = delete;

    Result<void> open(const std::string& host) {
        return ec::open(socket_, host, settings_.port, settings_.connect_within).transform([&] {
            asio::co_spawn(io_, read(),
                           [this](std::exception_ptr why) { end(lost(std::move(why))); });
        });
    }

    Result<std::string> call(const Request& request) {
        const std::scoped_lock turn(turn_);
        return send(request);
    }

    Result<std::string> interrupt(const Request& request) {
        const std::unique_lock turn(turn_, settings_.overtake_after);  // or else without its turn
        return send(request);
    }

private:
    /// A call without an answer.
    struct Open {
        asio::steady_timer deadline;
        Result<std::string> answer;
    };

    Result<std::string> send(const Request& request) {
        return asio::co_spawn(io_, exchange(request), asio::use_future).get();
    }

    // Its caller waits for the end, so the request stays there.
    awaitable<Result<std::string>> exchange(const Request& request) {
        if (lost_) {
            co_return std::unexpected(*lost_);
        }
        const std::int64_t id = ++last_id_;
        const std::string line = to_line(request, id);
        const auto patience = settings_.answer_within + request.work;
        const auto sent = std::chrono::steady_clock::now();
        Open& mine = open_
                         .try_emplace(id, asio::steady_timer(io_, sent + patience),
                                      failed(Error::Kind::timeout,
                                             std::format("no answer within {}", patience)))
                         .first->second;

        // The line goes out in one piece, and no other can get into it: this does not give the
        // thread away. A full buffer would block it, but there are never more than a few lines.
        std::error_code failure;  // of the connection, so read() hears of it too, and ends the call
        asio::write(socket_, asio::buffer(line), failure);
        co_await mine.deadline.async_wait(asio::as_tuple);
        const auto answered = std::chrono::steady_clock::now();

        auto result = std::move(open_.extract(id).mapped().answer);
        if (!result) {
            result.error().message = std::format("{}: {}", request.method, result.error().message);
        }
        if (settings_.listener) {
            settings_.listener({request, sent, answered, result});
        }
        co_return result;
    }

    awaitable<void> read() {
        for (std::string received;;) {
            const auto size =
                co_await asio::async_read_until(socket_, asio::dynamic_buffer(received), '\n');
            take(std::string_view(received).substr(0, size));
            received.erase(0, size);
        }
    }

    /// Gives the line to the call that it belongs to. What says no number belongs to the oldest one.
    /// If nobody waits for it any more, it came too late.
    void take(std::string_view line) {
        const auto answer = to_answer(line);
        const auto whose = answer && answer->id ? open_.find(*answer->id) : open_.begin();
        if (whose != open_.end()) {
            finish(whose->second,
                   answer ? answer->result
                          : failed(Error::Kind::unexpected, std::format("the answer {:?}", line)));
        }
    }

    void end(const Error& why) {
        lost_ = why;
        for (auto& [id, call] : open_) {
            finish(call, std::unexpected(why));
        }
    }

    static void finish(Open& call, Result<std::string> answer) {
        call.answer = std::move(answer);
        call.deadline.expires_at(asio::steady_timer::time_point::min());  // nothing to wait for
    }

    static Result<std::string> failed(Error::Kind kind, std::string message) {
        return std::unexpected(Error{kind, std::move(message)});
    }

    const ClientSettings settings_;
    std::timed_mutex turn_;

    asio::thread_pool io_{1};
    tcp::socket socket_{io_};
    std::int64_t last_id_ = 0;
    std::map<std::int64_t, Open> open_;
    std::optional<Error> lost_;  ///< once the connection has ended
};

Result<Client> Client::connect(const std::string& host, const ClientSettings& settings) {
    const auto connection = std::make_shared<Connection>(settings);
    return connection->open(host)
        .transform([&] { return Client(connection); })
        .transform_error(std::bind_front(at, host, settings.port));
}

Result<std::string> Client::call(const Request& request) {
    return connection_->call(request);
}

Result<std::string> Client::interrupt(const Request& request) {
    return connection_->interrupt(request);
}

}  // namespace ec

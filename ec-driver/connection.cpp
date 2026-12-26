#include <ec-driver/connection.hpp>

#include <format>
#include <system_error>
#include <utility>

namespace ec {
namespace {

using asio::ip::tcp;

// The two are passed by value: a coroutine may outlive the arguments of its call.
asio::awaitable<void> reach(tcp::socket& socket, std::string host, std::string port) {
    tcp::resolver resolver(socket.get_executor());
    co_await asio::async_connect(socket, co_await resolver.async_resolve(host, port));
    socket.set_option(tcp::no_delay(true));
}

std::string in_words(const std::error_code& code) {
    if (code == asio::error::eof) {
        return "the controller closed the connection";
    }
    if (code == asio::error::operation_aborted) {  // a time limit did it
        return "nothing came for too long";
    }
    return code.message();
}

}  // namespace

Result<void> open(tcp::socket& socket, const std::string& host, std::uint16_t port,
                  std::chrono::milliseconds within) {
    const auto one_thread = socket.get_executor();  // cancel_after() needs that for its two ends
    try {
        asio::co_spawn(
            one_thread, reach(socket, host, std::to_string(port)),
            asio::cancel_after(within, asio::bind_executor(one_thread, asio::use_future)))
            .get();
        return {};
    } catch (...) {
        return std::unexpected(lost(std::current_exception()));
    }
}

Error lost(std::exception_ptr why) {
    try {
        std::rethrow_exception(std::move(why));
    } catch (const std::system_error& e) {
        return {Error::Kind::connection, in_words(e.code())};
    }
}

Error at(const std::string& host, std::uint16_t port, Error error) {
    error.message = std::format("{}, port {}: {}", host, port, error.message);
    return error;
}

}  // namespace ec

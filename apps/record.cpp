// ec-record: records what the controller says about the arm, every byte with its time of arrival.

#include <pl_record.hpp>

#include <asio.hpp>

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <expected>
#include <filesystem>
#include <format>
#include <optional>
#include <print>
#include <span>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

using asio::ip::tcp;
using pl::record::Writer;
using Seconds = std::chrono::duration<double>;

namespace {

constexpr std::string_view kUsage =
    R"(usage: ec-record [--port N] [--seconds S] ADDRESS FILE.bsr

  ADDRESS      of the controller, for example 192.168.1.200
  FILE.bsr     a new file
  --port N     8056 without it, where the controller sends its states
  --seconds S  without it, Ctrl-C ends the recording
)";

struct Options {
    std::string address;
    std::string file;
    std::uint16_t port = 8056;
    Seconds length = Seconds::max();
};

/// The number that is all of `text`, if it is above 0.
template <typename T>
std::optional<T> positive(std::string_view text) {
    T number{};  // stays 0 if the text is no number or one that does not fit
    const auto result = std::from_chars(text.data(), text.data() + text.size(), number);
    const bool whole = result.ptr == text.data() + text.size();
    return whole && number > 0 ? std::optional(number) : std::nullopt;
}

/// Nothing if the arguments are not as in the usage.
std::optional<Options> parse(std::span<char*> arguments) {
    Options options;
    while (arguments.size() > 2) {
        const std::string_view name = arguments[0];
        const std::string_view value = arguments[1];
        if (const auto port = positive<std::uint16_t>(value); name == "--port" && port) {
            options.port = *port;
        } else if (const auto length = positive<double>(value); name == "--seconds" && length) {
            options.length = Seconds(*length);
        } else {
            return std::nullopt;
        }
        arguments = arguments.subspan(2);
    }
    if (arguments.size() != 2) {
        return std::nullopt;
    }
    options.address = arguments[0];
    options.file = arguments[1];
    return options;
}

/// Puts what the controller sends into a file, for as long as the context runs, and stops the
/// context when nothing more can come.
class Recording {
public:
    Recording(asio::io_context& io, tcp::socket& socket, Writer file)
        : io_(io), socket_(socket), file_(std::move(file)) {
        read();
    }

    std::uint64_t bytes() const { return bytes_; }

    /// Why nothing more can come.
    const std::optional<std::string>& error() const { return error_; }

private:
    void read() {
        socket_.async_read_some(
            asio::buffer(buffer_), [this](std::error_code error, std::size_t size) {
                const auto arrival = std::chrono::steady_clock::now();
                if (error) {
                    return end("the connection ended: " + error.message());
                }
                if (const auto written = file_.write(arrival, std::span(buffer_).first(size));
                    !written) {
                    return end(written.error());
                }
                bytes_ += size;
                read();
            });
    }

    void end(std::string why) {
        error_ = std::move(why);
        io_.stop();
    }

    asio::io_context& io_;
    tcp::socket& socket_;
    Writer file_;
    std::array<std::byte, 65536> buffer_{};  // half a second of states
    std::uint64_t bytes_ = 0;
    std::optional<std::string> error_;
};

/// The exit code.
int record(const Options& options) {
    asio::io_context io;
    tcp::socket socket(io);
    asio::connect(socket, tcp::resolver(io).resolve(options.address, std::to_string(options.port)));

    const auto note =
        std::format(R"({{"device":"arm","port":"{}:{}","recorder":"ec-record {}"}})",
                    socket.remote_endpoint().address().to_string(), options.port, EC_VERSION);
    auto file = Writer::create(options.file, note);
    if (!file) {
        std::println(stderr, "{}", file.error());
        return 1;
    }
    std::println(stderr, "recording {}, Ctrl-C ends it", options.address);

    asio::signal_set signals(io, SIGINT, SIGTERM);
    signals.async_wait([&](std::error_code, int) { io.stop(); });
    Recording recording(io, socket, std::move(*file));
    const auto start = std::chrono::steady_clock::now();
    Seconds length{};
    while (!io.stopped() && length < options.length) {
        const std::uint64_t before = recording.bytes();
        const Seconds round = std::min(Seconds(1), options.length - length);
        io.run_for(std::chrono::ceil<std::chrono::milliseconds>(round));
        length = std::chrono::steady_clock::now() - start;
        if (!io.stopped()) {  // the rate of an unfinished round would look like a loss
            std::print(stderr, "\r{:6.0f} s {:8} kB {:6.1f} kB/s", length.count(),
                       recording.bytes() / 1000,
                       static_cast<double>(recording.bytes() - before) / 1000 / round.count());
        }
    }
    std::println(stderr, "");

    if (recording.error()) {
        std::println(stderr, "{}", *recording.error());
    }
    if (recording.bytes() == 0) {
        std::filesystem::remove(options.file);
        std::println(stderr, "nothing came, the file is removed");
        return 1;
    }
    std::println(stderr, "{:.1f} s, {} kB in {}", length.count(), recording.bytes() / 1000,
                 options.file);
    return recording.error() ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
    const auto options = parse(std::span(argv, static_cast<std::size_t>(argc)).subspan(1));
    if (!options) {
        std::print(stderr, "{}", kUsage);
        return 2;
    }
    try {
        return record(*options);
    } catch (const std::system_error& e) {
        std::println(stderr, "{}: {}", options->address, e.code().message());
        return 1;
    }
}

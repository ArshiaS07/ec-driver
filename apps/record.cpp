// ec-record: records what the controller says about the arm, every byte with its time of arrival.

#include "program.hpp"

#include <pl_record.hpp>

#include <asio.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <format>
#include <limits>
#include <optional>
#include <print>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

using namespace ec;
using namespace ec::apps;
using asio::ip::tcp;
using pl::record::Writer;

namespace {

struct Options {
    std::string address, file;
    double seconds = std::numeric_limits<double>::max();
};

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

/// Connects to the port where the controller sends its states unasked (SDK manual, 3).
tcp::socket connect(asio::io_context& io, const std::string& address) {
    tcp::socket socket(io);
    std::error_code error;
    const auto endpoints = tcp::resolver(io).resolve(address, "8056", error);
    if (!error) {
        asio::connect(socket, endpoints, error);
    }
    if (error) {
        throw std::runtime_error(std::format("{}, port 8056: {}", address, error.message()));
    }
    return socket;
}

void record(const Options& options) {
    asio::io_context io;
    tcp::socket socket = connect(io, options.address);

    const auto note =
        std::format(R"({{"device":"arm","port":"{}:8056","recorder":"ec-record {}"}})",
                    socket.remote_endpoint().address().to_string(), EC_VERSION);
    Writer file = or_throw(Writer::create(options.file, note));
    std::println(stderr, "recording {}, Ctrl-C ends it", options.address);

    asio::signal_set signals(io, SIGINT, SIGTERM);
    signals.async_wait([&](std::error_code, int) { io.stop(); });
    Recording recording(io, socket, std::move(file));
    const auto start = std::chrono::steady_clock::now();
    Seconds length{};
    while (!io.stopped() && length.count() < options.seconds) {
        const std::uint64_t before = recording.bytes();
        const Seconds round = std::min(Seconds(1), Seconds(options.seconds) - length);
        io.run_for(std::chrono::ceil<std::chrono::milliseconds>(round));
        length = std::chrono::steady_clock::now() - start;
        if (!io.stopped()) {  // the rate of an unfinished round would look like a loss
            std::print(stderr, "\r{:6.0f} s {:8} kB {:6.1f} kB/s", length.count(),
                       recording.bytes() / 1000,
                       static_cast<double>(recording.bytes() - before) / 1000 / round.count());
        }
    }
    std::println(stderr, "");

    const std::string why = recording.error().value_or("");
    if (recording.bytes() == 0) {
        std::filesystem::remove(options.file);
        throw std::runtime_error("nothing came, so there is no file. " + why);
    }
    std::println(stderr, "{:.1f} s, {} kB in {}", length.count(), recording.bytes() / 1000,
                 options.file);
    if (!why.empty()) {
        throw std::runtime_error(why);
    }
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Records what the controller says about the arm. It only listens.", "ec-record"};
    Options options;
    add_address(app, options.address);
    app.add_option("FILE", options.file, "a new file, for example arm.bsr")
        ->required()
        ->type_name("");
    app.add_option("--seconds", options.seconds,
                   "for so long. Without it Ctrl-C ends the recording")
        ->check(CLI::PositiveNumber);
    return run(app, argc, argv, [&] { record(options); });
}

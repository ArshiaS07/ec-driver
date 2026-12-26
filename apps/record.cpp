// ec-record: records what the controller says about the arm, every byte with its time of arrival.

#include "program.hpp"

#include <pl_record.hpp>

#include <asio.hpp>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <exception>
#include <filesystem>
#include <format>
#include <limits>
#include <print>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

using namespace ec;
using namespace ec::apps;
using asio::ip::tcp;
using pl::record::Writer;

namespace {

struct Options {
    std::string address, file;
    double seconds = std::numeric_limits<double>::max();
};

/// What a recording has come to.
struct Outcome {
    std::uint64_t bytes = 0;
    Seconds length{};
    std::string why;  ///< it ended. Empty if somebody had asked for the end
};

/// Puts what the controller sends into the file, until one of the two fails. Returns why.
asio::awaitable<std::string> keep(tcp::socket& socket, Writer file, std::uint64_t& bytes) {
    for (std::vector<std::byte> buffer(65536);;) {  // half a second of states
        const auto [error, size] =
            co_await socket.async_read_some(asio::buffer(buffer), asio::as_tuple);
        const auto arrival = std::chrono::steady_clock::now();
        if (error) {
            co_return "the connection ended: " + error.message();
        }
        if (const auto written = file.write(arrival, std::span(buffer).first(size)); !written) {
            co_return written.error();
        }
        bytes += size;
    }
}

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

/// The file is closed when it returns.
Outcome listen(const Options& options) {
    asio::io_context io;
    tcp::socket socket = connect(io, options.address);

    const auto note =
        std::format(R"({{"device":"arm","port":"{}:8056","recorder":"ec-record {}"}})",
                    socket.remote_endpoint().address().to_string(), EC_VERSION);
    Writer file = or_throw(Writer::create(options.file, note));
    std::println(stderr, "recording {}, Ctrl-C ends it", options.address);

    asio::signal_set signals(io, SIGINT, SIGTERM);
    signals.async_wait([&](std::error_code, int) { io.stop(); });
    Outcome so_far;
    asio::co_spawn(io, keep(socket, std::move(file), so_far.bytes),
                   [&](const std::exception_ptr& fault, std::string why) {
                       if (fault) {
                           std::rethrow_exception(fault);
                       }
                       so_far.why = std::move(why);
                       io.stop();
                   });
    const auto start = std::chrono::steady_clock::now();
    while (!io.stopped() && so_far.length.count() < options.seconds) {
        const std::uint64_t before = so_far.bytes;
        const Seconds round = std::min(Seconds(1), Seconds(options.seconds) - so_far.length);
        io.run_for(std::chrono::ceil<std::chrono::milliseconds>(round));
        so_far.length = std::chrono::steady_clock::now() - start;
        if (!io.stopped()) {  // the rate of an unfinished round would look like a loss
            std::print(stderr, "\r{:6.0f} s {:8} kB {:6.1f} kB/s", so_far.length.count(),
                       so_far.bytes / 1000,
                       static_cast<double>(so_far.bytes - before) / 1000 / round.count());
        }
    }
    std::println(stderr, "");
    return so_far;
}

void record(const Options& options) {
    const auto [bytes, length, why] = listen(options);
    if (bytes == 0) {
        std::filesystem::remove(options.file);
        throw std::runtime_error("nothing came, so there is no file. " + why);
    }
    std::println(stderr, "{:.1f} s, {} kB in {}", length.count(), bytes / 1000, options.file);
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

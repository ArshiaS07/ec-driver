#include <ec-sim/server.hpp>

#include <asio.hpp>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

using namespace ec::sim;
using namespace std::chrono_literals;
using asio::ip::tcp;
using Clock = std::chrono::steady_clock;

namespace {

/// A program at one of the ports.
struct Visitor {
    explicit Visitor(std::uint16_t port) {
        socket.connect({asio::ip::address_v4::loopback(), port});
    }

    void say(std::string_view text) { asio::write(socket, asio::buffer(text)); }

    std::string line() {
        const auto size = asio::read_until(socket, asio::dynamic_buffer(received), '\n');
        std::string next = received.substr(0, size);
        received.erase(0, size);
        return next;
    }

    asio::io_context io;
    tcp::socket socket{io};
    std::string received;
};

Reply echo(std::string_view line) {
    return {std::string(line)};
}

std::vector<std::byte> nothing() {
    return {};
}

TEST(TheServer, AnswersEveryLine) {
    Server server(echo, nothing);
    Visitor one(server.calls()), other(server.calls());

    one.say("first\nsecond\nthi");
    other.say("from the other\n");
    EXPECT_EQ(one.line(), "first\n");
    EXPECT_EQ(one.line(), "second\n");
    EXPECT_EQ(other.line(), "from the other\n");
    one.say("rd\n");
    EXPECT_EQ(one.line(), "third\n");
}

TEST(TheServer, AnswersLaterOrNotAtAllIfToldSo) {
    Server server(
        [](std::string_view line) -> Reply {
            if (line == "late\n") {
                return {.line = std::string(line), .after = 50ms};
            }
            return {line == "lost\n" ? "" : std::string(line)};
        },
        nothing);
    Visitor one(server.calls());

    const auto begin = Clock::now();
    one.say("late\nlost\nin time\n");
    EXPECT_EQ(one.line(), "in time\n");
    EXPECT_EQ(one.line(), "late\n");
    EXPECT_GE(Clock::now() - begin, 50ms);
}

TEST(TheServer, TellsEveryListenerEvery8Milliseconds) {
    std::atomic<int> asked = 0;
    Server server(echo, [&] {
        ++asked;
        return std::vector<std::byte>(10);
    });
    Visitor one(server.states()), other(server.states());

    const auto begin = Clock::now();
    std::array<std::byte, 100> ten;
    asio::read(one.socket, asio::buffer(ten));
    EXPECT_GE(Clock::now() - begin, 9 * 8ms - 1ms);
    EXPECT_LT(Clock::now() - begin, 9 * 80ms);
    asio::read(other.socket, asio::buffer(ten));
    EXPECT_GE(asked, 20);
}

TEST(TheServer, HangsUpAndTakesTheNextOne) {
    Server server(echo, nothing);
    Visitor one(server.calls());
    one.say("hello\n");
    EXPECT_EQ(one.line(), "hello\n");

    server.hang_up();
    EXPECT_THROW(one.line(), std::system_error);

    Visitor next(server.calls());
    next.say("hello again\n");
    EXPECT_EQ(next.line(), "hello again\n");
}

TEST(TheServer, TakesThePortsThatItIsGiven) {
    std::uint16_t calls = 0, states = 0;
    {
        const Server free(echo, nothing);
        calls = free.calls();
        states = free.states();
    }
    const Server server(echo, nothing, {.calls = calls, .states = states});
    EXPECT_EQ(server.calls(), calls);
    EXPECT_EQ(server.states(), states);
    EXPECT_NE(calls, states);
    EXPECT_THROW(Server(echo, nothing, {.calls = calls}), std::system_error) << "it is taken";
}

TEST(TheServer, HasItsPortsAgainAtOnce) {
    auto server = std::make_unique<Server>(echo, nothing);
    const ServerSettings same{.calls = server->calls(), .states = server->states()};
    Visitor one(same.calls);
    one.say("hello\n");
    EXPECT_EQ(one.line(), "hello\n");
    server.reset();  // the system still keeps its side of the connection
    EXPECT_NO_THROW(Server(echo, nothing, same));
}

TEST(TheServer, LeavesWithEverythingOpen) {
    auto server =
        std::make_unique<Server>([](std::string_view line) { return Reply{std::string(line), 1h}; },
                                 [] { return std::vector<std::byte>(1024); });
    Visitor one(server->calls()), other(server->states());
    one.say("late\n");
    server.reset();
    EXPECT_THROW(one.line(), std::system_error);
}

}  // namespace

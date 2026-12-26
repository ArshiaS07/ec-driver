#include <ec-driver/client.hpp>

#include <ec-protocol/call.hpp>
#include <ec-sim/server.hpp>

#include <asio.hpp>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <format>
#include <future>
#include <mutex>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <vector>

using namespace ec;
using namespace ec::sim;
using namespace std::chrono_literals;
using testing::AllOf;
using testing::ElementsAre;
using testing::HasSubstr;
using testing::StartsWith;
using Clock = std::chrono::steady_clock;

namespace {

/// The number of a call in its line.
int id_of(std::string_view line) {
    return std::stoi(std::string(line.substr(line.rfind(':') + 1)));
}

std::string answered(int id, std::string_view result) {
    return std::format(R"({{"jsonrpc":"2.0","result":"{}","id":{}}})"
                       "\n",
                       result, id);
}

/// A controller that plays along: what it answers depends on the name of the call.
struct AController : testing::Test {
    Reply answer(std::string_view line) {
        const auto is = [&](std::string_view name) { return line.contains(name); };
        const std::string yes = answered(id_of(line), "true");
        if (is("lost")) {
            return {};
        }
        if (is("late")) {
            return {yes, 80ms};
        }
        if (is("refused")) {
            return {std::format(
                R"({{"jsonrpc":"2.0","error":{{"code":-32693,"message":"not now"}},"id":{}}})"
                "\n",
                id_of(line))};
        }
        if (is("nameless")) {
            return {R"({"jsonrpc":"2.0","error":{"code":-32700,"message":"Parse error"},"id":null})"
                    "\n"};
        }
        if (is("garbage")) {
            return {"what?\nand more\n"};
        }
        if (is("together")) {  // with the answer to the call before it
            return {answered(id_of(line) - 1, "too late") + yes};
        }
        if (is("number")) {
            return {answered(id_of(line), std::to_string(id_of(line)))};
        }
        return {yes};
    }

    Client client(std::chrono::milliseconds answer_within = 2s) {
        return Client::connect("127.0.0.1", {.port = server.calls(),
                                             .answer_within = answer_within,
                                             .listener =
                                                 [this](const Exchange& exchange) {
                                                     const std::scoped_lock lock(mutex);
                                                     heard.push_back(exchange);
                                                 }})
            .value();
    }

    std::mutex mutex;
    std::vector<Exchange> heard;
    Server server{[this](std::string_view line) { return answer(line); },
                  [] { return std::vector<std::byte>(); }};
};

TEST_F(AController, AnswersACall) {
    Client it = client();
    EXPECT_EQ(it.call({"getServoStatus"}).value(), "true");
    EXPECT_EQ(it.call({"getServoStatus"}).value(), "true");
}

TEST_F(AController, RefusesACall) {
    const auto result = client().call({"refused"});
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().kind, Error::Kind::refused);
    EXPECT_EQ(result.error().message, "refused: not now (-32693)");
}

TEST_F(AController, MayAnswerWithoutTheNumberOfTheCall) {
    Client it = client();
    const auto nameless = it.call({"nameless"});
    ASSERT_FALSE(nameless.has_value());
    EXPECT_EQ(nameless.error().message, "nameless: Parse error (-32700)");

    const auto garbage = it.call({"garbage"});
    ASSERT_FALSE(garbage.has_value());
    EXPECT_EQ(garbage.error().kind, Error::Kind::unexpected);
    EXPECT_EQ(garbage.error().message, R"(garbage: the answer "what?\n")");

    EXPECT_TRUE(it.call({"getServoStatus"}).has_value());
}

TEST_F(AController, IsNotWaitedForWithoutEnd) {
    Client it = client(40ms);
    const auto begin = Clock::now();
    const auto lost = it.call({"lost"});
    ASSERT_FALSE(lost.has_value());
    EXPECT_EQ(lost.error().kind, Error::Kind::timeout);
    EXPECT_EQ(lost.error().message, "lost: no answer within 40ms");
    EXPECT_GE(Clock::now() - begin, 40ms);
    EXPECT_TRUE(it.call({"getServoStatus"}).has_value()) << "the connection is still good";
}

TEST_F(AController, GetsMoreTimeForMoreWork) {
    Client it = client(40ms);
    EXPECT_FALSE(it.call({"late"}).has_value());
    EXPECT_TRUE(it.call({"late", "", 2s}).has_value());
    EXPECT_EQ(it.call({"lost", "", 20ms}).error().message, "lost: no answer within 60ms");
}

TEST_F(AController, AnswersTooLateAndNobodyMistakesIt) {
    Client it = client(40ms);
    EXPECT_FALSE(it.call({"late"}).has_value());
    // Its answer comes while others are asked. Every one gets its own number.
    for (int id = 2; id < 200; ++id) {
        EXPECT_EQ(it.call({"number"}).value(), std::to_string(id));
        std::this_thread::sleep_for(500us);
    }
}

TEST_F(AController, MaySendTwoAnswersTogether) {
    Client it = client(100ms);
    EXPECT_FALSE(it.call({"lost"}).has_value());
    EXPECT_EQ(it.call({"together"}).value(), "true");
}

/// Sends 200 from four threads. None may come before the one ahead has its answer.
void expect_one_at_a_time(Result<std::string> (Client::*send)(const Request&),
                          std::chrono::milliseconds overtake_after) {
    Clock::time_point busy_until;  // the thread of the server uses these two
    std::atomic<int> too_early = 0;
    const Server slow(
        [&](std::string_view line) -> Reply {
            too_early += Clock::now() < busy_until;
            busy_until = Clock::now() + 1ms;
            return {answered(id_of(line), "true"), 1ms};
        },
        [] { return std::vector<std::byte>(); });
    const Client it =
        Client::connect("127.0.0.1", {.port = slow.calls(), .overtake_after = overtake_after})
            .value();

    std::atomic<int> good = 0;
    {
        std::array<std::jthread, 4> threads;
        for (std::jthread& thread : threads) {
            thread = std::jthread([&good, send, mine = it] mutable {
                for (int k = 0; k < 50; ++k) {
                    good += (mine.*send)({"stop"}).has_value();
                }
            });
        }
    }

    EXPECT_EQ(good, 200);
    EXPECT_EQ(too_early, 0);
}

TEST_F(AController, NeverHasTwoCallsAtOnce) {
    expect_one_at_a_time(&Client::call, 0ms);
}

TEST_F(AController, HasTwoStopsAtOnceOnlyIfItIsSlow) {
    expect_one_at_a_time(&Client::interrupt, 1h);
}

TEST_F(AController, HearsAStopWhileACallIsOpen) {
    Client it = client();
    auto late = std::async(std::launch::async, [it] mutable { return it.call({"late"}); });
    std::this_thread::sleep_for(20ms);

    EXPECT_EQ(it.interrupt({"stop"}).value(), "true");
    EXPECT_EQ(late.wait_for(0ms), std::future_status::timeout) << "it is still open";
    EXPECT_EQ(late.get().value(), "true");
}

TEST_F(AController, ClosesTheConnection) {
    Client it = client(1h);
    ASSERT_TRUE(it.call({"getServoStatus"}).has_value());
    auto waiting = std::async(std::launch::async, [it] mutable { return it.call({"lost"}); });
    std::this_thread::sleep_for(20ms);

    server.hang_up();

    const auto result = waiting.get();
    ASSERT_FALSE(result.has_value());
    EXPECT_EQ(result.error().kind, Error::Kind::connection);
    EXPECT_EQ(result.error().message, "lost: the controller closed the connection");
    EXPECT_EQ(it.call({"getServoStatus"}).error().kind, Error::Kind::connection);
    EXPECT_TRUE(client().call({"getServoStatus"}).has_value()) << "a new connection";
}

TEST_F(AController, LetsAListenerHearEveryCall) {
    const auto begin = Clock::now();
    {
        Client it = client(40ms);
        EXPECT_TRUE(it.call({"late_or_not", R"({"index":3})"}).error().kind ==
                    Error::Kind::timeout);
        EXPECT_TRUE(it.call({"getServoStatus"}).has_value());
    }
    ASSERT_EQ(heard.size(), 2);
    EXPECT_EQ(heard[0].request, (Request{"late_or_not", R"({"index":3})"}));
    EXPECT_FALSE(heard[0].result.has_value());
    EXPECT_GE(heard[0].sent, begin);
    EXPECT_GE(heard[0].answered - heard[0].sent, 40ms);
    EXPECT_EQ(heard[1].result.value(), "true");
    EXPECT_GE(heard[1].sent, heard[0].answered);
    EXPECT_GT(heard[1].answered, heard[1].sent);
}

TEST(AClient, EndsItsConnectionInOrder) {
    asio::io_context io;
    asio::ip::tcp::acceptor port(io, {asio::ip::address_v4::loopback(), 0});
    asio::ip::tcp::socket controller(io);
    {
        Client it = Client::connect("127.0.0.1",
                                    {.port = port.local_endpoint().port(), .answer_within = 20ms})
                        .value();
        controller = port.accept();
        EXPECT_FALSE(it.call({"getServoStatus"}).has_value()) << "nobody answers";
    }
    std::string received;
    std::error_code end;
    asio::read(controller, asio::dynamic_buffer(received), end);
    EXPECT_EQ(end, asio::error::eof);
    EXPECT_THAT(received, HasSubstr("getServoStatus"));
}

TEST(NoController, IsAtAClosedPort) {
    const auto it = Client::connect("127.0.0.1", {.port = 1});
    ASSERT_FALSE(it.has_value());
    EXPECT_EQ(it.error().kind, Error::Kind::connection);
    EXPECT_EQ(it.error().message,
              "127.0.0.1, port 1: " + make_error_code(asio::error::connection_refused).message());
}

}  // namespace

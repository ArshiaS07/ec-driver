#include <ec-driver/connection.hpp>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <list>
#include <string>
#include <system_error>

using namespace ec;
using namespace std::chrono_literals;
using asio::ip::tcp;
using testing::HasSubstr;
using testing::StartsWith;
using Clock = std::chrono::steady_clock;

namespace {

const auto kHere = asio::ip::address_v4::loopback();

/// As the system puts it.
std::string words_for(asio::error::basic_errors error) {
    return make_error_code(error).message();
}

struct AConnection : testing::Test {
    asio::thread_pool io{1};
    tcp::socket socket{io};
};

TEST_F(AConnection, IsOpened) {
    tcp::acceptor port(io, {kHere, 0});

    EXPECT_TRUE(open(socket, "127.0.0.1", port.local_endpoint().port(), 1s).has_value());

    EXPECT_EQ(socket.remote_endpoint(), port.local_endpoint());
    tcp::no_delay at_once;
    socket.get_option(at_once);
    EXPECT_TRUE(at_once.value());
}

TEST_F(AConnection, IsOpenedEveryTime) {
    tcp::acceptor port(io, {kHere, 0});
    for (int i = 0; i < 3000; ++i) {
        ASSERT_TRUE(open(socket, "127.0.0.1", port.local_endpoint().port(), 10s).has_value()) << i;
        tcp::socket other = port.accept();
        other.set_option(tcp::socket::linger(true, 0));  // or else the system runs out of ports
        other.close();
        socket.close();
    }
}

TEST_F(AConnection, NeedsSomebodyAtTheOtherEnd) {
    const auto port = tcp::acceptor(io, {kHere, 0}).local_endpoint().port();  // free again

    const auto opened = open(socket, "127.0.0.1", port, 10s);  // Windows tries again for a while

    ASSERT_FALSE(opened.has_value());
    EXPECT_EQ(opened.error().kind, Error::Kind::connection);
    EXPECT_EQ(opened.error().message, words_for(asio::error::connection_refused));
}

TEST_F(AConnection, IsNotWaitedForWithoutEnd) {
    // Linux lets connections wait when a port already has as many as it wanted to.
    tcp::acceptor port(io, tcp::v4());
    port.bind({kHere, 0});
    port.listen(0);
    std::list<tcp::socket> others;
    for (int i = 0; i < 4; ++i) {
        others.emplace_back(io).async_connect(port.local_endpoint(), asio::detached);
    }

    const auto begin = Clock::now();
    const auto opened = open(socket, "127.0.0.1", port.local_endpoint().port(), 100ms);

    ASSERT_FALSE(opened.has_value());
    EXPECT_EQ(opened.error().message, "nothing came for too long");
    EXPECT_GE(Clock::now() - begin, 100ms);
    EXPECT_LT(Clock::now() - begin, 900ms);
}

TEST(TheEndOfAConnection, IsPutInWords) {
    const auto words = [](asio::error_code code) {
        const Error error = lost(std::make_exception_ptr(std::system_error(code)));
        EXPECT_EQ(error.kind, Error::Kind::connection);
        return error.message;
    };
    EXPECT_EQ(words(asio::error::eof), "the controller closed the connection");
    EXPECT_EQ(words(asio::error::operation_aborted), "nothing came for too long");
    EXPECT_EQ(words(asio::error::connection_reset), words_for(asio::error::connection_reset));
}

TEST(AnError, SaysWhereItHappened) {
    const Error error = at("192.168.1.200", 8055, {Error::Kind::connection, "No route to host"});
    EXPECT_EQ(error.kind, Error::Kind::connection);
    EXPECT_EQ(error.message, "192.168.1.200, port 8055: No route to host");
}

}  // namespace

// The test plays the controller.

#include "running.hpp"

#include <ec-protocol/state_decoder.hpp>
#include <pl_record.hpp>

#include <asio.hpp>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <format>
#include <fstream>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

using namespace ec::apps;
using namespace std::chrono_literals;
using asio::ip::tcp;
using pl::record::Chunk;
using pl::record::Reader;
using pl::record::Time;
using testing::AllOf;
using testing::Ge;
using testing::HasSubstr;
using testing::Le;
using testing::Not;
using Bytes = std::vector<std::byte>;

namespace {

class EcRecord : public ProgramTest {
protected:
    std::string file() const { return in_folder("arm.bsr"); }

    Running recorder(Texts options = {}) const {
        options.insert(options.end(), {address, file()});
        return Running("ec-record", std::move(options), folder);
    }

    /// Waits until the program connects.
    tcp::socket connection() { return controller_.accept(); }

    /// Sends a state every 8 ms until the program has gone.
    static void send_states(tcp::socket connection) {
        const std::string frames = text(TESTDATA "frames.bin");
        for (std::error_code error; !error; std::this_thread::sleep_for(8ms)) {
            asio::write(connection, asio::buffer(frames.data(), 1024), error);
        }
    }

    /// What the recording holds, also while it grows.
    std::vector<Chunk> chunks() const {
        std::vector<Chunk> chunks;
        if (auto recording = Reader::open(file())) {
            while (auto chunk = recording->next()) {
                chunks.push_back(*std::move(chunk));
            }
        }
        return chunks;
    }

    asio::io_context io_;
    tcp::acceptor controller_{io_, {asio::ip::make_address(address), 8056}};
};

TEST_F(EcRecord, KeepsEveryByteWithItsTime) {
    Running program = recorder();
    Bytes sent;
    std::vector<Time> times;  // of every byte
    {
        tcp::socket controller = connection();
        for (const std::size_t size : {1024UZ, 1UZ, 3000UZ, 200'000UZ}) {
            const Bytes piece(size, std::byte(size % 251));
            times.insert(times.end(), size, std::chrono::steady_clock::now());
            sent.append_range(piece);
            asio::write(controller, asio::buffer(piece));
            std::this_thread::sleep_for(20ms);
        }
    }
    EXPECT_EQ(program.exit_code(), 1);  // nobody had asked for the end
    const Time ended = std::chrono::steady_clock::now();

    Bytes kept;
    for (const Chunk& chunk : chunks()) {
        kept.append_range(chunk.bytes);
        EXPECT_GE(chunk.arrival, times.at(kept.size() - 1));
        EXPECT_LE(chunk.arrival, ended);
    }
    EXPECT_EQ(kept, sent);
    EXPECT_THAT(program.errors(), HasSubstr("the connection ended"));
    EXPECT_THAT(program.errors(), HasSubstr("204 kB in"));
}

TEST_F(EcRecord, EndsAfterTheTimeAskedFor) {
    const Time start = std::chrono::steady_clock::now();
    Running program = recorder({"--seconds", "0.5"});
    send_states(connection());

    EXPECT_EQ(program.exit_code(), 0) << program.errors();
    EXPECT_GE(std::chrono::steady_clock::now() - start, 500ms);

    const auto recording = Reader::open(file());
    ASSERT_TRUE(recording.has_value()) << recording.error();
    EXPECT_THAT(recording->note(),
                HasSubstr(std::format(R"("device":"arm","port":"{}:8056")", address)));
    ec::StateDecoder decoder;
    for (const Chunk& chunk : chunks()) {
        decoder.decode(chunk.bytes);
    }
    EXPECT_THAT(decoder.report().states, AllOf(Ge(10), Le(100)));  // 62 if nothing is slow
    EXPECT_EQ(decoder.report().skipped_bytes, 0);
    EXPECT_THAT(program.errors(), HasSubstr("kB/s"));
}

class EcRecordInterrupted : public EcRecord, public testing::WithParamInterface<Interruption> {};

TEST_P(EcRecordInterrupted, HasAWholeFile) {
    Running program = recorder();
    tcp::socket controller = connection();
    const Bytes piece(1000);
    do {
        asio::write(controller, asio::buffer(piece));
        std::this_thread::sleep_for(1ms);
    } while (chunks().empty());

    GetParam().happens(program);

    EXPECT_EQ(program.exit_code(), 0) << program.errors();
    std::size_t kept = 0;
    for (const Chunk& chunk : chunks()) {
        kept += chunk.bytes.size();
    }
    EXPECT_THAT(program.errors(), HasSubstr(std::format(" s, {} kB in ", kept / 1000)));
}

INSTANTIATE_TEST_SUITE_P(, EcRecordInterrupted,
                         testing::ValuesIn(interruptions_without_a_terminal()),
                         [](const auto& test) { return test.param.name; });

TEST_F(EcRecord, EndsWhenTheFileCannotGrow) {
    Running program = recorder();
    tcp::socket controller = connection();
    if (!program.limit_files(4096)) {
        GTEST_SKIP() << "this system has no limit for the size of a file";
    }
    send_states(std::move(controller));

    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr("cannot be extended"));
    EXPECT_FALSE(chunks().empty());
}

TEST_F(EcRecord, LeavesNoFileWithoutData) {
    Running program = recorder();
    connection().close();

    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), AllOf(HasSubstr("nothing came"), Not(HasSubstr("kB/s"))));
    EXPECT_FALSE(std::filesystem::exists(file()));
}

TEST_F(EcRecord, SaysWhenNobodyAnswers) {
    controller_.close();

    Running program = recorder();
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr(address + ", port 8056: "));
    EXPECT_FALSE(std::filesystem::exists(file()));
}

TEST_F(EcRecord, DoesNotReplaceAFile) {
    std::ofstream(file()) << "precious";

    Running program = recorder();
    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(program.errors(), HasSubstr(file()));
    EXPECT_EQ(text(file()), "precious");
}

TEST_F(EcRecord, WantsATimeAboveZero) {
    for (const std::string seconds : {"-1", "0", "a"}) {
        Running program = recorder({"--seconds", seconds});
        EXPECT_EQ(program.exit_code(), 2) << seconds;
        EXPECT_THAT(program.errors(), HasSubstr("--seconds"));
    }
    EXPECT_FALSE(std::filesystem::exists(file()));
}

}  // namespace

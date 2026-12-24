// ec-record as a program. The test plays the controller.

#include <ec-protocol/state_decoder.hpp>
#include <pl_record.hpp>

#include <asio.hpp>
#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <fcntl.h>
#include <spawn.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <ranges>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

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
using Texts = std::vector<std::string>;

namespace {

/// ec-record, running.
class Program {
public:
    /// What it says goes into the file `messages`.
    Program(Texts arguments, const std::string& messages) {
        arguments.insert(arguments.begin(), EC_RECORD);
        auto argv = arguments |
                    std::views::transform([](std::string& text) { return text.data(); }) |
                    std::ranges::to<std::vector>();
        argv.push_back(nullptr);

        posix_spawn_file_actions_t actions;
        ::posix_spawn_file_actions_init(&actions);
        ::posix_spawn_file_actions_addopen(&actions, STDERR_FILENO, messages.c_str(),
                                           O_CREAT | O_WRONLY | O_TRUNC, 0600);
        EXPECT_EQ(::posix_spawn(&id_, EC_RECORD, &actions, nullptr, argv.data(), environ), 0);
        ::posix_spawn_file_actions_destroy(&actions);
    }

    void send_signal(int signal) const { ::kill(id_, signal); }

    /// From now on none of its files can grow beyond this.
    void limit_files(rlim_t bytes) const {
        const rlimit limit{bytes, bytes};
        ::prlimit(id_, RLIMIT_FSIZE, &limit, nullptr);
    }

    /// Waits for the end. -1 if a signal was the end.
    int exit_code() const {
        int status = 0;
        ::waitpid(id_, &status, 0);
        return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
    }

private:
    pid_t id_ = -1;
};

class EcRecord : public testing::Test {
protected:
    EcRecord() {
        std::string name = std::filesystem::temp_directory_path() / "ec-record-XXXXXX";
        folder_ = ::mkdtemp(name.data());
    }
    ~EcRecord() override { std::filesystem::remove_all(folder_); }

    std::string file() const { return folder_ / "arm.bsr"; }

    std::string messages() const { return text(folder_ / "messages.txt"); }

    static std::string text(const std::filesystem::path& path) {
        std::ifstream file(path, std::ios::binary);
        return {std::istreambuf_iterator<char>(file), {}};
    }

    /// Starts ec-record for this controller and file().
    Program recorder(Texts options = {}) const {
        options.insert(options.end(), {"--port", std::to_string(port_), "127.0.0.1", file()});
        return {std::move(options), folder_ / "messages.txt"};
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
    tcp::acceptor controller_{io_, {asio::ip::make_address("127.0.0.1"), 0}};  // any free port
    std::uint16_t port_ = controller_.local_endpoint().port();
    std::filesystem::path folder_;
};

TEST_F(EcRecord, KeepsEveryByteWithItsTime) {
    const Program program = recorder();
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
    EXPECT_THAT(messages(), HasSubstr("the connection ended"));
    EXPECT_THAT(messages(), HasSubstr("204 kB in"));
}

TEST_F(EcRecord, EndsAfterTheTimeAskedFor) {
    const Time start = std::chrono::steady_clock::now();
    const Program program = recorder({"--seconds", "0.5"});
    send_states(connection());

    EXPECT_EQ(program.exit_code(), 0) << messages();
    EXPECT_GE(std::chrono::steady_clock::now() - start, 500ms);

    const auto recording = Reader::open(file());
    ASSERT_TRUE(recording.has_value()) << recording.error();
    EXPECT_THAT(recording->note(),
                HasSubstr(std::format(R"("device":"arm","port":"127.0.0.1:{}")", port_)));
    ec::StateDecoder decoder;
    for (const Chunk& chunk : chunks()) {
        decoder.decode(chunk.bytes);
    }
    EXPECT_THAT(decoder.report().states, AllOf(Ge(10), Le(100)));  // 62 if nothing is slow
    EXPECT_EQ(decoder.report().skipped_bytes, 0);
    EXPECT_THAT(messages(), HasSubstr("kB/s"));
}

class EcRecordSignal : public EcRecord, public testing::WithParamInterface<int> {};

TEST_P(EcRecordSignal, EndsTheRecording) {
    const Program program = recorder();
    tcp::socket controller = connection();
    asio::write(controller, asio::buffer("state", 5));
    while (chunks().empty()) {
        std::this_thread::sleep_for(1ms);
    }

    program.send_signal(GetParam());

    EXPECT_EQ(program.exit_code(), 0) << messages();
    EXPECT_EQ(chunks().size(), 1);
}

INSTANTIATE_TEST_SUITE_P(, EcRecordSignal, testing::Values(SIGINT, SIGTERM));

TEST_F(EcRecord, EndsWhenTheFileCannotGrow) {
    // The program inherits this: a write beyond the limit then fails, as on a full disk.
    ASSERT_NE(std::signal(SIGXFSZ, SIG_IGN), SIG_ERR);
    const Program program = recorder();
    tcp::socket controller = connection();
    program.limit_files(4096);
    send_states(std::move(controller));

    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(messages(), HasSubstr("cannot be extended: File too large"));
    EXPECT_FALSE(chunks().empty());
}

TEST_F(EcRecord, LeavesNoFileWithoutData) {
    const Program program = recorder();
    connection().close();

    EXPECT_EQ(program.exit_code(), 1);
    EXPECT_THAT(messages(), AllOf(HasSubstr("nothing came"), Not(HasSubstr("kB/s"))));
    EXPECT_FALSE(std::filesystem::exists(file()));
}

TEST_F(EcRecord, SaysWhenNobodyAnswers) {
    controller_.close();

    EXPECT_EQ(recorder().exit_code(), 1);
    EXPECT_THAT(messages(), HasSubstr("127.0.0.1: Connection refused"));
    EXPECT_FALSE(std::filesystem::exists(file()));
}

TEST_F(EcRecord, DoesNotReplaceAFile) {
    std::ofstream(file()) << "precious";

    EXPECT_EQ(recorder().exit_code(), 1);
    EXPECT_THAT(messages(), HasSubstr(file()));
    EXPECT_EQ(text(file()), "precious");
}

TEST_F(EcRecord, ExplainsItselfWhenTheArgumentsAreWrong) {
    const std::vector<Texts> wrong{
        {},
        {"127.0.0.1"},
        {"127.0.0.1", file(), "more"},
        {"--port", "127.0.0.1", file()},
        {"--port", "0", "127.0.0.1", file()},
        {"--port", "65536", "127.0.0.1", file()},
        {"--port", "80x", "127.0.0.1", file()},
        {"--seconds", "-1", "127.0.0.1", file()},
        {"--second", "1", "127.0.0.1", file()},
    };
    for (const Texts& arguments : wrong) {
        const Program program(arguments, folder_ / "messages.txt");
        EXPECT_EQ(program.exit_code(), 2) << testing::PrintToString(arguments);
        EXPECT_THAT(messages(), HasSubstr("usage: ec-record"));
    }
    EXPECT_FALSE(std::filesystem::exists(file()));
}

}  // namespace

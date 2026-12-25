#include "running.hpp"

#include <ec-protocol/calls.hpp>

#include <fcntl.h>
#include <spawn.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <format>
#include <fstream>
#include <functional>
#include <iterator>
#include <ranges>
#include <thread>

using namespace std::chrono_literals;

namespace ec::apps {
namespace {

constexpr auto kPatience = 30s;  // nothing here takes a third of it

/// Whether it became true in time.
bool wait_until(const std::function<bool()>& condition) {
    const auto end = std::chrono::steady_clock::now() + kPatience;
    while (!condition()) {
        if (std::chrono::steady_clock::now() > end) {
            return false;
        }
        std::this_thread::sleep_for(2ms);
    }
    return true;
}

}  // namespace

std::string text(const std::filesystem::path& file) {
    std::ifstream stream(file, std::ios::binary);
    return {std::istreambuf_iterator<char>(stream), {}};
}

Running::Running(const std::string& program, Texts arguments, const std::filesystem::path& folder,
                 Console console)
    : output_(folder / (program + ".out")), errors_(folder / (program + ".err")) {
    const std::string path = EC_PROGRAMS "/" + program;
    arguments.insert(arguments.begin(), path);
    auto argv = arguments | std::views::transform([](std::string& text) { return text.data(); }) |
                std::ranges::to<std::vector>();
    argv.push_back(nullptr);

    posix_spawnattr_t attributes;
    ::posix_spawnattr_init(&attributes);
    posix_spawn_file_actions_t files;
    ::posix_spawn_file_actions_init(&files);
    if (console == Console::person) {
        // In a session of its own the program opens the terminal, so it becomes the one from which
        // the signals of the keys come.
        terminal_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
        ::grantpt(terminal_);
        ::unlockpt(terminal_);
        ::posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSID);
        std::array<char, 64> name{};
        ::ptsname_r(terminal_, name.data(), name.size());
        ::posix_spawn_file_actions_addopen(&files, STDIN_FILENO, name.data(), O_RDWR, 0);
        ::posix_spawn_file_actions_adddup2(&files, STDIN_FILENO, STDOUT_FILENO);
        ::posix_spawn_file_actions_adddup2(&files, STDIN_FILENO, STDERR_FILENO);
    } else {
        constexpr int kNew = O_CREAT | O_WRONLY | O_TRUNC;
        ::posix_spawn_file_actions_addopen(&files, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
        ::posix_spawn_file_actions_addopen(&files, STDOUT_FILENO, output_.c_str(), kNew, 0600);
        ::posix_spawn_file_actions_addopen(&files, STDERR_FILENO, errors_.c_str(), kNew, 0600);
    }
    EXPECT_EQ(::posix_spawn(&id_, path.c_str(), &files, &attributes, argv.data(), environ), 0);
    ::posix_spawn_file_actions_destroy(&files);
    ::posix_spawnattr_destroy(&attributes);
}

Running::~Running() {
    if (!over()) {
        send_signal(SIGKILL);
        ::waitpid(id_, nullptr, 0);
    }
    close_terminal();
}

void Running::send_signal(int signal) const {
    ::kill(id_, signal);
}

void Running::limit_files(std::size_t bytes) const {
    const rlimit limit{bytes, bytes};
    ::prlimit(id_, RLIMIT_FSIZE, &limit, nullptr);
}

void Running::type(std::string_view keys) const {
    EXPECT_EQ(::write(terminal_, keys.data(), keys.size()), std::ssize(keys));
}

void Running::close_terminal() {
    if (terminal_ >= 0) {
        ::close(terminal_);
        terminal_ = -1;
    }
}

std::string Running::output() {
    if (terminal_ < 0) {
        return shown_.empty() ? text(output_) : shown_;
    }
    std::array<char, 4096> piece;
    for (ssize_t size; (size = ::read(terminal_, piece.data(), piece.size())) > 0;) {
        shown_.append(piece.data(), static_cast<std::size_t>(size));
    }
    return shown_;
}

std::string Running::errors() const {
    return text(errors_);
}

bool Running::says(std::string_view words) {
    const auto said = [&] { return output().contains(words) || errors().contains(words); };
    wait_until([&] { return said() || over(); });
    return said();
}

bool Running::over() {
    if (!over_) {
        over_ = ::waitpid(id_, &status_, WNOHANG) != 0;
    }
    return over_;
}

int Running::exit_code() {
    if (!wait_until([this] { return over(); })) {
        return -1;
    }
    return WIFEXITED(status_) ? WEXITSTATUS(status_) : -1;
}

ProgramTest::ProgramTest() {
    std::string name = std::filesystem::temp_directory_path() / "ec-driver-XXXXXX";
    folder = ::mkdtemp(name.data());

    // The number of a process has 22 bits at most (proc_pid_max(5)), and every test is one.
    const auto id = static_cast<unsigned>(::getpid());
    address = std::format("127.{}.{}.{}", 1 + (id >> 16), (id >> 8) & 0xff, id & 0xff);
}

ProgramTest::~ProgramTest() {
    std::filesystem::remove_all(folder);
}

const Joints kHome = kDegree * Joints{174, -95, 91, -86, 90, -6};

ArmTest::ArmTest()
    : simulator(
          [this](std::string_view call, const sim::Reply&) {
              const std::scoped_lock lock(mutex_);
              heard_.emplace_back(call);
          },
          {.address = address, .calls = 8055, .states = 8056}, sim::Controller(ec66(), kHome)) {
}

State ArmTest::state() {
    return simulator.with([](const sim::Controller& it, sim::Time now) { return it.state(now); });
}

Texts ArmTest::changes() {
    const std::scoped_lock lock(mutex_);
    Texts names;
    for (const std::string& line : heard_) {
        const std::size_t begin = line.find(R"("method":")") + 10;
        const std::string name = line.substr(begin, line.find('"', begin) - begin);
        if (!only_asks(name)) {
            names.push_back(name);
        }
    }
    return names;
}

}  // namespace ec::apps

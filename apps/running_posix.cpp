#include "running.hpp"

#include <fcntl.h>
#include <spawn.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <csignal>
#include <cstdlib>
#include <iterator>
#include <ranges>

namespace ec::apps {

struct Running::System {
    pid_t id = -1;
    int terminal = -1;  ///< our side of it
    std::string shown;
    std::optional<int> result;
};

Running::Running(const std::string& program, const Texts& arguments,
                 const std::filesystem::path& folder, Console console)
    : output_(folder / (program + ".out")), errors_(folder / (program + ".err")), console_(console),
      system_(std::make_unique<System>()) {
    Texts words{EC_PROGRAMS "/" + program};
    words.append_range(arguments);
    auto argv = words | std::views::transform([](std::string& word) { return word.data(); }) |
                std::ranges::to<std::vector>();
    argv.push_back(nullptr);

    posix_spawnattr_t attributes;
    ::posix_spawnattr_init(&attributes);
    posix_spawn_file_actions_t files;
    ::posix_spawn_file_actions_init(&files);
    if (console == Console::person) {
        // In a session of its own the program opens the terminal, so it becomes the one from which
        // the signals of the keys come.
        const int terminal = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
        ::grantpt(terminal);
        ::unlockpt(terminal);
        ::posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSID);
        std::array<char, 64> name{};
        ::ptsname_r(terminal, name.data(), name.size());
        ::posix_spawn_file_actions_addopen(&files, STDIN_FILENO, name.data(), O_RDWR, 0);
        ::posix_spawn_file_actions_adddup2(&files, STDIN_FILENO, STDOUT_FILENO);
        ::posix_spawn_file_actions_adddup2(&files, STDIN_FILENO, STDERR_FILENO);
        system_->terminal = terminal;
    } else {
        constexpr int kNew = O_CREAT | O_WRONLY | O_TRUNC;
        ::posix_spawn_file_actions_addopen(&files, STDIN_FILENO, "/dev/null", O_RDONLY, 0);
        ::posix_spawn_file_actions_addopen(&files, STDOUT_FILENO, output_.c_str(), kNew, 0600);
        ::posix_spawn_file_actions_addopen(&files, STDERR_FILENO, errors_.c_str(), kNew, 0600);
    }
    // The program inherits this: a write beyond limit_files() then fails, as on a full disk.
    EXPECT_NE(std::signal(SIGXFSZ, SIG_IGN), SIG_ERR);
    EXPECT_EQ(::posix_spawn(&system_->id, argv[0], &files, &attributes, argv.data(), environ), 0);
    ::posix_spawn_file_actions_destroy(&files);
    ::posix_spawnattr_destroy(&attributes);
}

Running::~Running() {
    if (!result()) {
        ::kill(id(), SIGKILL);
        ::waitpid(id(), nullptr, 0);
    }
    close_terminal();
}

int Running::id() const {
    return system_->id;
}

void Running::interrupt() const {
    ::kill(id(), SIGINT);
}

bool Running::limit_files(std::size_t bytes) const {
    const rlimit limit{bytes, bytes};
    return ::prlimit(id(), RLIMIT_FSIZE, &limit, nullptr) == 0;
}

void Running::type(std::string_view keys) const {
    EXPECT_EQ(::write(system_->terminal, keys.data(), keys.size()), std::ssize(keys));
}

void Running::close_terminal() {
    if (system_->terminal >= 0) {
        ::close(system_->terminal);
        system_->terminal = -1;
    }
}

std::optional<int> Running::result() {
    int status = 0;
    if (!system_->result && ::waitpid(id(), &status, WNOHANG) != 0) {
        system_->result = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
    }
    return system_->result;
}

std::string Running::shown() {
    std::array<char, 4096> piece;
    for (ssize_t size; (size = ::read(system_->terminal, piece.data(), piece.size())) > 0;) {
        system_->shown.append(piece.data(), static_cast<std::size_t>(size));
    }
    return system_->shown;
}

namespace {

std::function<void(Running&)> pressed(std::string_view keys) {
    return [keys](Running& program) { program.type(keys); };
}

std::function<void(Running&)> sent(int signal) {
    return [signal](Running& program) { ::kill(program.id(), signal); };
}

}  // namespace

std::vector<Interruption> interruptions_at_a_terminal() {
    return {{"CtrlC", pressed("\x03")},
            {"CtrlCAgainAndAgain", pressed("\x03\x03\x03")},
            {"CtrlBackslash", pressed("\x1c")},
            {"CtrlZ", pressed("\x1a")},
            {"ClosedWindow", &Running::close_terminal},
            {"SigTerm", sent(SIGTERM)}};
}

std::vector<Interruption> interruptions_without_a_terminal() {
    return {{"SigInt", sent(SIGINT)}, {"SigTerm", sent(SIGTERM)}, {"SigHup", sent(SIGHUP)}};
}

std::string end_of_input() {
    return "\x04";
}

int process_id() {
    return ::getpid();
}

}  // namespace ec::apps

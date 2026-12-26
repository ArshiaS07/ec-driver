#include "terminal.hpp"

#include <asio.hpp>

#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <system_error>
#include <tuple>

namespace ec::apps {

void prepare_output() {
    std::ignore = std::setvbuf(stdout, nullptr, _IOLBF, BUFSIZ);
    std::ignore = std::signal(SIGPIPE, SIG_IGN);
}

bool input_is_terminal() {
    return ::isatty(STDIN_FILENO) != 0;
}

bool output_is_terminal() {
    return ::isatty(STDOUT_FILENO) != 0;
}

struct StopSignals::System {
    asio::thread_pool io{1};
    asio::signal_set signals{io};
};

StopSignals::StopSignals() : system_(std::make_unique<System>()) {
    for (const int signal : {SIGINT, SIGQUIT, SIGTERM, SIGHUP, SIGTSTP}) {
        system_->signals.add(signal);
    }
    system_->signals.async_wait([this](std::error_code error, int) {
        if (!error) {
            stop_.request_stop();
        }
    });
}

StopSignals::~StopSignals() = default;

}  // namespace ec::apps

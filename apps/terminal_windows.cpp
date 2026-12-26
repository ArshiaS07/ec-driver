#include "terminal.hpp"

#include <windows.h>

#include <cstdio>
#include <mutex>
#include <tuple>

namespace ec::apps {
namespace {

/// Whether it is a terminal, and how it is set. (_isatty takes NUL for a terminal as well.)
bool get_mode(HANDLE handle, DWORD& mode) {
    return ::GetConsoleMode(handle, &mode) != 0;
}

/// While it lives, the terminal takes what is written to it for UTF-8.
class Utf8Output {
public:
    Utf8Output() { ::SetConsoleOutputCP(CP_UTF8); }
    ~Utf8Output() { ::SetConsoleOutputCP(before_); }

    Utf8Output(const Utf8Output&) = delete;
    Utf8Output& operator=(const Utf8Output&) = delete;

private:
    const UINT before_ = ::GetConsoleOutputCP();
};

// Windows calls the handler without an argument of ours, so what it stops is global.
std::mutex mutex;
std::stop_source to_stop(std::nostopstate);

void set_to_stop(const std::stop_source& stop) {
    const std::scoped_lock lock(mutex);
    to_stop = stop;
}

std::stop_source get_to_stop() {
    const std::scoped_lock lock(mutex);
    return to_stop;
}

/// Runs in a thread of its own (HandlerRoutine).
BOOL WINAPI on_control(DWORD event) {
    std::stop_source stop = get_to_stop();
    if (!stop.stop_possible()) {
        return FALSE;  // Windows ends the program
    }
    stop.request_stop();
    if (event != CTRL_C_EVENT && event != CTRL_BREAK_EVENT) {
        // The window is closed. Windows ends the program as soon as this returns, or after 5 s.
        // Before that the arm stands, and main() ends it.
        ::Sleep(INFINITE);
    }
    return TRUE;
}

}  // namespace

void prepare_output() {
    static const Utf8Output utf8;
    std::ignore = std::setvbuf(stdout, nullptr, _IONBF, 0);  // there is no _IOLBF on Windows
    const HANDLE output = ::GetStdHandle(STD_OUTPUT_HANDLE);
    if (DWORD mode = 0; get_mode(output, mode)) {
        ::SetConsoleMode(output, mode | ENABLE_VIRTUAL_TERMINAL_PROCESSING);
    }
}

bool input_is_terminal() {
    DWORD mode = 0;
    return get_mode(::GetStdHandle(STD_INPUT_HANDLE), mode);
}

bool output_is_terminal() {
    DWORD mode = 0;
    return get_mode(::GetStdHandle(STD_OUTPUT_HANDLE), mode);
}

/// How the keyboard and the mouse are set. In the classic console a click into the window marks text.
/// Then the program's output has to wait, and Ctrl-C copies the text instead of stopping the arm.
struct StopSignals::System {
    System() {
        if (get_mode(input, before)) {
            ::SetConsoleMode(input, (before & ~ENABLE_QUICK_EDIT_MODE) | ENABLE_EXTENDED_FLAGS);
        }
    }
    ~System() {
        if (before != 0) {
            ::SetConsoleMode(input, before | ENABLE_EXTENDED_FLAGS);
        }
    }

    HANDLE input = ::GetStdHandle(STD_INPUT_HANDLE);
    DWORD before = 0;
};

StopSignals::StopSignals() : system_(std::make_unique<System>()) {
    set_to_stop(stop_);
    ::SetConsoleCtrlHandler(on_control, TRUE);
    ::SetConsoleCtrlHandler(nullptr,
                            FALSE);  // whoever started the program may have disabled Ctrl-C
}

StopSignals::~StopSignals() {
    set_to_stop(std::stop_source(std::nostopstate));
}

}  // namespace ec::apps

#include "running.hpp"

#include <windows.h>

#include <algorithm>
#include <array>
#include <system_error>
#include <thread>

namespace ec::apps {
namespace {

void check(bool done) {
    if (!done) {
        throw std::system_error(static_cast<int>(::GetLastError()), std::system_category());
    }
}

struct Close {
    void operator()(HANDLE handle) const { ::CloseHandle(handle); }
};
using Handle = std::unique_ptr<void, Close>;

struct Pipe {
    Pipe() {
        HANDLE read = nullptr;
        HANDLE write = nullptr;
        check(::CreatePipe(&read, &write, nullptr, 0) != 0);
        to_read.reset(read);
        to_write.reset(write);
    }
    Handle to_read, to_write;
};

/// A file for a program that is started from here.
Handle open(const std::string& name, DWORD access, DWORD creation) {
    SECURITY_ATTRIBUTES inherited{.nLength = sizeof(SECURITY_ATTRIBUTES), .bInheritHandle = TRUE};
    const HANDLE file =
        ::CreateFileA(name.c_str(), access, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                      &inherited, creation, FILE_ATTRIBUTE_NORMAL, nullptr);
    check(file != INVALID_HANDLE_VALUE);
    return Handle(file);
}

/// Windows passes one line on, and the program takes it apart. So an argument stands in quotes, with
/// a backslash before each quote in it, and twice as many where backslashes stand before a quote
/// already (CommandLineToArgvW).
std::string in_quotes(std::string_view argument) {
    std::string text = "\"";
    std::size_t backslashes = 0;
    for (const char c : argument) {
        if (c == '"') {
            text.append(backslashes + 1, '\\');
        }
        backslashes = c == '\\' ? backslashes + 1 : 0;
        text += c;
    }
    text.append(backslashes, '\\');
    return text += '"';
}

/// Without the sequences that place and colour it (ECMA-48), and without carriage returns.
std::string plain(std::string_view text) {
    std::string words;
    for (std::size_t i = 0; i < text.size(); ++i) {
        if (text[i] != '\x1b') {
            if (text[i] != '\r') {
                words += text[i];
            }
        } else if (text.substr(i + 1).starts_with('[')) {  // up to a letter, or @[\]^_`{|}~
            i = std::min(text.find_first_not_of("[0123456789:;<=>? !\"#$%&'()*+,-./", i + 1),
                         text.size());
        } else if (text.substr(i + 1).starts_with(']')) {  // a title, up to BEL
            i = std::min(text.find('\a', i), text.size());
        } else {  // of one letter
            ++i;
        }
    }
    return words;
}

}  // namespace

struct Running::System {
    Handle process;
    HPCON terminal = nullptr;
    Handle keyboard;
    std::mutex mutex;
    std::string shown;
    std::jthread screen;  ///< reads what the terminal shows, until it is closed
};

Running::Running(const std::string& program, const Texts& arguments,
                 const std::filesystem::path& folder, Console console)
    : output_(folder / (program + ".out")), errors_(folder / (program + ".err")), console_(console),
      system_(std::make_unique<System>()) {
    // Also without a person there is a terminal, because Ctrl-C can only come from there. Its lines
    // are so long that none is broken.
    Pipe keys;
    Pipe picture;
    check(::CreatePseudoConsole({.X = 500, .Y = 100}, keys.to_read.get(), picture.to_write.get(), 0,
                                &system_->terminal) == S_OK);

    SIZE_T size = 0;
    ::InitializeProcThreadAttributeList(nullptr, 1, 0, &size);
    std::vector<std::byte> memory(size);
    auto* const attributes = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(memory.data());
    check(::InitializeProcThreadAttributeList(attributes, 1, 0, &size) != 0);
    check(::UpdateProcThreadAttribute(attributes, 0, PROC_THREAD_ATTRIBUTE_PSEUDOCONSOLE,
                                      system_->terminal, sizeof(HPCON), nullptr, nullptr) != 0);

    // Without files these stay empty. Then the program takes the terminal, and not what this test has.
    STARTUPINFOEXA start{};
    start.StartupInfo.cb = sizeof(start);
    start.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
    start.lpAttributeList = attributes;
    Handle input;
    Handle output;
    Handle errors;
    if (console == Console::script) {
        input = open("NUL", GENERIC_READ, OPEN_EXISTING);
        output = open(output_.string(), GENERIC_WRITE, CREATE_ALWAYS);
        errors = open(errors_.string(), GENERIC_WRITE, CREATE_ALWAYS);
        start.StartupInfo.hStdInput = input.get();
        start.StartupInfo.hStdOutput = output.get();
        start.StartupInfo.hStdError = errors.get();
    }

    std::string line = in_quotes(EC_PROGRAMS "/" + program + ".exe");
    for (const std::string& argument : arguments) {
        line += ' ' + in_quotes(argument);
    }
    ::SetConsoleCtrlHandler(nullptr, FALSE);  // the program inherits whether Ctrl-C is disabled
    PROCESS_INFORMATION process{};
    check(::CreateProcessA(nullptr, line.data(), nullptr, nullptr, TRUE,
                           EXTENDED_STARTUPINFO_PRESENT, nullptr, nullptr, &start.StartupInfo,
                           &process) != 0);
    ::CloseHandle(process.hThread);
    ::DeleteProcThreadAttributeList(attributes);

    system_->process.reset(process.hProcess);
    system_->keyboard = std::move(keys.to_write);
    system_->screen = std::jthread([system = system_.get(), picture = std::move(picture.to_read)] {
        std::array<char, 4096> piece;
        for (DWORD got = 0; ::ReadFile(picture.get(), piece.data(),
                                       static_cast<DWORD>(piece.size()), &got, nullptr) != 0;) {
            const std::scoped_lock lock(system->mutex);
            system->shown.append(piece.data(), got);
        }
    });
}

Running::~Running() {
    if (!result()) {
        ::TerminateProcess(system_->process.get(), 1);
        ::WaitForSingleObject(system_->process.get(), INFINITE);
    }
    close_terminal();
}

int Running::id() const {
    return static_cast<int>(::GetProcessId(system_->process.get()));
}

void Running::interrupt() const {
    type("\x03");
}

bool Running::limit_files(std::size_t) const {
    return false;
}

void Running::type(std::string_view keys) const {
    std::string pressed(keys);
    std::ranges::replace(pressed, '\n', '\r');
    DWORD written = 0;
    check(::WriteFile(system_->keyboard.get(), pressed.data(), static_cast<DWORD>(pressed.size()),
                      &written, nullptr) != 0);
}

void Running::close_terminal() {
    if (system_->terminal != nullptr) {
        ::ClosePseudoConsole(system_->terminal);
        system_->terminal = nullptr;
    }
}

std::optional<int> Running::result() {
    if (::WaitForSingleObject(system_->process.get(), 0) != WAIT_OBJECT_0) {
        return {};
    }
    DWORD code = 0;
    check(::GetExitCodeProcess(system_->process.get(), &code) != 0);
    return code < 0x80000000 ? static_cast<int>(code) : -1;  // or else the NTSTATUS that ended it
}

std::string Running::shown() {
    if (result()) {  // what it said last may still be on its way
        close_terminal();
        if (system_->screen.joinable()) {
            system_->screen.join();
        }
    }
    const std::scoped_lock lock(system_->mutex);
    return plain(system_->shown);
}

namespace {

std::function<void(Running&)> pressed(std::string_view keys) {
    return [keys](Running& program) { program.type(keys); };
}

}  // namespace

std::vector<Interruption> interruptions_at_a_terminal() {
    return {{"CtrlC", pressed("\x03")},
            {"CtrlCAgainAndAgain", pressed("\x03\x03\x03")},
            {"ClosedWindow", &Running::close_terminal}};
}

std::vector<Interruption> interruptions_without_a_terminal() {
    return {{"CtrlC", &Running::interrupt}, {"ClosedWindow", &Running::close_terminal}};
}

std::string end_of_input() {
    return "\x1a\n";
}

int process_id() {
    return static_cast<int>(::GetCurrentProcessId());
}

}  // namespace ec::apps

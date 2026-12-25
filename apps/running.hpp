// For the tests of the programs: a program as it runs for a script or for a person, and a simulated
// arm for it.
#pragma once

#include <ec-arm/arm.hpp>
#include <ec-protocol/state.hpp>
#include <ec-sim/controller.hpp>
#include <ec-sim/simulator.hpp>

#include <gtest/gtest.h>

#include <sys/types.h>

#include <cstddef>
#include <filesystem>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

namespace ec::apps {

using Texts = std::vector<std::string>;

/// What a file holds.
std::string text(const std::filesystem::path& file);

enum class Console {
    script,  ///< no input, and what the program says goes into files
    person,  ///< a terminal for everything
};

class Running {
public:
    /// Starts it. Its files for what it says are in `folder`.
    Running(const std::string& program, Texts arguments, const std::filesystem::path& folder,
            Console console = Console::script);
    ~Running();  ///< ends it if it still runs

    Running(const Running&) = delete;
    Running& operator=(const Running&) = delete;

    void send_signal(int signal) const;

    /// From now on none of its files can grow beyond this.
    void limit_files(std::size_t bytes) const;

    // Only for a person
    void type(std::string_view keys) const;  ///< "\x03" is Ctrl-C, and "\x1a" is Ctrl-Z
    void close_terminal();

    std::string output();  ///< so far. On a terminal it includes the errors and what was typed
    std::string errors() const;  ///< so far

    /// Waits until it has said this, in its output or as an error. False if it never does.
    bool says(std::string_view words);

    /// Waits for the end. -1 if a signal was the end, or if none came for a long time.
    int exit_code();

private:
    bool over();

    std::filesystem::path output_, errors_;
    int terminal_ = -1;  ///< our side of it
    std::string shown_;  ///< on the terminal
    pid_t id_ = -1;
    int status_ = -1;
    bool over_ = false;
};

/// A test with a folder and an address of its own: tests run at the same time, and the programs want
/// the ports of a real controller. All of 127.0.0.0/8 is this PC (RFC 1122, 3.2.1.3).
struct ProgramTest : testing::Test {
    ProgramTest();
    ~ProgramTest() override;

    std::filesystem::path folder;
    std::string address;
};

/// The flange looks down, in front of the arm.
extern const Joints kHome;

/// With a simulated arm at that address.
struct ArmTest : ProgramTest {
    ArmTest();

    State state();

    /// The names of the calls that came and are not only questions.
    Texts changes();

private:
    std::mutex mutex_;
    Texts heard_;

public:
    sim::Simulator simulator;  // the last one: its thread uses the others
};

}  // namespace ec::apps

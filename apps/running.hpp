// For the tests of the programs: a program as it runs for a script or for a person, and a simulated
// arm for it. What every system does its own way has a source for each of them.
#pragma once

#include <ec-arm/arm.hpp>
#include <ec-protocol/state.hpp>
#include <ec-sim/controller.hpp>
#include <ec-sim/simulator.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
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
    Running(const std::string& program, const Texts& arguments, const std::filesystem::path& folder,
            Console console = Console::script);
    ~Running();  ///< ends it if it still runs

    Running(const Running&) = delete;
    Running& operator=(const Running&) = delete;

    int id() const;  ///< of its process

    void interrupt() const;  ///< what Ctrl-C does, also without a person

    /// From now on none of its files can grow beyond this. False if the system knows no such limit.
    bool limit_files(std::size_t bytes) const;

    // Only for a person
    void type(std::string_view keys) const;  ///< "\n" is Enter, and "\x03" is Ctrl-C
    void close_terminal();

    std::string output();  ///< so far. On a terminal it includes the errors and what was typed
    std::string errors() const;  ///< so far

    /// Waits until it has said this, in its output or as an error. False if it never does.
    bool says(std::string_view words);

    /// Waits for the end. -1 if the program was not the one who ended it, or if it took too long.
    int exit_code();

private:
    std::optional<int> result();  ///< the exit code, once there is one
    std::string shown();          ///< on the terminal

    struct System;

    std::filesystem::path output_, errors_;
    Console console_;
    std::unique_ptr<System> system_;
};

/// Something from outside that ends a program, unless it takes care of it.
struct Interruption {
    std::string name;
    std::function<void(Running&)> happens;
    friend std::ostream& operator<<(std::ostream& out, const Interruption& it) {
        return out << it.name;
    }
};

/// All that this system has.
std::vector<Interruption> interruptions_at_a_terminal();
std::vector<Interruption> interruptions_without_a_terminal();

/// The keys that say in a terminal that there will be no more input.
std::string end_of_input();

int process_id();  ///< of this test

/// A test with a folder and an address of its own: tests run at the same time, and the programs want
/// the ports of a real controller. All of 127.0.0.0/8 is this PC (RFC 1122, 3.2.1.3).
struct ProgramTest : testing::Test {
    ProgramTest();
    ~ProgramTest() override;

    /// The name of a file there, as an argument.
    std::string in_folder(std::string_view file) const { return (folder / file).string(); }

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

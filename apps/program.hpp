// What the programs have in common: their arguments, their end, and the person at the terminal.
#pragma once

#include <ec-arm/arm.hpp>
#include <ec-arm/trajectory.hpp>
#include <ec-driver/client.hpp>
#include <ec-driver/robot.hpp>
#include <ec-protocol/error.hpp>

#include <CLI/CLI.hpp>
#include <asio.hpp>

#include <expected>
#include <functional>
#include <stdexcept>
#include <stop_token>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace ec::apps {

/// Reads the arguments and does the work. An exception ends the program with its message, after the
/// destructors have stopped the arm and switched its servos off. Returns the exit code: 0 if all went
/// well, 1 if not, and 2 for arguments that are not as in --help.
int run(CLI::App& app, int argc, char** argv, const std::function<void()>& work);

// Arguments that several programs have
void add_address(CLI::App& app, std::string& address);
void add_path(CLI::App& app, std::string& file);
void add_arm(CLI::App& app, std::string& file);
void add_frames(CLI::App& app, std::string& file);
void add_journal(CLI::App& app, std::string& file);
void add_yes(CLI::App& app, bool& yes);
CLI::Option* add_joints(CLI::App& app, const std::string& name, std::vector<double>& degrees,
                        const std::string& meaning);

/// Six angles in degrees, as a person gives them, in radians.
Joints from_degrees(const std::vector<double>& six);

inline std::string in_words(const std::string& message) {
    return message;
}
inline std::string in_words(const Error& error) {
    return error.message;
}

/// The value, or an exception that says why there is none.
template <class T, class E>
T or_throw(std::expected<T, E> result) {
    if (!result) {
        throw std::runtime_error(in_words(result.error()));
    }
    return *std::move(result);
}

/// For the calls of a program. Without a name of a file there is no journal.
ClientSettings with_journal(const std::string& file);

/// While it lives, Ctrl-C and the other signals that would end the program only ask for a stop. So
/// does Ctrl-Z: a program that sleeps cannot stop its arm.
class StopSignals {
public:
    StopSignals();

    std::stop_token token() const { return stop_.get_token(); }

private:
    std::stop_source stop_;
    asio::thread_pool io_{1};
    asio::signal_set signals_{io_};
};

/// Asks a person for a y. Without a terminal there is nobody to ask, and the answer is no.
bool agreed(std::string_view question);

}  // namespace ec::apps

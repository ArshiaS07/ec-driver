#include "program.hpp"

#include <ec-driver/journal.hpp>

#include <exception>
#include <iostream>
#include <print>

namespace ec::apps {

int run(CLI::App& app, int argc, char** argv, const std::function<void()>& work) {
    app.set_version_flag("--version", EC_VERSION);
    try {
        app.parse(argc, argv);
    } catch (const CLI::ParseError& e) {
        return app.exit(e) == 0 ? 0 : 2;  // --help and --version are no mistakes
    }
    prepare_output();
    try {
        work();
        return 0;
    } catch (const std::exception& e) {
        // The terminal may be gone. Unlike std::println this does not throw then.
        std::cerr << app.get_name() << ": " << e.what() << '\n';
        return 1;
    }
}

void add_address(CLI::App& app, std::string& address) {
    app.add_option("ADDRESS", address, "of the controller, for example 192.168.1.200")
        ->required()
        ->type_name("");
}

void add_path(CLI::App& app, std::string& file) {
    app.add_option("PATH", file, "a path file, see docs/path-file.md")->required()->type_name("");
}

void add_arm(CLI::App& app, std::string& file) {
    app.add_option("--arm", file, "the arm, a file that ec-info --save has written")
        ->required()
        ->type_name("FILE");
}

void add_frames(CLI::App& app, std::string& file) {
    app.add_option("--frames", file,
                   "which tool the path moves, and from where it is seen, see docs/frames-file.md. "
                   "Without it the flange, seen from the base")
        ->type_name("FILE");
}

void add_journal(CLI::App& app, std::string& file) {
    app.add_option("--journal", file, "a new file for all calls, see docs/journal.md")
        ->type_name("FILE");
}

void add_yes(CLI::App& app, bool& yes) {
    app.add_flag("--yes", yes, "moves the arm without asking first");
}

CLI::Option* add_joints(CLI::App& app, const std::string& name, std::vector<double>& degrees,
                        const std::string& meaning) {
    return app.add_option(name, degrees, meaning)->expected(6)->option_text("J1 ... J6");
}

Joints from_degrees(const std::vector<double>& six) {
    return kDegree * Joints::Map(six.data());
}

ClientSettings with_journal(const std::string& file) {
    return file.empty() ? ClientSettings{} : ClientSettings{.listener = or_throw(journal(file))};
}

bool agreed(std::string_view question) {
    if (!input_is_terminal()) {
        std::println("{} There is no terminal to ask at, so no. With --yes it goes on.", question);
        return false;
    }
    std::cout << question << " [y/N] " << std::flush;
    std::string answer;
    std::getline(std::cin, answer);
    return answer == "y" || answer == "Y" || answer == "yes";
}

}  // namespace ec::apps

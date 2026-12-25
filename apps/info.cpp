// ec-info: what the controller says about itself and its arm.

#include "program.hpp"

#include <ec-arm/arm_file.hpp>
#include <ec-driver/robot.hpp>
#include <ec-protocol/calls.hpp>
#include <ec-protocol/obstacle.hpp>

#include <format>
#include <fstream>
#include <print>
#include <stdexcept>
#include <string>

using namespace ec;
using namespace ec::apps;

namespace {

struct Options {
    std::string address, file, journal;
};

/// Never over a file that is there already.
void save(const Arm& arm, const std::string& name) {
    std::ofstream file(name, std::ios::out | std::ios::noreplace);
    if (!(file << to_text(arm) << std::flush)) {
        throw std::runtime_error(std::format("{} is there already, or cannot be written", name));
    }
    std::println("the arm is in {}", name);
}

void ask(const Options& options) {
    Robot robot =
        or_throw(Robot::connect(options.address, {.calls = with_journal(options.journal)}));
    const Geometry arm = or_throw(robot.geometry());
    std::println("version      {}", or_throw(robot.ask(calls::version())));
    std::println("lengths      d1 {:.3f}, a2 {:.3f}, a3 {:.3f}, d4 {:.3f}, d5 {:.3f}, d6 {:.3f} mm",
                 arm.d1 / kMillimetre, arm.a2 / kMillimetre, arm.a3 / kMillimetre,
                 arm.d4 / kMillimetre, arm.d5 / kMillimetre, arm.d6 / kMillimetre);
    std::println("speed        {:g} % at play and remote",
                 100 * or_throw(robot.ask(calls::speed_override())));
    std::println("last alarms  {}", or_throw(robot.ask(calls::last_alarms())));
    for (const Obstacle obstacle : obstacles(or_throw(robot.monitor().latest()))) {
        std::println("in the way   {}", describe(obstacle));
    }
    if (!options.file.empty()) {
        save({arm, ec66().limits}, options.file);
    }
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Asks the controller about itself and its arm. It changes nothing.", "ec-info"};
    Options options;
    add_address(app, options.address);
    app.add_option("--save", options.file, "a new file for the arm, which ec-plan and ec-play need")
        ->type_name("FILE");
    add_journal(app, options.journal);
    return run(app, argc, argv, [&] { ask(options); });
}

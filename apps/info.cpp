// ec-info: what the controller says about itself and its arm.

#include "program.hpp"

#include <ec-arm/arm_file.hpp>
#include <ec-arm/frames_file.hpp>
#include <ec-driver/robot.hpp>
#include <ec-protocol/calls.hpp>
#include <ec-protocol/obstacle.hpp>
#include <ec-protocol/pose.hpp>

#include <format>
#include <fstream>
#include <optional>
#include <print>
#include <stdexcept>
#include <string>

using namespace ec;
using namespace ec::apps;

namespace {

struct Options {
    std::string address, arm, frames, journal;
    std::optional<int> tool, user;
};

/// Never over a file that is there already. The bytes are the same on every system.
void save(const std::string& text, const std::string& name) {
    std::ofstream file(name, std::ios::out | std::ios::binary | std::ios::noreplace);
    if (!(file << text << std::flush)) {
        throw std::runtime_error(std::format("{} is there already, or cannot be written", name));
    }
    std::println("saved        {}", name);
}

/// The six numbers as the pendant shows them.
std::string shown(const Eigen::Isometry3d& pose) {
    Eigen::Array<double, 6, 1> numbers = to_numbers(pose);
    numbers.tail<3>() /= kDegree;
    numbers = (1000 * numbers).round() / 1000 + 0.0;  // which makes 0 of -0
    return std::format("{:.3f}, {:.3f}, {:.3f} mm, {:.3f}, {:.3f}, {:.3f}°", numbers[0], numbers[1],
                       numbers[2], numbers[3], numbers[4], numbers[5]);
}

/// Those that were asked for. In place of the others there is the flange, and the base.
Frames taught(Robot& robot, const Options& options) {
    Frames frames;
    if (options.tool) {
        frames.tool = or_throw(robot.ask(calls::tool(*options.tool)));
        std::println("tool {}       {}", *options.tool, shown(frames.tool));
    }
    if (options.user) {
        frames.work = or_throw(robot.ask(calls::user_frame(*options.user)));
        std::println("user frame {} {}", *options.user, shown(frames.work));
    }
    return frames;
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
    if (!options.arm.empty()) {
        save(to_text(Arm{arm, ec66().limits}), options.arm);
    }
    if (!options.frames.empty()) {
        save(to_text(taught(robot, options)), options.frames);
    }
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Asks the controller about itself and its arm. It changes nothing.", "ec-info"};
    Options options;
    add_address(app, options.address);
    app.add_option("--save", options.arm, "a new file for the arm, which ec-plan and ec-play need")
        ->type_name("FILE");
    auto* const frames =
        app.add_option(
               "--save-frames", options.frames,
               "a new file for a tool and a user frame that were taught on the pendant, see "
               "docs/frames-file.md")
            ->type_name("FILE");
    for (const auto& [name, number, meaning] :
         {std::tuple{"--tool", &options.tool, "the number of the tool. Without it the flange"},
          std::tuple{"--user", &options.user,
                     "the number of the user frame. Without it the base"}}) {
        app.add_option(name, *number, meaning)
            ->needs(frames)
            ->check(CLI::Range(0, 7))
            ->option_text("0 ... 7");
    }
    add_journal(app, options.journal);
    return run(app, argc, argv, [&] { ask(options); });
}

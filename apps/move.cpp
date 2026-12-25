// ec-move: turns the joints of the arm to a place.

#include "drive.hpp"
#include "program.hpp"

#include <ec-arm/trajectory.hpp>
#include <ec-driver/robot.hpp>

#include <format>
#include <print>
#include <stdexcept>
#include <string>
#include <vector>

using namespace ec;
using namespace ec::apps;

namespace {

struct Options {
    std::string address, journal;
    std::vector<double> to;  ///< degrees
    int joint = 0;
    double by = 0;      ///< degrees
    double speed = 10;  ///< percent
    bool yes = false;
};

void move(const Options& options) {
    Robot robot =
        or_throw(Robot::connect(options.address, {.calls = with_journal(options.journal)}));
    const Joints from = or_throw(robot.monitor().latest()).commanded;
    Joints to = from;
    if (options.to.empty()) {
        to[options.joint - 1] += options.by * kDegree;
    } else {
        to = from_degrees(options.to);
    }

    const Limits ends = ec66().limits;
    for (int i = 0; i < 6; ++i) {
        if (to[i] < ends.lowest[i] || to[i] > ends.highest[i]) {
            throw std::runtime_error(
                std::format("J{} cannot turn to {:.1f}°", i + 1, to[i] / kDegree));
        }
        std::println("J{}  {:7.2f}° to {:7.2f}°", i + 1, from[i] / kDegree, to[i] / kDegree);
    }
    std::println("at {} % of the joints' speed", options.speed);
    drive(robot, {JointMove{to, options.speed / 100}}, options.yes);
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{
        "Turns the joints of the arm to a place, so that all arrive together. Nobody checks "
        "what is in their way.",
        "ec-move"};
    Options options;
    add_address(app, options.address);
    auto* where = app.add_option_group("where to")->require_option(1);
    add_joints(*where, "--to", options.to, "all joints, in degrees");
    auto* joint = where->add_option("--joint", options.joint, "or one joint, by an angle")
                      ->option_text("1 ... 6")
                      ->check(CLI::Range(1, 6));
    auto* by = app.add_option("--by", options.by, "the angle for --joint, in degrees")
                   ->option_text("ANGLE");
    joint->needs(by);
    by->needs(joint);
    app.add_option("--speed", options.speed, "in percent of the highest speed. Without it 10")
        ->option_text("PERCENT")
        ->check(CLI::Range(0.01, 100.0));
    add_journal(app, options.journal);
    add_yes(app, options.yes);
    return run(app, argc, argv, [&] { move(options); });
}

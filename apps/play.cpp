// ec-play: the arm follows a path.

#include "drive.hpp"
#include "files.hpp"
#include "program.hpp"

#include <ec-arm/arm.hpp>
#include <ec-driver/robot.hpp>

#include <format>
#include <print>
#include <stdexcept>
#include <string>

using namespace ec;
using namespace ec::apps;

namespace {

/// Nobody has checked the way to the start, so the arm goes there slowly.
constexpr double kApproach = 0.1;

/// The controller computes the flange from the joints with the lengths of its arm. An arm file gives
/// them to the micrometre, so the same arm is off by a hundredth of a millimetre at most.
constexpr double kSameArm = 0.1 * kMillimetre;

struct Options {
    std::string address, path, arm, frames, journal;
    bool yes = false;
};

void play(const Options& options) {
    const auto path = read_path(options.path);
    const Arm arm = read_arm(options.arm);
    const Frames frames = read_frames(options.frames);
    Robot robot =
        or_throw(Robot::connect(options.address, {.calls = with_journal(options.journal)}));

    const State now = or_throw(robot.monitor().latest());
    const double off =
        (forward(arm.geometry, now.commanded).translation() - now.flange.translation()).norm();
    if (off > kSameArm) {
        throw std::runtime_error(
            std::format("{} is not of this arm, whose flange is {:.2f} mm away from there",
                        options.arm, off / kMillimetre));
    }

    std::println("{}", summary(path, frames));
    const Trajectory trajectory = planned(arm, path, now.commanded, frames);
    std::println("the arm can follow it:\n\n{}", table(trajectory, arm.limits));
    std::println(
        "First the joints turn to its start, by {:.1f}° at most and at {:.0f} % of their speed. "
        "Nobody checks what is in their way.",
        (trajectory.start() - now.commanded).cwiseAbs().maxCoeff() / kDegree, 100 * kApproach);
    drive(robot, {JointMove{trajectory.start(), kApproach}, trajectory}, options.yes);
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Lets the arm follow a path.", "ec-play"};
    Options options;
    add_address(app, options.address);
    add_path(app, options.path);
    add_arm(app, options.arm);
    add_frames(app, options.frames);
    add_journal(app, options.journal);
    add_yes(app, options.yes);
    return run(app, argc, argv, [&] { play(options); });
}

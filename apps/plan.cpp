// ec-plan: whether an arm can follow a path, and how. It needs no arm.

#include "files.hpp"
#include "program.hpp"

#include <print>
#include <string>
#include <vector>

using namespace ec;
using namespace ec::apps;

namespace {

struct Options {
    std::string path, arm, frames;
    std::vector<double> from;  ///< degrees
};

void plan(const Options& options) {
    const auto path = read_path(options.path);
    const Arm arm = read_arm(options.arm);
    const Frames frames = read_frames(options.frames);
    std::println("{}", summary(path, frames));
    const Trajectory trajectory = planned(arm, path, from_degrees(options.from), frames);
    std::println("the arm can follow it:\n\n{}", table(trajectory, arm.limits));
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Says whether the arm can follow a path, and how its joints turn.", "ec-plan"};
    Options options;
    add_path(app, options.path);
    add_arm(app, options.arm);
    add_frames(app, options.frames);
    add_joints(app, "--from", options.from,
               "where the arm is, in degrees. That decides its posture")
        ->required()
        ->option_text("J1 ... J6 REQUIRED");
    return run(app, argc, argv, [&] { plan(options); });
}

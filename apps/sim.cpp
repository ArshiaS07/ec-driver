// ec-sim: a controller with its arm, both simulated, to try the other programs with.

#include "program.hpp"

#include <ec-sim/simulator.hpp>

#include <algorithm>
#include <array>
#include <format>
#include <iostream>
#include <latch>
#include <string>
#include <string_view>
#include <vector>

using namespace ec;
using namespace ec::apps;
using namespace ec::sim;

namespace {

struct Options {
    std::string address = "127.0.0.1";
    std::vector<double> from;  ///< degrees
};

/// What a person can do to the arm, or what can happen to it.
struct Event {
    std::string_view name, meaning;
    void (*happens)(Controller&, Time);
};

constexpr auto kEvents = std::to_array<Event>({
    {"stop", "the emergency stop is pressed",
     [](Controller& it, Time now) { it.press_emergency_stop(now); }},
    {"release", "it is released", [](Controller& it, Time) { it.release_emergency_stop(); }},
    {"teach", "the key is turned to teach",
     [](Controller& it, Time now) { it.turn_key(Key::teach, now); }},
    {"play", "the key is turned to play",
     [](Controller& it, Time now) { it.turn_key(Key::play, now); }},
    {"remote", "the key is turned to remote",
     [](Controller& it, Time now) { it.turn_key(Key::remote, now); }},
    {"pause", "the motion is paused on the pendant",
     [](Controller& it, Time now) { it.pause(now); }},
    {"go", "and goes on", [](Controller& it, Time now) { it.go_on(now); }},
    {"collide", "the arm touches something", [](Controller& it, Time now) { it.collide(now); }},
    {"alarm", "the controller raises an alarm",
     [](Controller& it, Time now) { it.raise_alarm(now); }},
});

// Two threads write here, each a whole line at a time. std::print could do that as well, but
// ThreadSanitizer does not know its lock.

/// Shows a call and its answer, but not the thousands of points of a path.
void show(std::string_view call, const Reply& reply) {
    if (!call.contains(R"("push_pos")")) {
        std::cout << std::format("{}    {}", call, reply.line);
    }
}

void simulate(const Options& options) {
    Simulator simulator(show, {.address = options.address, .calls = 8055, .states = 8056},
                        options.from.empty() ? Controller()
                                             : Controller(ec66(), from_degrees(options.from)));
    std::string help = std::format("an arm at {}. A word and Enter let something happen to it:\n",
                                   options.address);
    for (const Event& event : kEvents) {
        help += std::format("  {:8} {}\n", event.name, event.meaning);
    }
    std::cout << help;
    for (std::string word; std::getline(std::cin, word);) {
        if (const auto event = std::ranges::find(kEvents, word, &Event::name);
            event != kEvents.end()) {
            simulator.with(event->happens);
        } else {
            std::cout << std::format("{:?} is none of these words\n", word);
        }
    }
    std::latch(1).wait();  // without input it goes on until somebody ends it
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Plays the controller of an arm, on the ports 8055 and 8056, until Ctrl-C.",
                 "ec-sim"};
    Options options;
    app.add_option("--address", options.address,
                   "of this PC, where the other programs find the arm")
        ->capture_default_str();
    add_joints(app, "--from", options.from, "where the joints are at first, in degrees");
    return run(app, argc, argv, [&] { simulate(options); });
}

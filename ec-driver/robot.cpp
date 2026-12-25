#include <ec-driver/robot.hpp>

#include <ec-protocol/calls.hpp>
#include <ec-protocol/obstacle.hpp>

#include <array>
#include <concepts>
#include <format>
#include <functional>
#include <ranges>
#include <set>
#include <string_view>
#include <tuple>
#include <variant>
#include <vector>

namespace ec {
namespace {

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

/// From so far away the controller still starts a path. It did with a joint 0.0004 degrees off, which
/// is one step of the places that it reads from the encoders, and did not with 0.0046.
constexpr double kThere = 0.0005 * kDegree;

/// So near to its end a motion has not been stopped before. In the first state without motion a
/// joint was up to 0.0016 degrees from where it stayed.
constexpr double kArrived = 0.01 * kDegree;

constexpr auto kAskAgain = 100ms;   // whether the brakes are open
constexpr auto kBegunWithin = 5s;   // a motion, after its last command
constexpr auto kStandsWithin = 2s;  // the arm, after a stop. It took 0.33 s at 5 % of the speed
constexpr auto kStandsFor = 500ms;  // then it counts as stopped
constexpr int kStops = 5;           // so often it is told to stop
constexpr auto kServosWithin = 2s;  // off, after the command

bool is_within(double distance, const State& state, const Joints& place) {
    return (state.commanded - place).cwiseAbs().maxCoeff() < distance;
}

/// On a motion, or in a pause of one.
bool moves(const State& state) {
    return state.activity == Activity::moving || state.activity == Activity::paused;
}

const Joints& end_of(const Motion& motion) {
    if (const auto* move = std::get_if<JointMove>(&motion)) {
        return move->to;
    }
    return std::get<Trajectory>(motion).points().back().joints;
}

std::string in_words(const std::vector<Obstacle>& all) {
    return all | std::views::transform([](Obstacle one) { return describe(one); }) |
           std::views::join_with(std::string_view(", ")) | std::ranges::to<std::string>();
}

std::unexpected<Error> failed(Error::Kind kind, std::string message) {
    return std::unexpected(Error{kind, std::move(message)});
}

std::unexpected<Error> asked_to_stop() {
    return failed(Error::Kind::stopped, "asked to stop");
}

/// Sends a command and makes sure that the controller has done it.
Result<void> carry_out(Client& client, const Command& command) {
    return client.call(command.request).and_then([&](const std::string& result) {
        return confirm(command, result);
    });
}

/// An error if a stop is requested meanwhile, or if the arm can no longer be seen.
Result<void> let_pass(std::chrono::milliseconds time, const Monitor& monitor,
                      const std::stop_token& stop) {
    const auto never = [](const State&) { return false; };
    const auto over = monitor.wait_for(never, stop, time);
    if (over.error().kind != Error::Kind::timeout) {
        return std::unexpected(over.error());
    }
    return {};
}

/// The states say nothing about the brakes, so this has to ask.
Result<void> wait_for_brakes(Client& client, const Monitor& monitor,
                             std::chrono::milliseconds patience, const std::stop_token& stop) {
    const auto question = calls::brakes_open();
    for (const auto end = Clock::now() + patience; Clock::now() < end;) {
        const auto open = client.call(question.request).and_then(question.read);
        if (!open) {
            return std::unexpected(open.error());
        }
        if (*open) {
            return {};
        }
        if (const auto passed = let_pass(kAskAgain, monitor, stop); !passed) {
            return passed;
        }
    }
    return failed(Error::Kind::timeout, std::format("the brakes are not open after {}", patience));
}

/// Removes what is in the way, and gives the controller a rest after that.
Result<void> remove(Obstacle obstacle, Client& client, const Monitor& monitor,
                    const RobotSettings& settings, const std::stop_token& stop) {
    const auto another = [&](const State& now) {
        const auto left = obstacles(now);
        return left.empty() || left.front() != obstacle;
    };
    const auto possible = obstacle == Obstacle::not_synchronised
                              ? wait_for_brakes(client, monitor, settings.patience, stop)
                              : Result<void>();
    const auto gone =
        possible.and_then([&] { return carry_out(client, remedy(obstacle).value()); })
            .and_then([&] { return monitor.wait_for(another, stop, settings.patience); });
    if (!gone) {
        return failed(gone.error().kind, std::format("{}, and its remedy: {}", describe(obstacle),
                                                     gone.error().message));
    }
    return let_pass(settings.settle, monitor, stop);
}

/// The state from which the motion can begin, or why it cannot.
Result<State> ready(const Monitor& monitor, const Motion& motion) {
    return monitor.latest().and_then([&](const State& now) -> Result<State> {
        if (const auto in_the_way = obstacles(now); !in_the_way.empty()) {
            return failed(Error::Kind::not_ready, in_words(in_the_way));
        }
        if (const auto* path = std::get_if<Trajectory>(&motion);
            path && !is_within(kThere, now, path->start())) {
            return failed(Error::Kind::not_ready, "the arm is not at the start of the path");
        }
        return now;
    });
}

/// Waits until the arm has stood still for a while.
Result<void> rest(const Monitor& monitor) {
    std::ignore = monitor.wait_for(std::not_fn(moves), {}, kStandsWithin);
    const auto again = monitor.wait_for(moves, {}, kStandsFor);
    if (again) {
        return failed(Error::Kind::timeout, "it does not come to rest");
    }
    if (again.error().kind != Error::Kind::timeout) {
        return std::unexpected(again.error());
    }
    return {};
}

/// What it means that the arm stands: the end of the motion, or that something ended it before.
Result<void> judged(const State& state, const Joints& end) {
    const auto obstacles = ec::obstacles(state);
    if (state.activity != Activity::still) {
        return failed(Error::Kind::fault, in_words(obstacles));
    }
    if (!is_within(kArrived, state, end)) {
        return failed(Error::Kind::stopped,
                      std::format("the arm was stopped before the end, and not by this program{}{}",
                                  obstacles.empty() ? "" : ": ", in_words(obstacles)));
    }
    return {};
}

/// The last thing to do in a destructor. An exception there would end the program at once, before
/// the destructors that follow have switched the servos off.
void at_last(const std::invocable auto& act) noexcept {
    try {
        act();
    } catch (...) {  // NOLINT(bugprone-empty-catch): there is nothing left to try
    }
}

}  // namespace

/// Servos that are on, or about to be.
struct Power {
    Monitor monitor;
    Client client;

    Power(Monitor states, Client calls) : monitor(std::move(states)), client(std::move(calls)) {}
    Power(const Power&) = delete;
    Power& operator=(const Power&) = delete;

    // Whether it has worked is for the program to see, in the state.
    ~Power() {
        at_last([&] {
            std::ignore = client.call(calls::switch_servos(false).request);
            std::ignore = monitor.wait_for([](const State& now) { return !now.servos_on; }, {},
                                           kServosWithin);
        });
    }
};

/// A motion whose last command goes out, or has gone out.
struct Moving {
    std::shared_ptr<Power> power;  // so that the servos go off after the stop
    Motion motion;
    bool over = false;

    Moving(std::shared_ptr<Power> servos, Motion way)
        : power(std::move(servos)), motion(std::move(way)) {}
    Moving(const Moving&) = delete;
    Moving& operator=(const Moving&) = delete;

    ~Moving() {
        if (!over) {
            at_last([&] { std::ignore = halt(); });
        }
    }

    /// Stops the arm. An error if it cannot be seen to stand after that.
    Result<void> halt() {
        over = true;
        Result<void> stands;
        // The controller answers the calls of a connection in their order. So it obeys a stop that
        // comes before the arm has begun to move, 8 times of 8. If the arm moves all the same, it is
        // told again.
        for (int i = 0; i < kStops; ++i) {
            std::ignore =
                power->client.interrupt(ec::stop(motion).request);  // the state will show it
            stands = rest(power->monitor);
            if (stands || stands.error().kind != Error::Kind::timeout) {
                break;
            }
        }
        return stands;
    }

    /// Stops the arm because of `why`.
    std::unexpected<Error> halt_after(Error why) {
        if (const auto stands = halt(); !stands) {
            const std::string& unseen = stands.error().message;
            why.message +=
                "; and the arm may still move" + (unseen == why.message ? "" : ": " + unseen);
        }
        return std::unexpected(std::move(why));
    }
};

Result<Robot> Robot::connect(const std::string& host, const RobotSettings& settings) {
    return Monitor::connect(host, settings.states).and_then([&](const Monitor& monitor) {
        return Client::connect(host, settings.calls).transform([&](const Client& client) {
            return Robot(monitor, client, settings);
        });
    });
}

Result<Geometry> Robot::geometry() {
    std::array<double, 8> lengths{};
    for (int index = 0; double& length : lengths) {
        const auto answer = ask(calls::length(index++));
        if (!answer) {
            return std::unexpected(answer.error());
        }
        length = *answer;
    }
    return to_geometry(lengths);
}

Result<PoweredRobot> Robot::power_up(const std::stop_token& stop) {
    std::shared_ptr<Power> power;
    for (std::set<Obstacle> removed;;) {
        const auto in_the_way = monitor_.latest().transform(obstacles);
        if (!in_the_way) {
            return std::unexpected(in_the_way.error());
        }
        if (in_the_way->empty()) {
            return PoweredRobot(power ? power : std::make_shared<Power>(monitor_, client_));
        }
        const Obstacle next = in_the_way->front();
        if (!remedy(next)) {
            return failed(Error::Kind::not_ready, in_words(*in_the_way));
        }
        if (!removed.insert(next).second) {
            return failed(Error::Kind::not_ready, std::format("{} again", describe(next)));
        }
        if (stop.stop_requested()) {
            return asked_to_stop();
        }
        if (next == Obstacle::servos_off) {
            power = std::make_shared<Power>(monitor_, client_);
        }
        if (const auto gone = remove(next, client_, monitor_, settings_, stop); !gone) {
            return std::unexpected(gone.error());
        }
    }
}

Result<Run> PoweredRobot::start(const Motion& motion, const std::stop_token& stop) {
    auto& [monitor, client] = *power_;
    const auto before = ready(monitor, motion);
    if (!before) {
        return std::unexpected(before.error());
    }
    if (std::holds_alternative<JointMove>(motion) && is_within(kThere, *before, end_of(motion))) {
        return Run(nullptr);
    }

    const auto all = commands(motion);
    for (const Command& command : all | std::views::take(all.size() - 1)) {
        if (stop.stop_requested()) {
            return asked_to_stop();
        }
        if (const auto done = carry_out(client, command); !done) {
            return std::unexpected(done.error());
        }
    }

    // The last command moves the arm. From here on it has to stop whatever happens.
    const auto moving = std::make_shared<Moving>(power_, motion);
    // At once, also while the last command has no answer yet.
    const std::stop_callback at_once(
        stop, [&] { std::ignore = client.interrupt(ec::stop(motion).request); });
    if (stop.stop_requested()) {
        return moving->halt_after(asked_to_stop().error());
    }
    const auto begun = [&](const State& now) {
        return now.activity != Activity::still || !is_within(kThere, now, before->commanded);
    };
    const auto started = carry_out(client, all.back()).and_then([&] {
        return monitor.wait_for(begun, stop, kBegunWithin);
    });
    if (stop.stop_requested()) {  // the arm may have begun, and stand again
        return moving->halt_after(asked_to_stop().error());
    }
    if (!started) {
        return moving->halt_after(started.error());
    }
    return Run(moving);
}

Result<void> Run::wait(const std::stop_token& stop) {
    if (!moving_) {
        return {};
    }
    const auto state = moving_->power->monitor.wait_for(std::not_fn(moves), stop);
    if (!state) {
        return moving_->halt_after(state.error());
    }
    moving_->over = true;
    return judged(*state, end_of(moving_->motion));
}

}  // namespace ec

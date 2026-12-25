// Who may do what with the arm:
//
//     Robot          looks and asks. It can switch the servos on, and then there is a
//     PoweredRobot   which can move, and its servos go off with it. A motion is a
//     Run            which can be waited for, and the arm stops with it.
//
// So however a program leaves them, by an error or an exception, the arm stops and its brakes close.
#pragma once

#include <ec-driver/client.hpp>
#include <ec-driver/monitor.hpp>
#include <ec-protocol/call.hpp>
#include <ec-protocol/error.hpp>
#include <ec-protocol/motion.hpp>

#include <chrono>
#include <memory>
#include <stop_token>
#include <string>
#include <utility>

namespace ec {

struct RobotSettings {
    ClientSettings calls = {};
    MonitorSettings states = {};

    /// The rest after each step of power_up(). In the example of the manual (2.2.9.10) it is half a
    /// second, and a whole one after the servos.
    std::chrono::milliseconds settle{1'000};

    /// For each step of power_up(). After an emergency stop the brakes need 4.5 s to open.
    std::chrono::milliseconds patience{10'000};
};

// Behind the two types that follow. Their destructors do what the types promise.
struct Moving;
struct Power;

/// A motion under way. When the last copy goes before the end of the motion, the arm is stopped.
class Run {
public:
    /// Returns when the arm stands still. Then it is at the end of the motion, or the error says why
    /// not. On a stop request the arm is stopped, and also if its state can no longer be seen. A
    /// pause on the pendant is part of the motion.
    Result<void> wait(const std::stop_token& stop);

private:
    friend class PoweredRobot;
    explicit Run(std::shared_ptr<Moving> moving) : moving_(std::move(moving)) {}

    std::shared_ptr<Moving> moving_;  ///< none if the arm was there already
};

/// The arm with its servos on. When the last copy and the last Run have gone, they go off.
class PoweredRobot {
public:
    /// Returns when the arm has begun to move. For a trajectory it has to be at the first point.
    /// If something goes wrong here, or `stop` is requested, the arm stands when this returns.
    Result<Run> start(const Motion& motion, const std::stop_token& stop);

    /// Starts the motion and waits for its end.
    Result<void> move(const Motion& motion, const std::stop_token& stop) {
        return start(motion, stop).and_then([&](Run run) { return run.wait(stop); });
    }

private:
    friend class Robot;
    explicit PoweredRobot(std::shared_ptr<Power> power) : power_(std::move(power)) {}

    std::shared_ptr<Power> power_;
};

class Robot {
public:
    static Result<Robot> connect(const std::string& host, const RobotSettings& settings = {});

    Monitor monitor() const { return monitor_; }

    /// Asks the controller for something. A Command does not compile here.
    template <class T>
    Result<T> ask(const Question<T>& question) {
        return client_.call(question.request).and_then(question.read);
    }

    /// Asks for the lengths of this very arm.
    Result<Geometry> geometry();

    /// Removes what keeps the arm from moving, one obstacle after the other, and the last one is that
    /// the servos are off. An error if one takes a person, or comes back.
    Result<PoweredRobot> power_up(const std::stop_token& stop);

private:
    Robot(Monitor monitor, Client client, RobotSettings settings)
        : monitor_(std::move(monitor)), client_(std::move(client)), settings_(std::move(settings)) {
    }

    Monitor monitor_;
    Client client_;
    RobotSettings settings_;
};

}  // namespace ec

#include <ec-sim/answer.hpp>

#include <glaze/ext/eigen.hpp>
#include <glaze/json.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <expected>
#include <format>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>

namespace ec::sim {
namespace wire {  // Glaze looks into these types. Without linkage they would not do

struct Call {
    std::string method;
    glz::generic params;
    std::optional<std::int64_t> id;
};

constexpr glz::opts kOtherKeysAllowed{.error_on_unknown_keys = false};

}  // namespace wire

namespace {

constexpr double kPercent = 1e-2;

// The errors of the manual (2), and the one of JSON-RPC 2.0 for a line that is no JSON
constexpr int kNoSuchMethod = -32601, kNotPossible = -32693, kNoJson = -32700;

struct Refusal {
    int code;
    std::string message;
};

using Parameters = glz::generic;

double number(const Parameters& parameters, std::string_view name, double lowest,
              double highest = std::numeric_limits<double>::max()) {
    const double value = parameters[name].get<double>();
    if (value < lowest || value > highest) {
        throw std::runtime_error(std::format("{} is out of range", name));
    }
    return value;
}

Joints joints(const Parameters& parameters, std::string_view name) {
    const auto& six = parameters[name].get<Parameters::array_t>();
    if (six.size() != 6) {
        throw std::runtime_error(std::format("{} has {} numbers", name, six.size()));
    }
    const Joints degrees = Joints::NullaryExpr(
        [&](Eigen::Index i) { return six[static_cast<std::size_t>(i)].get<double>(); });
    if (degrees.cwiseAbs().maxCoeff() > 360) {
        throw std::runtime_error(std::format("{} is out of range", name));
    }
    return kDegree * degrees;
}

/// d1 to d12 as the user manual draws them (figure 12-13). What Geometry calls d4 is the second,
/// less the fourth, plus the sixth.
std::array<double, 12> links(const Geometry& arm) {
    constexpr double kShoulder = 0.138, kElbow = 0.114;  // m
    return {arm.d1, kShoulder, arm.a2, kElbow, arm.a3, arm.d4 - kShoulder + kElbow, arm.d5, arm.d6};
}

std::string json(const auto& value) {
    return glz::write_json(value).value();
}

// Under the number 1 somebody has taught a tool and a user frame. In mm and rad
constexpr std::array<double, 6> kNothing{}, kTool{0, 50, 120, 0, 0, 0.5},
    kUserFrame{-400, -100, 30, 0, 0, 1.5};

/// One of the eight that the pendant keeps.
std::string taught(const Parameters& parameters, std::string_view name,
                   const std::array<double, 6>& first) {
    number(parameters, "unit_type", 1, 1);  // degrees are not simulated
    return json(number(parameters, name, 0, 7) == 1 ? first : kNothing);
}

/// What the controller found. If it refused, an exception says why.
template <class T>
T or_refuse(const std::expected<T, std::string_view>& found) {
    if (!found) {
        throw std::runtime_error(std::string(found.error()));
    }
    return *found;
}

/// Its answer to a command.
std::string confirmed(const Done& done) {
    or_refuse(done);
    return json(true);
}

struct Call {
    std::string_view method;
    bool changes;  ///< something, so the key has to be at remote
    std::string (*answer)(Controller&, const Parameters&, Time);
};

using P = const Parameters&;

constexpr auto kCalls = std::to_array<Call>({
    {"getServoStatus", false, [](Controller& c, P, Time t) { return json(c.state(t).servos_on); }},
    {"getMotorStatus", false,
     [](Controller& c, P, Time t) { return json(c.state(t).synchronised); }},
    {"getRobotState", false,
     [](Controller& c, P, Time t) { return json(std::to_underlying(c.state(t).activity)); }},
    {"getRobotMode", false,
     [](Controller& c, P, Time t) { return json(std::to_underlying(c.state(t).key)); }},
    {"get_joint_pos", false,
     [](Controller& c, P, Time t) { return json(Joints(c.state(t).commanded / kDegree)); }},
    {"getTcpPos", false, [](Controller&, P p, Time) { return taught(p, "tool_num", kTool); }},
    {"getUserFrame", false,
     [](Controller&, P p, Time) { return taught(p, "user_num", kUserFrame); }},
    {"getDH", false,
     [](Controller& c, P p, Time) {
         const auto index = static_cast<std::size_t>(number(p, "index", 0));
         return json(links(c.arm().geometry).at(index) / kMillimetre);
     }},
    {"getSoftVersion", false, [](Controller&, P, Time) { return json("simulated"); }},
    {"getAlarmNum", false, [](Controller&, P, Time) { return std::string("[],[],[],[],[]"); }},
    {"getSpeed", false, [](Controller& c, P, Time) { return json(c.speed() / kPercent); }},
    {"get_servo_brake_off_status", false,
     [](Controller& c, P, Time t) {
         std::array<int, 6> joints;
         joints.fill(c.brakes_open(t) ? 1 : 0);
         return json(joints);
     }},
    {"check_trajectory", false,
     [](Controller& c, P, Time t) {
         return json(std::to_underlying(or_refuse(c.check_upload(t))));
     }},
    {"set_servo_status", true,
     [](Controller& c, P p, Time t) {
         return confirmed(c.switch_servos(number(p, "status", 0, 1) == 1, t));
     }},
    {"syncMotorStatus", true, [](Controller& c, P, Time t) { return confirmed(c.synchronise(t)); }},
    {"clearAlarm", true, [](Controller& c, P, Time t) { return confirmed(c.clear_alarm(t)); }},
    {"resetCollisionState", true,
     [](Controller& c, P, Time) {
         c.clear_collision();
         return json(true);
     }},
    {"setSpeed", true,
     [](Controller& c, P p, Time) {
         c.set_speed(kPercent * number(p, "value", 0.05, 100));
         return json(true);
     }},
    {"moveByJoint", true,
     [](Controller& c, P p, Time t) {
         return confirmed(
             c.move_joints(joints(p, "targetPos"), kPercent * number(p, "speed", 0.01, 100), t));
     }},
    {"stop", true,
     [](Controller& c, P, Time t) {
         c.stop(t);
         return json(true);
     }},
    {"start_push_pos", true,
     [](Controller& c, P p, Time t) {
         joints(p, "ref_joint_pos");
         joints(p, "ref_frame");
         number(p, "pos_type", 0, 0);  // poses are not simulated,
         number(p, "ret_flag", 1, 1);  // nor calls without an answer
         return confirmed(c.start_upload(static_cast<std::size_t>(number(p, "path_lenth", 3)), t));
     }},
    {"push_pos", true,
     [](Controller& c, P p, Time) {
         return confirmed(c.add_point({Seconds(number(p, "timestamp", 0)), joints(p, "pos")}));
     }},
    {"stop_push_pos", true, [](Controller& c, P, Time) { return confirmed(c.end_upload()); }},
    {"start_trajectory", true,
     [](Controller& c, P p, Time t) {
         return confirmed(c.start_trajectory(kPercent * number(p, "speed_percent", 0.1), t));
     }},
    {"resume_trajectory", true,
     [](Controller& c, P, Time t) {
         c.go_on(t);
         return json(true);
     }},
    {"stop_trajectory", true,
     [](Controller& c, P, Time t) {
         c.stop_trajectory(t);
         return json(true);
     }},
});

std::expected<std::string, Refusal> result(Controller& controller, const wire::Call& call,
                                           Time now) {
    const auto known = std::ranges::find(kCalls, call.method, &Call::method);
    if (known == kCalls.end()) {
        return std::unexpected(Refusal{kNoSuchMethod, "Method not found."});
    }
    if (known->changes && controller.state(now).key != Key::remote) {
        return std::unexpected(
            Refusal{kNotPossible, "Can't operate, robot must be in remote mode."});
    }
    try {
        return known->answer(controller, call.params, now);
    } catch (const std::exception& e) {  // it does not do it, or a parameter is wrong
        return std::unexpected(Refusal{kNotPossible, e.what()});
    }
}

}  // namespace

std::string answer(Controller& controller, std::string_view line, Time now) {
    wire::Call call;
    if (glz::read<wire::kOtherKeysAllowed>(call, line)) {
        return std::format(
            R"({{"jsonrpc":"2.0","error":{{"code":{},"message":"Parse error."}},"id":null}})"
            "\n",
            kNoJson);
    }
    const std::string id = call.id ? std::to_string(*call.id) : "null";
    const auto done = result(controller, call, now);
    if (!done) {
        return std::format(R"({{"jsonrpc":"2.0","error":{{"code":{},"message":{}}},"id":{}}})"
                           "\n",
                           done.error().code, json(done.error().message), id);
    }
    return std::format(R"({{"jsonrpc":"2.0","result":{},"id":{}}})"
                       "\n",
                       json(*done), id);
}

}  // namespace ec::sim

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
    {"getDH", false,
     [](Controller& c, P p, Time) {
         const auto index = static_cast<std::size_t>(number(p, "index", 0));
         return json(links(c.arm().geometry).at(index) / kMillimetre);
     }},
    {"getSoftVersion", false, [](Controller&, P, Time) { return json("simulated"); }},
    {"getAlarmNum", false, [](Controller&, P, Time) { return std::string("[]"); }},
    {"getSpeed", false, [](Controller&, P, Time) { return json(100.0); }},
    {"get_servo_brake_off_status", false,
     [](Controller& c, P, Time t) {
         std::array<int, 6> joints;
         joints.fill(c.brakes_open(t) ? 1 : 0);
         return json(joints);
     }},
    {"check_trajectory", false,
     [](Controller& c, P, Time) { return json(std::to_underlying(c.check_upload())); }},
    {"set_servo_status", true,
     [](Controller& c, P p, Time t) {
         return json(c.switch_servos(number(p, "status", 0, 1) == 1, t));
     }},
    {"syncMotorStatus", true, [](Controller& c, P, Time t) { return json(c.synchronise(t)); }},
    {"clearAlarm", true, [](Controller& c, P, Time t) { return json(c.clear_alarm(t)); }},
    {"resetCollisionState", true, [](Controller& c, P, Time) { return json(c.clear_collision()); }},
    {"moveByJoint", true,
     [](Controller& c, P p, Time t) {
         return json(
             c.move_joints(joints(p, "targetPos"), kPercent * number(p, "speed", 0.01, 100), t));
     }},
    {"stop", true, [](Controller& c, P, Time t) { return json(c.stop(t)); }},
    {"start_push_pos", true,
     [](Controller& c, P p, Time t) {
         joints(p, "ref_joint_pos");
         joints(p, "ref_frame");
         number(p, "pos_type", 0, 0);  // poses are not simulated,
         number(p, "ret_flag", 1, 1);  // nor calls without an answer
         return json(c.start_upload(static_cast<std::size_t>(number(p, "path_lenth", 3)), t));
     }},
    {"push_pos", true,
     [](Controller& c, P p, Time) {
         c.add_point({Seconds(number(p, "timestamp", 0)), joints(p, "pos")});
         return json(true);
     }},
    {"stop_push_pos", true,
     [](Controller& c, P, Time) { return json(c.check_upload() == Upload::good); }},
    {"start_trajectory", true,
     [](Controller& c, P p, Time t) {
         return json(c.start_trajectory(kPercent * number(p, "speed_percent", 0.1), t));
     }},
    {"stop_trajectory", true, [](Controller& c, P, Time t) { return json(c.stop_trajectory(t)); }},
});

std::expected<std::string, Refusal> result(Controller& controller, const wire::Call& call,
                                           Time now) {
    const auto known = std::ranges::find(kCalls, call.method, &Call::method);
    if (known == kCalls.end()) {
        return std::unexpected(Refusal{kNoSuchMethod, "Method not found."});
    }
    if (known->changes && controller.state(now).key != Key::remote) {
        return std::unexpected(Refusal{kNotPossible, "only supported in remote mode"});
    }
    try {
        return known->answer(controller, call.params, now);
    } catch (const std::exception& e) {  // a parameter is missing, or not as it has to be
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

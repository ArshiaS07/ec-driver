#include <ec-protocol/calls.hpp>

#include <glaze/ext/eigen.hpp>
#include <glaze/json.hpp>

#include <numbers>
#include <string>
#include <utility>

namespace ec::calls {
namespace {

// The controller's units
constexpr double kDegree = std::numbers::pi / 180;  // rad
constexpr double kMillimetre = 1e-3;                // m
constexpr double kPercent = 1e-2;

/// The parameters are their names and values in turn, as in the manual.
template <class... T>
Request request(std::string_view method, T&&... parameters) {
    if constexpr (sizeof...(parameters) == 0) {
        return {method};
    } else {
        return {method, glz::write_json(glz::obj{std::forward<T>(parameters)...}).value()};
    }
}

Joints in_degrees(const Joints& joints) {
    return joints / kDegree;
}

}  // namespace

Command switch_servos(bool on) {
    return {request("set_servo_status", "status", on ? 1 : 0)};
}

Command synchronise() {
    return {request("syncMotorStatus")};
}

Command clear_alarm() {
    return {request("clearAlarm")};
}

Question<double> length(int index) {
    return {request("getDH", "index", index), [](const std::string& result) -> Result<double> {
                double number = 0;
                if (glz::read_json(number, result)) {
                    return std::unexpected(Error{Error::Kind::unexpected, "no length: " + result});
                }
                return number * kMillimetre;
            }};
}

Command clear_collision() {
    return {request("resetCollisionState")};
}

Command move_joints(const Joints& to, double speed) {
    return {request("moveByJoint", "targetPos", in_degrees(to), "speed", speed / kPercent)};
}

Command stop() {
    return {request("stop")};
}

Command start_upload(std::size_t points, const Joints& first) {
    const Joints no_frame = Joints::Zero();  // only poses would need one
    return {request("start_push_pos", "path_lenth", points, "pos_type", 0, "ref_joint_pos",
                    in_degrees(first), "ref_frame", no_frame, "ret_flag", 1)};
}

Command add_point(const JointPoint& point) {
    return {request("push_pos", "timestamp", point.time.count(), "pos", in_degrees(point.joints))};
}

Command end_upload() {
    return {request("stop_push_pos")};
}

Command check_upload() {
    return {request("check_trajectory"), "0"};
}

Command start_trajectory() {
    return {request("start_trajectory", "speed_percent", 100)};
}

Command stop_trajectory() {
    return {request("stop_trajectory")};
}

}  // namespace ec::calls

#include <ec-protocol/calls.hpp>
#include <ec-protocol/pose.hpp>

#include <glaze/ext/eigen.hpp>
#include <glaze/json.hpp>

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

namespace ec::calls {
namespace {

constexpr double kPercent = 1e-2;

/// For each point of a path that is to start. It took 3.3 s with 60,001 points, which is 0.055 ms for
/// each, and up to 0.19 s with 3001.
constexpr std::chrono::microseconds kWorkForAPoint{200};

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

template <class T>
Result<T> as(const std::string& result) {
    T value{};
    if (glz::read_json(value, result)) {
        return std::unexpected(Error{Error::Kind::unexpected, "the result " + result});
    }
    return value;
}

Result<std::string> as_it_is(const std::string& result) {
    return result;
}

Result<Eigen::Isometry3d> as_pose(const std::string& result) {
    const auto numbers = as<std::vector<double>>(result);
    if (!numbers || numbers->size() != PoseNumbers::SizeAtCompileTime) {
        return std::unexpected(Error{Error::Kind::unexpected, "the result " + result});
    }
    return to_pose(PoseNumbers::Map(numbers->data()));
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

Question<Eigen::Isometry3d> user_frame(int number) {
    return {request("getUserFrame", "user_num", number, "unit_type", 1), as_pose};
}

Question<Eigen::Isometry3d> tool(int number) {
    return {request("getTcpPos", "tool_num", number, "unit_type", 1), as_pose};
}

Question<double> length(int index) {
    return {request("getDH", "index", index), [](const std::string& result) {
                return as<double>(result).transform([](double mm) { return mm * kMillimetre; });
            }};
}

Question<double> speed_override() {
    return {request("getSpeed"), [](const std::string& result) {
                return as<double>(result).transform([](double part) { return part * kPercent; });
            }};
}

Question<std::string> last_alarms() {
    return {request("getAlarmNum"), as_it_is};
}

Question<std::string> version() {
    return {request("getSoftVersion"), as_it_is};
}

Question<bool> brakes_open() {
    return {request("get_servo_brake_off_status"), [](const std::string& result) {
                return as<std::array<int, 6>>(result).transform([](const auto& joints) {
                    return std::ranges::all_of(joints, [](int open) { return open == 1; });
                });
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

Command start_trajectory(std::size_t points) {
    Request start = request("start_trajectory", "speed_percent", 100);
    start.work = std::chrono::ceil<std::chrono::milliseconds>(points * kWorkForAPoint);
    return {std::move(start)};
}

Command stop_trajectory() {
    return {request("stop_trajectory")};
}

}  // namespace ec::calls

namespace ec {

Geometry to_geometry(const std::array<double, 8>& lengths) {
    // d2 goes to the side of the shoulder, d4 comes back at the elbow, and d6 goes on at the wrist.
    const auto [d1, d2, d3, d4, d5, d6, d7, d8] = lengths;
    return {.d1 = d1, .a2 = d3, .a3 = d5, .d4 = d2 - d4 + d6, .d5 = d7, .d6 = d8};
}

bool only_asks(std::string_view method) {
    constexpr std::array<std::string_view, 7> kBegin{
        "get",     "check",  "convertPose", "inverseKinematic", "positiveKinematic",
        "poseMul", "poseInv"};
    return std::ranges::any_of(kBegin, [&](auto begin) { return method.starts_with(begin); });
}

}  // namespace ec

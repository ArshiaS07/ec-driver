#include <ec-protocol/state_decoder.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <iterator>
#include <numbers>
#include <string_view>

namespace ec {
namespace {

constexpr double kDegree = std::numbers::pi / 180;  // rad
constexpr double kMillimetre = 1e-3;                // m

constexpr std::size_t kFrameSize = 1024;
using Frame = std::span<const std::byte, kFrameSize>;

struct Field {
    std::string_view name;
    int bytes;
};

// Table 3.1: all fields of a frame in their order, under the names of the manual. They are packed,
// and every number has its high byte first.
constexpr auto kFields = std::to_array<Field>({
    {"Message Size", 4},
    {"timestamp", 8},
    {"autorun_cycelMode", 1},
    {"machinePos", 8 * 8},  // 6 joints and 2 external axes, deg
    {"machinePose", 6 * 8},
    {"machineUserPose", 6 * 8},
    {"torque", 8 * 8},
    {"robotState", 4},
    {"servoReady", 4},
    {"can_motor_run", 4},
    {"motor_speed", 8 * 4},
    {"robotMode", 4},
    {"analog_ioInput", 3 * 8},
    {"analog_ioOutput", 5 * 8},
    {"digital_ioInput", 8},
    {"digital_ioOutput", 8},
    {"collision", 1},
    {"machineFlangePose", 6 * 8},  // x, y, z in mm, then rx, ry, rz in rad
    {"machineUserFlangePose", 6 * 8},
    {"emergencyStopState", 1},
    {"tcpSpeed", 8},
    {"jointSpeed", 8 * 8},  // 6 joints and 2 external axes, deg/s
    {"tcpAcc", 8},
    {"jointAcc", 8 * 8},
    {"jointTemperature", 6 * 8},
    {"jointTorque", 6 * 8},
    {"extJointTorques", 6 * 8},
    {"exTcpForceInTool", 6 * 8},
    {"dragState", 1},
    {"sensor_connected_state", 1},
    {"Reserved", 219},
    {"matchingWord", 4},
});
constexpr std::uint32_t kMatchingWord = 0xec8056ec;

/// Where a field begins. A name that is not in the table does not compile.
consteval std::size_t place_of(std::string_view name) {
    int place = 0;
    for (const Field& field : kFields) {
        if (field.name == name) {
            return static_cast<std::size_t>(place);
        }
        place += field.bytes;
    }
    throw "no such field";
}

static_assert(place_of("matchingWord") + 4 == kFrameSize);
static_assert(std::endian::native == std::endian::little);

template <class T>
T number(Frame frame, std::size_t place) {
    std::array<std::byte, sizeof(T)> bytes{};
    std::ranges::reverse_copy(frame.subspan(place, sizeof(T)), bytes.begin());
    return std::bit_cast<T>(bytes);
}

Joints six(Frame frame, std::size_t place) {
    return Joints::NullaryExpr([&](Eigen::Index i) {
        return number<double>(frame, place + static_cast<std::size_t>(i) * sizeof(double));
    });
}

/// R = Rz(rz) Ry(ry) Rx(rx), see docs/controller.md.
Eigen::Isometry3d to_pose(const Joints& numbers) {
    using Eigen::AngleAxisd, Eigen::Vector3d;
    return Eigen::Translation3d(kMillimetre * numbers.head<3>()) *
           AngleAxisd(numbers[5], Vector3d::UnitZ()) * AngleAxisd(numbers[4], Vector3d::UnitY()) *
           AngleAxisd(numbers[3], Vector3d::UnitX());
}

/// The controller has an own field for each of the two that need a person first.
Activity to_activity(Frame frame) {
    const auto is_set = [&](std::size_t place) { return frame[place] != std::byte{0}; };
    if (is_set(place_of("emergencyStopState"))) {
        return Activity::emergency_stop;
    }
    if (is_set(place_of("collision"))) {
        return Activity::collision;
    }
    return static_cast<Activity>(number<std::int32_t>(frame, place_of("robotState")));
}

State to_state(Frame frame) {
    const auto integer = [&](std::size_t place) { return number<std::int32_t>(frame, place); };
    return {
        .time = ControllerTime(
            std::chrono::milliseconds(number<std::int64_t>(frame, place_of("timestamp")))),
        .commanded = kDegree * six(frame, place_of("machinePos")),
        .flange = to_pose(six(frame, place_of("machineFlangePose"))),
        .speed = kDegree * six(frame, place_of("jointSpeed")),
        .activity = to_activity(frame),
        .key = static_cast<Key>(integer(place_of("robotMode"))),
        .servos_on = integer(place_of("servoReady")) != 0,
        .synchronised = integer(place_of("can_motor_run")) != 0,
    };
}

/// A frame begins with its size and ends with the matching word.
bool is_frame(Frame bytes) {
    return number<std::uint32_t>(bytes, place_of("Message Size")) == kFrameSize &&
           number<std::uint32_t>(bytes, place_of("matchingWord")) == kMatchingWord;
}

}  // namespace

std::vector<State> StateDecoder::decode(std::span<const std::byte> bytes) {
    pending_.append_range(bytes);
    report_.bytes += bytes.size();

    std::vector<State> states;
    std::span<const std::byte> rest = pending_;
    while (rest.size() >= kFrameSize) {
        const Frame next = rest.first<kFrameSize>();
        if (is_frame(next)) {
            states.push_back(to_state(next));
            rest = rest.subspan(kFrameSize);
        } else {
            rest = rest.subspan(1);
            ++report_.skipped_bytes;
        }
    }
    pending_.erase(pending_.begin(), pending_.end() - std::ssize(rest));
    report_.states += states.size();
    return states;
}

}  // namespace ec

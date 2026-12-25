#include <ec-arm/arm_file.hpp>

#include <glaze/yaml.hpp>

#include <array>
#include <format>
#include <ranges>

namespace ec {
namespace arm_file {  // Glaze looks into these types. Without linkage they would not do

struct JointLimits {
    double min_position, max_position, max_velocity, max_acceleration;
};

struct AllLimits {
    JointLimits joint1, joint2, joint3, joint4, joint5, joint6;
};

struct File {
    std::string format;
    int version;
    Geometry kinematics;
    AllLimits joint_limits;
};

struct Options : glz::yaml::yaml_opts {
    bool error_on_missing_keys = true;
};

}  // namespace arm_file

namespace {

using arm_file::AllLimits;

constexpr std::string_view kFormat = "ec-driver arm";
constexpr int kVersion = 1;

constexpr std::array kJoints{&AllLimits::joint1, &AllLimits::joint2, &AllLimits::joint3,
                             &AllLimits::joint4, &AllLimits::joint5, &AllLimits::joint6};

bool all_above_0(const auto& numbers) {
    return numbers.allFinite() && (numbers.array() > 0).all();
}

}  // namespace

std::expected<Arm, std::string> parse_arm(std::string_view text) {
    arm_file::File file{};
    if (const auto error = glz::read<arm_file::Options{}>(file, text)) {
        return std::unexpected(glz::format_error(error, text));
    }
    if (file.format != kFormat || file.version != kVersion) {
        return std::unexpected(std::format("this is no {}, version {}", kFormat, kVersion));
    }

    Arm arm{.geometry = file.kinematics, .limits = {}};
    auto& [lowest, highest, speed, acceleration] = arm.limits;
    for (const auto [i, joint] : std::views::enumerate(kJoints)) {
        const arm_file::JointLimits& limits = file.joint_limits.*joint;
        lowest[i] = limits.min_position;
        highest[i] = limits.max_position;
        speed[i] = limits.max_velocity;
        acceleration[i] = limits.max_acceleration;
    }

    // An empty value is read as 0, and .nan is a number in YAML.
    const auto& [d1, a2, a3, d4, d5, d6] = arm.geometry;
    if (!all_above_0(Joints{d1, a2, a3, d4, d5, d6})) {
        return std::unexpected("kinematics: every length has to be above 0");
    }
    if (!all_above_0(Joints(highest - lowest))) {
        return std::unexpected("joint_limits: every min_position has to be below its max_position");
    }
    if (!all_above_0(speed) || !all_above_0(acceleration)) {
        return std::unexpected(
            "joint_limits: every max_velocity and max_acceleration has to be above 0");
    }
    return arm;
}

std::string to_text(const Arm& arm) {
    const auto& [d1, a2, a3, d4, d5, d6] = arm.geometry;
    std::string text =
        std::format(R"(# What ec-plan and ec-play have to know of an arm: docs/arm-file.md
format: {}
version: {}
kinematics:  # m
  d1: {:.6f}
  a2: {:.6f}
  a3: {:.6f}
  d4: {:.6f}
  d5: {:.6f}
  d6: {:.6f}
joint_limits:  # rad, rad/s, rad/s^2, and the same in degrees behind the #
)",
                    kFormat, kVersion, d1, a2, a3, d4, d5, d6);
    const auto add = [&](std::string_view name, double value) {
        text += std::format("    {}: {:.6f}  # {:.1f}\n", name, value, value / kDegree);
    };
    for (int i = 0; i < 6; ++i) {
        text += std::format("  joint{}:\n", i + 1);
        add("min_position", arm.limits.lowest[i]);
        add("max_position", arm.limits.highest[i]);
        add("max_velocity", arm.limits.speed[i]);
        add("max_acceleration", arm.limits.acceleration[i]);
    }
    return text;
}

}  // namespace ec

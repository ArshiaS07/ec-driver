#include <ec-arm/frames_file.hpp>
#include <ec-arm/pose.hpp>

#include <glaze/yaml.hpp>

#include <format>

namespace ec {
namespace frames_file {  // Glaze looks into these types. Without linkage they would not do

struct Position {
    double x, y, z;
};

struct Orientation {
    double x, y, z, w;
};

struct Pose {
    Position position;
    Orientation orientation;
};

struct File {
    std::string format;
    int version;
    Pose tool, work;
};

struct Options : glz::yaml::yaml_opts {
    bool error_on_missing_keys = true;
};

}  // namespace frames_file

namespace {

constexpr std::string_view kFormat = "ec-driver frames";
constexpr int kVersion = 1;

std::optional<Eigen::Isometry3d> to_pose(const frames_file::Pose& pose) {
    const auto& [place, turn] = pose;
    return ec::to_pose({place.x, place.y, place.z}, {turn.w, turn.x, turn.y, turn.z});
}

std::string to_text(const Eigen::Isometry3d& pose) {
    const Eigen::Vector3d place = pose.translation();
    const Eigen::Quaterniond turn(pose.linear());
    return std::format("  position: {{x: {:.6f}, y: {:.6f}, z: {:.6f}}}  # m\n"
                       "  orientation: {{x: {:.9f}, y: {:.9f}, z: {:.9f}, w: {:.9f}}}\n",
                       place.x(), place.y(), place.z(), turn.x(), turn.y(), turn.z(), turn.w());
}

}  // namespace

std::expected<Frames, std::string> parse_frames(std::string_view text) {
    frames_file::File file{};
    if (const auto error = glz::read<frames_file::Options{}>(file, text)) {
        return std::unexpected(glz::format_error(error, text));
    }
    if (file.format != kFormat || file.version != kVersion) {
        return std::unexpected(std::format("this is no {}, version {}", kFormat, kVersion));
    }
    const auto tool = to_pose(file.tool), work = to_pose(file.work);
    if (!tool || !work) {
        return std::unexpected(
            std::format("{}: the orientation is not a unit quaternion", tool ? "work" : "tool"));
    }
    if (!tool->matrix().allFinite() || !work->matrix().allFinite()) {  // .nan is a number in YAML
        return std::unexpected("every position has to be a number");
    }
    return Frames{.tool = *tool, .work = *work};
}

std::string to_text(const Frames& frames) {
    return std::format("# What a path moves, and from where it is seen: docs/frames-file.md\n"
                       "format: {}\n"
                       "version: {}\n"
                       "tool:  # seen from the flange\n{}"
                       "work:  # seen from the base of the arm\n{}",
                       kFormat, kVersion, to_text(frames.tool), to_text(frames.work));
}

}  // namespace ec

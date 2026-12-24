// The text of a path file, as docs/path-file.md describes it.
#pragma once

#include <ec-arm/trajectory.hpp>

#include <expected>
#include <string>
#include <string_view>
#include <vector>

namespace ec {

/// The waypoints in the order of the text, or what is wrong with it, and in which line. Whether an
/// arm can follow them, and whether their times make sense, is for plan() to say.
std::expected<std::vector<Waypoint>, std::string> parse_path(std::string_view text);

}  // namespace ec

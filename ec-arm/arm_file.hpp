// The text of an arm file, as docs/arm-file.md describes it.
#pragma once

#include <ec-arm/trajectory.hpp>

#include <expected>
#include <string>
#include <string_view>

namespace ec {

/// The arm, or what is wrong with the text, and where.
std::expected<Arm, std::string> parse_arm(std::string_view text);

/// The text for an arm.
std::string to_text(const Arm& arm);

}  // namespace ec

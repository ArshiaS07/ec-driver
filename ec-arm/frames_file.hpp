// The text of a frames file, as docs/frames-file.md describes it.
#pragma once

#include <ec-arm/trajectory.hpp>

#include <expected>
#include <string>
#include <string_view>

namespace ec {

/// The tool and the work frame, or what is wrong with the text, and where.
std::expected<Frames, std::string> parse_frames(std::string_view text);

/// The text for them.
std::string to_text(const Frames& frames);

}  // namespace ec

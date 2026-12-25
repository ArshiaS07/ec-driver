// A file with every call to the controller, its times and its answer: docs/journal.md.
#pragma once

#include <ec-driver/client.hpp>

#include <expected>
#include <filesystem>
#include <functional>
#include <string>

namespace ec {

/// A listener for ClientSettings that writes every call into a new file, at once. An error if the
/// file is there already, or cannot be written.
std::expected<std::function<void(const Exchange&)>, std::string>
journal(const std::filesystem::path& file);

}  // namespace ec

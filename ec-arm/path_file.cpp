#include <ec-arm/path_file.hpp>

#include <Eigen/Geometry>

#include <charconv>
#include <cmath>
#include <format>
#include <optional>
#include <ranges>
#include <system_error>

namespace ec {
namespace {

constexpr std::string_view kBlanks = " \t\r";

// Four numbers with four decimals each are off by 5e-5 at most, so the length of the quaternion is
// off by 1e-4 at most. Ten times that is a mistake in the file.
constexpr double kLengthTolerance = 1e-3;

auto words(std::string_view line) {
    const auto blank = [](char c) { return kBlanks.contains(c); };
    return line | std::views::chunk_by([=](char a, char b) { return blank(a) == blank(b); }) |
           std::views::filter([=](auto word) { return !blank(word.front()); }) |
           std::views::transform([](auto word) { return std::string_view(word); });
}

std::optional<double> to_number(std::string_view word) {
    double number{};
    const auto [end, error] = std::from_chars(word.data(), word.data() + word.size(), number);
    const bool whole = error == std::errc{} && end == word.data() + word.size();
    return whole && std::isfinite(number) ? std::optional(number) : std::nullopt;
}

std::expected<Waypoint, std::string> to_waypoint(std::string_view line) {
    std::vector<double> numbers;
    for (const std::string_view word : words(line)) {
        const auto number = to_number(word);
        if (!number) {
            return std::unexpected(std::format("\"{}\" is not a number", word));
        }
        numbers.push_back(*number);
    }
    if (numbers.size() != 8) {
        return std::unexpected(std::format("{} numbers instead of 8", numbers.size()));
    }
    const Eigen::Translation3d place(numbers[1], numbers[2], numbers[3]);
    const Eigen::Quaterniond turn(numbers[7], numbers[4], numbers[5], numbers[6]);  // w first
    if (std::abs(turn.norm() - 1) > kLengthTolerance) {
        return std::unexpected("the last four numbers are not a unit quaternion");
    }
    return Waypoint{Seconds(numbers[0]), place * turn.normalized()};
}

}  // namespace

std::expected<std::vector<Waypoint>, std::string> parse_path(std::string_view text) {
    std::vector<Waypoint> path;
    for (const auto [index, part] : text | std::views::split('\n') | std::views::enumerate) {
        const std::string_view line(part);
        const auto first = line.find_first_not_of(kBlanks);
        if (first == std::string_view::npos || line[first] == '#') {
            continue;
        }
        const auto waypoint = to_waypoint(line);
        if (!waypoint) {
            return std::unexpected(std::format("line {}: {}", index + 1, waypoint.error()));
        }
        path.push_back(*waypoint);
    }
    return path;
}

}  // namespace ec

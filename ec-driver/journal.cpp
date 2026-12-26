#include <ec-driver/journal.hpp>

#include <glaze/json.hpp>

#include <chrono>
#include <cstdint>
#include <format>
#include <fstream>
#include <memory>
#include <optional>
#include <string_view>

namespace ec {
namespace wire {  // Glaze looks into these types. Without linkage they would not do

/// The first line. It gives the same moment on both clocks.
struct Head {
    std::string_view format = "ec-driver calls";
    int version = 1;
    std::string started;
    std::int64_t started_ns;
};

/// Every other line.
struct Call {
    std::int64_t sent_ns, answered_ns;
    std::string_view method;
    std::optional<glz::raw_json> params, result;
    std::optional<std::string_view> error;
};

}  // namespace wire

namespace {

std::int64_t nanoseconds(std::chrono::steady_clock::time_point time) {
    return std::chrono::nanoseconds(time.time_since_epoch()).count();
}

std::string json(const auto& value) {
    return glz::write_json(value).value();
}

/// The text as it is, or as a string if it is no JSON.
glz::raw_json as_json(const std::string& text) {
    return {glz::validate_json(text) ? json(text) : text};
}

}  // namespace

std::expected<std::function<void(const Exchange&)>, std::string>
journal(const std::filesystem::path& file) {
    const auto stream = std::make_shared<std::ofstream>(file, std::ios::out | std::ios::binary |
                                                                  std::ios::noreplace);
    const auto now =
        std::chrono::floor<std::chrono::milliseconds>(std::chrono::system_clock::now());
    *stream << json(wire::Head{.started = std::format("{:%FT%TZ}", now),
                               .started_ns = nanoseconds(std::chrono::steady_clock::now())})
            << '\n'
            << std::flush;
    if (!*stream) {
        return std::unexpected(
            std::format("{} is there already, or cannot be written", file.string()));
    }
    return [stream](const Exchange& call) {
        wire::Call line{.sent_ns = nanoseconds(call.sent),
                        .answered_ns = nanoseconds(call.answered),
                        .method = call.request.method,
                        .params = {},
                        .result = {},
                        .error = {}};
        if (!call.request.parameters.empty()) {
            line.params = as_json(call.request.parameters);
        }
        if (call.result) {
            line.result = as_json(*call.result);
        } else {
            line.error = call.result.error().message;
        }
        *stream << json(line) << '\n'
                << std::flush;  // it is there if the program does not end well
    };
}

}  // namespace ec

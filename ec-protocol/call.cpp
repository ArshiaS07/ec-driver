#include <ec-protocol/call.hpp>

#include <glaze/json.hpp>

#include <format>
#include <utility>

namespace ec {
namespace wire {  // Glaze looks into these types. Without linkage they would not do

struct Error {
    int code = 0;
    std::string message;
};

struct Answer {
    std::optional<std::string> result;
    std::optional<Error> error;
    std::optional<std::int64_t> id;
};

constexpr glz::opts kOtherKeysAllowed{.error_on_unknown_keys = false};

}  // namespace wire

std::string to_line(const Request& request, std::int64_t id) {
    const std::string parameters =
        request.parameters.empty() ? "" : std::format(R"("params":{},)", request.parameters);
    return std::format(R"({{"jsonrpc":"2.0","method":"{}",{}"id":{}}})", request.method, parameters,
                       id) +
           '\n';
}

std::optional<Answer> to_answer(std::string_view line) {
    wire::Answer answer;
    if (glz::read<wire::kOtherKeysAllowed>(answer, line)) {
        return std::nullopt;
    }
    if (answer.error) {
        const auto& [code, message] = *answer.error;
        return Answer{answer.id, std::unexpected(Error{Error::Kind::refused,
                                                       std::format("{} ({})", message, code)})};
    }
    if (!answer.result) {
        return std::nullopt;
    }
    return Answer{answer.id, *std::move(answer.result)};
}

Result<void> confirm(const Command& command, const std::string& result) {
    if (result != command.done) {
        return std::unexpected(
            Error{Error::Kind::refused,
                  std::format("the controller answered {} to {}", result, command.request.method)});
    }
    return {};
}

}  // namespace ec

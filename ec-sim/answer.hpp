// The calls of the SDK manual as the simulated controller answers them, in the controller's own
// units: a line in, a line out.
#pragma once

#include <ec-sim/controller.hpp>

#include <string>
#include <string_view>

namespace ec::sim {

/// Does what the line asks for. The answer ends with a newline, as the line may.
std::string answer(Controller& controller, std::string_view line, Time now);

}  // namespace ec::sim

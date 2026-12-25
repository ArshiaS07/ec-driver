#include <ec-sim/simulator.hpp>

#include <ec-protocol/state_decoder.hpp>
#include <ec-sim/answer.hpp>

#include <ranges>

namespace ec::sim {

Simulator::Simulator(Listener listener, const ServerSettings& settings, Controller controller)
    : controller_(std::move(controller)), listener_(std::move(listener)),
      server_(
          [this](std::string_view line) {
              Reply reply{with([&](Controller& it, Time now) { return answer(it, line, now); })};
              if (listener_) {
                  listener_(line, reply);
              }
              return reply;
          },
          [this] {
              return to_frame(with([](Controller& it, Time now) { return it.state(now); })) |
                     std::ranges::to<std::vector>();
          },
          settings) {
}

}  // namespace ec::sim

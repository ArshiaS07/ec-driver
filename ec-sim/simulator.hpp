// The simulated controller on the network: for tests, and for trying a program without an arm.
#pragma once

#include <ec-sim/controller.hpp>
#include <ec-sim/server.hpp>

#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string_view>
#include <utility>

namespace ec::sim {

class Simulator {
public:
    /// Sees every call and its answer, and may change the answer: make it late, false, or none.
    using Listener = std::function<void(std::string_view call, Reply& reply)>;

    explicit Simulator(Listener listener = {}, const ServerSettings& settings = {},
                       Controller controller = Controller());

    std::uint16_t calls() const { return server_.calls(); }  ///< the port
    std::uint16_t states() const { return server_.states(); }

    /// Lets something happen to the controller, or looks at it, between two calls:
    ///     simulator.with([](Controller& it, Time now) { it.collide(now); });
    template <class F>
    auto with(F&& what) {
        const std::scoped_lock lock(mutex_);
        return std::invoke(std::forward<F>(what), controller_, std::chrono::steady_clock::now());
    }

    void hang_up() { server_.hang_up(); }

private:
    std::mutex mutex_;
    Controller controller_;
    Listener listener_;
    Server server_;  // the last one: its thread uses the others
};

}  // namespace ec::sim

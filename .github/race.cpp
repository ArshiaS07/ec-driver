// Temporary: how often does a time limit lose the end of its operation, if its two handlers run on two threads?
#include <asio.hpp>

#include <atomic>
#include <chrono>
#include <future>
#include <print>
#include <thread>
#include <vector>

using namespace std::chrono_literals;

asio::awaitable<void> nothing() { co_return; }

void race(int threads, int times, bool bound) {
    std::atomic<int> broken = 0;
    const auto begin = std::chrono::steady_clock::now();
    {
        std::vector<std::jthread> all;
        for (int n = 0; n < threads; ++n) {
            all.emplace_back([&] {
                asio::thread_pool io{1};
                const auto it = io.get_executor();
                for (int i = 0; i < times; ++i) {
                    try {
                        if (bound) {
                            asio::co_spawn(it, nothing(), asio::cancel_after(10s, asio::bind_executor(it, asio::use_future))).get();
                        } else {
                            asio::co_spawn(it, nothing(), asio::cancel_after(10s, asio::use_future)).get();
                        }
                    } catch (const std::future_error&) {
                        ++broken;
                    }
                }
            });
        }
    }
    std::println("{} threads, {} times each, {}: {} broken promises, {}", threads, times, bound ? "bound to one thread" : "as it was", broken.load(),
                 std::chrono::round<std::chrono::milliseconds>(std::chrono::steady_clock::now() - begin));
}

int main() {
    for (const bool bound : {false, true}) {
        race(1, 200'000, bound);
        race(16, 20'000, bound);
    }
}

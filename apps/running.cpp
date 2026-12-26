#include "running.hpp"

#include <ec-protocol/calls.hpp>

#include <chrono>
#include <format>
#include <fstream>
#include <iterator>
#include <random>
#include <thread>

using namespace std::chrono_literals;

namespace ec::apps {
namespace {

constexpr auto kPatience = 30s;  // nothing here takes a third of it

/// Whether it became true in time.
bool wait_until(const std::function<bool()>& condition) {
    const auto end = std::chrono::steady_clock::now() + kPatience;
    while (!condition()) {
        if (std::chrono::steady_clock::now() > end) {
            return false;
        }
        std::this_thread::sleep_for(2ms);
    }
    return true;
}

/// Without the carriage return with which Windows ends a line.
std::string in_lines(std::string text) {
    std::erase(text, '\r');
    return text;
}

}  // namespace

std::string text(const std::filesystem::path& file) {
    std::ifstream stream(file, std::ios::binary);
    return {std::istreambuf_iterator<char>(stream), {}};
}

std::string Running::output() {
    return in_lines(console_ == Console::person ? shown() : text(output_));
}

std::string Running::errors() const {
    return in_lines(text(errors_));
}

bool Running::says(std::string_view words) {
    const auto said = [&] { return output().contains(words) || errors().contains(words); };
    wait_until([&] { return said() || result(); });
    return said();
}

int Running::exit_code() {
    wait_until([this] { return result().has_value(); });
    return result().value_or(-1);
}

ProgramTest::ProgramTest()
    : folder(std::filesystem::temp_directory_path() /
             std::format("ec-driver-{:08x}", std::random_device{}())) {
    std::filesystem::create_directory(folder);

    // No other test has the number of this process, and it has 22 bits at most (proc_pid_max(5)).
    const auto id = static_cast<unsigned>(process_id());
    address = std::format("127.{}.{}.{}", 1 + (id >> 16), (id >> 8) & 0xff, id & 0xff);
}

ProgramTest::~ProgramTest() {
    std::filesystem::remove_all(folder);
}

const Joints kHome = kDegree * Joints{174, -95, 91, -86, 90, -6};

ArmTest::ArmTest()
    : simulator(
          [this](std::string_view call, const sim::Reply&) {
              const std::scoped_lock lock(mutex_);
              heard_.emplace_back(call);
          },
          {.address = address, .calls = 8055, .states = 8056}, sim::Controller(ec66(), kHome)) {
}

State ArmTest::state() {
    return simulator.with([](const sim::Controller& it, sim::Time now) { return it.state(now); });
}

Texts ArmTest::changes() {
    const std::scoped_lock lock(mutex_);
    Texts names;
    for (const std::string& line : heard_) {
        const std::size_t begin = line.find(R"("method":")") + 10;
        const std::string name = line.substr(begin, line.find('"', begin) - begin);
        if (!only_asks(name)) {
            names.push_back(name);
        }
    }
    return names;
}

}  // namespace ec::apps

// ec-call: sends one call of the SDK manual, and shows the answer.

#include "program.hpp"

#include <ec-driver/client.hpp>
#include <ec-protocol/calls.hpp>

#include <chrono>
#include <cstdio>
#include <format>
#include <print>
#include <stdexcept>
#include <string>

using namespace ec;
using namespace ec::apps;

namespace {

struct Options {
    std::string address, method, parameters, journal;
    bool changes = false;
};

void call(const Options& options) {
    if (!options.changes && !only_asks(options.method)) {
        throw std::runtime_error(std::format(
            "{} may change something, or move the arm. --changes allows it", options.method));
    }
    Client client = or_throw(Client::connect(options.address, with_journal(options.journal)));
    const auto begin = std::chrono::steady_clock::now();
    const std::string result = or_throw(client.call({options.method, options.parameters}));
    const std::chrono::duration<double, std::milli> took = std::chrono::steady_clock::now() - begin;
    std::println("{}", result);
    std::println(stderr, "{:.1f} ms", took.count());
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Sends one call of the SDK manual, and shows the answer.", "ec-call"};
    Options options;
    add_address(app, options.address);
    app.add_option("METHOD", options.method, "of the manual, for example getDH")
        ->required()
        ->type_name("");
    app.add_option("PARAMETERS", options.parameters, R"(as JSON, for example "{\"index\": 0}")")
        ->type_name("");
    app.add_flag("--changes", options.changes,
                 "allows a call that changes something, or moves the arm");
    add_journal(app, options.journal);
    return run(app, argc, argv, [&] { call(options); });
}

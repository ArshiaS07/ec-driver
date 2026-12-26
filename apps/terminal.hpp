// What the programs want from the terminal. Every system has its own source for it.
#pragma once

#include <memory>
#include <stop_token>

namespace ec::apps {

/// For the start of a program. From then on every line appears at once, also in a file, and a closed
/// output is an exception, and no sudden end.
void prepare_output();

bool input_is_terminal();
bool output_is_terminal();

/// While it lives, whatever would end the program only asks for a stop: Ctrl-C, the end of the
/// terminal, a signal. So does Ctrl-Z, because a program that sleeps cannot stop its arm.
class StopSignals {
public:
    StopSignals();
    ~StopSignals();

    StopSignals(const StopSignals&) = delete;
    StopSignals& operator=(const StopSignals&) = delete;

    std::stop_token token() const { return stop_.get_token(); }

private:
    struct System;

    std::stop_source stop_;
    std::unique_ptr<System> system_;
};

}  // namespace ec::apps

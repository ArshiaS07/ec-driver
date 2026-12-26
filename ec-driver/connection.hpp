// What both connections to the controller have in common. Not part of the public interface.
#pragma once

#include <ec-protocol/error.hpp>

#include <asio.hpp>

#include <chrono>
#include <cstdint>
#include <exception>
#include <string>

namespace ec {

/// Connects `socket` to a port of `host`. Another thread has to run the socket's executor, and only
/// one.
Result<void> open(asio::ip::tcp::socket& socket, const std::string& host, std::uint16_t port,
                  std::chrono::milliseconds within);

/// Why a connection ended, in words for a person. `why` is what its coroutine has thrown.
Error lost(std::exception_ptr why);

/// The same error, with the place where it happened.
Error at(const std::string& host, std::uint16_t port, Error error);

}  // namespace ec

#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <string>
#include <termios.h>

namespace controller_arm {

using Clock = std::chrono::steady_clock;
using Ids = std::array<std::uint8_t, 7>;
enum class Mode { Auto, Read, Sync };

struct Position {
  bool received = false;  // Valid packet for this ID, even if the servo reports a fault.
  std::uint8_t status = 0;
  std::uint16_t raw = 0;

  bool valid() const { return received && status == 0; }
  // STS uses bit 15 as the sign, not two's complement. Preserve the original word too.
  int ticks() const { return (raw & 0x8000) ? -int(raw & 0x7fff) : int(raw); }
};

struct Frame {
  Ids ids{};
  std::array<Position, 7> positions{};
  Clock::time_point start{}, end{};
  unsigned checksum_errors = 0;
  bool complete() const;
};

// One owner per port. Only READ and SYNC READ of Present_Position are implemented.
class FeetechBus {
 public:
  explicit FeetechBus(const std::string& port, int baud = 1000000,
                      std::chrono::milliseconds timeout = std::chrono::milliseconds(8));
  ~FeetechBus();
  FeetechBus(const FeetechBus&) = delete;
  FeetechBus& operator=(const FeetechBus&) = delete;

  Ids discover();  // Scan 0..7, require exactly seven distinct replies.
  void configure(const Ids& ids, Mode mode = Mode::Auto);
  Mode mode() const { return mode_; }
  Frame poll();

 private:
  void query(Frame& frame, std::size_t first, std::size_t count);
  int fd_ = -1;
  termios saved_{};
  std::chrono::milliseconds timeout_;
  Ids ids_{};
  Mode mode_ = Mode::Auto;
};

}  // namespace controller_arm

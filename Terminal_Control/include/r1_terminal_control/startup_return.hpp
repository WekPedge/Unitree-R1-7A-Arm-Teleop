#pragma once

#include <chrono>
#include <cmath>
#include <optional>

namespace r1_terminal_control {

// Per-joint startup exception. Time comes from this encoder, not the servo timer.
class StartupReturn {
 public:
  using Stamp = std::chrono::nanoseconds;

  void observe(bool waiting, bool beyond_normal_band, bool inside_soft_limits,
               double velocity, Stamp stamp, Stamp max_gap) {
    if (waiting && beyond_normal_band && !completed_) active_ = true;
    if (!active_) return;

    if (!inside_soft_limits || !std::isfinite(velocity) || std::abs(velocity) > 0.05) {
      stable_since_.reset();
    } else {
      if (!stable_since_ || stamp < previous_ || stamp - previous_ > max_gap) {
        stable_since_ = stamp;
      }
      if (stamp - *stable_since_ >= std::chrono::milliseconds(200)) {
        active_ = false;
        completed_ = true;
      }
    }
    previous_ = stamp;
  }

  bool active() const { return active_; }
  void interrupt() { stable_since_.reset(); }

 private:
  bool active_{false};
  bool completed_{false};
  Stamp previous_{};
  std::optional<Stamp> stable_since_;
};

}  // namespace r1_terminal_control

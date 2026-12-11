#pragma once

#include "r1_arm_driver/backend.hpp"

#include <algorithm>
#include <cmath>

namespace r1_arm_driver {

// Explicit, one-way transfer from an existing mode-1 hold. Not a new limit
// for incoming JointCommand messages or Cartesian inverse kinematics.
struct J6Startup {
  static constexpr double rest_min = -0.77968;  // measured lower endpoint, rounded inward
  static constexpr double max_speed = 0.035;
  static constexpr double max_lead = 0.020;
  double origin{}, goal{}, duration{}, elapsed{};
  Clock::time_point started{}, previous{}, settled{};
  bool entered{};

  bool begin(double lower, double held, const Feedback& sample, Clock::time_point now) {
    if (!(sample.q >= rest_min && sample.q < lower && held >= rest_min &&
          held <= lower && std::abs(held - sample.q) <= 0.010 &&
          std::abs(sample.dq) <= 0.15)) return false;
    origin = held;
    goal = lower + 0.035;
    // The maximum derivative of quintic smoothstep is 1.875.
    duration = 1.875 * (goal - origin) / max_speed;
    elapsed = 0.;
    started = previous = now;
    settled = {};
    entered = false;
    return true;
  }

  const char* advance(double lower, const Feedback& sample, Clock::time_point now,
                      double period, float& reference, bool& done) {
    using namespace std::chrono_literals;
    done = false;
    if (now - started > 7s) return "j6_return_timeout";
    if (sample.q < rest_min || sample.q > goal + max_lead ||
        (entered && sample.q < lower - 1e-6)) return "j6_return_range";
    if (sample.q >= lower) entered = true;
    if (std::abs(sample.dq) > 0.40) return "j6_return_overspeed";
    if (std::abs(reference - sample.q) > max_lead) return "j6_return_tracking";
    // Never catch up in one dispatch following a scheduling delay.
    elapsed += std::min(period, std::chrono::duration<double>(now - previous).count());
    previous = now;
    const double u = std::min(1., elapsed / duration);
    const double next = origin + (goal-origin) * u*u*u*(10. + u*(-15. + 6.*u));
    if (next - sample.q > max_lead) return "j6_return_tracking";
    reference = static_cast<float>(next);
    if (u < 1. || sample.q < lower + 0.010 || std::abs(sample.q-goal) > 0.015 ||
        std::abs(sample.dq) > 0.050) {
      settled = {};
    } else if (settled == Clock::time_point{}) {
      settled = sample.received_at;
    } else {
      done = sample.received_at - settled >= 200ms;
    }
    return nullptr;
  }
};

}  // namespace r1_arm_driver

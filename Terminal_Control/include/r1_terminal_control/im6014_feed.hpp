#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace r1_terminal_control {

// Experimental output-side feedforward for the three IM6014 axes, J3..J5.
// Units: rad/s and N m. MotorProtocol applies the 38/3 ratio.
struct Im6014Feed {
  struct Axis {
    double friction_limit;
    double blend_speed;
    double total_limit;
  };
  // Conservative fractions of the directional torque gaps in the two
  // slow-circle recordings. These are not manufacturer-rated torques.
  static constexpr std::array<Axis, 3> axes{{
      {0.090, 0.016, 0.65}, {0.055, 0.012, 1.65}, {0.040, 0.008, 0.040}}};
  std::array<double, 3> speed{};
  std::array<double, 3> total{};

  // Only the opt-in square trial uses the larger J4 gravity envelope.
  double limit(std::size_t j) const {
    return square_load && j == 1 ? 3.4 : axes[j].total_limit;
  }
  bool square_load{false};

  double update(std::size_t j, double reference_speed, double gravity,
                double dt, bool moving) {
    const auto& axis = axes[j];
    // Average the rate-limited reference (100 Hz targets, 200 Hz servo).
    // The reported motor velocity has ~0.00775 rad/s steps at these IDs.
    if (moving) {
      speed[j] += dt / (0.025 + dt) * (reference_speed - speed[j]);
    } else {
      speed[j] = 0.;
    }
    const double v = std::copysign(std::max(0., std::abs(speed[j]) - 0.0015), speed[j]);
    const double friction = axis.friction_limit * std::tanh(v / axis.blend_speed);
    const double target = std::clamp(gravity + friction, -limit(j), limit(j));
    // Limit the sum, including on a reversal, freeze or supported unload.
    const double step = 0.8 * dt;
    total[j] = std::clamp(target, total[j] - step, total[j] + step);
    return total[j];
  }
};

}  // namespace r1_terminal_control

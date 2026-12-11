#pragma once
#include <algorithm>
#include <cmath>

namespace r1_arm_driver::gripper {
// This right arm: metres of SDK stroke per radian at the M4010 output.
// Two model jaws travel 41 mm each over 44 mm of reported stroke.
constexpr double kScale = 0.00816326;
constexpr double kStroke = 0.044;
constexpr double kGapTravel = 0.082;
constexpr double kGapRatio = kGapTravel / kStroke;
constexpr double kSdkPerNewton = kGapRatio * kScale * kScale;

// Virtual work: torque_out = F_open * d(gap)/d(theta_out).
// The SDK divides its tau field by signed axis gain, then by gear ratio.
inline double sdkTorque(double closing_newtons, double measured_stroke, bool travel_test) {
  // SDK documents 5.38 output radians at full opening (0.044 m rounded).
  if (travel_test && ((closing_newtons > 0. && measured_stroke <= 0.) ||
                      (closing_newtons < 0. && measured_stroke >= 5.38 * kScale))) {
    return 0.;
  }
  const double force = travel_test ? closing_newtons : std::clamp(closing_newtons, -1., 1.);
  return -force * kSdkPerNewton;
}

inline double simulatedOpeningForce(float sdk_tau) {
  const float rotor_tau = (sdk_tau / static_cast<float>(kScale)) / 25.f;
  const auto counts = std::trunc(rotor_tau * 2560.f);
  return counts * 25. / (2560. * kScale * kGapRatio);
}
}  // namespace r1_arm_driver::gripper

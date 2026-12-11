#pragma once

#include "r1_arm_driver/backend.hpp"

#include <algorithm>
#include <cmath>

namespace r1_arm_driver {

// Compute a static PD reference at a healthy dispatch sample. Only the registered gravity source sends static
// weight compensation in tau; other senders may use tau for motion.
inline ArmJointCmd staticHold(std::size_t i, double measured, const ArmJointCmd& sent,
                              ArmJointCmd hold, double lower, double upper, bool gravity = false) {
  hold.q = static_cast<float>(measured);
  hold.dq = hold.tau = 0.f;
  if (i == kGripperJointIndex) return hold;
  if (gravity) hold.tau = sent.tau;
  if (sent.kp <= 0.f) return hold;

  hold.kd = std::max(hold.kd, sent.kd);
  // A velocity-tracking command may carry substantial following error.
  // Do not convert that error into continued travel on loss of feedback.
  if (sent.dq != 0.f) return hold;
  double preload = sent.kp * (static_cast<double>(sent.q) - measured);
  // Only the terminal controller's J3/J4 position profile carries load
  // compensation. Its total also includes a small friction component. Do not
  // turn an arbitrary torque-mode command into a permanent position offset.
  const double cap = i == 2 ? 0.65 : i == 3 ? 1.65 : 0.;
  if (!gravity && sent.kp == hold.kp && sent.kd == 1.f && cap > 0. &&
      std::abs(sent.tau) <= static_cast<float>(cap)) {
    preload += sent.tau;
  }
  // Bound only the captured static hold reference. For a joint already outside its range,
  // allow inward support, never command a jump to the limit or farther out.
  const double lo = std::max(measured - 0.10, std::min(lower, measured));
  const double hi = std::min(measured + 0.10, std::max(upper, measured));
  hold.q = static_cast<float>(std::clamp(measured + preload / hold.kp, lo, hi));
  return hold;
}

}  // namespace r1_arm_driver

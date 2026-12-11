#include "r1_arm_driver/support_hold.hpp"

#include <iostream>
#include <stdexcept>

using r1_arm_driver::staticHold;

void check(bool ok) {
  if (!ok) throw std::runtime_error("static hold regression");
}

int main() {
  ArmJointCmd hold{};
  hold.kp = 60.f;
  hold.kd = .5f;
  hold.timed_out = false;
  auto sent = hold;
  sent.kd = 1.f;

  // Last CONTROL and first FAULT_HOLD from r1_arm_20261209_133016_469419338.
  // Evaluate both controllers at the same position and zero velocity.
  auto replay = [&](int i, float ref, float measured, float tau, double lo, double hi) {
    sent.q = ref;
    sent.tau = tau;
    const auto out = staticHold(i, measured, sent, hold, lo, hi);
    const double before = sent.kp * (sent.q - measured) + sent.tau;
    const double after = out.kp * (out.q - measured);
    std::cout << "J" << i+1 << " static Nm " << before << " -> " << after
              << ", reference " << out.q << " rad\n";
    check(std::abs(before - after) < 1e-5 && out.kd == sent.kd);
    check(out.dq == 0 && out.tau == 0 && out.mode == 1 && !out.timed_out);
    check(out.q >= lo && out.q <= hi);
  };
  replay(2, .306699842f, .315955281f, -.275141597f, -3.455852, .313852);
  replay(3, -1.16557527f, -1.11938882f, -1.48141527f, -3.127956, 0.);

  // The registered source carries gravity alone. Keep it once, even with
  // reduced startup stiffness or at a soft boundary. Unload captures zero.
  sent.q = 1.f;
  sent.tau = -7.25f;
  auto shoulder = staticHold(1, 1., sent, hold, 0., 3., true);
  check(shoulder.q == 1.f && shoulder.tau == -7.25f && shoulder.dq == 0.f);
  check(staticHold(1, 1., sent, hold, 0., 3.).tau == 0.f);
  sent.q = -.5f;
  sent.tau = -1.f;
  auto elbow = staticHold(3, -.5, sent, hold, -3., 0., true);
  check(elbow.q == -.5f && elbow.tau == -1.f);
  sent.tau = 0.f;
  check(staticHold(3, -.5, sent, hold, -3., 0., true).tau == 0.f);

  sent.q = -1.10f;
  sent.tau = -1.65f;
  check(std::abs(staticHold(3, -1., sent, hold, -3., 0.).q + 1.10) < 1e-6);
  sent.q = 0.f;
  sent.tau = 1.65f;
  check(staticHold(3, -.01, sent, hold, -3., 0.).q == 0.f);
  check(staticHold(3, .3, sent, hold, -3., 0.).q >= .19999f);
  sent.q = -1.f;
  sent.tau = 6.f;
  check(staticHold(3, -1., sent, hold, -3., 0.).q == -1.f);
  sent.tau = .2f;
  check(staticHold(0, -1., sent, hold, -2., 2.).q == -1.f);
  sent.dq = 1.f;
  sent.kp = 12.f;
  sent.q = -.95f;
  auto moving = staticHold(3, -1., sent, hold, -3., 0.);
  check(moving.q == -1.f && moving.dq == 0 && moving.tau == 0);
  sent.dq = 0.f;
  auto reduced = staticHold(3, -1., sent, hold, -3., 0.);
  check(std::abs(reduced.q + .99) < 1e-6 && reduced.dq == 0 && reduced.tau == 0);
  sent.kp = sent.kd = 0.f;
  auto torque_mode = staticHold(3, -1., sent, hold, -3., 0.);
  check(torque_mode.q == -1.f && torque_mode.kp == 60 && torque_mode.tau == 0);
  check(staticHold(7, .02f, sent, hold, 0., .044).q == .02f);
}

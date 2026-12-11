#include "r1_terminal_control/startup_return.hpp"

#include <chrono>
#include <stdexcept>

using namespace std::chrono_literals;
using r1_terminal_control::StartupReturn;

void check(bool condition) {
  if (!condition) throw std::runtime_error("startup return regression");
}

int main() {
  StartupReturn joint;
  auto observe = [&](auto t, bool inside, double dq) {
    joint.observe(false, false, inside, dq, t, 40ms);
  };
  joint.observe(false, true, false, 0., 0ms, 40ms);
  check(!joint.active());  // CONTROL cannot start an exception.
  joint.observe(true, true, false, 0., 1ms, 40ms);
  for (auto t = 10ms; t <= 400ms; t += 10ms) observe(t, false, 0.);
  check(joint.active());  // Stable in the tolerance band only.
  for (auto t = 410ms; t < 600ms; t += 10ms) observe(t, true, .05);
  observe(600ms, false, 0.);  // Position rebound.
  for (auto t = 610ms; t < 800ms; t += 10ms) observe(t, true, -.05);
  observe(800ms, true, -.051);  // Speed rebound.
  for (auto t = 810ms; t < 1000ms; t += 10ms) observe(t, true, .05);
  observe(1100ms, true, 0.);  // Missing samples.
  check(joint.active());
  for (auto t = 1110ms; t < 1300ms; t += 10ms) observe(t, true, 0.);
  joint.interrupt();  // Unhealthy frame.
  for (auto t = 1300ms; t < 1500ms; t += 10ms) observe(t, true, 0.);
  for (int i = 0; i < 50; ++i) observe(1490ms, true, 0.);
  check(joint.active());
  observe(1500ms, true, 0.);
  check(!joint.active());
  joint.observe(true, true, false, 0., 1510ms, 40ms);
  check(!joint.active());  // Completion is latched for this session.
}

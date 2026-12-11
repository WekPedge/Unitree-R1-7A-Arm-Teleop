#include "r1_arm_driver/j6_startup.hpp"
#include <stdexcept>
#include <string_view>

using namespace r1_arm_driver;
using namespace std::chrono_literals;

static void check(bool ok) {
  if (!ok) throw std::runtime_error("J6 startup regression");
}

int main() {
  constexpr double lower = -.744775;
  const auto start = Clock::now();
  J6Startup ramp;
  Feedback f{};
  auto reset = [&](float q) {
    f = {};
    f.q = q;
    f.received_at = start;
    return ramp.begin(lower, q, f, start);
  };
  check(!reset(-.780f) && !reset(-.71f) && !reset(.77f));
  check(reset(-.773498f));
  float ref = f.q;
  bool done = false;
  for (int i=1; i<2500 && !done; ++i) {
    const float prev = ref;
    f.q = prev;
    f.received_at = start + i * 2ms;
    check(!ramp.advance(lower, f, f.received_at, .002, ref, done));
    check(ref >= prev && ref-prev <= .035 * .002 + 1e-7);
    if (done) check(f.received_at >= start + 3600ms);
  }
  check(done && std::abs(ref - (lower+.035)) < 1e-6);
  f.q = -.75f;
  check(std::string_view(ramp.advance(lower, f, start+4s, .002, ref, done)) == "j6_return_range");
  check(reset(-.773498f));
  ref = f.q;
  f.dq = .45f;
  check(std::string_view(ramp.advance(lower, f, start+2ms, .002, ref, done)) == "j6_return_overspeed");
  f.dq = 0.f;
  check(std::string_view(ramp.advance(lower, f, start+8s, .002, ref, done)) == "j6_return_timeout");
  check(reset(-.773498f));
  ref = f.q;
  const char* issue = nullptr;
  for (int i=1; i<2000 && !issue; ++i) {
    f.received_at = start + i*2ms;
    issue = ramp.advance(lower, f, f.received_at, .002, ref, done);
  }
  check(issue && std::string_view(issue) == "j6_return_tracking" && !done);
  check(ref - f.q <= J6Startup::max_lead);
}

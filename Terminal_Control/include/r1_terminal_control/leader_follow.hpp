#pragma once

#include "r1_terminal_control/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>

namespace leader_follow {

using r1_terminal_control::ArmPosition;

inline constexpr double kRadiansPerDegree = 3.14159265358979323846 / 180.;
inline constexpr double kMaxSpeed = 35. * kRadiansPerDegree;
inline constexpr double kMaxLeaderSpeedForFeedforward = 30. * kRadiansPerDegree;
inline constexpr double kMaxAcceleration = 6.0;            // rad/s^2
inline constexpr double kMaxJerk = 80.0;                   // rad/s^3
inline constexpr double kMaxInterval = 0.1;                // leader watchdog, s
inline constexpr double kNaturalFrequency = 14.0;           // 1/s, critically damped reference
inline constexpr double kLeaderVelocityFraction = .25;
inline constexpr std::int64_t kVelocityWindowMs = 35;
inline constexpr std::int64_t kVelocityWindowNs = kVelocityWindowMs * 1000000;

struct Trajectory {
  ArmPosition q;
  ArmPosition velocity = ArmPosition::Zero();
  ArmPosition acceleration = ArmPosition::Zero();
};

inline bool validInterval(double dt) {
  return std::isfinite(dt) && dt > 0. && dt < kMaxInterval;
}

inline ArmPosition bounded(const ArmPosition& q, const ArmPosition& lower, const ArmPosition& upper) {
  return q.cwiseMax(lower).cwiseMin(upper);
}

// Only accepted leader samples advance the window. A cached position remains a position
// target on later command ticks, but it cannot keep an old hand velocity alive.
class LeaderVelocityWindow {
public:
  void clear() {
    samples_.clear();
    velocity_.setZero();
  }

  bool observe(std::int64_t stamp, const ArmPosition& goal, double speed_limit) {
    if (!samples_.empty()) {
      if (stamp <= samples_.back().stamp) return false;
      if (stamp - samples_.back().stamp >= kVelocityWindowNs) clear();
    }
    const auto cutoff = stamp - kVelocityWindowNs;
    samples_.push_back({stamp, goal});
    while (samples_.size() >= 2 && samples_[1].stamp <= cutoff) samples_.pop_front();
    const auto& first = samples_.front();
    if (first.stamp <= cutoff) {
      // Interpolate the exact left edge from observed samples on either side of it.
      const auto& second = samples_[1];
      const double fraction = static_cast<double>(cutoff - first.stamp) / (second.stamp - first.stamp);
      const ArmPosition start = first.q + fraction * (second.q - first.q);
      const double hand_limit = std::min(speed_limit, kMaxLeaderSpeedForFeedforward);
      velocity_ = ((goal - start) / (kVelocityWindowNs * 1e-9)).cwiseMax(-hand_limit).cwiseMin(hand_limit);
    }
    return true;
  }

  ArmPosition velocity(std::int64_t now) const {
    if (samples_.empty() || now - samples_.back().stamp >= kVelocityWindowNs) return ArmPosition::Zero();
    return velocity_;
  }

private:
  struct Sample { std::int64_t stamp; ArmPosition q; };
  std::deque<Sample> samples_;
  ArmPosition velocity_ = ArmPosition::Zero();
};

struct Command {
  Trajectory trajectory;  // Includes the original measured pose during soft-limit recovery.
  ArmPosition q;         // The limited positions delivered to the motor driver.
  ArmPosition dq;        // Finite difference of those positions over the command interval.
};

inline Command advance(Trajectory previous, const ArmPosition& target, const ArmPosition& lower,
                       const ArmPosition& upper, double dt, double speed_limit = kMaxSpeed,
                       const ArmPosition& leader_velocity = ArmPosition::Zero()) {
  if (!validInterval(dt)) throw std::invalid_argument("invalid leader trajectory interval");
  const ArmPosition goal = bounded(target, lower, upper);
  const ArmPosition last_output = bounded(previous.q, lower, upper);
  // Integrate actual elapsed time. Small substeps keep the same dynamics when a timer cycle is late.
  const int count = std::max(1, static_cast<int>(std::ceil(dt / .005)));
  const double h = dt / count;
  for (int step = 0; step < count; ++step) {
    for (Eigen::Index i = 0; i < previous.q.size(); ++i) {
      double& q = previous.q[i];
      double& v = previous.velocity[i];
      double& a = previous.acceleration[i];
      double target_velocity = kLeaderVelocityFraction * leader_velocity[i];
      if ((goal[i] <= lower[i] && target_velocity < 0.) ||
          (goal[i] >= upper[i] && target_velocity > 0.)) target_velocity = 0.;
      const double desired = kNaturalFrequency * kNaturalFrequency * (goal[i] - q)
                             + 2. * kNaturalFrequency * (target_velocity - v);
      // Leave sufficient speed headroom to return acceleration to zero at the jerk limit.
      // Solving a*h + a^2/(2*jerk) <= headroom gives this bound on the next acceleration.
      const double jh = kMaxJerk * h;
      auto brakeBound = [jh](double headroom) {
        return std::sqrt(jh * jh + 2. * kMaxJerk * std::max(0., headroom)) - jh;
      };
      const double low = std::max(-kMaxAcceleration, -brakeBound(speed_limit + v));
      const double high = std::min(kMaxAcceleration, brakeBound(speed_limit - v));
      const double next_a = std::clamp(std::clamp(desired, low, high), a - jh, a + jh);
      const double next_v = std::clamp(v + next_a * h, -speed_limit, speed_limit);
      const double next_q = q + .5 * (v + next_v) * h;
      // At takeover an axis may already be outside its soft band. Only allow inward recovery.
      const double projected = std::clamp(next_q, std::min(q, lower[i]), std::max(q, upper[i]));
      a = next_a;
      v = next_v;
      if (projected != next_q || (projected <= lower[i] && v < 0.) ||
          (projected >= upper[i] && v > 0.)) {
        v = 0.;
        a = 0.;
      }
      q = projected;
    }
  }
  const ArmPosition sent = bounded(previous.q, lower, upper);
  ArmPosition dq = (sent - last_output) / dt;
  for (Eigen::Index i = 0; i < dq.size(); ++i) {
    // A partial step can arrive at a stop. Do not request outward speed there.
    if ((sent[i] == lower[i] && dq[i] < 0.) || (sent[i] == upper[i] && dq[i] > 0.)) dq[i] = 0.;
  }
  return {previous, sent, dq};
}

}  // namespace leader_follow

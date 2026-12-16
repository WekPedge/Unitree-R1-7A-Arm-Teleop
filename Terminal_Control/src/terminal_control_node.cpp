#include "r1_terminal_control/kinematics.hpp"
#include "r1_terminal_control/leader_follow.hpp"
#include "r1_terminal_control/startup_return.hpp"
#include "r1_terminal_control/im6014_feed.hpp"

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <r1_arm_driver/msg/joint_command.hpp>
#include <r1_arm_driver/msg/joint_feedback.hpp>
#include <r1_arm_driver/gravity_command.hpp>
#include <r1_arm_driver/gripper_force.hpp>
#include <r1_arm_driver/srv/transition.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <poll.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
#include <string_view>

namespace r1_terminal_control {
namespace {

using Clock = std::chrono::steady_clock;
using Pose = geometry_msgs::msg::PoseStamped;
using JointCommand = r1_arm_driver::msg::JointCommand;
using JointFeedback = r1_arm_driver::msg::JointFeedback;
using Trigger = std_srvs::srv::Trigger;
using namespace std::chrono_literals;

constexpr char kBaseFrame[] = "base_link";
constexpr char kCommandTopic[] = "/r1_arm/command";
constexpr std::size_t kGripper = kArmJoints;
constexpr std::size_t kJointCount = kArmJoints + 1;
constexpr auto kAllowedFuture = 50ms;
constexpr double kGripperMax = 0.044;
constexpr double kBoundaryTolerance = 1e-6;
// Only the zero-side stops of J2 and J4 can be just outside the command
// interval at rest. Rounded inward from the calibrated encoder endpoints.
constexpr double kJ2RestMin = -0.01055;
constexpr double kJ4RestMax = 0.02136;
constexpr double kDefaultSpeed = 25.0 * 3.141592653589793 / 180.0;
constexpr double kAcceleration = 6.0;  // rad/s^2, official web console

// Identified J1 friction, using the P4 low-speed scale in joint units.
// Streaming IK has no known end time. Drop the feed at rest or reversal
// instead of carrying the previous torque into a stationary command.
double j1FrictionFeedforward(double step, double dt, double previous) {
  constexpr double kScale = 0.97;
  constexpr double kMaxFeed = 0.60;   // N m
  constexpr double kSlew = 3.26654;  // N m/s
  if (!(dt > 0.0) || std::abs(step) < 1e-9 || step * previous < 0.0) {
    return 0.0;
  }
  const double v = step / dt;
  const double blend = std::tanh(v / 0.03467);
  const double desired = kScale * (0.408351 * blend + 0.100276 * std::clamp(v, -0.68, 0.68)
                                   - 0.040686 * std::abs(blend));
  const double delta = kSlew * dt;
  return std::clamp(std::clamp(desired, previous - delta, previous + delta), -kMaxFeed, kMaxFeed);
}

struct Target {
  Eigen::Isometry3d pose;
  Clock::time_point received;
  std::int64_t source_ns;
};

std::int64_t timestamp(const builtin_interfaces::msg::Time& stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) {
    return 0;
  }
  return static_cast<std::int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
}

std::chrono::nanoseconds age(std::int64_t now, std::int64_t stamp) {
  return std::chrono::nanoseconds(now - stamp);
}

bool activeDriver(const JointFeedback& feedback) {
  return feedback.state == "WAITING_COMMAND" || feedback.state == "CONTROL";
}

bool motorHealthy(const JointFeedback& feedback, std::size_t joint) {
  return feedback.mode[joint] == 1 && !feedback.timeout[joint] && feedback.error_code[joint] == 0;
}

std::optional<Eigen::Isometry3d> transformOf(const Pose& message) {
  const auto& pos = message.pose.position;
  const auto& rot = message.pose.orientation;
  const Eigen::Vector3d xyz(pos.x, pos.y, pos.z);
  Eigen::Quaterniond quaternion(rot.w, rot.x, rot.y, rot.z);
  const double length = quaternion.norm();
  if (!xyz.allFinite() || !quaternion.coeffs().allFinite() || !std::isfinite(length) ||
      std::abs(length - 1.0) > 0.01) {
    return std::nullopt;
  }
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.translation() = xyz;
  result.linear() = quaternion.normalized().toRotationMatrix();
  return result;
}

class TerminalController final : public rclcpp::Node {
public:
  TerminalController() : Node("r1_terminal_control") {
    const std::string urdf = declare_parameter("urdf_path", std::string{});
    // Only a local test session supplies this inherited Linux pidfd. It
    // identifies the driver instance even if its PID is later reused.
    driver_pidfd_ = declare_parameter("driver_pidfd", -1);
    const auto tcp_xyz = vectorParameter("tcp_xyz");
    const auto tcp_rpy = vectorParameter("tcp_rpy");
    const int rate_hz = declare_parameter("rate_hz", 200);
    target_timeout_ = std::chrono::milliseconds(declare_parameter("target_timeout_ms", 250));
    feedback_timeout_ = std::chrono::milliseconds(declare_parameter("feedback_timeout_ms", 40));
    max_skew_ = std::chrono::milliseconds(declare_parameter("max_feedback_skew_ms", 12));
    const bool leader_mode = declare_parameter("leader_follow", false);
    const double max_speed = declare_parameter("max_joint_speed_rad_s",
                                               leader_mode ? leader_follow::kMaxSpeed : kDefaultSpeed);
    workspace_radius_ = declare_parameter("workspace_radius_m", 0.80);
    if (urdf.empty() || rate_hz < 25 || rate_hz > 200 || target_timeout_ <= 0ms ||
        feedback_timeout_ <= 0ms || max_skew_ <= 0ms || !std::isfinite(max_speed) ||
        max_speed <= 0.0 || max_speed > 3.0 || !std::isfinite(workspace_radius_) ||
        workspace_radius_ <= 0.0) {
      throw std::invalid_argument("invalid URDF, rate, timeout or movement bound parameter");
    }
    max_speed_ = max_speed;
    command_period_s_ = 1.0 / rate_hz;
    gravity_scale_[2] = declare_parameter("gravity_j3_scale", 0.0);
    gravity_scale_[3] = declare_parameter("gravity_j4_scale", 0.0);
    im6014_enabled_ = declare_parameter("im6014_feedforward", false);
    calibrated_gravity_ = declare_parameter("calibrated_gravity", gravity_scale_.isZero(0.));
    if (calibrated_gravity_ && !gravity_scale_.isZero(0.)) {
      throw std::invalid_argument("calibrated gravity and legacy gravity scales are mutually exclusive");
    }
    if (im6014_enabled_ && !calibrated_gravity_ && (gravity_scale_[2] != 0.5 || gravity_scale_[3] != 0.5)) {
      throw std::invalid_argument("IM6014 trial requires J3 and J4 gravity scales of 0.5");
    }
    if (!gravity_scale_.allFinite() || gravity_scale_.minCoeff() < 0.0 ||
        gravity_scale_.maxCoeff() > 1.0) {
      throw std::invalid_argument("gravity scales must be finite and in [0, 1]");
    }
    square_load_ = declare_parameter("square_load", false);
    if (square_load_) {
      if (calibrated_gravity_ || !im6014_enabled_ || driver_pidfd_ < 0) {
        throw std::invalid_argument("square_load requires a local IM6014 test session");
      }
      gravity_scale_[1] = gravity_scale_[3] = 1.0;
      im6014_.square_load = true;
    }
    kinematics_ = std::make_unique<Kinematics>(urdf, tcp_xyz, tcp_rpy);

    command_lower_ = kinematics_->lower();
    command_upper_ = kinematics_->upper();
    command_ = create_publisher<JointCommand>(kCommandTopic, rclcpp::QoS(1).reliable());
    pose_ = create_publisher<Pose>("/r1_arm/cartesian/pose", rclcpp::QoS(1).reliable());
    status_ = create_publisher<std_msgs::msg::String>(
        "/r1_arm/cartesian/status", rclcpp::QoS(1).reliable().transient_local());
    feedback_sub_ = create_subscription<JointFeedback>(
        "/r1_arm/feedback", rclcpp::QoS(1).best_effort(),
        [this](JointFeedback::ConstSharedPtr sample) {
          feedback_ = std::move(sample);
          feedback_received_ = Clock::now();
          if (paused_at_ != Clock::time_point{} && !allFresh()) {
            stable_since_ns_ = 0;
          }
          observeStartupReturn();
        });
    applied_sub_ = create_subscription<JointCommand>(
        "/r1_arm/applied_command", rclcpp::QoS(1).best_effort(),
        [this](JointCommand::ConstSharedPtr sample) { applied_ = std::move(sample); });
    if (leader_mode) {
      if (max_speed_ > leader_follow::kMaxSpeed + 1e-12) {
        throw std::invalid_argument("leader following speed exceeds 35 deg/s");
      }
      leader_speed_limits_ = leader_follow::speedLimits(max_speed_);
      gripper_travel_test_ = declare_parameter("gripper_travel_test", false);
      leader_open_limit_n_ = declare_parameter("leader_open_limit_n", 1.0);
      leader_close_limit_n_ = declare_parameter("leader_close_limit_n", 1.0);
      if (!(std::isfinite(leader_open_limit_n_) && leader_open_limit_n_ > 0. &&
            std::isfinite(leader_close_limit_n_) && leader_close_limit_n_ > 0.)) {
        throw std::invalid_argument("invalid leader gripper force limits");
      }
      const auto lo = declare_parameter("leader_lower_rad", std::vector<double>{});
      const auto hi = declare_parameter("leader_upper_rad", std::vector<double>{});
      leader_feedback_margin_ = declare_parameter("leader_feedback_margin_rad", 0.);
      if (lo.size() != kArmJoints || hi.size() != kArmJoints ||
          !std::isfinite(leader_feedback_margin_) || leader_feedback_margin_ <= 0.) {
        throw std::invalid_argument("leader_follow requires the calibrated teleop_limits.yaml");
      }
      for (std::size_t i = 0; i < kArmJoints; ++i) {
        if (!std::isfinite(lo[i]) || !std::isfinite(hi[i]) || lo[i] >= hi[i] ||
            lo[i] < command_lower_[i] || hi[i] > command_upper_[i]) {
          throw std::invalid_argument("invalid calibrated teleoperation bounds for J" + std::to_string(i + 1));
        }
        command_lower_[i] = lo[i];
        command_upper_[i] = hi[i];
      }
      leader_sub_ = create_subscription<sensor_msgs::msg::JointState>(
          "/r1_arm/leader/target", rclcpp::QoS(1).best_effort(),
          [this](const sensor_msgs::msg::JointState& msg) { acceptLeader(msg); });
    } else {
      target_sub_ = create_subscription<Pose>(
          "/r1_arm/cartesian/target", rclcpp::QoS(1).best_effort(),
          [this](const Pose& target) { acceptTarget(target); });
    }
    freeze_ = create_service<Trigger>(
        "/r1_arm/cartesian/freeze",
        [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
          // A manual freeze always wins over automatic feedback recovery.
          if (leader_sub_ && paused_at_ != Clock::time_point{}) {
            freezeLeader();
            target_rejection_ = "manual_freeze";
            gripper_force_.reset();
            reply->success = true;  // This acknowledges the latch, not physical motor health.
            reply->message = "automatic resume cancelled during feedback hold";
            publishStatus();
            return;
          }
          frozen_ = true;
          leader_goal_.reset();
          clearTarget();
          ArmPosition measured;
          reply->success = controllerReady(measured, Clock::now());
          if (reply->success) {
            hold("FROZEN");
            publishStatus();
            reply->message = "holding last position reference until motion session stops";
          } else {
            reply->message = "targets frozen, but healthy feedback or exclusive command topic is unavailable";
          }
        });
    if (declare_parameter("continuous_circle", false)) {
      anchor_service_ = create_service<Trigger>(
          "/r1_arm/cartesian/anchor_circle",
          [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
            if (circle_seed_ || frozen_ || !ready_ || state_ != "TRACKING" ||
                !freshStamp(kJointCount, Clock::now()) || !circleInterior(measuredArm()) ||
                !circleInterior(last_command_)) {
              reply->success = false;
              reply->message = "circle requires fresh tracking away from joint limits";
              return;
            }
            // A seven-axis arm can accumulate null-space displacement even
            // on a closed Cartesian path. Use one branch for every lap.
            circle_seed_ = last_command_;
            solution_.reset();
            reply->success = true;
            reply->message = "circle posture anchored";
          });
    }
    if (calibrated_gravity_ || !gravity_scale_.isZero(0.0)) {
      unload_ = create_service<Trigger>(
          "/r1_arm/cartesian/unload_gravity",
          [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
            reply->success = frozen_ && ready_ && state_ == "FROZEN";
            if (reply->success) unloading_ = true;
            reply->message = reply->success ? "unloading gravity" : "freeze first";
          });
    }
    timer_ = create_wall_timer(1s / static_cast<double>(rate_hz), [this] { tick(); });
    if (calibrated_gravity_) timer_->cancel();
  }

  void registerGravitySource() {
    if (!calibrated_gravity_) return;
    auto client = create_client<Transition>("/r1_arm/transition");
    if (!client->wait_for_service(3s)) throw std::runtime_error("gravity handoff service unavailable");
    auto request = std::make_shared<Transition::Request>();
    request->action = r1_arm_driver::gravitySourceAction(command_->get_gid(),
        leader_sub_ ? r1_arm_driver::kTeleopSource : r1_arm_driver::kGravitySource);
    auto response = client->async_send_request(request);
    if (rclcpp::spin_until_future_complete(shared_from_this(), response, 2s) !=
        rclcpp::FutureReturnCode::SUCCESS) throw std::runtime_error("gravity registration timed out");
    const auto reply = response.get();
    if (!reply->success) throw std::runtime_error(reply->message);
    if (leader_sub_) resume_client_ = client;
    timer_->reset();
  }

private:
  using Transition = r1_arm_driver::srv::Transition;
  Eigen::Vector3d vectorParameter(const std::string& name) {
    const auto values = declare_parameter(name, std::vector<double>{0.0, 0.0, 0.0});
    if (values.size() != 3 || !std::all_of(values.begin(), values.end(), [](double value) {
          return std::isfinite(value);
        })) {
      throw std::invalid_argument(name + " must contain three finite values");
    }
    return Eigen::Vector3d(values[0], values[1], values[2]);
  }

  void clearTarget() {
    target_.reset();
    solution_.reset();
  }

  void rejectTarget(const char* reason) {
    clearTarget();
    target_rejection_ = reason;
  }

  void acceptLeader(const sensor_msgs::msg::JointState& msg) {
    if (!ready_ || frozen_) return;
    const auto stamp = timestamp(msg.header.stamp);
    if (stamp <= last_target_ns_) return;
    const auto latency = age(system_clock_.now().nanoseconds(), stamp);
    const bool gripper = msg.name.size() == kJointCount;
    if (latency < -kAllowedFuture || latency >= 100ms ||
        (leader_goal_ && stamp - last_target_ns_ >= 100000000) ||
        msg.position.size() != msg.name.size() || (!gripper && msg.name.size() != kArmJoints) ||
        (gripper && (msg.name.back() != "gripper_closure" || msg.effort.size() != kJointCount ||
                     !std::isfinite(msg.effort.back()) || (!gripper_travel_test_ &&
                     (msg.effort.back() < -leader_open_limit_n_ || msg.effort.back() > leader_close_limit_n_)) ||
                     !std::isfinite(msg.position.back()) || msg.position.back() < 0. ||
                     msg.position.back() > r1_arm_driver::gripper::kGapTravel))) {
      freezeLeader();
      return;
    }
    ArmPosition goal;
    for (std::size_t i = 0; i < kArmJoints; ++i) {
      goal[i] = msg.position[i];
      if (msg.name[i] != "J" + std::to_string(i + 1) || !std::isfinite(goal[i])) {
        freezeLeader();
        return;
      }
    }
    if (!leader_goal_) {
      leader_velocity_.clear();
      last_command_ = measuredArm();
      velocity_.setZero();
      leader_acceleration_.setZero();
      gripper_hold_ = std::clamp(feedback_->q[kGripper], 0., kGripperMax);
    }
    if (paused_at_ != Clock::time_point{}) {
      gripper_force_.reset();
    } else if (gripper) {
      gripper_force_ = msg.effort.back();
    } else {
      releaseGripperForce();
    }
    leader_goal_ = goal.cwiseMax(command_lower_).cwiseMin(command_upper_);
    if (paused_at_ == Clock::time_point{}) leader_velocity_.observe(stamp, *leader_goal_, max_speed_);
    last_target_ns_ = stamp;
    leader_received_ = Clock::now();
  }

  void freezeLeader() {
    leader_velocity_.clear();
    frozen_ = true;
    leader_goal_.reset();
    target_rejection_ = "leader_stream_interrupted";
  }

  void acceptTarget(const Pose& message) {
    if (!ready_ || frozen_) {
      return;
    }
    const auto stamp = timestamp(message.header.stamp);
    if (stamp != 0 && stamp <= last_target_ns_) {
      return;
    }
    const auto stamp_age = age(system_clock_.now().nanoseconds(), stamp);
    if (stamp == 0 || stamp_age < -kAllowedFuture || stamp_age > target_timeout_) {
      rejectTarget("invalid_target_time");
      return;
    }
    last_target_ns_ = stamp;
    if (message.header.frame_id != kBaseFrame) {
      rejectTarget("invalid_target_frame");
      return;
    }
    auto transform = transformOf(message);
    if (!transform || transform->translation().norm() > workspace_radius_) {
      rejectTarget("invalid_target_pose");
      return;
    }
    target_.emplace(Target{std::move(*transform), Clock::now(), stamp});
    solution_.reset();
    target_rejection_ = "";
  }

  std::optional<std::int64_t> freshStamp(std::size_t count, Clock::time_point steady_now) {
    if (!feedback_ || steady_now - feedback_received_ > feedback_timeout_) {
      return std::nullopt;
    }
    const auto now = system_clock_.now().nanoseconds();
    std::int64_t oldest = now + kAllowedFuture.count() * 1000000;
    std::int64_t newest = 0;
    for (std::size_t i = 0; i < count; ++i) {
      const auto stamp = timestamp(feedback_->received_at[i]);
      if (!feedback_->fresh[i] || !std::isfinite(feedback_->q[i]) || stamp == 0 ||
          age(now, stamp) < -kAllowedFuture || age(now, stamp) > feedback_timeout_) {
        return std::nullopt;
      }
      oldest = std::min(oldest, stamp);
      newest = std::max(newest, stamp);
    }
    if (age(newest, oldest) > max_skew_) {
      return std::nullopt;
    }
    return oldest;
  }

  ArmPosition measuredArm() const {
    ArmPosition q;
    for (std::size_t i = 0; i < kArmJoints; ++i) {
      q[i] = feedback_->q[i];
    }
    return q;
  }

  void publishPose(Clock::time_point now) {
    const auto stamp = freshStamp(kArmJoints, now);
    if (!stamp || *stamp <= last_pose_ns_) {
      return;
    }
    const auto measured = kinematics_->forward(measuredArm());
    if (!measured.matrix().allFinite()) {
      return;
    }
    const Eigen::Quaterniond quaternion(measured.linear());
    Pose result;
    result.header.frame_id = kBaseFrame;
    result.header.stamp = rclcpp::Time(*stamp, RCL_SYSTEM_TIME);
    result.pose.position.x = measured.translation().x();
    result.pose.position.y = measured.translation().y();
    result.pose.position.z = measured.translation().z();
    result.pose.orientation.x = quaternion.x();
    result.pose.orientation.y = quaternion.y();
    result.pose.orientation.z = quaternion.z();
    result.pose.orientation.w = quaternion.w();
    pose_->publish(result);
    last_pose_ns_ = *stamp;
  }

  void observeStartupReturn() {
    if (leader_sub_ && feedback_->state == "FEEDBACK_HOLD") {
      j2_return_.interrupt();
      j4_return_.interrupt();
      return;
    }
    if (!activeDriver(*feedback_)) {
      j2_return_ = {};
      j4_return_ = {};
      return;
    }
    if (!freshStamp(kJointCount, feedback_received_)) {
      j2_return_.interrupt();
      j4_return_.interrupt();
      return;
    }
    const bool waiting = feedback_->state == "WAITING_COMMAND";
    auto observe = [&](StartupReturn& recovery, std::size_t joint, bool below_lower) {
      const double q = feedback_->q[joint];
      const double lo = command_lower_[joint], hi = command_upper_[joint];
      if (!motorHealthy(*feedback_, joint)) {
        recovery.interrupt();
        return;
      }
      const bool rest_side = below_lower ? q < lo - leader_feedback_margin_
                                        : q > hi + leader_feedback_margin_;
      recovery.observe(waiting, rest_side, q >= lo && q <= hi, feedback_->dq[joint],
                       std::chrono::nanoseconds(timestamp(feedback_->received_at[joint])), feedback_timeout_);
    };
    observe(j2_return_, 1, true);
    observe(j4_return_, 3, false);
  }

  const char* controllerIssue(ArmPosition& measured, Clock::time_point now) {
    if (feedback_ && feedback_->state == "FAULT_HOLD") {
      return "DRIVER_FAULT";
    }
    if (!feedback_ || (!activeDriver(*feedback_) &&
        !(leader_sub_ && feedback_->state == "FEEDBACK_HOLD"))) {
      return "WAITING_DRIVER";
    }
    if (!freshStamp(kJointCount, now)) {
      return "FEEDBACK_STALE";
    }
    if (count_publishers(kCommandTopic) > 1) {
      return "COMMAND_CONFLICT";
    }
    for (std::size_t i = 0; i < kJointCount; ++i) {
      if (!motorHealthy(*feedback_, i)) {
        return "DRIVER_FAULT";
      }
    }
    measured = measuredArm();
    const auto& lower = command_lower_;
    const auto& upper = command_upper_;
    // Only the original rest side is extended while that axis is recovering.
    ArmPosition feedback_min = lower.array() - leader_feedback_margin_;
    ArmPosition feedback_max = upper.array() + leader_feedback_margin_;
    if (j2_return_.active()) feedback_min[1] = std::min(feedback_min[1], kJ2RestMin);
    if (j4_return_.active()) feedback_max[3] = std::max(feedback_max[3], kJ4RestMax);
    const double tolerance = leader_sub_ ? 1e-12 : kBoundaryTolerance;
    if ((measured.array() < feedback_min.array() - tolerance).any() ||
        (measured.array() > feedback_max.array() + tolerance).any() ||
        feedback_->q[kGripper] < -kBoundaryTolerance ||
        feedback_->q[kGripper] > kGripperMax + kBoundaryTolerance) {
      return "FEEDBACK_OUTSIDE_LIMITS";
    }
    // Only the IK seed and legal command references are clipped. FK and
    // both the driver hold and its display keep the raw measured pose.
    measured = measured.cwiseMax(lower).cwiseMin(upper);
    return nullptr;
  }

  bool controllerReady(ArmPosition& measured, Clock::time_point now) {
    const char* issue = controllerIssue(measured, now);
    if (issue) {
      if (leader_goal_) freezeLeader();
      gripper_force_.reset();
      ready_ = false;
      j2_return_ = {};
      j4_return_ = {};
      last_j1_feed_ = 0.0;
      gravity_feed_.setZero();
      takeover_support_.setZero();
      gravity_ramp_time_ = 0.;
      im6014_ = {};
      im6014_.square_load = square_load_;
      last_command_time_ = {};
      clearTarget();
      last_target_ns_ = 0;
      target_rejection_ = "";
      state_ = issue;
      return false;
    }
    if (!ready_) {
      driver_hold_ = feedback_->state == "WAITING_COMMAND" && (calibrated_gravity_ || leader_sub_ || j2_return_.active() || j4_return_.active());
      velocity_.setZero();
      last_command_ = measured;
      gripper_hold_ = std::clamp(feedback_->q[kGripper], 0.0, kGripperMax);
      state_ = "HOLD";
      ready_ = true;
    }
    return true;
  }

  bool staleTarget(Clock::time_point steady_now) {
    return target_ && (steady_now - target_->received > target_timeout_ ||
                       age(system_clock_.now().nanoseconds(), target_->source_ns) > target_timeout_);
  }

  void releaseGripperForce() {
    if (!gripper_force_) return;
    gripper_hold_ = std::clamp(feedback_->q[kGripper], 0., kGripperMax);
    gripper_force_.reset();
  }

  void hold(const char* state) {
    if (leader_sub_) {
      leader_velocity_.clear();
      leader_acceleration_.setZero();
    }
    releaseGripperForce();
    // Capture a local support reference on the transition to hold. A stalled
    // arm may have a distant motion target; do not latch that target on freeze.
    if (state_ == "TRACKING" && feedback_->state == "CONTROL") {
      const ArmPosition measured = measuredArm();
      ArmPosition sent = last_command_;
      if (applied_) {
        const auto elapsed = age(system_clock_.now().nanoseconds(), timestamp(applied_->stamp));
        const Eigen::Map<const ArmPosition> dispatched(applied_->q.data());
        if (elapsed >= 0ns && elapsed <= feedback_timeout_ && dispatched.allFinite()) {
          const Eigen::Map<const ArmPosition> stiffness(applied_->kp.data());
          sent = measured + (dispatched - measured).cwiseProduct(stiffness) / 60.;
        }
      }
      const ArmPosition support = measured + (sent - measured).cwiseMax(-0.10).cwiseMin(0.10);
      last_command_ = support;
      if (!leader_sub_) last_command_ = last_command_.cwiseMax(command_lower_).cwiseMin(command_upper_);
    }
    velocity_.setZero();
    state_ = state;
    publishCommand(last_command_);
  }

  bool publishCommand(const ArmPosition& goal, bool tracking = false,
                      const ArmPosition& issued_velocity = ArmPosition::Zero(),
                      Clock::time_point command_time = {}) {
    // A clamped HOLD would move the arm on startup, timeout or freeze.
    // Leave the driver's existing mode-1 hold intact until a valid IK target.
    if (driver_hold_ && !tracking) return false;
    if (last_command_time_ == Clock::time_point{} && calibrated_gravity_) {
      if (!applied_) return false;
      const auto elapsed = age(system_clock_.now().nanoseconds(), timestamp(applied_->stamp));
      if (elapsed < 0ns || elapsed > feedback_timeout_) return false;
      for (std::size_t i = 0; i < kArmJoints; ++i) {
        const double previous = applied_->tau[i] + applied_->kp[i] * (applied_->q[i] - feedback_->q[i]);
        const double limit = r1_arm_driver::kGravityMax[i];
        takeover_support_[i] = std::clamp(previous, -limit, limit);
      }
      gravity_feed_ = takeover_support_;
    }
    driver_hold_ = false;
    JointCommand result;
    const auto now = command_time == Clock::time_point{} ? Clock::now() : command_time;
    result.stamp = system_clock_.now();
    for (std::size_t i = 0; i < kArmJoints; ++i) {
      result.q[i] = goal[i];
      result.dq[i] = issued_velocity[i];
      result.kp[i] = 60.0;
      result.kd[i] = 1.0;
    }
    result.q[kGripper] = gripper_hold_;
    result.kp[kGripper] = 5.0;
    result.kd[kGripper] = 0.05;
    if (tracking && gripper_force_) {
      // Position and velocity gains are off. The leader computes gripper effort from feedback.
      result.q[kGripper] = std::clamp(feedback_->q[kGripper], 0., kGripperMax);
      result.kp[kGripper] = result.kd[kGripper] = 0.;
      result.tau[kGripper] = r1_arm_driver::gripper::sdkTorque(*gripper_force_, feedback_->q[kGripper],
          gripper_travel_test_ || leader_open_limit_n_ > 1. || leader_close_limit_n_ > 1.);
    }
    // J1 uses the limited reference step. Gravity uses measured joint angles.
    const double dt = std::chrono::duration<double>(now - last_command_time_).count();
    if (!calibrated_gravity_ && tracking && last_command_time_ != Clock::time_point{} && dt <= 2.0 * command_period_s_) {
      result.tau[0] = j1FrictionFeedforward(goal[0] - last_command_[0], dt, last_j1_feed_);
    }
    if (unload_) {
      // No load before the first IK target. Latch support during hold/freeze,
      // including a freeze partway through ramp-up. Unload only on request.
      if ((calibrated_gravity_ || tracking || unloading_) && paused_at_ == Clock::time_point{}) {
        ArmPosition desired = ArmPosition::Zero();
        if (!unloading_) {
          const ArmPosition q = measuredArm();
          if (calibrated_gravity_) {
            gravity_ramp_time_ = std::min(3., gravity_ramp_time_ + std::clamp(dt, 0., command_period_s_));
            const double u = gravity_ramp_time_ / 3.;
            const double blend = u * u * (3. - 2. * u);
            desired = blend * kinematics_->calibratedGravity(q);
            desired += (1. - blend) * takeover_support_;
          } else {
            desired = kinematics_->gravity(q).cwiseProduct(gravity_scale_);
          }
          if (!desired.allFinite()) {
            rejectTarget("nonfinite_gravity");
            hold("HOLD_INVALID_TARGET");
            return false;
          }
        }
        const double step = 0.8 * std::clamp(dt, 0.0, command_period_s_);  // N m/s
        if (calibrated_gravity_) {
          for (int i = 0; i < static_cast<int>(kArmJoints); ++i) {
            const double slew = 4. * std::clamp(dt, 0., command_period_s_);
            const double limit = r1_arm_driver::kGravityMax[i];
            const double target = std::clamp(desired[i], -limit, limit);
            gravity_feed_[i] = std::clamp(target, gravity_feed_[i] - slew, gravity_feed_[i] + slew);
          }
        } else {
          if (square_load_) {
            // Only support the negative-load portion of J2. Do not lift the
            // arm from its rest stop with positive feedforward. Unload slowly.
            const double j2_step = unloading_ ? step : 2.0 * step;
            const double target = std::clamp(desired[1], -3.0, 0.);
            gravity_feed_[1] = std::clamp(target, gravity_feed_[1] - j2_step,
                                         gravity_feed_[1] + j2_step);
          }
          for (int i : {2, 3}) {
            const double limit = im6014_.limit(i - 2);
            const double target = std::clamp(desired[i], -limit, limit);
            gravity_feed_[i] = std::clamp(target, gravity_feed_[i] - step, gravity_feed_[i] + step);
          }
        }
      }
      if (calibrated_gravity_) {
        std::copy_n(gravity_feed_.data(), kArmJoints, result.tau.begin());
      } else {
        result.tau[1] = gravity_feed_[1];
        result.tau[2] = gravity_feed_[2];
        result.tau[3] = gravity_feed_[3];
      }
      if (im6014_enabled_ && !calibrated_gravity_) {
        const bool moving = tracking && !unloading_ && last_command_time_ != Clock::time_point{}
                            && dt > 0.0 && dt <= 2.0 * command_period_s_;
        for (std::size_t j = 0; j < Im6014Feed::axes.size(); ++j) {
          result.tau[j + 2] = im6014_.update(j, velocity_[j + 2], result.tau[j + 2],
                                              std::clamp(dt, 0.0, command_period_s_), moving);
        }
      }
    }
    for (std::size_t i = 0; i < kArmJoints; ++i) {
      const double ref = result.q[i];
      const double bounded = std::clamp(ref, command_lower_[i], command_upper_[i]);
      if ((leader_sub_ || calibrated_gravity_) && ref != bounded) {
        // At takeover the encoder may already be outside the soft interval.
        // Moving the transmitted reference inward must not add a spring-torque step.
        const double q = feedback_->q[i];
        if ((ref < bounded && q < bounded) || (ref > bounded && q > bounded)) {
          result.kp[i] *= std::clamp((ref - q) / (bounded - q), 0., 1.);
        }
      }
      result.q[i] = bounded;
    }
    command_->publish(result);
    last_command_time_ = now;
    last_j1_feed_ = result.tau[0];
    last_command_ = goal;
    return true;
  }

  bool circleInterior(const ArmPosition& q) const {
    constexpr double margin = 0.08;  // rad, inside the existing hard limits
    return (q - kinematics_->lower()).minCoeff() > margin &&
           (kinematics_->upper() - q).minCoeff() > margin;
  }

  void freezeCircle() {
    frozen_ = true;
    rejectTarget("circle_joint_margin");
    hold("FROZEN");
  }

  void track() {
    if (!solution_) {
      solution_ = kinematics_->inverse(target_->pose, circle_seed_ ? *circle_seed_ : last_command_);
      // The numerical solve shares the executor with feedback callbacks.
      // Recheck sample age before using its output if the solve ran long.
      ArmPosition checked;
      const auto now = Clock::now();
      if (!controllerReady(checked, now)) {
        return;
      }
      if (staleTarget(now)) {
        rejectTarget("target_timeout");
        hold("HOLD_STALE_TARGET");
        return;
      }
    }
    if (!solution_->converged) {
      hold("HOLD_INVALID_IK");
      return;
    }
    if (circle_seed_ && !circleInterior(solution_->q)) {
      freezeCircle();
      return;
    }
    followJoints(solution_->q);
  }

  void followJoints(const ArmPosition& goal) {
    // Match the console's fixed-rate position servo. Keep joint limits
    // separate from the driver-side limit on position error.
    ArmPosition next;
    const double dv = kAcceleration * command_period_s_;
    for (std::size_t i = 0; i < kArmJoints; ++i) {
      const double error = goal[i] - last_command_[i];
      const double desired = std::clamp(error / command_period_s_, -max_speed_, max_speed_);
      const double speed = std::clamp(desired, velocity_[i] - dv, velocity_[i] + dv);
      next[i] = std::clamp(last_command_[i] + speed * command_period_s_, command_lower_[i], command_upper_[i]);
      velocity_[i] = (next[i] - last_command_[i]) / command_period_s_;
    }
    if (circle_seed_ && !circleInterior(next)) {
      freezeCircle();
      return;
    }
    state_ = "TRACKING";
    publishCommand(next, true);
  }

  void followLeader(const ArmPosition& goal) {
    const auto now = Clock::now();
    if (last_command_time_ == Clock::time_point{}) {
      // Wait for a valid gravity handoff. Only a successful publication starts the clock.
      const ArmPosition measured = measuredArm();
      if (publishCommand(measured, true, ArmPosition::Zero(), now)) {
        // Samples queued before the gravity handoff must not preload leader velocity.
        leader_velocity_.clear();
        leader_velocity_.observe(last_target_ns_, goal, max_speed_);
        state_ = "TRACKING";
      }
      return;
    }
    const double dt = std::chrono::duration<double>(now - last_command_time_).count();
    if (!leader_follow::validInterval(dt)) {
      freezeLeader();
      hold("FROZEN");
      return;
    }
    const leader_follow::Trajectory previous{last_command_, velocity_, leader_acceleration_};
    const ArmPosition hand = leader_velocity_.velocity(system_clock_.now().nanoseconds());
    const double coordination = leader_follow::tableCoordination(*kinematics_, previous.q, goal);
    const auto next = leader_follow::advance(previous, goal, command_lower_, command_upper_, dt,
                                             leader_speed_limits_, hand, coordination);
    // Keep the raw reference for production's soft-limit startup stiffness adjustment.
    if (publishCommand(next.trajectory.q, true, next.dq, now)) {
      velocity_ = next.trajectory.velocity;
      leader_acceleration_ = next.trajectory.acceleration;
      state_ = "TRACKING";
    }
  }

  void publishStatus() {
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::boolalpha << std::setprecision(7)
         << "{\"ready\":" << ready_ << ",\"state\":\"" << state_ << "\",\"reason\":\""
         << target_rejection_ << "\",\"frozen\":" << frozen_
         << ",\"driver_hold\":" << (ready_ && driver_hold_)
         << ",\"ik_position_error_m\":";
    if (solution_ && std::isfinite(solution_->position_error)) {
      json << solution_->position_error;
    } else {
      json << "null";
    }
    json << ",\"ik_orientation_error_rad\":";
    if (solution_ && std::isfinite(solution_->rotation_error)) {
      json << solution_->rotation_error;
    } else {
      json << "null";
    }
    if (leader_sub_) {
      json << ",\"tick_gap_ms\":" << tick_gap_ms_ << ",\"max_tick_gap_ms\":" << max_tick_gap_ms_
           << ",\"max_feedback_age_ms\":" << max_feedback_age_ms_
           << ",\"feedback_holds\":" << feedback_holds_ << ",\"feedback_resumes\":" << feedback_resumes_
           << ",\"feedback_hold_ms\":" << feedback_hold_ms_;
      json << ",\"leader_speed_limits_deg_s\":[" << (leader_speed_limits_ / leader_follow::kRadiansPerDegree)
          .transpose().format(Eigen::IOFormat(Eigen::StreamPrecision, Eigen::DontAlignCols, ",")) << ']';
      json << ",\"leader_velocity_ff_fraction\":" << leader_follow::kLeaderVelocityFraction
           << ",\"leader_velocity_window_ms\":" << leader_follow::kVelocityWindowMs;
    }
    if (anchor_service_) {
      json << ",\"circle_anchored\":" << circle_seed_.has_value();
    }
    if (unload_) {
      bool zero = gravity_feed_.isZero(0.0);
      if (calibrated_gravity_) {
        json << ",\"calibrated_gravity_nm\":[" << gravity_feed_.transpose().format(
            Eigen::IOFormat(Eigen::StreamPrecision, Eigen::DontAlignCols, ",")) << ']';
        if (unloading_ && zero) {
          json << ",\"unloaded_q\":[" << last_command_.cwiseMax(command_lower_).cwiseMin(command_upper_).transpose().format(
              Eigen::IOFormat(Eigen::StreamPrecision, Eigen::DontAlignCols, ",")) << ']';
        }
      }
      if (square_load_) json << ",\"square_j2_nm\":" << gravity_feed_[1];
      json << ",\"gravity_nm\":[" << gravity_feed_[2] << ',' << gravity_feed_[3] << ']';
      if (im6014_enabled_ && !calibrated_gravity_) {
        json << ",\"im6014_friction_nm\":[";
        for (std::size_t j = 0; j < im6014_.total.size(); ++j) {
          if (j) json << ',';
          json << im6014_.total[j] - gravity_feed_[j + 2];
          zero = zero && im6014_.total[j] == 0.0;
        }
        json << ']';
      }
      json << ",\"gravity_unloaded\":" << (unloading_ && zero);
    }
    json << '}';
    std_msgs::msg::String status;
    status.data = json.str();
    status_->publish(status);
  }

  bool allFresh() const {
    return std::all_of(feedback_->fresh.begin(), feedback_->fresh.end(), [](bool fresh) { return fresh; });
  }

  void requestBusHold(bool resume, std::int64_t sample_ns = 0) {
    auto request = std::make_shared<Transition::Request>();
    request->action = r1_arm_driver::gravitySourceAction(command_->get_gid(),
        resume ? r1_arm_driver::kTeleopResume : r1_arm_driver::kTeleopHold);
    if (resume) request->action += ":" + std::to_string(sample_ns);
    // Only feedback confirms a transition. Never wait for a service reply on the servo thread.
    resume_client_->async_send_request(request, [](rclcpp::Client<Transition>::SharedFuture) {});
  }

  // A timing pause is distinct from the latched operator/leader freeze. Keep
  // validating incoming hand samples, but discard all motion and effort history.
  bool feedbackPause(Clock::time_point now) {
    const auto interval = last_tick_ == Clock::time_point{} ? Clock::duration::zero() : now - last_tick_;
    last_tick_ = now;
    tick_gap_ms_ = std::chrono::duration<double, std::milli>(interval).count();
    max_tick_gap_ms_ = std::max(max_tick_gap_ms_, tick_gap_ms_);
    if (!feedback_ || !ready_ || !calibrated_gravity_ || last_command_time_ == Clock::time_point{} ||
        (!leader_goal_ && !frozen_ && paused_at_ == Clock::time_point{})) return false;
    const bool driver_paused = feedback_->state == "FEEDBACK_HOLD";
    if (!driver_paused && feedback_->state != "CONTROL") {
      paused_at_ = {};
      return false;
    }
    const auto system_now = system_clock_.now().nanoseconds();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto stamp = timestamp(feedback_->received_at[i]);
      if (stamp > 0) max_feedback_age_ms_ = std::max(max_feedback_age_ms_, (system_now - stamp) * 1e-6);
    }
    const auto stamp = freshStamp(kJointCount, now);
    const bool late = interval > feedback_timeout_;
    if (paused_at_ == Clock::time_point{} && !driver_paused && stamp && !late) return false;
    ArmPosition measured;
    const char* issue = controllerIssue(measured, now);
    if (issue && std::string_view(issue) != "FEEDBACK_STALE") {
      paused_at_ = {};
      return false;
    }
    if (paused_at_ == Clock::time_point{}) {
      paused_at_ = now;
      stable_since_ns_ = 0;
      ++feedback_holds_;
      velocity_.setZero();
      leader_acceleration_.setZero();
      leader_velocity_.clear();
      gripper_force_.reset();
      sent_seed_ = false;
      if (!driver_paused) requestBusHold(false);
      target_rejection_ = late ? "control_tick_gap" : driver_paused ? "driver_feedback_hold" : "feedback_stale";
      RCLCPP_WARN(get_logger(), "FEEDBACK_HOLD: %s, tick %.2f ms", target_rejection_, tick_gap_ms_);
    }
    feedback_hold_ms_ = std::chrono::duration<double, std::milli>(now - paused_at_).count();
    state_ = "FEEDBACK_HOLD";
    if (leader_goal_ && (now - leader_received_ >= 100ms || age(system_now, last_target_ns_) >= 100ms ||
        leader_sub_->get_publisher_count() > 1)) freezeLeader();
    if (now - paused_at_ >= r1_arm_driver::kFeedbackRecoveryWindow ||
        interval >= r1_arm_driver::kFeedbackRecoveryWindow) {
      freezeLeader();
      target_rejection_ = "feedback_recovery_timeout";
      paused_at_ = {};
      return false;
    }
    // Do not command a cached position while the bus is still moving. Its
    // own FEEDBACK_HOLD must be observed before issuing any stationary seed.
    if (!driver_paused && !sent_seed_) return true;
    if (!driver_paused && (!stamp || late)) {
      sent_seed_ = false;
      requestBusHold(false);
    }
    // Measure settling with encoder timestamps, never with recycled callbacks.
    if (!stamp || late) stable_since_ns_ = 0;
    else if (!stable_since_ns_ || *stamp < stable_since_ns_) stable_since_ns_ = *stamp;
    const bool stable = stamp && stable_since_ns_ &&
                        age(*stamp, stable_since_ns_) >= r1_arm_driver::kFeedbackSettle;
    if (!stable) hand_after_ns_ = 0;
    else if (!hand_after_ns_) hand_after_ns_ = system_now;
    if (!stable || (!frozen_ && (!leader_goal_ || last_target_ns_ <= hand_after_ns_))) return true;
    // Acknowledge only samples seen in this hold. Never block the servo on
    // service discovery or replies. CONTROL confirms the subsequent seed.
    if (driver_paused && now - last_ack_ >= 10ms) {
      requestBusHold(true, *stamp);
      last_ack_ = now;
    }
    gripper_hold_ = std::clamp(feedback_->q[kGripper], 0., kGripperMax);
    sent_seed_ = publishCommand(measuredArm(), false, ArmPosition::Zero(), now);
    if (!sent_seed_ || driver_paused) return true;
    paused_at_ = {};
    if (frozen_) {
      state_ = "FROZEN";
    } else {
      ++feedback_resumes_;
      target_rejection_ = "";
      leader_velocity_.observe(last_target_ns_, *leader_goal_, max_speed_);
      state_ = "TRACKING";
      RCLCPP_INFO(get_logger(), "Resumed following after %.2f ms", feedback_hold_ms_);
    }
    return true;
  }

  void tick() {
    if (driver_pidfd_ >= 0) {
      pollfd driver{driver_pidfd_, POLLIN, 0};
      if (::poll(&driver, 1, 0) > 0) {
        RCLCPP_INFO(get_logger(), "Test driver exited, closing its Cartesian publisher");
        rclcpp::shutdown();
        return;
      }
    }
    const auto now = Clock::now();
    publishPose(now);
    if (leader_sub_ && feedbackPause(now)) {
      publishStatus();
      return;
    }
    ArmPosition measured;
    if (controllerReady(measured, now)) {
      if (leader_goal_ && (now - leader_received_ >= 100ms ||
          age(system_clock_.now().nanoseconds(), last_target_ns_) >= 100ms ||
          count_publishers("/r1_arm/leader/target") > 1)) freezeLeader();
      if (frozen_) {
        hold("FROZEN");
      } else if (leader_goal_) {
        followLeader(*leader_goal_);
      } else if (circle_seed_ && !circleInterior(measured)) {
        freezeCircle();
      } else if (staleTarget(now)) {
        rejectTarget("target_timeout");
        hold("HOLD_STALE_TARGET");
      } else if (target_) {
        track();
      } else if (target_rejection_[0] != '\0') {
        hold(std::string_view(target_rejection_) == "target_timeout"
                           ? "HOLD_STALE_TARGET" : "HOLD_INVALID_TARGET");
      } else {
        hold("HOLD");
      }
    }
    publishStatus();
  }

  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
  std::unique_ptr<Kinematics> kinematics_;
  std::chrono::milliseconds feedback_timeout_{};
  std::chrono::milliseconds target_timeout_{};
  std::chrono::milliseconds max_skew_{};
  int driver_pidfd_{-1};
  double max_speed_{};
  double command_period_s_{};
  double last_j1_feed_{};
  ArmPosition gravity_scale_ = ArmPosition::Zero();
  ArmPosition gravity_feed_ = ArmPosition::Zero();
  bool calibrated_gravity_{false};
  double gravity_ramp_time_{0.};
  bool im6014_enabled_{false};
  bool square_load_{false};
  Im6014Feed im6014_;
  bool unloading_{false};
  Clock::time_point last_command_time_{};
  double workspace_radius_{};
  double gripper_hold_{};
  std::optional<double> gripper_force_;
  bool gripper_travel_test_ = false;
  double leader_open_limit_n_{1.};
  double leader_close_limit_n_{1.};
  bool ready_{false};
  bool driver_hold_{false};
  StartupReturn j2_return_, j4_return_;
  bool frozen_{false};
  std::string_view state_{"WAITING_DRIVER"};
  const char* target_rejection_{""};
  ArmPosition velocity_ = ArmPosition::Zero();
  ArmPosition leader_acceleration_ = ArmPosition::Zero();
  ArmPosition leader_speed_limits_ = ArmPosition::Zero();
  leader_follow::LeaderVelocityWindow leader_velocity_;
  ArmPosition last_command_ = ArmPosition::Zero();
  std::optional<ArmPosition> circle_seed_;
  std::optional<Target> target_;
  ArmPosition command_lower_, command_upper_;
  double leader_feedback_margin_{0.};  // zero for Cartesian control
  std::optional<ArmPosition> leader_goal_;
  ArmPosition takeover_support_ = ArmPosition::Zero();
  Clock::time_point leader_received_{};
  std::optional<IkResult> solution_;
  std::int64_t last_target_ns_{};
  std::int64_t last_pose_ns_{};
  Clock::time_point feedback_received_{};
  Clock::time_point last_tick_{}, paused_at_{}, last_ack_{};
  std::int64_t stable_since_ns_{}, hand_after_ns_{};
  rclcpp::Client<Transition>::SharedPtr resume_client_;
  double tick_gap_ms_{}, max_tick_gap_ms_{}, max_feedback_age_ms_{}, feedback_hold_ms_{};
  std::uint64_t feedback_holds_{}, feedback_resumes_{};
  bool sent_seed_{false};

  JointFeedback::ConstSharedPtr feedback_;
  JointCommand::ConstSharedPtr applied_;
  rclcpp::Subscription<JointCommand>::SharedPtr applied_sub_;
  rclcpp::Subscription<JointFeedback>::SharedPtr feedback_sub_;
  rclcpp::Subscription<Pose>::SharedPtr target_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr leader_sub_;
  rclcpp::Publisher<JointCommand>::SharedPtr command_;
  rclcpp::Publisher<Pose>::SharedPtr pose_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_;
  rclcpp::Service<Trigger>::SharedPtr freeze_;
  rclcpp::Service<Trigger>::SharedPtr anchor_service_;
  rclcpp::Service<Trigger>::SharedPtr unload_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace
}  // namespace r1_terminal_control

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    const auto controller = std::make_shared<r1_terminal_control::TerminalController>();
    controller->registerGravitySource();
    rclcpp::spin(controller);
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("r1_terminal_control"), "%s", error.what());
    code = 1;
  }
  if (rclcpp::ok()) rclcpp::shutdown();
  return code;
}

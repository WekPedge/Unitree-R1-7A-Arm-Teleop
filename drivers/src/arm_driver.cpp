#include "r1_arm_driver/backend.hpp"
#include "r1_arm_driver/gravity_command.hpp"
#include "r1_arm_driver/support_hold.hpp"
#include "r1_arm_driver/j6_startup.hpp"
#include "r1_arm_driver/msg/joint_command.hpp"
#include "r1_arm_driver/msg/joint_feedback.hpp"
#include "r1_arm_driver/srv/transition.hpp"

#include <rclcpp/rclcpp.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>

#include <algorithm>
#include <atomic>
#include <charconv>
#include <cmath>
#include <condition_variable>
#include <iomanip>
#include <locale>
#include <mutex>
#include <optional>
#include <sstream>
#include <string_view>
#include <thread>

namespace r1_arm_driver {
namespace {

using namespace std::chrono_literals;
using JointCommand = msg::JointCommand;
using JointFeedback = msg::JointFeedback;
using Transition = srv::Transition;
constexpr int kFaultClearRounds = 5;
constexpr auto kFaultClearInterval = 20ms;

enum class State { Disabled, Hold, WaitingCommand, ReturningJ6, Control, FeedbackHold, FaultHold };

const char* name(State state) {
  switch (state) {
    case State::Disabled: return "DISABLED";
    case State::Hold: return "HOLD";
    case State::WaitingCommand: return "WAITING_COMMAND";
    case State::ReturningJ6: return "RETURNING_J6";
    case State::Control: return "CONTROL";
    case State::FeedbackHold: return "FEEDBACK_HOLD";
    case State::FaultHold: return "FAULT_HOLD";
  }
  return "UNKNOWN";
}

using JointValues = std::array<double, kJointCount>;

// This right arm's measured endpoints in calibrated radians, inset by 2 deg.
// Preserve zero at the J2 lower and J4 upper ends. Gripper stroke is in metres.
// The single-joint and terminal builds extract these two declarations verbatim.
constexpr JointValues kMinQ{-2.685066, 0., -3.455852, -3.127956, -2.245295, -0.744775, -1.534505, 0.};
constexpr JointValues kMaxQ{2.685066, 3.117247, 0.313852, 0., 2.245295, 0.744775, 1.534505, 0.044};
constexpr JointValues kMaxDq{3., 3., 3., 3., 4., 4., 4., 0.020};
constexpr JointValues kMaxTau{6., 6., 6., 6., 6., 4., 4., 0.020};
constexpr JointValues kHoldKp{60., 60., 60., 60., 60., 60., 60., 5.};
constexpr JointValues kHoldKd{0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.5, 0.05};
constexpr JointValues kMaxKd{5., 5., 5., 5., 5., 5., 5., 0.5};

bool finiteFeedback(const Feedback& sample) {
  return std::isfinite(sample.q) && std::isfinite(sample.dq) &&
         std::isfinite(sample.tau_est);
}

Commands holdAt(const JointValues& q) {
  Commands result{};
  for (std::size_t i = 0; i < kJointCount; ++i) {
    result[i].mode = 1;
    result[i].timed_out = false;
    result[i].q = static_cast<float>(q[i]);
    result[i].kp = static_cast<float>(kHoldKp[i]);
    result[i].kd = static_cast<float>(kHoldKd[i]);
  }
  return result;
}

JointCommand asMessage(const Commands& commands, const rclcpp::Time& stamp) {
  JointCommand message;
  message.stamp = stamp;
  for (std::size_t i = 0; i < kJointCount; ++i) {
    message.q[i] = commands[i].q;
    message.dq[i] = commands[i].dq;
    message.tau[i] = commands[i].tau;
    message.kp[i] = commands[i].kp;
    message.kd[i] = commands[i].kd;
  }
  return message;
}

bool validCommand(const JointCommand& input, bool gravity) {
  for (std::size_t i = 0; i < kJointCount; ++i) {
    if (!std::isfinite(input.q[i]) || input.q[i] < kMinQ[i] || input.q[i] > kMaxQ[i] ||
        !std::isfinite(input.dq[i]) || std::abs(input.dq[i]) > kMaxDq[i] ||
        !std::isfinite(input.tau[i]) || std::abs(input.tau[i]) >
          (gravity && i < kGripperJointIndex ? kGravityMax[i] : kMaxTau[i]) ||
        !std::isfinite(input.kp[i]) || input.kp[i] < 0. || input.kp[i] > kHoldKp[i] ||
        !std::isfinite(input.kd[i]) || input.kd[i] < 0. || input.kd[i] > kMaxKd[i]) {
      return false;
    }
  }
  return true;
}

struct Publication {
  std::optional<JointCommand> applied;
  JointFeedback feedback;
};

struct FaultReset {
  int rounds{};
  Clock::time_point next_round{};
  Clock::time_point last_round_finished{};
  std::string write_error;
  bool done{};
  bool success{};
  std::string detail;
};

// The bus worker and the ROS executor share this lock. An eight-axis write can
// take longer than a control period. Let a waiting thread take the state lock
// before the current owner can enter the next cycle, even on an overrun.
class StateMutex {
 public:
  void lock() {
    std::lock_guard<std::mutex> turn(entry_);
    state_.lock();
  }

  void unlock() { state_.unlock(); }

 private:
  std::mutex entry_;
  std::mutex state_;
};

class ArmDriver : public rclcpp::Node {
 public:
  ArmDriver() : Node("r1_arm_driver") {
    const auto steady = Clock::now().time_since_epoch();
    clock_offset_ns_ = system_clock_.now().nanoseconds() -
        std::chrono::duration_cast<std::chrono::nanoseconds>(steady).count();
    sim_ = declare_parameter("sim", true);
    port_ = declare_parameter("port", std::string{});
    baud_ = declare_parameter("baud", 6000000);
    const auto share = ament_index_cpp::get_package_share_directory("r1_arm_driver");
    calib_path_ = declare_parameter("calib_path", share + "/config/joint_calib_right.txt");
    rate_hz_ = declare_parameter("rate_hz", 500);
    command_timeout_ = std::chrono::milliseconds(declare_parameter("command_timeout_ms", 100));
    feedback_timeout_ = std::chrono::milliseconds(declare_parameter("feedback_timeout_ms", 40));
    if (rate_hz_ < 1 || rate_hz_ > 500 || command_timeout_ <= 0ms ||
        feedback_timeout_ <= 0ms || (!sim_ && port_.empty()) || baud_ <= 0) {
      throw std::invalid_argument("invalid port, baud, rate or timeout parameter");
    }
    period_ = std::chrono::nanoseconds(1s) / rate_hz_;

    const auto qos = rclcpp::QoS(8).reliable().durability_volatile();
    feedback_pub_ = create_publisher<JointFeedback>("/r1_arm/feedback", qos);
    applied_pub_ = create_publisher<JointCommand>("/r1_arm/applied_command", qos);
    command_sub_ = create_subscription<JointCommand>(
        "/r1_arm/command", qos, [this](const JointCommand& message, const rclcpp::MessageInfo& info) {
          accept(message, info.get_rmw_message_info().publisher_gid);
        });
    transition_ = create_service<Transition>(
        "/r1_arm/transition",
        [this](const Transition::Request::SharedPtr request, Transition::Response::SharedPtr reply) {
          std::unique_lock<StateMutex> lock(state_mutex_);
          try {
            if (request->action == "fault_reset") {
              reply->success = resetFaults(lock, reply->message);
            } else {
              reply->success = transition(request->action, reply->message);
            }
          } catch (const std::exception& error) {
            reply->success = false;
            reply->message = error.what();
          }
        });

    worker_ = std::thread([this] { run(); });
    try {
      publisher_ = std::thread([this] { publish(); });
    } catch (...) {
      stopThreads();
      throw;
    }
  }

  ~ArmDriver() override {
    stopThreads();
    if (backend_) {
      try {
        backend_->disable();
      } catch (const std::exception& error) {
        RCLCPP_ERROR(get_logger(), "Disable on shutdown failed: %s", error.what());
      }
    }
  }

 private:
  bool fresh(const Feedback& sample, Clock::time_point now) const {
    return sample.received_at != Clock::time_point{} &&
           now - sample.received_at <= feedback_timeout_ && finiteFeedback(sample);
  }

  bool healthy(const Feedback& sample, Clock::time_point now) const {
    return fresh(sample, now) && sample.mode == 1 && !sample.timeout && sample.error_code == 0;
  }

  void sampleFeedback() {
    feedback_ = backend_->feedback();
  }

  bool allHealthy(Clock::time_point now) const {
    return std::all_of(feedback_.begin(), feedback_.end(),
                       [&](const Feedback& sample) { return healthy(sample, now); });
  }

  void lockPose(Clock::time_point now) {
    // Only enable seeds a hold from scratch. On every other transition keep
    // the reference prepared at the last successful CONTROL dispatch.
    if (state_ == State::Disabled) {
      for (std::size_t i = 0; i < kJointCount; ++i) {
        position_cmd_[i] = feedback_[i].q;
      }
      hold_commands_ = holdAt(position_cmd_);
    }
    for (std::size_t i = 0; i < kJointCount; ++i) {
      position_cmd_[i] = hold_commands_[i].q;
    }
    latest_.reset();
    command_received_ = now;
  }

  void prepareHold(const Commands& sent) {
    auto next = holdAt(position_cmd_);
    for (std::size_t i = 0; i < kJointCount; ++i) {
      next[i] = staticHold(i, feedback_[i].q, sent[i], next[i], kMinQ[i], kMaxQ[i], gravity_source_.has_value());
    }
    hold_commands_ = next;
  }

  bool enable(std::string& detail) {
    if (state_ != State::Disabled) {
      detail = "already enabled";
      return true;
    }
    backend_ = sim_ ? makeSimBackend() : makeHardwareBackend(port_, baud_, calib_path_);
    feedback_ = {};
    try {
      const auto deadline = Clock::now() + 1500ms;
      Commands probe{};
      for (auto& command : probe) {
        command.mode = 0;
        command.timed_out = false;
      }
      while (Clock::now() < deadline && rclcpp::ok()) {
        backend_->step(probe);
        sampleFeedback();
        const auto now = Clock::now();
        if (std::all_of(feedback_.begin(), feedback_.end(), [&](const Feedback& sample) {
              return fresh(sample, now) && sample.error_code == 0;
            })) {
          lockPose(now);
          const auto enabled_at = Clock::now();
          const auto enable_deadline = enabled_at + 500ms;
          while (Clock::now() < enable_deadline && rclcpp::ok()) {
            backend_->step(hold_commands_);
            sampleFeedback();
            const auto checked_at = Clock::now();
            if (allHealthy(checked_at) &&
                std::all_of(feedback_.begin(), feedback_.end(), [&](const Feedback& sample) {
                  return sample.received_at >= enabled_at;
                })) {
              state_ = State::Hold;
              fault_reason_.clear();
              motion_started_ns_ = 0;
              detail = "HOLD";
              return true;
            }
            std::this_thread::sleep_until(checked_at + period_);
          }
          break;
        }
        std::this_thread::sleep_until(now + period_);
      }
      backend_->disable();
      backend_.reset();
      detail = "enable failed: no healthy response from all eight motors";
      return false;
    } catch (...) {
      backend_.reset();
      throw;
    }
  }

  bool disable(std::string& detail) {
    state_ = State::Disabled;
    motion_active_ = false;
    latest_.reset();
    fault_reason_.clear();
    if (backend_) {
      const auto started_at = Clock::now();
      const auto deadline = started_at + 500ms;
      while (Clock::now() < deadline && rclcpp::ok()) {
        try {
          backend_->disable();
        } catch (const std::exception& error) {
          RCLCPP_WARN_THROTTLE(get_logger(), system_clock_, 2000,
                               "Disable write failed: %s", error.what());
        }
        sampleFeedback();
        const auto now = Clock::now();
        if (std::all_of(feedback_.begin(), feedback_.end(), [&](const Feedback& sample) {
              return fresh(sample, now) && sample.received_at >= started_at && sample.mode == 0;
            })) {
          backend_.reset();
          detail = "DISABLED";
          return true;
        }
        std::this_thread::sleep_until(now + period_);
      }
      fault_reason_ = "disable_unconfirmed";
      detail = "mode 0 unconfirmed on one or more motors; check the arm and retry stop";
      return false;
    }
    detail = "DISABLED";
    return true;
  }

  bool resetFaults(std::unique_lock<StateMutex>& lock, std::string& detail) {
    // The daemon can still be up after an enable failed due to a motor fault.
    // In that case, reopen the configured bus and query it in mode 0 only.
    const bool temporary_bus = !backend_;
    if (temporary_bus) {
      backend_ = sim_ ? makeSimBackend() : makeHardwareBackend(port_, baud_, calib_path_);
      feedback_ = {};
    }
    sampleFeedback();
    const auto now = Clock::now();
    if (motion_active_) {
      enterFault("fault_reset", now);
    }
    fault_reset_.emplace();
    fault_reset_->next_round = now;
    const bool completed = fault_reset_cv_.wait_for(lock, 3s, [this] {
      return fault_reset_->done;
    });
    const bool success = completed && fault_reset_->success;
    detail = completed ? fault_reset_->detail : "Fault reset did not complete";
    fault_reset_.reset();
    if (temporary_bus) {
      backend_.reset();
    }
    return success;
  }

  void runFaultReset(Clock::time_point now) {
    auto& reset = *fault_reset_;
    if (reset.rounds < kFaultClearRounds) {
      if (now < reset.next_round) {
        return;
      }
      try {
        backend_->clearFaults();
      } catch (const std::exception& error) {
        ++write_errors_;
        if (reset.write_error.empty()) {
          reset.write_error = error.what();
        }
      }
      ++reset.rounds;
      reset.next_round = now + kFaultClearInterval;
      reset.last_round_finished = Clock::now();
      return;
    }

    sampleFeedback();
    const auto checked_at = Clock::now();
    const std::uint8_t expected_mode = state_ == State::Disabled ? 0 : 1;
    const bool verified = std::all_of(
        feedback_.begin(), feedback_.end(), [&](const Feedback& sample) {
          return sample.received_at > reset.last_round_finished &&
                 fresh(sample, checked_at) && sample.mode == expected_mode &&
                 !sample.timeout && sample.error_code == 0;
        });
    if (!verified && checked_at < reset.last_round_finished + 700ms) {
      return;
    }
    if (!reset.write_error.empty()) {
      reset.detail = "Fault reset had a serial write error: " + reset.write_error;
    } else if (!verified) {
      reset.detail = "Fault reset unconfirmed: one or more motors lack fresh, healthy feedback";
    } else {
      reset.success = true;
      reset.detail = "Fault reset verified on 8 motors (5 rounds, 20 ms interval), state=" +
                     std::string(name(state_));
    }
    reset.done = true;
    fault_reset_cv_.notify_one();
  }

  bool transition(const std::string& action, std::string& detail) {
    if (action.compare(0, kTeleopHold.size(), kTeleopHold) == 0) {
      const auto id = parseGravitySource(std::string_view(action).substr(kTeleopHold.size()));
      if (!teleop_ || !id || id != gravity_source_ ||
          (state_ != State::Control && state_ != State::FeedbackHold)) {
        detail = "no matching live teleop session";
        return false;
      }
      // Capture support in the bus thread, never from the controller's
      // delayed view of the encoder. Repeated requests do not extend the window.
      hold_requested_ = state_ == State::Control;
      detail = "teleop hold requested";
      return true;
    }
    if (action.compare(0, kTeleopResume.size(), kTeleopResume) == 0) {
      // A zero-speed command alone cannot authorize resumption. Require a
      // sample from this specific recovery window before accepting a seed.
      const auto payload = std::string_view(action).substr(kTeleopResume.size());
      const auto split = payload.find(':');
      const auto id = parseGravitySource(payload.substr(0, split));
      if (!teleop_ || !id || id != gravity_source_ || split == std::string_view::npos ||
          state_ != State::FeedbackHold || !resume_after_ns_) {
        detail = "teleop feedback hold not ready";
        return false;
      }
      std::int64_t sample_ns{};
      const auto end = payload.data() + payload.size();
      const auto parsed = std::from_chars(payload.data() + split + 1, end, sample_ns);
      const auto now_ns = system_clock_.now().nanoseconds();
      if (parsed.ec != std::errc{} || parsed.ptr != end || sample_ns < resume_after_ns_ ||
          sample_ns > now_ns || std::chrono::nanoseconds(now_ns - sample_ns) > feedback_timeout_) {
        detail = "waiting for fresh post-settle feedback";
        return false;
      }
      if (!resume_armed_ns_) resume_armed_ns_ = now_ns;
      detail = "waiting for stationary teleop seed";
      return true;
    }
    const bool teleop = action.compare(0, kTeleopSource.size(), kTeleopSource) == 0;
    if (teleop || action.compare(0, kGravitySource.size(), kGravitySource) == 0) {
      const auto prefix = teleop ? kTeleopSource : kGravitySource;
      const auto id = parseGravitySource(std::string_view(action).substr(prefix.size()));
      if (!id || state_ != State::WaitingCommand || latest_ || (gravity_source_ && gravity_source_ != id)) {
        detail = "gravity publisher requires an idle motion session";
        return false;
      }
      gravity_source_ = id;
      teleop_ = teleop;
      detail = "GRAVITY_SOURCE_READY";
      return true;
    }
    if (action == "status") {
      detail = status();
      return true;
    }
    if (action == "enable") {
      if (state_ == State::Disabled && backend_) {
        detail = "previous disable has not been confirmed; retry stop first";
        return false;
      }
      return enable(detail);
    }
    if (action == "disable") {
      return disable(detail);
    }
    constexpr std::string_view motor_fault_prefix = "sim_motor_fault_";
    if (action.size() == motor_fault_prefix.size() + 1 &&
        action.compare(0, motor_fault_prefix.size(), motor_fault_prefix) == 0 &&
        action.back() >= '0' && action.back() <= '7') {
      const bool accepted = backend_ && backend_->setMotorFault(action.back() - '0');
      detail = accepted ? "simulation motor fault injected" : "simulation backend required";
      return accepted;
    }
    if (action == "sim_restore_feedback" ||
        (action.size() == 19 && action.compare(0, 18, "sim_drop_feedback_") == 0 &&
         action.back() >= '0' && action.back() <= '7')) {
      const int joint = action == "sim_restore_feedback" ? -1 : action.back() - '0';
      const bool accepted = backend_ && backend_->setFeedbackFault(joint);
      detail = accepted ? "simulation feedback setting updated" : "simulation backend required";
      return accepted;
    }
    if (action == "begin_j6_return" || action == "keep_j6_return") {
      const auto now = Clock::now();
      if (action == "keep_j6_return") {
        if (state_ == State::WaitingCommand && j6_returned_) {
          detail = "J6_READY";
          return true;
        }
        if (state_ != State::ReturningJ6 || now - command_received_ > j6Watchdog()) {
          detail = "J6 return not active: " + fault_reason_;
          return false;
        }
      } else {
        if (state_ != State::WaitingCommand || latest_ || j6_returned_ ||
            rate_hz_ != 500 || !allHealthy(now) || !startupPoseValid() ||
            !j6_startup_.begin(kMinQ[5], hold_commands_[5].q, feedback_[5], now)) {
          detail = "J6 return requires an idle, healthy 500 Hz session at the lower rest pose";
          return false;
        }
        state_ = State::ReturningJ6;
      }
      command_received_ = now;
      detail = name(state_);
      return true;
    }
    if (action == "start") {
      if (motion_active_) {
        detail = "motion already active; stop it before restarting";
        return false;
      }
      if (state_ == State::Disabled || !backend_) {
        detail = "enable motors first";
        return false;
      }
      sampleFeedback();
      const auto now = Clock::now();
      if (!allHealthy(now)) {
        enterFault("feedback_unhealthy", now);
        detail = "feedback unhealthy; holding";
        return false;
      }
      lockPose(now);
      motion_started_ns_ = system_clock_.now().nanoseconds();
      latest_source_ns_ = 0;
      j6_returned_ = false;
      gravity_source_.reset();
      teleop_ = false;
      hold_requested_ = false;
      last_cycle_ = {};
      max_cycle_gap_ms_ = max_write_ms_ = max_feedback_age_ms_ = 0.;
      feedback_holds_ = feedback_resumes_ = 0;
      motion_active_ = true;
      state_ = State::WaitingCommand;
      fault_reason_.clear();
      detail = "WAITING_COMMAND";
      return true;
    }
    if (action == "stop") {
      if (motion_active_) {
        sampleFeedback();
        const auto now = Clock::now();
        motion_active_ = false;
        if (allHealthy(now)) {
          lockPose(now);
          state_ = State::Hold;
          fault_reason_.clear();
        } else {
          enterFault("feedback_unhealthy", now);
        }
      }
      detail = name(state_);
      return true;
    }
    detail = "unknown action";
    return false;
  }

  void accept(const JointCommand& message, const rmw_gid_t& sender) {
    if (message.stamp.sec < 0 || message.stamp.nanosec >= 1000000000u) {
      return;
    }
    const auto stamp = rclcpp::Time(message.stamp, RCL_SYSTEM_TIME).nanoseconds();
    const auto rx = Clock::now();
    const auto age = std::chrono::nanoseconds(system_clock_.now().nanoseconds() - stamp);
    if (age < -50ms || age > command_timeout_) {
      return;
    }
    std::lock_guard<StateMutex> lock(state_mutex_);
    if (!motion_active_ || (state_ != State::WaitingCommand && state_ != State::Control &&
                            state_ != State::FeedbackHold) ||
        stamp < motion_started_ns_ || stamp <= latest_source_ns_) {
      return;
    }
    if (gravity_source_ && !std::equal(gravity_source_->begin(), gravity_source_->end(), sender.data)) return;
    if (!validCommand(message, gravity_source_.has_value())) return;
    if (state_ == State::FeedbackHold) {
      // Never replay a queued trajectory or a gripper effort after a pause.
      if (!resume_armed_ns_ || stamp <= resume_armed_ns_ || message.tau[kGripperJointIndex] != 0. ||
          message.kp[kGripperJointIndex] <= 0. ||
          std::any_of(message.dq.begin(), message.dq.end(), [](double dq) { return dq != 0.; })) return;
    }
    latest_source_ns_ = stamp;
    command_received_ = rx;
    latest_ = message;
  }

  void enterFault(const char* reason, Clock::time_point now) {
    if (state_ == State::FaultHold) {
      return;
    }
    lockPose(now);
    state_ = State::FaultHold;
    fault_reason_ = reason;
    RCLCPP_WARN(get_logger(), "FAULT_HOLD: %s", reason);
  }

  Commands motionCommand() {
    const auto& target = *latest_;
    auto result = holdAt(position_cmd_);
    const auto seconds = std::chrono::duration<double>(period_).count();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const double step = seconds * kMaxDq[i];
      position_cmd_[i] += std::clamp(target.q[i] - position_cmd_[i], -step, step);
      // Arm references advance from the last dispatch, independent of tracking error.
      // The gripper uses linear stroke rather than joint radians.
      if (i == kGripperJointIndex) {
        const double q = feedback_[i].q;
        position_cmd_[i] = std::clamp(position_cmd_[i], q - 0.002, q + 0.002);
      }
      result[i].q = static_cast<float>(position_cmd_[i]);
      result[i].dq = static_cast<float>(target.dq[i]);
      result[i].tau = static_cast<float>(target.tau[i]);
      result[i].kp = static_cast<float>(target.kp[i]);
      result[i].kd = static_cast<float>(target.kd[i]);
    }
    return result;
  }

  std::string status() const {
    const auto now = Clock::now();
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::boolalpha << std::setprecision(8)
         << "{\"state\":\"" << name(state_) << "\",\"fault_reason\":\"" << fault_reason_
         << "\",\"motion_active\":" << motion_active_ << ",\"target_rate_hz\":" << rate_hz_
         << ",\"cycles\":" << cycles_ << ",\"missed_periods\":" << missed_periods_
         << ",\"write_errors\":" << write_errors_
         << ",\"max_cycle_gap_ms\":" << max_cycle_gap_ms_ << ",\"max_write_ms\":" << max_write_ms_
         << ",\"max_feedback_age_ms\":" << max_feedback_age_ms_
         << ",\"feedback_holds\":" << feedback_holds_ << ",\"feedback_resumes\":" << feedback_resumes_
         << ",\"feedback\":[";
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto& sample = feedback_[i];
      const bool valid = sample.received_at != Clock::time_point{} && finiteFeedback(sample);
      if (i != 0) {
        json << ',';
      }
      json << "{\"joint\":" << i << ",\"q\":";
      if (valid) {
        json << sample.q << ",\"dq\":" << sample.dq << ",\"tau_est\":" << sample.tau_est
             << ",\"age_ms\":"
             << std::chrono::duration<double, std::milli>(now - sample.received_at).count();
      } else {
        json << "null,\"dq\":null,\"tau_est\":null,\"age_ms\":null";
      }
      json << ",\"mode\":" << static_cast<int>(sample.mode)
           << ",\"timeout\":" << (sample.timeout != 0)
           << ",\"error_code\":" << sample.error_code
           << ",\"healthy\":" << healthy(sample, now)
           << ",\"fresh\":" << fresh(sample, now) << '}';
    }
    json << "]}";
    return json.str();
  }

  std::chrono::milliseconds j6Watchdog() const {
    return std::min(command_timeout_, 100ms);
  }

  bool startupPoseValid() const {
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const double lo = i == 1 ? -0.01055 : i == 5 ? J6Startup::rest_min : kMinQ[i];
      const double hi = i == 3 ? 0.02136 : kMaxQ[i];
      if (feedback_[i].q < lo - 1e-6 || feedback_[i].q > hi + 1e-6) return false;
    }
    return true;
  }

  void enqueuePublication(std::optional<JointCommand> applied) {
    Publication publication;
    publication.applied = std::move(applied);
    auto& message = publication.feedback;
    message.state = name(state_);
    message.fault_reason = fault_reason_;
    const auto now = Clock::now();
    for (std::size_t i = 0; i < kJointCount; ++i) {
      const auto& sample = feedback_[i];
      if (sample.received_at != Clock::time_point{}) {
        const auto ticks = std::chrono::duration_cast<std::chrono::nanoseconds>(
            sample.received_at.time_since_epoch()).count();
        message.received_at[i] = rclcpp::Time(clock_offset_ns_ + ticks, RCL_SYSTEM_TIME);
      }
      message.q[i] = sample.q;
      message.dq[i] = sample.dq;
      message.tau_est[i] = sample.tau_est;
      message.mode[i] = sample.mode;
      message.timeout[i] = sample.timeout != 0;
      message.error_code[i] = sample.error_code;
      message.fresh[i] = fresh(sample, now);
    }
    {
      std::lock_guard<std::mutex> lock(publish_mutex_);
      publication_ = std::move(publication);
    }
    publish_ready_.notify_one();
  }

  static double milliseconds(Clock::duration duration) {
    return std::chrono::duration<double, std::milli>(duration).count();
  }

  void checkFeedback(Clock::time_point now) {
    const auto gap = last_cycle_ == Clock::time_point{} ? Clock::duration::zero() : now - last_cycle_;
    last_cycle_ = now;
    max_cycle_gap_ms_ = std::max(max_cycle_gap_ms_, milliseconds(gap));
    const auto oldest = std::min_element(feedback_.begin(), feedback_.end(),
        [](const auto& a, const auto& b) { return a.received_at < b.received_at; });
    const auto age = now - oldest->received_at;
    if (oldest->received_at != Clock::time_point{})
      max_feedback_age_ms_ = std::max(max_feedback_age_ms_, milliseconds(age));
    const bool stale = !allHealthy(now);
    const bool late = gap > feedback_timeout_;
    if (teleop_ && (state_ == State::Control || state_ == State::FeedbackHold) &&
        (stale || late || hold_requested_ || state_ == State::FeedbackHold)) {
      // Only an age/dispatch gap qualifies. Never clear motor or transport faults.
      if (std::any_of(feedback_.begin(), feedback_.end(), [](const auto& f) {
            return f.mode != 1 || f.timeout || f.error_code != 0 || !finiteFeedback(f) ||
                   f.received_at == Clock::time_point{};
          })) {
        enterFault("feedback_unhealthy", now);
        return;
      }
      if (age >= kFeedbackRecoveryWindow || gap >= kFeedbackRecoveryWindow ||
          (state_ == State::FeedbackHold && now - paused_at_ >= kFeedbackRecoveryWindow)) {
        enterFault("feedback_recovery_timeout", now);
        return;
      }
      if (state_ == State::Control) {
        if (now - command_received_ > command_timeout_) {
          enterFault("command_timeout", now);
          return;
        }
        lockPose(now);
        state_ = State::FeedbackHold;
        fault_reason_ = late ? "cycle_gap" : stale ? "feedback_stale" : "controller_timing";
        hold_requested_ = false;
        paused_at_ = now;
        ++feedback_holds_;
        RCLCPP_WARN(get_logger(), "FEEDBACK_HOLD %s: cycle %.2f ms, previous write %.2f ms, oldest J%zu %.2f ms",
                    fault_reason_.c_str(), milliseconds(gap), last_write_ms_,
                    static_cast<std::size_t>(oldest - feedback_.begin()) + 1, milliseconds(age));
      }
      if (stale || late || oldest->received_at <= paused_at_) {
        healthy_since_ = {};
        resume_after_ns_ = resume_armed_ns_ = 0;
        latest_.reset();
      } else if (healthy_since_ == Clock::time_point{}) {
        healthy_since_ = oldest->received_at;
      } else if (!resume_after_ns_ && oldest->received_at - healthy_since_ >= kFeedbackSettle) {
        resume_after_ns_ = system_clock_.now().nanoseconds();
      } else if (resume_armed_ns_ && latest_ && now - command_received_ <= feedback_timeout_) {
        // A new zero-speed anchor from the registered controller completed the handshake.
        state_ = State::Control;
        fault_reason_.clear();
        ++feedback_resumes_;
        RCLCPP_INFO(get_logger(), "CONTROL after %.2f ms of FEEDBACK_HOLD", milliseconds(now - paused_at_));
      }
    } else if (stale) {
      enterFault("feedback_unhealthy", now);
    } else if (state_ == State::Control && now - command_received_ > command_timeout_) {
      enterFault("command_timeout", now);
    } else if (state_ == State::WaitingCommand && latest_ &&
               now - command_received_ <= command_timeout_) {
      state_ = State::Control;
    }
  }

  void cycle() {
    sampleFeedback();
    const auto now = Clock::now();
    checkFeedback(now);

    auto commands = state_ == State::Control ? motionCommand() : hold_commands_;
    bool returned = false;
    if (state_ == State::ReturningJ6) {
      const char* issue = nullptr;
      if (now - command_received_ > j6Watchdog()) issue = "j6_return_watchdog";
      else if (!startupPoseValid()) issue = "j6_return_range";
      else issue = j6_startup_.advance(kMinQ[5], feedback_[5], now,
          std::chrono::duration<double>(period_).count(), commands[5].q, returned);
      if (issue) {
        enterFault(issue, now);
        commands = hold_commands_;
      }
    }
    const auto dispatched_at = system_clock_.now();
    std::optional<JointCommand> applied;
    try {
      const auto write_start = Clock::now();
      backend_->step(commands);
      last_write_ms_ = milliseconds(Clock::now() - write_start);
      max_write_ms_ = std::max(max_write_ms_, last_write_ms_);
      // feedback_ is still the healthy pre-write snapshot. A thrown write,
      // pending target or subsequent bad feedback must never change the latch.
      if (state_ == State::ReturningJ6) {
        // Keep the other seven mode-1 holds byte-for-byte unchanged.
        hold_commands_[5] = commands[5];
        if (returned) {
          lockPose(now);
          j6_returned_ = true;
          motion_started_ns_ = system_clock_.now().nanoseconds();
          state_ = State::WaitingCommand;
        }
      }
      if (state_ == State::Control) prepareHold(commands);
      ++cycles_;
      if (motion_active_) {
        applied = asMessage(commands, dispatched_at);
      }
    } catch (const std::exception& error) {
      ++write_errors_;
      if (state_ != State::FaultHold) {
        RCLCPP_ERROR(get_logger(), "Serial write failed: %s", error.what());
      }
      enterFault("write_failed", Clock::now());
    }

    if (motion_active_) {
      sampleFeedback();
      enqueuePublication(std::move(applied));
    }
  }

  void run() {
    auto next = Clock::now();
    while (!stopping_) {
      {
        std::lock_guard<StateMutex> lock(state_mutex_);
        const auto now = Clock::now();
        const auto skipped = (now - next) / period_;
        if (skipped > 0) {
          if (backend_) {
            missed_periods_ += static_cast<std::uint64_t>(skipped);
          }
          next += period_ * skipped;
        }
        const bool clearing = fault_reset_ && !fault_reset_->done;
        if (clearing) {
          runFaultReset(now);
        }
        if (backend_) {
          if (state_ != State::Disabled) {
            cycle();
          } else if (clearing && !fault_reset_->done) {
            try {
              backend_->disable();
            } catch (const std::exception& error) {
              ++write_errors_;
              if (fault_reset_->write_error.empty()) {
                fault_reset_->write_error = error.what();
              }
            }
          }
        }
      }
      next += period_;
      std::this_thread::sleep_until(next);
    }
  }

  void publish() {
    std::unique_lock<std::mutex> lock(publish_mutex_);
    while (!stopping_) {
      publish_ready_.wait(lock, [this] { return stopping_ || publication_.has_value(); });
      if (stopping_) {
        break;
      }
      auto publication = std::move(*publication_);
      publication_.reset();
      lock.unlock();
      if (rclcpp::ok()) {
        try {
          publication.feedback.stamp = system_clock_.now();
          if (publication.applied) {
            applied_pub_->publish(*publication.applied);
          }
          feedback_pub_->publish(publication.feedback);
        } catch (const std::exception& error) {
          if (rclcpp::ok()) {
            RCLCPP_WARN_THROTTLE(get_logger(), system_clock_, 2000,
                                 "ROS publication failed: %s", error.what());
          }
        }
      }
      lock.lock();
    }
  }

  void stopThreads() {
    {
      std::lock_guard<std::mutex> lock(publish_mutex_);
      stopping_ = true;
    }
    publish_ready_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
    if (publisher_.joinable()) {
      publisher_.join();
    }
  }

  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
  std::int64_t clock_offset_ns_{};
  bool sim_{true};
  std::string port_;
  std::string calib_path_;
  int baud_{};
  int rate_hz_{};
  std::chrono::nanoseconds period_{};
  std::chrono::milliseconds command_timeout_{};
  std::chrono::milliseconds feedback_timeout_{};

  StateMutex state_mutex_;
  std::condition_variable_any fault_reset_cv_;
  std::optional<FaultReset> fault_reset_;
  std::unique_ptr<Backend> backend_;
  FeedbackArray feedback_{};
  J6Startup j6_startup_{};
  bool j6_returned_{false};
  State state_{State::Disabled};
  bool motion_active_{false};
  std::optional<GravitySourceId> gravity_source_;
  bool teleop_{false};
  bool hold_requested_{false};
  Clock::time_point last_cycle_{}, paused_at_{}, healthy_since_{};
  std::int64_t resume_after_ns_{}, resume_armed_ns_{};
  double max_cycle_gap_ms_{}, max_feedback_age_ms_{}, last_write_ms_{}, max_write_ms_{};
  std::uint64_t feedback_holds_{}, feedback_resumes_{};
  std::string fault_reason_;
  Commands hold_commands_{};
  JointValues position_cmd_{};
  std::optional<JointCommand> latest_;
  Clock::time_point command_received_{};
  std::int64_t motion_started_ns_{};
  std::int64_t latest_source_ns_{};
  std::uint64_t cycles_{};
  std::uint64_t missed_periods_{};
  std::uint64_t write_errors_{};

  std::atomic<bool> stopping_{false};
  std::mutex publish_mutex_;
  std::condition_variable publish_ready_;
  std::optional<Publication> publication_;
  std::thread worker_;
  std::thread publisher_;

  rclcpp::Publisher<JointFeedback>::SharedPtr feedback_pub_;
  rclcpp::Publisher<JointCommand>::SharedPtr applied_pub_;
  rclcpp::Subscription<JointCommand>::SharedPtr command_sub_;
  rclcpp::Service<Transition>::SharedPtr transition_;
};

}  // namespace
}  // namespace r1_arm_driver

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    const auto driver = std::make_shared<r1_arm_driver::ArmDriver>();
    rclcpp::spin(driver);
  } catch (const std::exception& error) {
    RCLCPP_ERROR(rclcpp::get_logger("r1_arm_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

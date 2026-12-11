#include "r1_arm_driver/backend.hpp"

#include "r1_arm_driver/gripper_force.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <stdexcept>

namespace r1_arm_driver {
namespace {

Commands stopCommands() {
    ArmJointCmd stop;
    stop.mode = 0;
    stop.timed_out = false;
    Commands commands;
    commands.fill(stop);
    return commands;
}

class HardwareBackend final : public Backend {
public:
    HardwareBackend(const std::string& port, int baud, const std::string& calib) {
        if (!bus_.open(port, baud, calib)) {
            throw std::runtime_error("could not start motor bus on " + port +
                                     " with calibration " + calib);
        }
    }

    void step(const Commands& commands) override {
        bus_.step(commands);
    }

    void disable() override {
        step(stopCommands());
    }

    void clearFaults() override {
        bus_.clearFaults();
    }

    FeedbackArray feedback() const override {
        const auto states = bus_.states();
        FeedbackArray result{};
        for (std::size_t i = 0; i < kJointCount; ++i) {
            const auto& state = states[i];
            result[i] = {
                state.q, state.dq, state.tau_est, state.mode, state.timeout,
                state.error_code, state.received_at,
            };
        }
        return result;
    }

    bool setFeedbackFault(int) override {
        return false;
    }

    bool setMotorFault(int) override {
        return false;
    }

private:
    ArmMotorBus bus_;
};

// Bounded position/velocity response for testing the driver lifecycle.
class SimBackend final : public Backend {
public:
    SimBackend() {
        motor_[kGripperJointIndex].q = 0.02f;
    }

    void step(const Commands& commands) override {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto now = Clock::now();
        const float dt = std::min(0.010f, std::chrono::duration<float>(now - last_step_).count());
        last_step_ = now;
        for (std::size_t i = 0; i < kJointCount; ++i) {
            const auto& command = commands[i];
            auto& state = motor_[i];
            const bool active = command.mode != 0 && !command.timed_out && state.error_code == 0;
            state.mode = active ? 1 : 0;
            state.timeout = command.timed_out;
            if (active && i == kGripperJointIndex && command.kp == 0 && command.kd == 0) {
                const double force = gripper::simulatedOpeningForce(command.tau);
                state.dq += static_cast<float>((force - 30. * state.dq) * dt / .5);
                const float next = state.q + state.dq * dt;
                state.q = std::clamp(next, 0.f, static_cast<float>(gripper::kStroke));
                if (next != state.q) state.dq = 0.f;
                state.tau_est = static_cast<float>(force * gripper::kSdkPerNewton);
            } else if (active) {
                const float error = command.q - state.q;
                const float speed_cap = (i == kGripperJointIndex) ? 0.04f : 0.8f;
                const float position_speed = std::min(command.kp, 25.0f) * error;
                state.dq = std::clamp(position_speed + command.dq, -speed_cap, speed_cap);
                state.tau_est =
                    command.kp * error + command.kd * (command.dq - state.dq) + command.tau;
                state.q += state.dq * dt;
            } else {
                state.dq = 0.f;
                state.tau_est = 0.f;
            }
            updateReply(i, now);
        }
    }

    void disable() override {
        step(stopCommands());
    }

    void clearFaults() override {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto& state : motor_) {
            state.error_code = 0;
        }
    }

    FeedbackArray feedback() const override {
        std::lock_guard<std::mutex> lock(mutex_);
        return replies_;
    }

    bool setFeedbackFault(int joint) override {
        if (joint < -1 || joint >= static_cast<int>(kJointCount)) {
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        missing_joint_ = joint;
        return true;
    }

    bool setMotorFault(int joint) override {
        if (joint < 0 || joint >= static_cast<int>(kJointCount)) {
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        motor_[static_cast<std::size_t>(joint)].error_code = kSimulatedMotorFault;
        return true;
    }

private:
    static constexpr std::uint32_t kSimulatedMotorFault = 0x08;

    void updateReply(std::size_t joint, Clock::time_point now) {
        if (static_cast<int>(joint) != missing_joint_) {
            motor_[joint].received_at = now;
            replies_[joint] = motor_[joint];
        }
    }

    mutable std::mutex mutex_;
    FeedbackArray motor_{};
    FeedbackArray replies_{};
    Clock::time_point last_step_ = Clock::now();
    int missing_joint_ = -1;
};

}  // namespace

std::unique_ptr<Backend> makeHardwareBackend(
    const std::string& port, int baud, const std::string& calib) {
    return std::make_unique<HardwareBackend>(port, baud, calib);
}

std::unique_ptr<Backend> makeSimBackend() {
    return std::make_unique<SimBackend>();
}

}  // namespace r1_arm_driver

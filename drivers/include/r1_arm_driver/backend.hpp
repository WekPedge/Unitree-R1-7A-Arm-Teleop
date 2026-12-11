#pragma once

#include "arm_motor_bus.h"

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace r1_arm_driver {

inline constexpr std::size_t kJointCount = kArmJointCount;
using Clock = std::chrono::steady_clock;
using Commands = std::array<ArmJointCmd, kJointCount>;

struct Feedback {
    float q{};
    float dq{};
    float tau_est{};
    std::uint8_t mode{};
    std::uint8_t timeout{};
    std::uint32_t error_code{};
    Clock::time_point received_at{};
};

using FeedbackArray = std::array<Feedback, kJointCount>;

class Backend {
public:
    virtual ~Backend() = default;

    // Bus writes belong to the same serialized owner.
    // A hardware write failure is reported as an exception.
    virtual void step(const Commands& commands) = 0;
    virtual void disable() = 0;
    virtual void clearFaults() = 0;
    virtual FeedbackArray feedback() const = 0;

    // Simulation only. Set a joint index to stop its replies, or -1 to resume.
    virtual bool setFeedbackFault(int joint) = 0;
    // Simulation only. Set a motor fault on a joint until clearFaults().
    virtual bool setMotorFault(int joint) = 0;
};

std::unique_ptr<Backend> makeHardwareBackend(
    const std::string& port, int baud, const std::string& calib);
std::unique_ptr<Backend> makeSimBackend();

}  // namespace r1_arm_driver

#pragma once

#include <rmw/types.h>

#include <array>
#include <charconv>
#include <chrono>
#include <optional>
#include <string>
#include <string_view>

namespace r1_arm_driver {

// Joint-side Nm for calibrated gravity. J2 uses the existing empty-gripper
// model envelope: 6 + 3.5 + at most 1.508 Nm of calibrated residual.
inline constexpr std::array<double, 7> kGravityMax{6., 11.01, 6., 6., 6., 4., 4.};
inline constexpr std::string_view kGravitySource = "gravity_source:";
// Only a registered live leader controller can re-seed a paused motion.
inline constexpr std::string_view kTeleopSource = "teleop_source:";
inline constexpr std::string_view kTeleopHold = "teleop_hold:";
inline constexpr std::string_view kTeleopResume = "teleop_resume:";
inline constexpr std::chrono::milliseconds kFeedbackSettle{50};
inline constexpr std::chrono::milliseconds kFeedbackRecoveryWindow{200};
using GravitySourceId = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;

inline std::string gravitySourceAction(const rmw_gid_t& gid, std::string_view prefix = kGravitySource) {
  constexpr char hex[] = "0123456789abcdef";
  std::string action(prefix);
  for (auto byte : gid.data) {
    action += hex[byte >> 4];
    action += hex[byte & 15];
  }
  return action;
}

inline std::optional<GravitySourceId> parseGravitySource(std::string_view hex) {
  GravitySourceId result{};
  if (hex.size() != 2 * result.size()) return std::nullopt;
  for (auto& byte : result) {
    const auto part = std::from_chars(hex.data(), hex.data() + 2, byte, 16);
    if (part.ec != std::errc{} || part.ptr != hex.data() + 2) return std::nullopt;
    hex.remove_prefix(2);
  }
  return result;
}

}  // namespace r1_arm_driver

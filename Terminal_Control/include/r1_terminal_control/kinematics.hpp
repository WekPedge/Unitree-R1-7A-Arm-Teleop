#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <memory>
#include <string>

namespace r1_terminal_control {

constexpr std::size_t kArmJoints = 7;
using ArmPosition = Eigen::Matrix<double, kArmJoints, 1>;

struct IkResult {
  ArmPosition q;
  double position_error;
  double rotation_error;
  bool converged;
};

class Kinematics {
public:
  Kinematics(const std::string& urdf_path, const Eigen::Vector3d& tcp_xyz,
             const Eigen::Vector3d& tcp_rpy);
  ~Kinematics();

  Eigen::Isometry3d forward(const ArmPosition& q);
  double fingertipHeight(const ArmPosition& q);
  ArmPosition gravity(const ArmPosition& measured);
  ArmPosition calibratedGravity(const ArmPosition& measured);
  IkResult inverse(const Eigen::Isometry3d& target, const ArmPosition& seed);
  const ArmPosition& lower() const;
  const ArmPosition& upper() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace r1_terminal_control

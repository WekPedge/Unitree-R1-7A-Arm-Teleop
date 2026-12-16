#include "r1_terminal_control/kinematics.hpp"
#include "driver_position_limits.hpp"

#include <Eigen/Cholesky>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace r1_terminal_control {
namespace {

using Jacobian = Eigen::Matrix<double, 6, kArmJoints>;
using Error = Eigen::Matrix<double, 6, 1>;
using Normal = Eigen::Matrix<double, 6, 6>;

constexpr double kRotationWeight = 0.15;
constexpr double kPositionTolerance = 0.00005;  // 0.05 mm, below a 10 ms step on the slow circle.
constexpr double kRotationTolerance = 0.001;  // rad
constexpr double kDampingSquared = 0.005 * 0.005;
constexpr double kMaxIterationStep = 0.12;
const Eigen::Vector3d kFingertips(.000131643, -.195898435, 0.);

pinocchio::Model loadModel(const std::string& path) {
  pinocchio::Model model;
  pinocchio::urdf::buildModel(path, model);
  return model;
}

Error poseError(const Eigen::Isometry3d& target, const Eigen::Isometry3d& actual) {
  Error error;
  error.head<3>() = target.translation() - actual.translation();
  const Eigen::AngleAxisd relative(target.linear() * actual.linear().transpose());
  error.tail<3>() = kRotationWeight * relative.angle() * relative.axis();
  return error;
}

}  // namespace

struct Kinematics::Impl {
  Impl(const std::string& urdf_path, const Eigen::Vector3d& xyz, const Eigen::Vector3d& rpy)
      : model(loadModel(urdf_path)),
        data(model),
        configuration(pinocchio::neutral(model)),
        full_jacobian(6, model.nv) {
    for (std::size_t i = 0; i < kArmJoints; ++i) {
      const auto name = "J" + std::to_string(i + 1);
      const auto joint = model.getJointId(name);
      if (joint >= static_cast<pinocchio::JointIndex>(model.njoints) ||
          model.joints[joint].nq() != 1 || model.joints[joint].nv() != 1) {
        throw std::runtime_error("expected scalar arm joint " + name);
      }
      q_index[i] = model.joints[joint].idx_q();
      v_index[i] = model.joints[joint].idx_v();
      lower[i] = std::max(model.lowerPositionLimit[q_index[i]], kMinQ[i]);
      upper[i] = std::min(model.upperPositionLimit[q_index[i]], kMaxQ[i]);
      if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) || lower[i] >= upper[i]) {
        throw std::runtime_error("invalid position limits for " + name);
      }
    }

    base = model.getFrameId("base_link");
    flange = model.getFrameId("Link7");
    if (base >= static_cast<pinocchio::FrameIndex>(model.nframes) ||
        flange >= static_cast<pinocchio::FrameIndex>(model.nframes) ||
        model.frames[base].parentJoint != 0 ||
        model.frames[flange].parentJoint != model.getJointId("J7")) {
      throw std::runtime_error("expected fixed base_link and Link7 attached to J7");
    }
    flange_tcp.translation() = xyz;
    flange_tcp.rotation() =
        (Eigen::AngleAxisd(rpy.z(), Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(rpy.y(), Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(rpy.x(), Eigen::Vector3d::UnitX())).toRotationMatrix();
  }

  Eigen::Isometry3d evaluate(const ArmPosition& q, Jacobian* jacobian = nullptr,
                             const Eigen::Vector3d* lever_point = nullptr) {
    for (std::size_t i = 0; i < kArmJoints; ++i) {
      configuration[q_index[i]] = q[i];
    }

    if (jacobian) {
      pinocchio::computeJointJacobians(model, data, configuration);
      pinocchio::updateFramePlacements(model, data);
      full_jacobian.setZero();
      pinocchio::getFrameJacobian(
          model, data, flange, pinocchio::LOCAL_WORLD_ALIGNED, full_jacobian);
      const Eigen::Vector3d world_offset = data.oMf[flange].rotation() *
          (lever_point ? *lever_point : Eigen::Vector3d(flange_tcp.translation()));
      const Eigen::Matrix3d world_to_base = data.oMf[base].rotation().transpose();
      for (std::size_t i = 0; i < kArmJoints; ++i) {
        const auto evaluation = full_jacobian.col(v_index[i]);
        const Eigen::Vector3d angular = evaluation.tail<3>();
        jacobian->col(i).head<3>() =
            world_to_base * (evaluation.head<3>() + angular.cross(world_offset));
        jacobian->col(i).tail<3>() = kRotationWeight * world_to_base * angular;
      }
    } else {
      pinocchio::framesForwardKinematics(model, data, configuration);
    }

    const auto base_tcp = data.oMf[base].actInv(data.oMf[flange] * flange_tcp);
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.linear() = base_tcp.rotation();
    result.translation() = base_tcp.translation();
    return result;
  }

  ArmPosition clamp(const ArmPosition& q) const {
    return q.cwiseMax(lower).cwiseMin(upper);
  }

  ArmPosition boundedStep(const ArmPosition& q, const Error& error, Jacobian jacobian) const {
    ArmPosition step;
    // Exclude axes whose step would point out of an already active limit.
    for (std::size_t pass = 0; pass <= kArmJoints; ++pass) {
      Normal normal = jacobian * jacobian.transpose();
      normal.diagonal().array() += kDampingSquared;
      step = jacobian.transpose() * normal.ldlt().solve(error);
      bool limited = false;
      for (std::size_t i = 0; i < kArmJoints; ++i) {
        if ((q[i] <= lower[i] + 1e-8 && step[i] < 0.0) ||
            (q[i] >= upper[i] - 1e-8 && step[i] > 0.0)) {
          jacobian.col(i).setZero();
          limited = true;
        }
      }
      if (!limited) {
        break;
      }
    }
    const double largest_step = step.cwiseAbs().maxCoeff();
    if (largest_step > kMaxIterationStep) {
      step *= kMaxIterationStep / largest_step;
    }
    return step;
  }

  pinocchio::Model model;
  pinocchio::Data data;
  Eigen::VectorXd configuration;
  Eigen::Matrix<double, 6, Eigen::Dynamic> full_jacobian;
  std::array<int, kArmJoints> q_index{};
  std::array<int, kArmJoints> v_index{};
  ArmPosition lower;
  ArmPosition upper;
  pinocchio::FrameIndex base{};
  pinocchio::FrameIndex flange{};
  pinocchio::SE3 flange_tcp = pinocchio::SE3::Identity();
};

Kinematics::Kinematics(const std::string& urdf_path, const Eigen::Vector3d& tcp_xyz,
                       const Eigen::Vector3d& tcp_rpy)
    : impl_(std::make_unique<Impl>(urdf_path, tcp_xyz, tcp_rpy)) {}

Kinematics::~Kinematics() = default;

Eigen::Isometry3d Kinematics::forward(const ArmPosition& q) {
  return impl_->evaluate(q);
}

double Kinematics::fingertipHeight(const ArmPosition& q) {
  impl_->evaluate(q);
  const auto flange = impl_->data.oMf[impl_->base].actInv(impl_->data.oMf[impl_->flange]);
  return (flange.rotation() * kFingertips + flange.translation()).z();
}

ArmPosition Kinematics::gravity(const ArmPosition& measured) {
  // Same static RNEA as algo/src/gravity_compensation.cpp. Both symmetric
  // fingers remain at neutral, with their masses included in the model.
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    impl_->configuration[impl_->q_index[i]] = measured[i];
  }
  const auto& g = pinocchio::computeGeneralizedGravity(
      impl_->model, impl_->data, impl_->configuration);
  ArmPosition torque;
  for (std::size_t i = 0; i < kArmJoints; ++i) {
    torque[i] = g[impl_->v_index[i]];
  }
  return torque;
}

// Calibration with the stock empty gripper. The gravity lever is always at
// the physical fingertips, independent of the TCP chosen for the trajectory.
ArmPosition Kinematics::calibratedGravity(const ArmPosition& q) {
  const ArmPosition raw = gravity(q);
  Jacobian jac;
  impl_->evaluate(q, &jac, &kFingertips);
  const auto smooth = [](double x) {
    const double u = std::clamp(x, 0., 1.);
    return u * u * (3. - 2. * u);
  };
  ArmPosition target = raw;
  for (int i : {2, 3}) {
    const double load = std::abs(raw[i]);
    const double sign = raw[i] < 0. ? -1. : 1.;
    const double lever = std::clamp(sign * jac(2, i) * (i == 2 ? .981 : 1.2753),
                                    0., std::min(.35 * load, i == 2 ? .40 : .55));
    const double blend = i == 2 ? (load - 1.3) / 1.2 : (upper()[3] - q[3]) / .15;
    target[i] += sign * ((i == 2 ? .28 : .40) * smooth((load - 1.) / 2.5)
                         + lever * smooth(blend));
  }
  // Three static J2 residuals from the December 10 forward-reaching holds.
  const double angle = q[1];
  const double weight = smooth((angle - 1.058612) / .5) * smooth((.75 - std::abs(q[2])) / .5)
                        * smooth((-raw[1] - .5) / 1.5);
  const double branch = smooth((.80 - std::abs(angle + q[3])) / .55);
  const double local = -1.022855 + (.077564) * smooth((angle - 1.558612) / .929826)
                       - .562458 * smooth((angle - 2.488438) / .508964);
  const double projected = -1.507749 * std::clamp(jac(2, 1) / -.60562, 0., 1.);
  const double correction = weight * (branch * local + (1. - branch)
                               * smooth((-q[3] - 2.70) / .35) * projected);
  // Keep the calibrated hand-guidance envelope for the total gravity request.
  const double capacity = 6. + 3.5 + std::abs(correction);
  target[1] = std::clamp(raw[1] + correction, -capacity, capacity);
  return target;
}

IkResult Kinematics::inverse(const Eigen::Isometry3d& target, const ArmPosition& seed) {
  ArmPosition q = impl_->clamp(seed);
  for (int iteration = 0; iteration < 48; ++iteration) {
    Jacobian jacobian;
    const Eigen::Isometry3d actual = impl_->evaluate(q, &jacobian);
    const Error error = poseError(target, actual);
    const double pos = error.head<3>().norm();
    const double rot = error.tail<3>().norm() / kRotationWeight;
    if (pos <= kPositionTolerance && rot <= kRotationTolerance) {
      return {q, pos, rot, true};
    }

    const ArmPosition step = impl_->boundedStep(q, error, jacobian);
    if (!step.allFinite() || step.squaredNorm() < 1e-14) {
      break;
    }
    bool improved = false;
    for (double scale : {1.0, 0.5, 0.25, 0.125}) {
      const ArmPosition trial = impl_->clamp(q + scale * step);
      if (poseError(target, impl_->evaluate(trial)).squaredNorm() < error.squaredNorm()) {
        q = trial;
        improved = true;
        break;
      }
    }
    if (!improved) {
      break;
    }
  }

  const Error error = poseError(target, impl_->evaluate(q));
  const double pos = error.head<3>().norm();
  const double rot = error.tail<3>().norm() / kRotationWeight;
  return {q, pos, rot, pos <= kPositionTolerance && rot <= kRotationTolerance};
}

const ArmPosition& Kinematics::lower() const { return impl_->lower; }
const ArmPosition& Kinematics::upper() const { return impl_->upper; }

}  // namespace r1_terminal_control

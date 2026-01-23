#pragma once

#include <array>
#include <string>

#include "controller/robot_state.h"

namespace controller {

class RobotModelBase {
 public:
  virtual ~RobotModelBase() = default;

  // F1A
  virtual std::array<double, 7> gravity_7(RobotState& s,
                                          const std::array<double, 3>& gravity_earth = {
                                              {0., 0., -9.81}}) noexcept = 0;

  // F1B
  virtual std::array<double, 14> gravity_14(RobotState& s,
                                            const std::array<double, 3>& gravity_earth = {
                                                {0., 0., -9.81}}) noexcept = 0;

  // F2A
  virtual std::array<double, 7> coriolis(const RobotState& s, RobotArm arm = RobotArm::kLeftArm) noexcept = 0;

  // F3A
  virtual void zeroJacobian(const std::array<double, 7>& q,
                            std::array<double, 42>& output,
                            RobotArm arm = RobotArm::kLeftArm) = 0;

  // F4A
  virtual const std::array<double, 16> getOTEE_ColumnMajor(RobotArm arm = RobotArm::kLeftArm) = 0;

  // F5A
  virtual void updateEndEffectorPose(RobotState& state, RobotArm arm = RobotArm::kLeftArm) = 0;

  // F6A
  virtual void setEndEffector(const double& m_total,
                              const std::array<double, 9>& i_total,
                              const std::array<double, 3>& f_x_ctotal,
                              RobotArm arm = RobotArm::kLeftArm) = 0;

  // F7A
  virtual double getJointGravityTorque(int32_t joint_idx, RobotArm arm = RobotArm::kLeftArm) = 0;

  // F8A
  virtual void updateJoints(const std::array<double, 7>& q, RobotArm arm = RobotArm::kLeftArm) = 0;

  // F9A
  virtual void setModelParam(std::array<double, 7> m,
                             std::array<double, 7> rx,
                             RobotArm arm = RobotArm::kLeftArm) = 0;

  // F10A
  virtual const std::array<double, 7> getMass(RobotArm arm = RobotArm::kLeftArm) const noexcept = 0;

  // F11A
  virtual const std::array<double, 42> spaceJacobianColumnMajor(const RobotState& s,
                                                                RobotArm arm = RobotArm::kLeftArm) = 0;
};

}  // namespace controller
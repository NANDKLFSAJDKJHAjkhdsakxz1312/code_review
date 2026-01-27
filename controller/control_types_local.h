#pragma once

#include <array>
#include <cmath>
#include <initializer_list>
#include "controller/include/control_types.h"

namespace controller {

class JointVelocities : public ControlTypeBase
{
 public:
  JointVelocities(const std::array<double, 14>& joint_velocities) noexcept;

  JointVelocities(std::initializer_list<double> joint_velocities);

  std::array<double, 14> dq{};
};

class CartesianPose : public ControlTypeBase
{
 public:
  CartesianPose(const std::array<double, 16>& cartesian_pose) noexcept;

  CartesianPose(const std::array<double, 16>& cartesian_pose, const std::array<double, 2>& elbow) noexcept;

  CartesianPose(std::initializer_list<double> cartesian_pose);

  CartesianPose(std::initializer_list<double> cartesian_pose, std::initializer_list<double> elbow);

  std::array<double, 16> O_T_EE{};  // NOLINT(readability-identifier-naming)

  std::array<double, 2> elbow{};

  bool hasElbow() const noexcept;
};

class CartesianVelocities : public ControlTypeBase
{
 public:
  CartesianVelocities(const std::array<double, 6>& cartesian_velocities) noexcept;

  CartesianVelocities(const std::array<double, 6>& cartesian_velocities,
                      const std::array<double, 2>& elbow) noexcept;

  CartesianVelocities(std::initializer_list<double> cartesian_velocities);

  CartesianVelocities(std::initializer_list<double> cartesian_velocities,
                      std::initializer_list<double> elbow);

  std::array<double, 6> O_dP_EE{};  // NOLINT(readability-identifier-naming)

  std::array<double, 2> elbow{};

  bool hasElbow() const noexcept;
};

inline JointVelocities MotionFinished(JointVelocities command) noexcept
{
  command.motion_finished = true;
  return command;
}

inline CartesianPose MotionFinished(CartesianPose command) noexcept
{
  command.motion_finished = true;
  return command;
}

inline CartesianVelocities MotionFinished(CartesianVelocities command) noexcept
{
  command.motion_finished = true;
  return command;
}

}  // namespace controller
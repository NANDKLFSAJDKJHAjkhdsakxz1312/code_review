#pragma once
#include <Eigen/Dense>

#include "controller/robot_state.h"

namespace controller {

class SelfRobotModel {
 public:
  SelfRobotModel();
  ~SelfRobotModel() = default;

  void setModelParam(std::array<double, 7> m, std::array<double, 7> rx);

  // 1.更新变换矩阵
  void updateJoints(const std::array<double, 7> &q);

  // 2.获取变换矩阵
  const Eigen::Matrix4d getJointPoseInWorld(int32_t joint_idx) const { return T_base_to_joint_origin_[joint_idx]; };

  // 3.获取Z轴旋转轴的夹角
  const double getJointZAxisIntersectionAngle(int32_t joint_ind);

  // Eigen::Matrix<double, 7, 3> getJointVelocityJacobian(int32_t joint_idx);
  double getJointGravityTorque(int32_t joint_idx);

  const std::array<double, 7> gravity() noexcept
  {
    std::array<double, 7> output = {0.0};
    for (auto i = 0; i < 7; ++i)
    {
      output.at(i) = getJointGravityTorque(i);
    }
    return output;
  };  // fan gravity

  std::array<double, 7> gravity(RobotState &s, const std::array<double, 3> &gravity_earth = {{0., 0., -9.81}}) noexcept
  {
    std::array<double, 7> output = {0.0};

    // gravity(s.q, gravity_earth, s.m_total, s.F_x_Ctotal, output);

    return output;
  };  // fan gravity

  std::array<double, 7> coriolis(const RobotState &s) noexcept
  {
    std::array<double, 7> output = {0.0};
    // coriolis(s.q, s.dq, s.I_total, s.m_total, s.F_x_Ctotal, output);
    return output;
  };  // fan coriolis

  void zeroJacobian(const std::array<double, 7> &q, std::array<double, 42> &output) {};  // fan zeroJacobian

  void updateEndEffectorPose(const RobotState &s) {};  // fan updateEndEffectorPose

  const std::array<double, 7> getMass() const noexcept { return m_; }

 private:
  std::array<Eigen::Matrix4d, 7> T_;

  std::array<Eigen::Matrix4d, 7> T_base_to_joint_origin_;

  std::array<Eigen::Matrix4d, 7> Rzq_;

  std::array<double, 7> q_;

  // URDF 参数
  Eigen::Matrix<double, 7, 3> RPY_;
  Eigen::Matrix<double, 7, 3> XYZ_;

  // 动力学参数
  std::array<double, 7> m_{0, 0, 0, 0, 0, 0, 0};  // 质量
  std::array<Eigen::Vector3d, 7> r_;              // 质心
};

}  // namespace controller
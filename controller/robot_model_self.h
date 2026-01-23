#pragma once
#include <Eigen/Dense>
#include <iomanip>
#include <iostream>

#include "controller/controller_data.h"
#include "controller/robot_model_base.h"
#include "controller/robot_state.h"

namespace controller {

class SelfRobotModel : public RobotModelBase {
 public:
  explicit SelfRobotModel(ControllerData& data);
  ~SelfRobotModel() = default;

  // F1
  std::array<double, 7> gravity_7(RobotState& s,
                                const std::array<double, 3>& gravity_earth = {{0., 0., -9.81}}
                               ) noexcept override
  {
    std::array<double, 7> output = {0.0};

    // gravity(s.q, gravity_earth, s.m_total, s.F_x_Ctotal, output);

    return output;
  };  // fan gravity

  // F1B
  std::array<double, 14> gravity_14(RobotState& s,
                                 const std::array<double, 3>& gravity_earth = {
                                     {0., 0., -9.81}}) noexcept override
  {
    std::array<double, 14> output;

    // gravity(s.q, gravity_earth, s.m_total, s.F_x_Ctotal, output);

    return output;
  };
  

  // F2
  std::array<double, 7> coriolis(const RobotState& s, RobotArm arm = RobotArm::kLeftArm) noexcept override
  {
    std::array<double, 7> output = {0.0};
    // coriolis(s.q, s.dq, s.I_total, s.m_total, s.F_x_Ctotal, output);
    return output;
  };  // fan coriolis

  // F3
  void zeroJacobian(const std::array<double, 7>& q,
                    std::array<double, 42>& output,
                    RobotArm arm = RobotArm::kLeftArm) override;

  // F4
  const std::array<double, 16> getOTEE_ColumnMajor(RobotArm arm = RobotArm::kLeftArm) override
  {
    std::array<double, 16> O_T_EE_array{0};
    Eigen::Matrix4d O_T_EE_eigen = T_base_to_joint_origin_.at(6) * Rzq_[6];
    // std::cout << std::fixed << std::setprecision(3);
    // std::cout << "getOTEE:";
    for (auto i = 0; i < 4; ++i)
    {
      for (auto j = 0; j < 4; ++j)
      {
        O_T_EE_array.at(i * 4 + j) = O_T_EE_eigen(j, i);
        // std::cout << O_T_EE_eigen(i, j) << " ";
      }
    }
    // std::cout << "\n";
    return O_T_EE_array;
  }

  // F5
  void updateEndEffectorPose(RobotState& state) override {};

  // F6
  void setEndEffector(const double& m_total,
                      const std::array<double, 9>& i_total,
                      const std::array<double, 3>& f_x_ctotal,
                      RobotArm arm = RobotArm::kLeftArm) override {};

  // F7
  double getJointGravityTorque(int32_t joint_idx, RobotArm arm = RobotArm::kLeftArm) override;

  // F8 1.更新变换矩阵
  void updateJoints(const std::array<double, 7>& q, RobotArm arm = RobotArm::kLeftArm) override;

  // F9
  void setModelParam(std::array<double, 7> m,
                     std::array<double, 7> rx,
                     RobotArm arm = RobotArm::kLeftArm) override;

  // F10
  const std::array<double, 7> getMass(RobotArm arm = RobotArm::kLeftArm) const noexcept override
  {
    return m_;
  }

  // F11
  const std::array<double, 42> spaceJacobianColumnMajor(const RobotState& s,
                                                        RobotArm arm = RobotArm::kLeftArm) override;

   const EEPose getEndEfftorPose(const std::array<double, 14> q) override
   {
    EEPose ee_pose;
    return ee_pose;
  };

    const EEPoseAndJacobian getEEData(const std::array<double, 14> q) override
  { 
    EEPoseAndJacobian result;
  return result;
  }

  // 2.获取变换矩阵
  const Eigen::Matrix4d getJointPoseInWorld(int32_t joint_idx) const
  {
    return T_base_to_joint_origin_[joint_idx];
  };

  // 3.获取Z轴旋转轴的夹角
  const double getJointZAxisIntersectionAngle(int32_t joint_ind);

  // Eigen::Matrix<double, 7, 3> getJointVelocityJacobian(int32_t joint_idx);

  void updateGravity(const bool cmd) noexcept
  {
    for (auto i = 0; i < 7; ++i)
    {
      if (cmd) { data_.tau_gravity.at(i) = getJointGravityTorque(i); }
      else
      {
        data_.tau_gravity.at(i) = 0.0;
      }
    }
  };  // fan gravity

  void spaceJacobianScrew(const std::array<double, 7>& q, std::array<double, 42>& output);

  const std::array<double, 7> getPosition() const noexcept { return q_; }
  void setRpyXyz(std::array<double, 21> rpy, std::array<double, 21> xyz);

 private:
  ControllerData& data_;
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
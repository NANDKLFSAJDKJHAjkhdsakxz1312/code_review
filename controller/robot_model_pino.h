#pragma once

#include <array>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <string>

#include "controller/message.h"
#include "controller/robot_model_base.h"

namespace controller {

class PinoRobotModel : public RobotModelBase {
 public:
  explicit PinoRobotModel(const std::string& urdf);

  ~PinoRobotModel() = default;

  // F1A
  std::array<double, 7> gravity_7(RobotState& s,
                                const std::array<double, 3>& gravity_earth = {{0., 0., -9.81}}
                                ) noexcept override
  {
    std::array<double, 7> output;

    gravity<7>(s.q, gravity_earth, s.m_total, s.F_x_Ctotal, output);

    return output;
  };

  // F1B
  std::array<double, 14> gravity_14(RobotState& s,
                                 const std::array<double, 3>& gravity_earth = {
                                     {0., 0., -9.81}}) noexcept override
  {
    std::array<double, 14> output;
    std::array<double, 14> q;
    std::copy(s.right_arm.q.begin(), s.right_arm.q.end(), q.begin());
    std::copy(s.left_arm.q.begin(), s.left_arm.q.end(), q.begin() + 7);

    gravity(q, gravity_earth, s.left_arm.m_total, s.left_arm.F_x_Ctotal, output);

    return output;
  };
  

  // F2
  std::array<double, 7> coriolis(const RobotState& s, RobotArm arm = RobotArm::kLeftArm) noexcept override
  {
    std::array<double, 7> arr{0.0};
    return arr;
  };

  // F3
  void zeroJacobian(const std::array<double, 7>& q,
                    std::array<double, 42>& output,
                    RobotArm arm = RobotArm::kLeftArm) override {};

  // F4
  const std::array<double, 16> getOTEE_ColumnMajor(RobotArm arm = RobotArm::kLeftArm) override
  {
    std::array<double, 16> arr{0.0};
    return arr;
  };

  // F5
  void updateEndEffectorPose(RobotState& state, RobotArm arm = RobotArm::kLeftArm) override {};

  // F6
  void setEndEffector(const double& m_total,
                      const std::array<double, 9>& i_total,
                      const std::array<double, 3>& f_x_ctotal,
                      RobotArm arm = RobotArm::kLeftArm) override
  {
    m_total_    = m_total;
    i_total_    = i_total;
    f_x_ctotal_ = f_x_ctotal;
  }

  // F7
  double getJointGravityTorque(int32_t joint_idx, RobotArm arm = RobotArm::kLeftArm) override { return 0.0; };

  // F8
  void updateJoints(const std::array<double, 7>& q, RobotArm arm = RobotArm::kLeftArm) override {};

  // F9
  void setModelParam(std::array<double, 7> m,
                     std::array<double, 7> rx,
                     RobotArm arm = RobotArm::kLeftArm) override {};

  // F10
  const std::array<double, 7> getMass(RobotArm arm = RobotArm::kLeftArm) const noexcept override
  {
    std::array<double, 7> arr{0.0};
    return arr;
  };

  // F11
  const std::array<double, 42> spaceJacobianColumnMajor(const RobotState& s,
                                                        RobotArm arm = RobotArm::kLeftArm) override
  {
    std::array<double, 42> arr{0.0};
    return arr;
  };

 private:
  void coriolis(const std::array<double, 7>& q,
                const std::array<double, 7>& dq,
                const std::array<double, 9>& i_total,
                double m_total,
                const std::array<double, 3>& f_x_ctotal,
                std::array<double, 7>& c_ne) {};

template <size_t N>
void gravity(const std::array<double, N>& q,
             const std::array<double, 3>& g_earth,
             double m_total,
             const std::array<double, 3>& f_x_ctotal,
             std::array<double, N>& g_ne);

  void mass(const std::array<double, 7>& q,
            const std::array<double, 9>& i_total,
            double m_total,
            const std::array<double, 3>& f_x_ctotal,
            std::array<double, 49>& m_ne) {};

  void computeDynamics(const std::array<double, 9>& i_total,
                       double m_total,
                       const std::array<double, 3>& f_x_ctotal,
                       pinocchio::Data& data,
                       const std::function<void(pinocchio::Model&, pinocchio::Data&)>& compute_func);

  void addInertiaToLastLink(const std::array<double, 9>& i_total,
                            double m_total,
                            const std::array<double, 3>& f_x_ctotal);

  pinocchio::Model model_;
  pinocchio::Data data_;

  pinocchio::Inertia initial_last_link_inertia_;
  pinocchio::FrameIndex last_link_frame_index_;
  pinocchio::JointIndex last_joint_index_;
  double m_total_;
  std::array<double, 9> i_total_;
  std::array<double, 3> f_x_ctotal_;

  pinocchio::Inertia left_initial_last_link_inertia_;
  pinocchio::FrameIndex left_last_link_frame_index_;
  pinocchio::JointIndex left_last_joint_index_;
  double left_m_total_;
  std::array<double, 9> left_i_total_;
  std::array<double, 3> left_f_x_ctotal_;

  pinocchio::Inertia right_initial_last_link_inertia_;
  pinocchio::FrameIndex right_last_link_frame_index_;
  pinocchio::JointIndex right_last_joint_index_;
  double right_m_total_;
  std::array<double, 9> right_i_total_;
  std::array<double, 3> right_f_x_ctotal_;
};

}  // namespace controller

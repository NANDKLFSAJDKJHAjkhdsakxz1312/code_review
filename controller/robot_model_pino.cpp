#include "robot_model_pino.h"

#include <Eigen/src/Core/util/Constants.h>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/fwd.hpp>

#include "pinocchio/parsers/urdf.hpp"

namespace controller {

PinoRobotModel::PinoRobotModel(const std::string& urdf)
{
  pinocchio::urdf::buildModelFromXML(urdf, model_);
  data_ = pinocchio::Data(model_);

  left_last_joint_index_  = model_.getJointId("b_left_joint7");
  right_last_joint_index_ = model_.getJointId("a_right_joint7");
  printf("left_last_joint_index_:%d\n", left_last_joint_index_);
  printf("right_last_joint_index_:%d\n", right_last_joint_index_);

  last_joint_index_          = model_.joints.back().id();
  last_link_frame_index_     = model_.getFrameId(model_.frames.back().name);
  initial_last_link_inertia_ = model_.inertias[last_joint_index_];

  std::cout << YELLOW << "Pinocchio模型:\n" << RESET << model_ << std::endl;

  // 打印所有关节名称和索引
  for (pinocchio::JointIndex i = 0; i < model_.njoints; ++i)
  {
    std::cout << "关节 " << i << ": " << model_.names[i] << " 质量: " << model_.inertias[i].mass() << " kg"
              << std::endl;
  }

  // 测试重力
  RobotState robot_state;
  robot_state.left_arm.q          = {M_PI_2, 0, 0, 0, 0, 0, 0};
  robot_state.left_arm.m_total    = 12;         // 末端执行器+负载总质量
  robot_state.left_arm.F_x_Ctotal = {1, 1, 1};  // 末端执行器+负载合成质心
  robot_state.right_arm.q          = {M_PI_2, 0, 0, 0, 0, 0, 0};
  robot_state.right_arm.m_total    = 12;         // 末端执行器+负载总质量
  robot_state.right_arm.F_x_Ctotal = {1, 1, 1};  // 末端执行器+负载合成质心

  auto g           = gravity_14(robot_state);
  printf("g_right:");
  for (auto i = 0; i < g.size(); ++i)
  {
    if(i == 7)
    {
      printf("\ng_left:");
    }
    printf(" %.3f", g.at(i));
  }
  printf("\n");
};

std::array<double, 14> PinoRobotModel::gravity_14(RobotState& s,
                                                  const std::array<double, 3>& gravity_earth) noexcept
{
  std::array<double, 14> output;
  std::array<double, 14> q;
  std::copy(s.right_arm.q.begin(), s.right_arm.q.end(), q.begin());
  std::copy(s.left_arm.q.begin(), s.left_arm.q.end(), q.begin() + 7);

  gravity(q, gravity_earth, s.left_arm.m_total, s.left_arm.F_x_Ctotal, output);

  return output;
};

template <size_t N>
void PinoRobotModel::gravity(const std::array<double, N>& q,
             const std::array<double, 3>& g_earth,
             double m_total,
             const std::array<double, 3>& f_x_ctotal,
             std::array<double, N>& g_ne)
{
  model_.gravity.linear(Eigen::Vector3d(g_earth[0], g_earth[1], g_earth[2]));

  pinocchio::Data data(model_);
  Eigen::VectorXd q_vec = Eigen::Map<const Eigen::VectorXd>(q.data(), N);

  std::array<double, 9> zero_inertia = {0, 0, 0, 0, 0, 0, 0, 0, 0};

  auto lambda_gravity = [&](pinocchio::Model& model, pinocchio::Data& data) {
    pinocchio::computeGeneralizedGravity(model, data, q_vec);
  };

  computeDynamics(zero_inertia, m_total, f_x_ctotal, data, lambda_gravity);

  Eigen::VectorXd g_ne_vec = data.g;

  std::copy(g_ne_vec.data(), g_ne_vec.data() + g_ne_vec.size(), g_ne.begin());
}

void PinoRobotModel::computeDynamics(
    const std::array<double, 9>& i_total, double m_total, const std::array<double, 3>& f_x_ctotal,
    pinocchio::Data& data, const std::function<void(pinocchio::Model&, pinocchio::Data&)>& compute_func)
{
  // printf("computeDynamics\n");
  // addInertiaToLastLink(i_total, m_total, f_x_ctotal);

  // printf("compute_func\n");
  compute_func(model_, data);

  model_.inertias[last_joint_index_] = initial_last_link_inertia_;
}

void PinoRobotModel::addInertiaToLastLink(const std::array<double, 9>& i_total, double m_total,
                                          const std::array<double, 3>& f_x_ctotal)
{
  printf("addInertiaToLastLink\n");
  Eigen::Matrix3d inertia_matrix = Eigen::Map<const Eigen::Matrix3d>(i_total.data(), 3, 3);
  Eigen::Vector3d com(f_x_ctotal[0], f_x_ctotal[1], f_x_ctotal[2]);
  pinocchio::Inertia inertia(m_total, com, inertia_matrix);

  model_.inertias[last_joint_index_] =
      initial_last_link_inertia_ + model_.frames[last_link_frame_index_].placement.act(inertia);
}

template void PinoRobotModel::gravity<7>(const std::array<double, 7>&,
                                         const std::array<double, 3>&,
                                         double m_total,
                                         const std::array<double, 3>&,
                                         std::array<double, 7>&);

template void PinoRobotModel::gravity<14>(const std::array<double, 14>&,
                                          const std::array<double, 3>&,
                                          double m_total,
                                          const std::array<double, 3>&,
                                          std::array<double, 14>&);

}  // namespace controller
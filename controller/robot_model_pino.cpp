#include "robot_model_pino.h"

#include <Eigen/src/Core/util/Constants.h>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/multibody/fwd.hpp>

#include "pinocchio/parsers/urdf.hpp"

namespace controller {

PinoRobotModel::PinoRobotModel(const std::string& urdf, StartConfig& config)
{
  pinocchio::urdf::buildModelFromXML(urdf, model_);
  data_ = pinocchio::Data(model_);

  left_ee.last_joint_index_          = model_.getJointId("left_joint7");
  left_ee.last_link_frame_index_     = model_.getFrameId("left_link7");
  left_ee.initial_last_link_inertia_ = model_.inertias[left_ee.last_joint_index_];

  right_ee.last_joint_index_          = model_.getJointId("right_joint7");
  right_ee.last_link_frame_index_     = model_.getFrameId("right_link7");
  right_ee.initial_last_link_inertia_ = model_.inertias[right_ee.last_joint_index_];

  // last_joint_index_          = model_.joints.back().id();
  // last_link_frame_index_     = model_.getFrameId(model_.frames.back().name);
  // initial_last_link_inertia_ = model_.inertias[last_joint_index_];

  left_ee.m_total_    = config.left_end_effector.m;
  left_ee.f_x_ctotal_ = config.left_end_effector.com;
  auto l_i            = config.left_end_effector.inertia;
  left_ee.i_total_    = {l_i.ixx, l_i.ixy, l_i.ixz, l_i.ixy, l_i.iyy, l_i.iyz, l_i.ixz, l_i.iyz, l_i.izz};

  right_ee.m_total_    = config.right_end_effector.m;
  right_ee.f_x_ctotal_ = config.right_end_effector.com;
  auto r_i             = config.right_end_effector.inertia;
  left_ee.i_total_     = {r_i.ixx, r_i.ixy, r_i.ixz, r_i.ixy, r_i.iyy, r_i.iyz, r_i.ixz, r_i.iyz, r_i.izz};

  // std::cout << YELLOW << "Pinocchio模型:\n" << RESET << model_ << std::endl;

  // // 打印所有关节名称和索引
  // for (pinocchio::JointIndex i = 0; i < model_.njoints; ++i)
  // {
  //   std::cout << "关节 " << i << ": " << model_.names[i] << " 质量: " << model_.inertias[i].mass() << " kg"
  //             << std::endl;
  // }

  // // 测试重力
  // RobotState robot_state;
  // robot_state.left_arm.q          = {M_PI_2, 0, 0, 0, 0, 0, 0};
  // robot_state.left_arm.m_total    = 12;         // 末端执行器+负载总质量
  // robot_state.left_arm.F_x_Ctotal = {1, 1, 1};  // 末端执行器+负载合成质心
  // robot_state.right_arm.q          = {-M_PI_2, 0, 0, 0, 0, 0, 0};
  // robot_state.right_arm.m_total    = 12;         // 末端执行器+负载总质量
  // robot_state.right_arm.F_x_Ctotal = {1, 1, 1};  // 末端执行器+负载合成质心

  // auto g           = gravity(robot_state);
  // printf("g_left:");
  // for (auto i = 0; i < g.size(); ++i)
  // {
  //   if(i == 7)
  //   {
  //     printf("\ng_right:");
  //   }
  //   printf(" %.3f", g.at(i));
  // }
  // printf("\n");
};

// mark updateEndEffectorPose
void PinoRobotModel::updateEndEffectorPose(RobotState& state)
{
  std::array<double, 14> q{0.0};
  Eigen::VectorXd q_eigen = Eigen::Map<const Eigen::VectorXd>(q.data(), 14);
  // 执行前向运动学
  pinocchio::forwardKinematics(model_, data_, q_eigen);
  pinocchio::updateFramePlacements(model_, data_);
}

std::array<double, 14> PinoRobotModel::gravity(RobotState& s,
                                                  const std::array<double, 3>& gravity_earth) noexcept
{
  std::array<double, 14> output;
  std::array<double, 14> q{0.0};
  std::copy(s.left_arm.q.begin(), s.left_arm.q.end(), q.begin());
  std::copy(s.right_arm.q.begin(), s.right_arm.q.end(), q.begin() + 7);

  gravity(q,
          gravity_earth,
          s.left_arm.m_total,
          s.left_arm.F_x_Ctotal,
          s.right_arm.m_total,
          s.right_arm.F_x_Ctotal,
          output);

  // printf("pino_q:right_0:");
  // printf(" %.3f", q.at(7));
  // printf("tau:");
  // printf(" %.3f", output.at(7));
  // printf("\n");
  //     printf("tau:");
  // for (auto i = 0; i < 14; ++i)
  // {
  //   printf(" %.3f", output.at(i));
  // }
  // printf("\n");

  return output;
};

template <size_t N>
void PinoRobotModel::gravity(const std::array<double, N>& q,
                             const std::array<double, 3>& g_earth,
                             double m_total_left,
                             const std::array<double, 3>& f_x_ctotal_left,
                             double m_total_right,
                             const std::array<double, 3>& f_x_ctotal_right,
                             std::array<double, N>& g_ne)
{
  model_.gravity.linear(Eigen::Vector3d(g_earth[0], g_earth[1], g_earth[2]));

  pinocchio::Data data(model_);
  Eigen::VectorXd q_vec = Eigen::Map<const Eigen::VectorXd>(q.data(), N);

  std::array<double, 9> zero_inertia = {0, 0, 0, 0, 0, 0, 0, 0, 0};

  auto lambda_gravity = [&](pinocchio::Model& model, pinocchio::Data& data) {
    pinocchio::computeGeneralizedGravity(model, data, q_vec);
  };

  computeDynamics(zero_inertia,
                  m_total_left,
                  f_x_ctotal_left,
                  zero_inertia,
                  m_total_right,
                  f_x_ctotal_right,
                  data,
                  lambda_gravity);

  Eigen::VectorXd g_ne_vec = data.g;

  std::copy(g_ne_vec.data(), g_ne_vec.data() + g_ne_vec.size(), g_ne.begin());
}

void PinoRobotModel::computeDynamics(
    const std::array<double, 9>& i_total_left,
    double m_total_left,
    const std::array<double, 3>& f_x_ctotal_left,
    const std::array<double, 9>& i_total_right,
    double m_total_right,
    const std::array<double, 3>& f_x_ctotal_right,
    pinocchio::Data& data,
    const std::function<void(pinocchio::Model&, pinocchio::Data&)>& compute_func)
{
  addInertiaToLastLink(i_total_left,
                       m_total_left,
                       f_x_ctotal_left,
                       i_total_right,
                       m_total_right,
                       f_x_ctotal_right);

  compute_func(model_, data);
  
  model_.inertias[left_ee.last_joint_index_] = left_ee.initial_last_link_inertia_;
  model_.inertias[right_ee.last_joint_index_] = right_ee.initial_last_link_inertia_;
}

void PinoRobotModel::addInertiaToLastLink(const std::array<double, 9>& i_total_left,
                                          double m_total_left,
                                          const std::array<double, 3>& f_x_ctotal_left,
                                          const std::array<double, 9>& i_total_right,
                                          double m_total_right,
                                          const std::array<double, 3>& f_x_ctotal_right)
{
  Eigen::Matrix3d inertia_matrix_left = Eigen::Map<const Eigen::Matrix3d>(i_total_left.data(), 3, 3);
  Eigen::Vector3d com_left(f_x_ctotal_left[0], f_x_ctotal_left[1], f_x_ctotal_left[2]);
  pinocchio::Inertia inertia_left(m_total_left, com_left, inertia_matrix_left);

  model_.inertias[left_ee.last_joint_index_] =
      left_ee.initial_last_link_inertia_ +
      model_.frames[left_ee.last_link_frame_index_].placement.act(inertia_left);

  Eigen::Matrix3d inertia_matrix_right = Eigen::Map<const Eigen::Matrix3d>(i_total_right.data(), 3, 3);
  Eigen::Vector3d com_right(f_x_ctotal_right[0], f_x_ctotal_right[1], f_x_ctotal_right[2]);
  pinocchio::Inertia inertia_right(m_total_right, com_right, inertia_matrix_right);

  model_.inertias[right_ee.last_joint_index_] =
      right_ee.initial_last_link_inertia_ +
      model_.frames[right_ee.last_link_frame_index_].placement.act(inertia_right);
}

const EEPose PinoRobotModel::getEndEfftorPose(const std::array<double, 14> q)
{
  // 转换为 Eigen 向量
  Eigen::VectorXd q_eigen = Eigen::Map<const Eigen::VectorXd>(q.data(), 14);

  // 执行前向运动学
  pinocchio::forwardKinematics(model_, data_, q_eigen);

  pinocchio::updateFramePlacements(model_, data_);

  // 获取末端执行器的位姿（4x4 齐次变换矩阵）
  const pinocchio::SE3& left_end_effector_pose_se3 = data_.oMf[left_ee.last_link_frame_index_];
  const Eigen::Matrix4d& left_end_effector_pose    = left_end_effector_pose_se3.toHomogeneousMatrix();

  const pinocchio::SE3& right_end_effector_pose_se3 = data_.oMf[right_ee.last_link_frame_index_];
  const Eigen::Matrix4d& right_end_effector_pose    = right_end_effector_pose_se3.toHomogeneousMatrix();

  // 将 Eigen 矩阵转换为 std::array
  EEPose ee_pose;
  Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(ee_pose.left_o_t_ee.data()) =
      left_end_effector_pose;

  Eigen::Map<Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(ee_pose.right_o_t_ee.data()) =
      right_end_effector_pose;

  return ee_pose;
}

const EEPoseAndJacobian PinoRobotModel::getEEData(const std::array<double, 14> q)
{
  EEPoseAndJacobian res;

  // 1. 将 std::array 转换为 Eigen 向量
  // 假设前 7 位是左臂，后 7 位是右臂
  Eigen::VectorXd q_eigen = Eigen::Map<const Eigen::Matrix<double, 14, 1>>(q.data());

  // 2. 核心计算链：FK -> Joint Jacobians -> Frame Placements
  pinocchio::forwardKinematics(model_, data_, q_eigen);
  pinocchio::computeJointJacobians(model_, data_, q_eigen);
  pinocchio::updateFramePlacements(model_, data_);

  // 3. 定义获取数据的 Lambda 函数（减少重复代码）
  auto extractData =
      [&](const std::string& frame_name, std::array<double, 16>& pose_arr, std::array<double, 42>& jac_arr) {
        pinocchio::FrameIndex frame_id = model_.getFrameId(frame_name);

        // --- 提取位姿 (4x4 Matrix) ---
        // SE3.toHomogeneousMatrix() 返回 4x4 矩阵
        // Pinocchio/Eigen 默认是列优先存储，适合直接拷贝
        Eigen::Map<Eigen::Matrix4d>(pose_arr.data()) = data_.oMf[frame_id].toHomogeneousMatrix();

        // --- 提取雅可比 (6x7 Matrix) ---
        pinocchio::Data::Matrix6x J(6, model_.nv);
        J.setZero();
        // 获取 LOCAL_WORLD_ALIGNED 参考系下的雅可比
        pinocchio::getFrameJacobian(model_, data_, frame_id, pinocchio::LOCAL_WORLD_ALIGNED, J);

        // 提取该手臂对应的 7 列 (假设左臂用 0-6 列，右臂用 7-13 列)
        int start_col = (frame_name.find("left") != std::string::npos) ? 0 : 7;

        // 将 6x7 部分拷贝到 array 中
        // 注意：Eigen 默认列优先，拷贝后在 array 里的顺序是 [col0, col1, ..., col6]
        Eigen::Matrix<double, 6, 7> arm_J = J.block<6, 7>(0, start_col);
        std::copy_n(arm_J.data(), 42, jac_arr.begin());
      };

  // 4. 执行提取
  extractData("left_end_effector", res.left_o_t_ee, res.left_jacobian);
  extractData("right_end_effector", res.right_o_t_ee, res.right_jacobian);

  return res;
}

template void PinoRobotModel::gravity<14>(const std::array<double, 14>&,
                                          const std::array<double, 3>&,
                                          double m_total_left,
                                          const std::array<double, 3>&,
                                          double m_total_right,
                                          const std::array<double, 3>&,
                                          std::array<double, 14>&);

}  // namespace controller
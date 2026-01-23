#include "controller/robot_model_self.h"

#include <iomanip>
#include <iostream>

#include "controller/controller_data.h"
#include "controller/message.h"

namespace controller {
// 构造函数
SelfRobotModel::SelfRobotModel(ControllerData& data) : data_(data)
{
  // clang-format off
        RPY_ << 1,-1, 0,
                1, 2, 0,
                1, 2, 1,
                2,-1, 0,
                0, 1, 0,
                2,-1, 0,
               -1, 0, 0;

        XYZ_ <<     0, -0.095,     0,
                    0,      0,     0,
                    0,      0,     0,
                    0,      0, 0.360,
                    0,      0,     0,
                    0,      0, 0.288,
                0.062,      0,     0;
        
        for (int i = 0; i < 7; ++i)
        {
            // 将欧拉角转换为弧度 (1 = 90度 = π/2)
            double roll = RPY_(i, 0) * M_PI / 2.0;  // X轴旋转
            double pitch = RPY_(i, 1) * M_PI / 2.0; // Y轴旋转
            double yaw = RPY_(i, 2) * M_PI / 2.0;   // Z轴旋转

            // if (i == 0)
            // {
            //     printf("roll0:%.3f, pitch0:%.3f, yaw0:%.3f\n", roll, pitch, yaw);
            // }

            // ZYX顺序的欧拉角转旋转矩阵
            Eigen::Matrix3d rotation = (
                Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX())
                ).toRotationMatrix();

            // 创建4x4齐次变换矩阵
            T_[i] = Eigen::Matrix4d::Identity();
            T_[i].block<3, 3>(0, 0) = rotation;    // 旋转部分
            T_[i].block<3, 1>(0, 3) = XYZ_.row(i); // 平移部分
        }
  // clang-format on
}

void SelfRobotModel::setModelParam(std::array<double, 7> m, std::array<double, 7> rx, RobotArm arm)
{
  printf(YELLOW "setModelParam:\n" RESET);
  m_ = m;
  for (int i = 0; i < 7; ++i)
  {
    r_.at(i) = Eigen::Vector3d(rx.at(i), 0, 0);
  }
}

// 1.更新变换矩阵
void SelfRobotModel::updateJoints(const std::array<double, 7>& q, RobotArm arm)
{
  q_ = q;
  for (int i = 0; i < 7; ++i)
  {
    // clang-format off
    Rzq_[i] << 
        std::cos(q_[i]), -std::sin(q_[i]), 0, 0,
        std::sin(q_[i]),  std::cos(q_[i]), 0, 0,
        0,                0,               1, 0,
        0,                0,               0, 1;
  }
  // clang-format on
  for (int i = 0; i < 7; ++i)
  {
    if (i == 0) { T_base_to_joint_origin_[i] = T_[i]; }
    else
    {
      T_base_to_joint_origin_[i] = T_base_to_joint_origin_[i - 1] * Rzq_[i - 1] * T_[i];
    }
  }
}

// 3.获取Z轴旋转轴的夹角
const double SelfRobotModel::getJointZAxisIntersectionAngle(int32_t joint_idx)
{
  if (joint_idx < 0 || joint_idx >= 7) { throw std::out_of_range("Joint index out of range"); }

  // 获取关节i在基坐标系下的变换矩阵
  Eigen::Matrix4d T_0_i = T_base_to_joint_origin_.at(joint_idx);

  // 提取关节i的z轴方向向量（变换矩阵的第三列）
  Eigen::Vector3d z_i = T_0_i.block<3, 1>(0, 2);

  // 基坐标系的z轴方向
  Eigen::Vector3d z_0(0, 0, 1);

  // 计算两个向量之间的夹角
  double dot_product = z_i.dot(z_0);
  double cos_angle   = dot_product;  // 因为两个向量都是单位向量

  // 处理浮点误差
  cos_angle = std::clamp(cos_angle, -1.0, 1.0);

  // 返回夹角（弧度）
  return std::acos(cos_angle);
}

double SelfRobotModel::getJointGravityTorque(int32_t joint_idx, RobotArm arm)
{
  double tau_g = 0.0;

  // 关节 joint_idx 在基坐标系中的位置和方向
  const Eigen::Matrix4d T_0_joint = T_base_to_joint_origin_.at(joint_idx) * Rzq_[joint_idx];
  // std::cout << T_0_joint << std::endl;
  const Eigen::Matrix3d R_0_to_joint = T_0_joint.block<3, 3>(0, 0);
  const Eigen::Vector3d p_0_to_joint = T_0_joint.block<3, 1>(0, 3);

  const Eigen::Vector3d z_0_to_joint = R_0_to_joint * Eigen::Vector3d(0, 0, 1);

  const Eigen::Vector3d g0(0, 0, -9.81);

  for (int link_i = joint_idx; link_i < 7; ++link_i)  // 只考虑受影响的连杆
  {
    // 计算第 link_i 个质心在基坐标系中的位置
    const Eigen::Matrix4d T_0_link    = T_base_to_joint_origin_.at(link_i) * Rzq_[link_i];
    const Eigen::Matrix3d R_0_to_link = T_0_link.block<3, 3>(0, 0);
    const Eigen::Vector3d p_0_to_link = T_0_link.block<3, 1>(0, 3);

    const Eigen::Vector3d p_0_to_ci = p_0_to_link + R_0_to_link * r_.at(link_i);

    // 关节 joint_idx 运动对质心 link_i 速度的影响
    const Eigen::Vector3d Jv_ij = z_0_to_joint.cross(p_0_to_ci - p_0_to_joint);

    // 累加重力贡献
    const double tau_add = m_[link_i] * g0.dot(Jv_ij);

    tau_g += tau_add;
  }

  return -tau_g;
}

void SelfRobotModel::zeroJacobian(const std::array<double, 7>& q, std::array<double, 42>& output, RobotArm arm)
{
  // 1. 更新关节变换
  updateJoints(q);

  // 2. 计算末端在基坐标系中的位置和方向
  const Eigen::Matrix4d T_0_ee    = T_base_to_joint_origin_.at(6) * Rzq_[6];
  const Eigen::Vector3d p_0_to_ee = T_0_ee.block<3, 1>(0, 3);

  // 3. 为每个关节计算雅可比矩阵的列
  for (int joint_idx = 0; joint_idx < 7; ++joint_idx)
  {
    // 获取关节在基坐标系中的变换
    const Eigen::Matrix4d T_0_joint    = T_base_to_joint_origin_.at(joint_idx) * Rzq_[joint_idx];
    const Eigen::Matrix3d R_0_to_joint = T_0_joint.block<3, 3>(0, 0);
    const Eigen::Vector3d p_0_to_joint = T_0_joint.block<3, 1>(0, 3);

    if (joint_idx == 0) { std::cout << "T_0_joint:\n" << T_0_joint << ":\n"; }

    // 关节的z轴方向（在基坐标系中）
    const Eigen::Vector3d z_0_to_joint = R_0_to_joint * Eigen::Vector3d(0, 0, 1);

    // 对于旋转关节的标准雅可比计算：
    // 线性速度部分：J_v = z_i × (p_ee - p_i)
    // 角速度部分：J_ω = z_i

    // 计算线性速度雅可比
    const Eigen::Vector3d p_ee_relative = p_0_to_ee - p_0_to_joint;
    const Eigen::Vector3d J_v           = z_0_to_joint.cross(p_ee_relative);

    // 角速度雅可比就是z轴本身
    const Eigen::Vector3d J_w = z_0_to_joint;

    // 4. 按行主序存储到output数组
    // 前3行：角速度部分 (ωx, ωy, ωz)
    // 后3行：线性速度部分 (vx, vy, vz)

    const int row_offset = joint_idx;  // 每列内元素的偏移

    // 第0行: ∂ωx/∂q_joint_idx
    output[row_offset + 0 * 7] = J_w.x();
    // 第1行: ∂ωy/∂q_joint_idx
    output[row_offset + 1 * 7] = J_w.y();
    // 第2行: ∂ωz/∂q_joint_idx
    output[row_offset + 2 * 7] = J_w.z();

    // 第3行: ∂vx/∂q_joint_idx
    output[row_offset + 3 * 7] = J_v.x();
    // 第4行: ∂vy/∂q_joint_idx
    output[row_offset + 4 * 7] = J_v.y();
    // 第5行: ∂vz/∂q_joint_idx
    output[row_offset + 5 * 7] = J_v.z();
  }

  // 从output数组重建本体雅可比矩阵 J_body (6x7)
  Eigen::MatrixXd J_body(6, 7);
  for (int col = 0; col < 7; ++col)
  {
    for (int row = 0; row < 6; ++row)
    {
      J_body(row, col) = output[row * 7 + col];
    }
  }

  // std::cout << "本体雅可比 J_body (6x7):" << std::endl;
  // std::cout << J_body << std::endl;

  // 提取末端执行器的旋转矩阵
  Eigen::Matrix3d R_0_ee = T_0_ee.block<3, 3>(0, 0);

  // 构建坐标系转换矩阵
  Eigen::Matrix<double, 6, 6> T_convert;
  T_convert.setZero();
  T_convert.block<3, 3>(0, 0) = R_0_ee;  // 左上角
  T_convert.block<3, 3>(3, 3) = R_0_ee;  // 右下角

  // 本体雅可比转空间雅可比: J_space = T_convert * J_body
  Eigen::MatrixXd J_space = T_convert * J_body;

  // 打印空间雅可比
  // std::cout << "\n空间雅可比 J_space (6x7):" << std::endl;
  // std::cout << std::fixed << std::setprecision(6);

  // for (int row = 0; row < 6; ++row)
  // {
  //   if (row == 0) std::cout << "角速度部分:" << std::endl;
  //   if (row == 3) std::cout << "\n线速度部分:" << std::endl;

  //   // std::cout << "行" << row << ": [";
  //   for (int col = 0; col < 7; ++col)
  //   {
  //     std::cout << std::setw(10) << J_space(row, col);
  //     if (col < 6) std::cout << ", ";
  //   }
    // std::cout << "]" << std::endl;
  // }
}

void SelfRobotModel::setRpyXyz(std::array<double, 21> rpy, std::array<double, 21> xyz)
{
  for (int i = 0; i < 7; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      RPY_(i, j) = rpy[i * 3 + j];
      XYZ_(i, j) = xyz[i * 3 + j];
    }
  }

  std::cout << "RPY_(ZYX):\n";
  std::cout << RPY_ << std::endl;
  std::cout << "XYZ_:\n";
  std::cout << XYZ_ << std::endl;
}

const std::array<double, 42> SelfRobotModel::spaceJacobianColumnMajor(const RobotState& s, RobotArm arm)
{
  std::array<double, 42> J{0.0};

  const Eigen::Matrix4d T_0_ee    = T_base_to_joint_origin_.at(6) * Rzq_.at(6);
  const Eigen::Vector3d p_0_to_ee = T_0_ee.block<3, 1>(0, 3);

  // 3. 为每个关节计算雅可比矩阵的列
  for (int i = 0; i < 7; ++i)
  {
    // 获取关节在基坐标系中的变换
    const Eigen::Matrix4d T_0_joint    = T_base_to_joint_origin_.at(i) * Rzq_[i];
    const Eigen::Matrix3d R_0_to_joint = T_0_joint.block<3, 3>(0, 0);
    const Eigen::Vector3d p_0_to_joint = T_0_joint.block<3, 1>(0, 3);

    // 关节的z轴方向（在基坐标系中）
    const Eigen::Vector3d z_0_to_joint = R_0_to_joint * Eigen::Vector3d(0, 0, 1);

    // 线性速度部分：J_v = z_i × (p_ee - p_i)
    const Eigen::Vector3d p_ee_relative = p_0_to_ee - p_0_to_joint;
    const Eigen::Vector3d J_v           = z_0_to_joint.cross(p_ee_relative);

    // 角速度部分：J_ω = z_i
    const Eigen::Vector3d J_w = z_0_to_joint;

    // 4. 按列主序存储
    // 前3行：角速度部分 (ωx, ωy, ωz)
    J[i * 6 + 0] = J_w.x();  // 第0行: ∂ωx/∂q_i
    J[i * 6 + 1] = J_w.y();  // 第1行: ∂ωy/∂q_i
    J[i * 6 + 2] = J_w.z();  // 第2行: ∂ωz/∂q_i

    // 后3行：线性速度部分 (vx, vy, vz)
    J[i * 6 + 3] = J_v.x();  // 第3行: ∂vx/∂q_i
    J[i * 6 + 4] = J_v.y();  // 第4行: ∂vy/∂q_i
    J[i * 6 + 5] = J_v.z();  // 第5行: ∂vz/∂q_i

    // 4. 按行主序存储
    // 前3行：角速度部分 (ωx, ωy, ωz)
    // J[i + 0 * 7] = J_w.x();  // 第0行: ∂ωx/∂q_i
    // J[i + 1 * 7] = J_w.y();  // 第1行: ∂ωy/∂q_i
    // J[i + 2 * 7] = J_w.z();  // 第2行: ∂ωz/∂q_i

    // 后3行：线性速度部分 (vx, vy, vz)
    // J[i + 3 * 7] = J_v.x();  // 第3行: ∂vx/∂q_i
    // J[i + 4 * 7] = J_v.y();  // 第4行: ∂vy/∂q_i
    // J[i + 5 * 7] = J_v.z();  // 第5行: ∂vz/∂q_i
  }
  return J;
}

}  // namespace controller
#include "controller/impedance_controller_new.h"

#include <spdlog/spdlog.h>

#include <iomanip>   // std::setprecision
#include <iostream>  // std::cout

#include "impedance_controller_new.h"

namespace controller {

ImpedanceControllerNew::ImpedanceControllerNew(RobotStateLocal& state,
                                               std::unique_ptr<RobotModelBase>& robot_model)
    : local_state_(state), robot_model_(robot_model)
{
  // spdlog::info("ImpendanceControllerNew 构造完成");
}

void ImpedanceControllerNew::init()
{
  if (JOINT_SIZE != 14)
  {
    printf("impedance_controller.cpp: Robot::Robot ERROR\n");
  }

  std::copy_n(local_state_.left_arm.joint_k_gains.begin(), 7, joint_k_gains_.begin());
  std::copy_n(local_state_.left_arm.joint_d_gains.begin(), 7, joint_d_gains_.begin());

  std::copy_n(local_state_.right_arm.joint_k_gains.begin(), 7, joint_k_gains_.begin() + 7);
  std::copy_n(local_state_.right_arm.joint_d_gains.begin(), 7, joint_d_gains_.begin() + 7);

  // printf("========== Gains Copy Debug ==========\n");
  // printf("Joint K (L): ");
  // for (int i = 0; i < 7; ++i) printf("%.2f ", joint_k_gains_[i]);
  // printf("\nJoint K (R): ");
  // for (int i = 7; i < 14; ++i) printf("%.2f ", joint_k_gains_[i]);
  // printf("\n");
  // printf("Joint D (L): ");
  // for (int i = 0; i < 7; ++i) printf("%.2f ", joint_d_gains_[i]);
  // printf("\nJoint D (R): ");
  // for (int i = 7; i < 14; ++i) printf("%.2f ", joint_d_gains_[i]);
  // printf("\n======================================\n");

  left_stiffness_  = Eigen::Matrix<double, 6, 6>::Zero();
  left_damping_    = Eigen::Matrix<double, 6, 6>::Zero();
  right_stiffness_ = Eigen::Matrix<double, 6, 6>::Zero();
  right_damping_   = Eigen::Matrix<double, 6, 6>::Zero();

  for (auto i = 0; i < 6; ++i)
  {
    left_stiffness_(i, i)  = local_state_.left_arm.stiffness[i];
    left_damping_(i, i)    = local_state_.left_arm.damping[i];
    right_stiffness_(i, i) = local_state_.right_arm.stiffness[i];
    right_damping_(i, i)   = local_state_.right_arm.damping[i];
  }
}

Torques ImpedanceControllerNew::runjointImpedance(Duration period)
{
  if (!is_runing_)
  {
    init();

    is_runing_ = true;
  }

  return jointImpedanceController(local_state_, period);
}

Torques ImpedanceControllerNew::runCartesianImpedance(Duration period)
{
  if (!is_runing_)
  {
    init();
    is_runing_ = true;
  }

  return cartesianImpedanceController(local_state_, period);
}

Torques ImpedanceControllerNew::jointImpedanceController(RobotStateLocal& state, Duration period)
{
  std::array<double, 14> tau_d_calculated{0.0};

  std::array<double, 14> q, dq, q_d;
  std::copy_n(state.left_arm.q.begin(), 7, q.begin());
  std::copy_n(state.right_arm.q.begin(), 7, q.begin() + 7);
  std::copy_n(state.left_arm.dq.begin(), 7, dq.begin());
  std::copy_n(state.right_arm.dq.begin(), 7, dq.begin() + 7);
  std::copy_n(state.left_arm.q_d.begin(), 7, q_d.begin());
  std::copy_n(state.right_arm.q_d.begin(), 7, q_d.begin() + 7);

  for (size_t i = 0; i < 14; i++)
  {
    const auto k           = joint_k_gains_.at(i);
    const auto d           = joint_d_gains_.at(i);
    const auto delta_q     = q_d.at(i) - q.at(i);
    tau_d_calculated.at(i) = k * delta_q - d * dq.at(i);
  }

  // printf("jointImpedanceController  DT: %lu ms\n",
  //         (unsigned long)period.toMSec());

  return tau_d_calculated;
}

Torques ImpedanceControllerNew::cartesianImpedanceController(const RobotStateLocal& state, Duration period)
{
  std::cout << std::fixed << std::setprecision(3);
  auto get_cartesian_tau = [&](const std::array<double, 7>& q_array,
                               const std::array<double, 7>& dq_array,
                               const std::array<double, 42>& jacobian_array,
                               const std::array<double, 16>& otee_array,
                               const std::array<double, 16>& otee_d_array,
                               const Eigen::Matrix<double, 6, 6>& stiffness,
                               const Eigen::Matrix<double, 6, 6>& damping) {
    Eigen::VectorXd tau_task(7), tau_damping(7);

    Eigen::Map<const Eigen::Matrix<double, 7, 1>> q(q_array.data());
    Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq(dq_array.data());

    Eigen::Map<const Eigen::Matrix<double, 6, 7>> jacobian(jacobian_array.data());

    // 计算奇异值
    Eigen::JacobiSVD<Eigen::MatrixXd> svd(jacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
    double min_sv = svd.singularValues()(svd.singularValues().size() - 1);

    // printf("svd:%.6f ", min_sv);

    Eigen::Affine3d transform(Eigen::Matrix4d::Map(otee_array.data()));
    Eigen::Vector3d position(transform.translation());
    Eigen::Quaterniond orientation(transform.rotation());

    Eigen::Affine3d transform_d(Eigen::Matrix4d::Map(otee_d_array.data()));
    Eigen::Vector3d position_d(transform_d.translation());
    Eigen::Quaterniond orientation_d(transform_d.rotation());

    Eigen::Matrix<double, 6, 1> error;

    if (orientation_d.coeffs().dot(orientation.coeffs()) < 0.0)
    {
      orientation.coeffs() << -orientation.coeffs();
    }
    Eigen::Quaterniond error_quaternion(orientation.inverse() * orientation_d);

    error.head(3) << position - position_d;  // if (v, w)
    // error.tail(3) << position - position_d;  // if (w, v)
    error.tail(3) << error_quaternion.x(), error_quaternion.y(), error_quaternion.z();  // if (v, w)
    // error.head(3) << error_quaternion.x(), error_quaternion.y(), error_quaternion.z();  // if(w, v)

    // printf("left_o_t_ee_d");
    // for (auto i = 0; i < otee_d_array.size(); ++i)
    // {
    //   printf(" %.2f", otee_d_array.at(i));
    // }
    // printf("\n");

    // std::cout << "error:(v,w):" << error.transpose() << "\n";

    constexpr double d_joint = 1.0;
    tau_task << jacobian.transpose() * (-stiffness * error - damping * (jacobian * dq)) - d_joint * dq;
    // 计算零空间阻尼（防止奇异点抖动）

    return tau_task;
  };

  std::array<double, 14> current_q;
  for (size_t i = 0; i < 7; ++i)
  {
    current_q[i]     = state.left_arm.q[i];
    current_q[i + 7] = state.right_arm.q[i];
  }
  auto ee_data = robot_model_->getEEData(current_q);

  // printf("ee_data.left_o_t_ee");
  // for (auto i = 0; i < ee_data.left_o_t_ee.size(); ++i)
  // {
  //   printf(" %.2f", ee_data.left_o_t_ee.at(i));
  // }
  // printf("\n");

  auto left_tau = get_cartesian_tau(state.left_arm.q,
                                    state.left_arm.dq,
                                    ee_data.left_jacobian,
                                    ee_data.left_o_t_ee,
                                    state.left_arm.O_T_EE_d,
                                    left_stiffness_,
                                    left_damping_);

  auto right_tau = get_cartesian_tau(state.right_arm.q,
                                     state.right_arm.dq,
                                     ee_data.right_jacobian,
                                     ee_data.right_o_t_ee,
                                     state.right_arm.O_T_EE_d,
                                     right_stiffness_,
                                     right_damping_);

  std::array<double, 14> tau_d_array{0.0};
  Eigen::Map<Eigen::VectorXd>(tau_d_array.data(), 7) = left_tau;  // 左臂
  Eigen::Map<Eigen::VectorXd>(tau_d_array.data() + 7, 7) = right_tau;  // 右臂

  // printf("cic:tau");
  // for (auto i = 0; i < tau_d_array.size(); ++i)
  // {
  //   printf(" %.2f", tau_d_array.at(i));
  // }
  // printf("\n");

  return tau_d_array;
}

}  // namespace controller
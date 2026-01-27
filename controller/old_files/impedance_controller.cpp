#include "controller/impedance_controller.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>

#include "controller/control_loop.h"
#include "controller/message.h"
#include "controller/rate_limiting.h"

namespace controller {

Robot::Robot(RobotStateLocal& state, std::unique_ptr<RobotModelBase>& robot_model):
    local_state_(state), robot_model_(robot_model)
{
  if (JOINT_SIZE != 14)
  {
    printf("impedance_controller.cpp: Robot::Robot ERROR\n");
  }

  // for (auto i = 0; i < 7; ++i)
  // {
  //   joint_k_gains_.at(i)     = data_.right_arm.joint_k_gains.at(i).load();
  //   joint_k_gains_.at(i + 7) = data_.left_arm.joint_k_gains.at(i).load();
  //   joint_d_gains_.at(i)     = data_.right_arm.joint_d_gains.at(i).load();
  //   joint_d_gains_.at(i + 7) = data_.left_arm.joint_d_gains.at(i).load();
  // }

  left_stiffness_  = Eigen::Matrix<double, 6, 6>::Zero();
  left_damping_    = Eigen::Matrix<double, 6, 6>::Zero();
  right_stiffness_ = Eigen::Matrix<double, 6, 6>::Zero();
  right_damping_   = Eigen::Matrix<double, 6, 6>::Zero();

  // for (auto i = 0; i < 6; ++i)
  // {
  //   left_stiffness_(i, i)  = data_.left_arm.cartesian_k_gains[i].load();
  //   left_damping_(i, i)    = data_.left_arm.cartesian_d_gains[i].load();
  //   right_stiffness_(i, i) = data_.right_arm.cartesian_k_gains[i].load();
  //   right_damping_(i, i)   = data_.right_arm.cartesian_d_gains[i].load();
  // }
  spdlog::info("ImpendanceController 构造完成");
}

// 读取URDF文件内容到字符串
std::string Robot::readUrdfFile(const std::string& filepath)
{
  std::ifstream file(filepath);
  if (!file.is_open())
  {
    throw std::runtime_error("无法打开URDF文件: " + filepath);
  }

  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

void Robot::control(std::function<Torques(RobotStateLocal&, Duration)> control_callback,
                    std::function<CartesianPose(RobotStateLocal&, Duration)> motion_generator_callback,
                    bool limit_rate,
                    double cutoff_frequency)
{
  std::unique_lock<std::mutex> control_lock(control_mutex_, std::try_to_lock);
  if (!control_lock.owns_lock())
  {
    error_message("Controller::control: 其他控制函数正在运行！！！");
    throw -1;
  }

  if (!control_callback)
  {
    error_message("Controller::control: Invalid control callback given.");
    throw -1;
  }

  if (!motion_generator_callback)
  {
    error_message("Controller::control: Invalid motion callback given.");
    throw -2;
  }

  info_message("Controller::control");

  runing_time_ = 0.0;
  ControlLoop<CartesianPose> loop(std::move(control_callback),
                                  std::move(motion_generator_callback),
                                  local_state_,
                                  limit_rate,
                                  cutoff_frequency);

  loop.run();
};

void Robot::control(std::function<Torques(RobotStateLocal&, Duration)> control_callback,
                    std::function<JointVelocities(RobotStateLocal&, Duration)> motion_generator_callback,
                    bool limit_rate,
                    double cutoff_frequency)
{
  std::unique_lock<std::mutex> control_lock(control_mutex_, std::try_to_lock);
  if (!control_lock.owns_lock())
  {
    error_message("Robot::control: 其他控制函数正在运行！！！");
    throw -1;
  }

  if (!control_callback)
  {
    error_message("Robot::control: Invalid control callback given.");
    throw -1;
  }

  if (!motion_generator_callback)
  {
    error_message("Controller::control: Invalid motion callback given.");
    throw -2;
  }

  info_message("Controller::control JointVelocities");

  runing_time_ = 0.0;
  ControlLoop<JointVelocities> loop(std::move(control_callback),
                                    std::move(motion_generator_callback),
                                    local_state_,
                                    limit_rate,
                                    cutoff_frequency);

  loop.run();
};

std::array<double, 42> Robot::zeroJacobian(Frame frame, const RobotStateLocal& robot_state) const
{
  return zeroJacobian(frame,
                      robot_state.right_arm.q,
                      robot_state.right_arm.F_T_EE,
                      robot_state.right_arm.EE_T_K);
};

std::array<double, 42> Robot::zeroJacobian(Frame frame,
                                           const std::array<double, 7>& q,
                                           const std::array<double, 16>& F_T_EE,
                                           const std::array<double, 16>& EE_T_K) const
{
  std::array<double, 42> output;
  switch (frame)
  {
    case Frame::kJoint1:
      robot_model_->zeroJacobian(q, output);
      break;
    case Frame::kJoint2:
      robot_model_->zeroJacobian(q, output);
      break;
    case Frame::kJoint3:
      robot_model_->zeroJacobian(q, output);
      break;
    case Frame::kJoint4:
      robot_model_->zeroJacobian(q, output);
      break;
    case Frame::kJoint5:
      robot_model_->zeroJacobian(q, output);
      break;
    case Frame::kJoint6:
      robot_model_->zeroJacobian(q, output);
      break;
    case Frame::kJoint7:
      robot_model_->zeroJacobian(q, output);
      break;
    case Frame::kFlange:
      robot_model_->zeroJacobian(q, output);
      break;
    case Frame::kEndEffector:
      robot_model_->zeroJacobian(q, output);
      break;
    case Frame::kStiffness:
      robot_model_->zeroJacobian(q, output);
      break;
    default:
      throw std::invalid_argument("Robot::zeroJacobian: Invalid frame given.");
  }

  return output;
}

void Robot::setModelParam(std::array<double, 7> m, std::array<double, 7> rx)
{
  robot_model_->setModelParam(m, rx);
}

// void Robot::setDefaultBehavior()
// {
//   setJointImpedance({{500, 500, 100, 200, 100, 100, 100}});
//   setCartesianImpedance({{10, 10, 10, 80, 80, 80}});  // w, v
// }

// void Robot::setJointImpedance(const std::array<double, 7>& K_x, const std::array<double, 7>& D_x) noexcept
// {

// }

// void Robot::setCartesianImpedance(const std::array<double, 6>& K_x,const std::array<double, 6>& D_x)
// noexcept
// {
//   Eigen::Vector3d trans_stiffness_vec, rot_stiffness_vec;

//   // 原始值150, 10-3000 N/m
//   trans_stiffness_vec = Eigen::Vector3d(K_x[0], K_x[1], K_x[2]);

//   // 原始值10, 1-300 Nm/rad
//   rot_stiffness_vec = Eigen::Vector3d(K_x[3], K_x[4], K_x[5]);

//   stiffness_                         = Eigen::Matrix<double, 6, 6>::Zero();
//   stiffness_.topLeftCorner(3, 3)     = trans_stiffness_vec.asDiagonal();
//   stiffness_.bottomRightCorner(3, 3) = rot_stiffness_vec.asDiagonal();

//   // 阻尼矩阵(临界阻尼)
//   damping_                         = Eigen::Matrix<double, 6, 6>::Zero();
//   damping_.topLeftCorner(3, 3)     = 2.0 * trans_stiffness_vec.array().sqrt().matrix().asDiagonal();
//   damping_.bottomRightCorner(3, 3) = 2.0 * rot_stiffness_vec.array().sqrt().matrix().asDiagonal();

//   using namespace std;
//   cout << fixed << setprecision(3);
//   cout << "stiffness:\n" << stiffness_ << "\n";
//   cout << "damping:\n" << damping_ << "\n";
// }

CartesianPose Robot::cartesianPoseMotionGenerator(const RobotStateLocal& state, Duration period)
{
  runing_time_ += period.toSec();

  static std::array<double, 16> initial_pose = state.right_arm.O_T_EE;

  constexpr double kRadius = 0.3;
  double angle             = M_PI / 4 * (1 - std::cos(M_PI / 5.0 * runing_time_));
  double delta_x           = kRadius * std::sin(angle);
  double delta_z           = kRadius * (std::cos(angle) - 1);

  std::array<double, 16> new_pose = initial_pose;
  new_pose[12] += delta_x;  // 控制机器人末端在x-z平面执行圆周运动
  new_pose[14] += delta_z;

  if (runing_time_ >= 2.0)
  {
    return MotionFinished(new_pose);
  }

  printf("time:%.3f otee:%.3f %.3f %.3f ", runing_time_, new_pose[12], new_pose[13], new_pose[14]);

  return new_pose;
}

// mark Robot::cartesianImpedanceController
Torques Robot::cartesianImpedanceController(const RobotStateLocal& state, Duration period)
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

    printf("svd:%.6f ",min_sv);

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
    
    std::cout <<"error:(v,w):"<< error.transpose()<<"\n";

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

  // auto right_tau = get_cartesian_tau(state.right_arm.q,
  //                                    state.right_arm.dq,
  //                                    ee_data.right_jacobian,
  //                                    ee_data.right_o_t_ee,
  //                                    state.right_arm.O_T_EE_d,
  //                                    right_stiffness_,
  //                                    right_damping_);


  std::array<double, 14> tau_d_array{0.0};
  Eigen::Map<Eigen::VectorXd>(tau_d_array.data(), 7)     = left_tau;   // 左臂
  // Eigen::Map<Eigen::VectorXd>(tau_d_array.data() + 7, 7) = right_tau;  // 右臂

  // printf("cic:tau");
  // for (auto i = 0; i < tau_d_array.size(); ++i)
  // {
  //   printf(" %.2f", tau_d_array.at(i));
  // }
  // printf("\n");

  return tau_d_array;
}

Torques Robot::jointImpedanceController(RobotStateLocal& state, Duration period)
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

  return tau_d_calculated;
}

bool Robot::runJointImpedanceOnce()
{
  if (!current_loop_ptr_)
  {
    auto control_cbk = getJointImpedanceControllerCallback();
    std::function<JointVelocities(const RobotStateLocal&, Duration)> motion_cbk =
        [this](const RobotStateLocal&, Duration period) -> JointVelocities {
      runing_time_ += period.toSec();
      // if (local_state_.current_mission != CurrentMission::kJointImpedance)
      // {
      //   JointVelocities j({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
      //   return MotionFinished(j);
      // }
      return {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    };

    bool limit_rate         = false;
    double cutoff_frequency = kDefaultCutoffFrequency;
    current_loop_ptr_       = std::make_unique<ControlLoop<JointVelocities>>(control_cbk,
                                                                       motion_cbk,
                                                                       local_state_,
                                                                       limit_rate,
                                                                       cutoff_frequency);
    spdlog::info("current_loop_ptr_ set as JointVelocities");
  }

  return current_loop_ptr_->spinOnce();
}

bool Robot::runCartesianImpedanceOnce()
{
  if (!current_loop_ptr_)
  {
    auto control_cbk = getCartesianImpedanceControllerCallback();
    std::function<JointVelocities(const RobotStateLocal&, Duration)> motion_cbk =
        [this](const RobotStateLocal&, Duration period) -> JointVelocities {
      runing_time_ += period.toSec();
      // if (!data_.cartesian_impedance_enable.load())
      // {
      //   JointVelocities j({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
      //   return MotionFinished(j);
      // }
      return {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    };

    bool limit_rate         = false;
    double cutoff_frequency = kDefaultCutoffFrequency;

    current_loop_ptr_ = std::make_unique<ControlLoop<JointVelocities>>(control_cbk,
                                                                       motion_cbk,
                                                                       local_state_,
                                                                       limit_rate,
                                                                       cutoff_frequency);
    spdlog::info("current_loop_ptr_ set as JointVelocities");
  }

  return current_loop_ptr_->spinOnce();
}

}  // namespace controller
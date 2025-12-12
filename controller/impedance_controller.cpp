#include "controller/impedance_controller.h"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>

#include "GlobalData.h"
#include "controller/control_loop.h"
#include "controller/message.h"
#include "controller/rate_limiting.h"
#include "controller/robot_state.h"

namespace controller {

Controller::Controller()
{
  try
  {
    // warning_message("测试用Controller构造函数");

    // 读取URDF文件内容
    std::string urdf_content = readUrdfFile("../controller/right_arm.urdf");

    // std::cout << urdf_content << std::endl;

    // 实例化RobotModel, pinocchio::urdf::buildModelFromXML可能会抛出异常
    // robot_model_ = new RobotModel(urdf_content); //fan pinocchio
    robot_model_ = std::make_unique<SelfRobotModel>();
    robot_state_ = std::make_shared<RobotState>();

    // std::array<double, 6> K_x = {{800.0, 800.0, 800.0, 80.0, 80.0, 80.0}};
    // setCartesianImpedance(K_x);

    // fan 验证ee_pos成功，应为：0.3072 0.0004 0.5904
    // robot_state_->q = {{0.0005, -0.7847, 0.0005, -2.3559, 0.0005, 1.5711, 0.7857}};

    // fan 验证coriolis成功，应为0
    // robot_state_->dq = {{0, 0, 0, 0, 0, 0, 0}};
    // robot_state_->dq = {{1, 1, 1, 1, 1, 1, 1}};

    // std::array<double, 7> coriolis_array = robot_model_->coriolis(*robot_state_);

    // std::cout << std::fixed << std::setprecision(4);
    // std::cout << "\ncoriolis_array:";
    // for (const auto &c : coriolis_array)
    // {
    //   std::cout << " " << c;
    // }
    // std::cout << "\n\n";

    // fan 验证重力
    // std::array<double, 7> gravity_array = robot_model_->gravity(*robot_state_);

    // std::cout << "gravity_array:";
    // for (const auto &g : gravity_array)
    // {
    //   std::cout << " " << g;
    // }
    // std::cout << "\n";

    // std::array<double, 42> jacobian_array = zeroJacobian(Frame::kEndEffector, *robot_state_);

    // std::cout << "\njacobian_array:\n";
    // uint t = 1;
    // for (const auto &j : jacobian_array)
    // {
    //   if (j >= 0)
    //   {
    //     std::cout << " ";
    //   }
    //   std::cout << j << "\t";
    //   if (t % 6 == 0)
    //   {
    //     std::cout << "\n";
    //   }
    //   ++t;
    // }

    // updateEndEffectorPose();
    // std::cout << "\nee_pose:\n";
    // t = 1;
    // for (const auto &e : robot_state_->O_T_EE)
    // {
    //   if (e >= 0)
    //   {
    //     std::cout << " ";
    //   }
    //   std::cout << " " << e;
    //   if (t % 4 == 0)
    //   {
    //     std::cout << "\n";
    //   }
    //   ++t;
    // }
    // std::cout << "\n";

  } catch (const std::exception &e)
  {
    std::cerr << "Error: " << e.what() << std::endl;
  }

  info_message("ImpendanceController 构造完成");
}

Controller::Controller(std::array<int32_t *, 7> tau, std::array<int32_t *, 7> q, std::array<int32_t *, 7> dq,
                       std::array<int32_t *, 7> tau_d)
{
  try
  {
    std::string urdf_content = readUrdfFile("../fr3.urdf");

    // 实例化RobotModel, pinocchio::urdf::buildModelFromXML可能会抛出异常
    // robot_model_ = new RobotModel(urdf_content); //fan pinocchio
    robot_model_ = std::make_unique<SelfRobotModel>();
    robot_state_ = std::make_unique<RobotState>();

    std::array<double, 6> K_x = {{800.0, 800.0, 800.0, 80.0, 80.0, 80.0}};
    setCartesianImpedance(K_x);
  } catch (const std::exception &e)
  {
    std::cerr << "Error: " << e.what() << std::endl;
  }
}

Controller::Controller(ControlPDOs *pdos)
{
  try
  {
    pdos_ = pdos;
    // 读取URDF文件内容
    std::string urdf_content = readUrdfFile("../fr3.urdf");

    // 实例化RobotModel, pinocchio::urdf::buildModelFromXML可能会抛出异常
    // robot_model_ = new RobotModel(urdf_content); //fan pinocchio
    robot_model_ = std::make_unique<SelfRobotModel>();
    robot_state_ = std::make_unique<RobotState>();

    std::array<double, 6> K_x = {{800.0, 800.0, 800.0, 80.0, 80.0, 80.0}};
    setCartesianImpedance(K_x);

  } catch (const std::exception &e)
  {
    std::cerr << "Error: " << e.what() << std::endl;
  }
  info_message("ImpendanceController 构造完成");
}

Controller::~Controller()
{
  if (pdos_ != nullptr)
  {
    delete pdos_;
    pdos_ = nullptr;
  }
}

// 读取URDF文件内容到字符串
std::string Controller::readUrdfFile(const std::string &filepath)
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

void Controller::control(std::function<Torques(RobotState &, Duration)> control_callback,
                         std::function<CartesianPose(RobotState &, Duration)> motion_generator_callback,
                         bool limit_rate, double cutoff_frequency)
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
  ControlLoop<CartesianPose> loop(std::move(control_callback), std::move(motion_generator_callback), robot_state_,
                                  limit_rate, cutoff_frequency);

  loop.run();
};

void Controller::control(std::function<Torques(RobotState &, Duration)> control_callback,
                         std::function<JointVelocities(RobotState &, Duration)> motion_generator_callback,
                         bool limit_rate, double cutoff_frequency)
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

  info_message("Controller::control JointVelocities");

  runing_time_ = 0.0;
  ControlLoop<JointVelocities> loop(std::move(control_callback), std::move(motion_generator_callback), robot_state_,
                                    limit_rate, cutoff_frequency);

  loop.run();
};

std::array<double, 42> Controller::zeroJacobian(Frame frame, const RobotState &robot_state) const
{
  return zeroJacobian(frame, robot_state.q, robot_state.F_T_EE, robot_state.EE_T_K);
};

std::array<double, 42> Controller::zeroJacobian(Frame frame, const std::array<double, 7> &q,
                                                const std::array<double, 16> &F_T_EE,
                                                const std::array<double, 16> &EE_T_K) const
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
      throw std::invalid_argument("Controller::zeroJacobian: Invalid frame given.");
  }

  return output;
}

void Controller::setModelParam(std::array<double, 7> m, std::array<double, 7> rx)
{
  robot_model_->setModelParam(m, rx);
}

void Controller::setDefaultBehavior()
{
  setJointImpedance({{500, 500, 100, 200, 100, 100, 100}});
  setCartesianImpedance({{3000, 3000, 3000, 300, 300, 300}});
}

void Controller::setJointImpedance(const std::array<double, 7> &K_x) noexcept
{
  constexpr double ratio = 1.0;

  auto mass = robot_model_->getMass();
  std::array<double, 7> mass_sum;
  mass_sum.at(6) = mass.at(6);
  for (auto i = 5; i > -1; i--)
  {
    mass_sum.at(i) = mass_sum.at(i + 1) + mass.at(i);
  }
  k_gains_ = K_x;

  d_gains_ = {{ratio * 2 * std::sqrt(k_gains_[0] * mass_sum[0]), ratio * 2 * std::sqrt(k_gains_[1] * mass_sum[1]),
               ratio * 2 * std::sqrt(k_gains_[2] * mass_sum[2]), ratio * 2 * std::sqrt(k_gains_[3] * mass_sum[3]),
               ratio * 2 * std::sqrt(k_gains_[4] * mass_sum[4]), ratio * 2 * std::sqrt(k_gains_[5] * mass_sum[5]),
               ratio * 2 * std::sqrt(k_gains_[6] * mass_sum[6])}};

  auto print_array_7 = [](const std::array<double, 7> &array) {
    for (auto i = 0; i < 7; ++i)
    {
      printf("%.3f ", array.at(i));
    }
    printf("\n");
  };
  printf("mass:");
  print_array_7(mass);
  printf("mass_sum:");
  print_array_7(mass_sum);
  printf("k_gains:");
  print_array_7(k_gains_);
  printf("d_gains:");
  print_array_7(d_gains_);
}

void Controller::setJointImpedance(const std::array<double, 7> &K_x, const std::array<double, 7> &D_x) noexcept
{
  k_gains_ = K_x;
  d_gains_ = D_x;

  auto print_array_7 = [](const std::array<double, 7> &array) {
    for (auto i = 0; i < 7; ++i)
    {
      printf("%.0f ", array.at(i));
    }
    printf("\n");
  };

  printf("k_gains:");
  print_array_7(k_gains_);
  printf("d_gains:");
  print_array_7(d_gains_);
}

void Controller::setCartesianImpedance(const std::array<double, 6> &K_x) noexcept
{
  Eigen::Vector3d trans_stiffness_vec, rot_stiffness_vec;

  // 原始值150, 10-3000 N/m
  trans_stiffness_vec = Eigen::Vector3d(K_x[0], K_x[1], K_x[2]);

  // 原始值10, 1-300 Nm/rad
  rot_stiffness_vec = Eigen::Vector3d(K_x[3], K_x[4], K_x[5]);

  stiffness_                         = Eigen::Matrix<double, 6, 6>::Zero();
  stiffness_.topLeftCorner(3, 3)     = trans_stiffness_vec.asDiagonal();
  stiffness_.bottomRightCorner(3, 3) = rot_stiffness_vec.asDiagonal();

  // 阻尼矩阵(临界阻尼)
  damping_                         = Eigen::Matrix<double, 6, 6>::Zero();
  damping_.topLeftCorner(3, 3)     = 2.0 * trans_stiffness_vec.array().sqrt().matrix().asDiagonal();
  damping_.bottomRightCorner(3, 3) = 2.0 * rot_stiffness_vec.array().sqrt().matrix().asDiagonal();
}

CartesianPose Controller::cartesianPoseMotionGenerator(const RobotState &state, Duration period)
{
  runing_time_ += period.toSec();

  static std::array<double, 16> initial_pose = state.O_T_EE;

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

Torques Controller::cartesianImpedanceController(const RobotState &state, Duration period)
{
  std::array<double, 7> coriolis_array  = robot_model_->coriolis(state);
  std::array<double, 42> jacobian_array = zeroJacobian(Frame::kEndEffector, state);

  Eigen::Map<const Eigen::Matrix<double, 7, 1>> coriolis(coriolis_array.data());
  Eigen::Map<const Eigen::Matrix<double, 6, 7>> jacobian(jacobian_array.data());
  Eigen::Map<const Eigen::Matrix<double, 7, 1>> q(state.q.data());
  Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq(state.dq.data());

  Eigen::Affine3d transform(Eigen::Matrix4d::Map(state.O_T_EE.data()));
  Eigen::Vector3d position(transform.translation());
  Eigen::Quaterniond orientation(transform.rotation());
  Eigen::Affine3d transform_c(Eigen::Matrix4d::Map(state.O_T_EE_c.data()));
  Eigen::Vector3d position_c(transform_c.translation());
  Eigen::Quaterniond orientation_c(transform_c.rotation());
  Eigen::VectorXd tau_task(7), tau_d(7);

  Eigen::Matrix<double, 6, 1> error;
  error.head(3) << position - position_c;

  if (orientation_c.coeffs().dot(orientation.coeffs()) < 0.0)
  {
    orientation.coeffs() << -orientation.coeffs();
  }
  Eigen::Quaterniond error_quaternion(orientation.inverse() * orientation_c);
  error.tail(3) << error_quaternion.x(), error_quaternion.y(), error_quaternion.z();

  tau_task << jacobian.transpose() * (-stiffness_ * error - damping_ * (jacobian * dq));

  tau_d << tau_task + coriolis;
  std::array<double, 7> tau_d_array{};
  Eigen::VectorXd::Map(&tau_d_array[0], 7) = tau_d;

  std::cout << std::fixed << std::setprecision(3);
  // std::cout << "coriolis: " << coriolis.transpose() << " ";

  return tau_d_array;
}

Torques Controller::jointImpedanceController(RobotState &state, Duration period)
{
  std::array<double, 7> tau_d_calculated{0, 0, 0, 0, 0, 0, 0};

  std::array<double, 7> coriolis = robot_model_->coriolis(state);
  auto &data                     = controller_data.data_buffers[controller_data.current_data_buffer.load()];
  for (int i = 0; i < 7; ++i)
  {
    state.q[i]  = data.q[i];
    state.dq[i] = data.dq[i];
  }
  for (size_t i = 0; i < 7; i++)
  {
    state.q_d[i]        = controller_data.q_save.at(i).load();
    tau_d_calculated[i] = k_gains_[i] * (state.q_d[i] - state.q[i]) - d_gains_[i] * state.dq[i] + coriolis[i];
    // if(i == 0)
    // {
    //   printf("q_d:%.3f, q:%.3f, k_gain:%.3f, d_gain:%.3f, dq:%.3f\n",state.q_d[i], data.q[i], k_gains_[i],
    //   d_gains_[i], data.q[i]);
    // }
  }

  return tau_d_calculated;
}

}  // namespace controller
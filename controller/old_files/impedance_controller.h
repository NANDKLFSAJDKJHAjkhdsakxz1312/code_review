#pragma once
#include <memory>
#include <mutex>
#include <functional>

#include <Eigen/Dense>

#include "controller/control_loop.h"
#include "controller/control_types_local.h"
#include "controller/lowpass_filter.h"
#include "controller/my_control_types.h"
#include <controller/controller_data.h>
#include <controller/include/duration.h>  // Duration

#include "controller/robot_model_base.h"
#include <controller/robot_state_local.h> 
#include "spdlog/spdlog.h"

namespace controller {

class Robot {
 public:
  explicit Robot(RobotStateLocal& state, std::unique_ptr<RobotModelBase>& robot_model);
  // fan 904，内部控制构造，已完成

  Robot(const Robot&)            = delete;
  Robot& operator=(const Robot&) = delete;

  ~Robot() { spdlog::info("~Robot()"); }

  void setModelParam(std::array<double, 7> m, std::array<double, 7> rx);

  void runCartesianPoseImpedance()
  {
    auto controller       = getCartesianImpedanceControllerCallback();
    auto motion_generator = getCartesianPoseMotionGeneratorCallback();

    control(controller, motion_generator);
  };

  void runJointImpedance()
  {
    auto controller = getJointImpedanceControllerCallback();

    std::function<JointVelocities(const RobotStateLocal&, Duration)> motion_generator =
        [this](const RobotStateLocal&, Duration period) -> JointVelocities {
      runing_time_ += period.toSec();
      if (!local_state_.impedance_enable)
      {
        JointVelocities j({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        printf("\nrunJointImpedance finish\n");
        return MotionFinished(j);
      }
      return {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    };

    control(controller, motion_generator);
  };

  [[nodiscard]] bool runJointImpedanceOnce();

  [[nodiscard]] bool runCartesianImpedanceOnce();


  // fan 903，笛卡尔位置控制函数接口，已实现
  void control(std::function<CartesianPose(RobotStateLocal&, Duration)> motion_generator_callback)
  {
    control(getCartesianImpedanceControllerCallback(), motion_generator_callback);
  };

  // fan 903，笛卡尔速度控制函数接口，已实现
  void control(std::function<CartesianVelocities(RobotStateLocal&, Duration)> motion_generator_callback)
  {
    control(getCartesianImpedanceControllerCallback(), motion_generator_callback);
  };

  // todo 笛卡尔外环位置控制函数，待完成
  void control(std::function<Torques(RobotStateLocal&, Duration)> control_callback,
               std::function<CartesianPose(RobotStateLocal&, Duration)> motion_generator_callback, bool limit_rate = false,
               double cutoff_frequency = kDefaultCutoffFrequency);

  // todo 笛卡尔外环速度控制函数，待实现
  void control(std::function<Torques(RobotStateLocal&, Duration)> control_callback,
               std::function<CartesianVelocities(RobotStateLocal&, Duration)> motion_generator_callback,
               bool limit_rate = false, double cutoff_frequency = kDefaultCutoffFrequency);

  void control(std::function<Torques(RobotStateLocal&, Duration)> control_callback,
               std::function<JointVelocities(RobotStateLocal&, Duration)> motion_generator_callback, bool limit_rate = false,
               double cutoff_frequency = kDefaultCutoffFrequency);

  void setDefaultBehavior();

  // void setJointImpedance(const std::array<double, 7>& K_x) noexcept;
  // void setJointImpedance(const std::array<double, 7>& K_x, const std::array<double, 7>& D_x) noexcept;
  // fan 903，阻抗参数设置，已实现
  void setCartesianImpedance(const std::array<double, 6>& K_x) noexcept;

  void setCartesianImpedance(const std::array<double, 6>& K_x, const std::array<double, 7>& D_x) noexcept;

  void setEndEffector(const std::array<double, 16>& F_T_EE) noexcept;

  double getJointGravityTorque(int32_t joint_idx) noexcept { return robot_model_->getJointGravityTorque(joint_idx); }

  void updateJoints(const std::array<double, 7>& q) { robot_model_->updateJoints(q); }

 private:
  // fan 笛卡尔位置控制器，已实现
  CartesianPose cartesianPoseMotionGenerator(const RobotStateLocal& state, Duration period);

  std::function<CartesianPose(const RobotStateLocal&, Duration)> getCartesianPoseMotionGeneratorCallback()
  {
    return
        [this](const RobotStateLocal& state, Duration period) { return this->cartesianPoseMotionGenerator(state, period); };
  }

  // todo 笛卡尔速度控制器，待实现
  CartesianVelocities cartesianVelocitiesMotionGenerator(const RobotStateLocal& state, Duration period);

  std::function<CartesianVelocities(const RobotStateLocal&, Duration)> getCartesianVelocitiesMotionGeneratorCallback()
  {
    return [this](const RobotStateLocal& state, Duration period) {
      return this->cartesianVelocitiesMotionGenerator(state, period);
    };
  }

  std::function<Torques(const RobotStateLocal&, Duration)> getCartesianImpedanceControllerCallback()
  {
    return
        [this](const RobotStateLocal& state, Duration period) { return this->cartesianImpedanceController(state, period); };
  }

  std::function<Torques(RobotStateLocal&, Duration)> getJointImpedanceControllerCallback()
  {
    return [this](RobotStateLocal& state, Duration period) { return this->jointImpedanceController(state, period); };
  }

  // fan 903，笛卡尔阻抗控制器，已实现
  Torques cartesianImpedanceController(const RobotStateLocal& state, Duration period);

  // 关节阻抗控制器
  Torques jointImpedanceController(RobotStateLocal& state, Duration period);

  std::string readUrdfFile(const std::string& filepath);  // fan 902，URDF模型加载，已实现

  // fan 903，雅可比计算，已实现
  std::array<double, 42> zeroJacobian(Frame frame, const RobotStateLocal& robot_state) const;

  std::array<double, 42> zeroJacobian(Frame frame, const std::array<double, 7>& q, const std::array<double, 16>& F_T_EE,
                                      const std::array<double, 16>& EE_T_K) const;

  // fan 903，末端位置计算，已实现
  void updateEndEffectorPose() { robot_model_->updateEndEffectorPose(local_state_); };

  RobotStateLocal& local_state_;
  std::unique_ptr<RobotModelBase>& robot_model_;

  std::unique_ptr<BaseControlLoop> current_loop_ptr_;

  Eigen::Matrix<double, 6, 6> left_stiffness_;
  Eigen::Matrix<double, 6, 6> left_damping_;
  Eigen::Matrix<double, 6, 6> right_stiffness_;
  Eigen::Matrix<double, 6, 6> right_damping_;

  std::array<double, JOINT_SIZE> q_d_{};
  std::array<double, JOINT_SIZE> joint_k_gains_{};
  std::array<double, JOINT_SIZE> joint_d_gains_{};

  double runing_time_{0.0};
  bool is_runing_{false};

  std::mutex control_mutex_;

  Duration start_time_{};
};

}  // namespace controller
#pragma once
#include <memory>
#include <mutex>

#include "controller/control_loop.h"
#include "controller/control_types.h"
#include "controller/lowpass_filter.h"
#include "controller/my_control_types.h"
// #include "controller/robot_model.h>
#include <controller/controller_data.h>
#include <controller/duration.h>  // Duration

#include "controller/my_robot_model.h"
#include "controller/robot_state.h"
#include "spdlog/spdlog.h"

namespace controller {

class Controller {
 public:
  explicit Controller(ControllerData& data);

  // fan 904，内部控制构造，已完成
  // [[deprecated]]  explicit Controller(std::array<int32_t *, 7> tau, std::array<int32_t *, 7> q, std::array<int32_t *,
  // 7> dq,
  //                     std::array<int32_t *, 7> tau_d);

  // [[deprecated]]  explicit Controller(ControlPDOs *pdos);

  Controller(const Controller&)            = delete;
  Controller& operator=(const Controller&) = delete;

  ~Controller() { spdlog::info("~Controller()"); }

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

    std::function<JointVelocities(const RobotState&, Duration)> motion_generator =
        [this](const RobotState&, Duration period) -> JointVelocities {
      runing_time_ += period.toSec();
      if (!controller_data.impedance_enable.load())
      {
        JointVelocities j({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
        printf("\nrunJointImpedance finish\n");
        return MotionFinished(j);
      }
      return {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    };

    control(controller, motion_generator);
  };

  [[nodiscard]] bool runJointImpedanceOnce()
  {
    if (!current_loop_ptr_)
    {
      auto control_cbk = getJointImpedanceControllerCallback();
      std::function<JointVelocities(const RobotState&, Duration)> motion_cbk =
          [this](const RobotState&, Duration period) -> JointVelocities {
        runing_time_ += period.toSec();
        if (!controller_data.impedance_enable.load())
        {
          JointVelocities j({0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
          printf("\nrunJointImpedance finish\n");
          return MotionFinished(j);
        }
        return {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
      };

      bool limit_rate         = false;
      double cutoff_frequency = kDefaultCutoffFrequency;
      current_loop_ptr_       = std::make_unique<ControlLoop<JointVelocities>>(control_cbk, motion_cbk, robot_state_,
                                                                               limit_rate, cutoff_frequency);
      spdlog::info("current_loop_ptr_ set as JointVelocities");
    }
    // spdlog::trace("runJointImpedanceOnce");
    bool cycle_end = current_loop_ptr_->spinOnce();
    // spdlog::trace(robot_state_->tau_J_d.at(0));
    for (auto i = 0; i < 7; ++i)
    {
      data_.tau_impedance.at(i).store(robot_state_->tau_J_d.at(i)); 
    }
    return cycle_end;
  }

  // fan 903，笛卡尔位置控制函数接口，已实现
  void control(std::function<CartesianPose(RobotState&, Duration)> motion_generator_callback)
  {
    control(getCartesianImpedanceControllerCallback(), motion_generator_callback);
  };

  // fan 903，笛卡尔速度控制函数接口，已实现
  void control(std::function<CartesianVelocities(RobotState&, Duration)> motion_generator_callback)
  {
    control(getCartesianImpedanceControllerCallback(), motion_generator_callback);
  };

  // todo 笛卡尔外环位置控制函数，待完成
  void control(std::function<Torques(RobotState&, Duration)> control_callback,
               std::function<CartesianPose(RobotState&, Duration)> motion_generator_callback, bool limit_rate = false,
               double cutoff_frequency = kDefaultCutoffFrequency);

  // todo 笛卡尔外环速度控制函数，待实现
  void control(std::function<Torques(RobotState&, Duration)> control_callback,
               std::function<CartesianVelocities(RobotState&, Duration)> motion_generator_callback,
               bool limit_rate = false, double cutoff_frequency = kDefaultCutoffFrequency);

  void control(std::function<Torques(RobotState&, Duration)> control_callback,
               std::function<JointVelocities(RobotState&, Duration)> motion_generator_callback, bool limit_rate = false,
               double cutoff_frequency = kDefaultCutoffFrequency);

  void setDefaultBehavior();

  void setJointImpedance(const std::array<double, 7>& K_x) noexcept;
  void setJointImpedance(const std::array<double, 7>& K_x, const std::array<double, 7>& D_x) noexcept;
  // fan 903，阻抗参数设置，已实现
  void setCartesianImpedance(const std::array<double, 6>& K_x) noexcept;

  void setEndEffector(const std::array<double, 16>& F_T_EE) noexcept;

  double getJointGravityTorque(int32_t joint_idx) noexcept { return robot_model_->getJointGravityTorque(joint_idx); }

  void updateJoints(const std::array<double, 7>& q) { robot_model_->updateJoints(q); }

 private:
  // fan 笛卡尔位置控制器，已实现
  CartesianPose cartesianPoseMotionGenerator(const RobotState& state, Duration period);

  std::function<CartesianPose(const RobotState&, Duration)> getCartesianPoseMotionGeneratorCallback()
  {
    return
        [this](const RobotState& state, Duration period) { return this->cartesianPoseMotionGenerator(state, period); };
  }

  // todo 笛卡尔速度控制器，待实现
  CartesianVelocities cartesianVelocitiesMotionGenerator(const RobotState& state, Duration period);

  std::function<CartesianVelocities(const RobotState&, Duration)> getCartesianVelocitiesMotionGeneratorCallback()
  {
    return [this](const RobotState& state, Duration period) {
      return this->cartesianVelocitiesMotionGenerator(state, period);
    };
  }

  std::function<Torques(const RobotState&, Duration)> getCartesianImpedanceControllerCallback()
  {
    return
        [this](const RobotState& state, Duration period) { return this->cartesianImpedanceController(state, period); };
  }

  std::function<Torques(RobotState&, Duration)> getJointImpedanceControllerCallback()
  {
    return [this](RobotState& state, Duration period) { return this->jointImpedanceController(state, period); };
  }

  // fan 903，笛卡尔阻抗控制器，已实现
  Torques cartesianImpedanceController(const RobotState& state, Duration period);

  // 关节阻抗控制器
  Torques jointImpedanceController(RobotState& state, Duration period);

  std::string readUrdfFile(const std::string& filepath);  // fan 902，URDF模型加载，已实现

  // fan 903，雅可比计算，已实现
  std::array<double, 42> zeroJacobian(Frame frame, const RobotState& robot_state) const;

  std::array<double, 42> zeroJacobian(Frame frame, const std::array<double, 7>& q, const std::array<double, 16>& F_T_EE,
                                      const std::array<double, 16>& EE_T_K) const;

  // fan 903，末端位置计算，已实现
  void updateEndEffectorPose() { robot_model_->updateEndEffectorPose(*robot_state_); };

  // todo send command
  void sendCommand();

  // RobotModel     *robot_model_      = nullptr;  // fan 预留pinicchio模型
  ControlPDOs* pdos_ = nullptr;
  ControllerData& data_;

  std::unique_ptr<BaseControlLoop> current_loop_ptr_;

  std::unique_ptr<SelfRobotModel> robot_model_;
  std::shared_ptr<RobotState> robot_state_;

  Eigen::Matrix<double, 6, 6> stiffness_;
  Eigen::Matrix<double, 6, 6> damping_;
  std::array<double, 7> k_gains_{};
  std::array<double, 7> d_gains_{};

  double runing_time_{0.0};
  bool is_runing_{false};

  std::mutex control_mutex_;

  Duration start_time_{};
};

}  // namespace controller
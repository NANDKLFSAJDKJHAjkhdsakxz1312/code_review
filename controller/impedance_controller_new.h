#pragma once
#include <Eigen/Dense>
#include <memory>  //std::unique_ptr


#include "controller/controller_data.h"
#include "controller/robot_model_base.h"
#include "controller/robot_state_local.h"
#include "controller/control_types_local.h"

namespace controller {

class ImpedanceControllerNew
{
 public:
  explicit ImpedanceControllerNew(RobotStateLocal& state, std::unique_ptr<RobotModelBase>& robot_model);

  [[nodiscard]] Torques runjointImpedance(Duration period);

  [[nodiscard]] Torques runCartesianImpedance(Duration period);

  bool is_runing_{false};

 protected:
  void init();

  Torques jointImpedanceController(RobotStateLocal& state, Duration period);  // 关节阻抗控制器

  Torques cartesianImpedanceController(const RobotStateLocal& state,
                                       Duration period);                      // 笛卡尔阻抗控制器


 private:
  RobotStateLocal& local_state_;
  std::unique_ptr<RobotModelBase>& robot_model_;



  Eigen::Matrix<double, 6, 6> left_stiffness_;
  Eigen::Matrix<double, 6, 6> left_damping_;
  Eigen::Matrix<double, 6, 6> right_stiffness_;
  Eigen::Matrix<double, 6, 6> right_damping_;

  std::array<double, JOINT_SIZE> joint_k_gains_{0.0};
  std::array<double, JOINT_SIZE> joint_d_gains_{0.0};
};
}  // namespace controller
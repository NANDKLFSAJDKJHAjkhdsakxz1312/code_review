#pragma once

#include <atomic>
#include <deque>

#include "GlobalData.h"
#include "controller/impedance_controller.h"
#include "controller/my_robot_model.h"

namespace controller {

class ZeroForce {
 public:
  ZeroForce();
  ~ZeroForce() = default;
  void updateModelParam();
  void setController(bool cmd);
  void setJointImpedance(bool cmd);
  void setGravityCompensator(bool cmd);
  void setFrictionCompensator(bool cmd);

  void setGravity(int value);
  void setGravity(std::array<double, NUM_OF_JOINTS> values);
  void setFriction(int value);
  void setFriction(std::array<double, NUM_OF_JOINTS> values);

 private:
  void run();
  void runGravityCompensator();
  void runFrictionCompensator();
  void loadParameters();
  void gravityCompensator();               // 重力补偿函数
  void frictionCompensator();              // 零力拖动专用摩擦力补偿函数
  void frictionCompensatorForImpedance();  // 阻抗控制专用摩擦力补偿函数
  void updateModelPosition();

  void startThread();
  void startJointImpedanceThread();

  inline void sendControlCmd();
  inline bool setControlCmd();

 public:
  std::array<std::atomic<double>, NUM_OF_JOINTS> gravity_value_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> friction_value_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> a_g_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> r_x_;
  // std::array<std::atomic<double>, NUM_OF_JOINTS> phi_g_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> fc_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> k_gains_;

  std::array<std::atomic<double>, NUM_OF_JOINTS> p_g_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> p_f_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> p_out_;

  std::array<std::atomic<double>, NUM_OF_JOINTS> impedance_torque_;

  std::atomic<double> b_g{0.0};
  std::atomic<double> fv{0.0};

 private:
  bool impedance_thread_runing_flg_{false};

  std::unique_ptr<SelfRobotModel> model_;
  std::unique_ptr<Controller> controller_;

  std::array<double, 7> current_q_;

  std::atomic<int> friction_compensation_status_{0};  // -1:neg, 0:stop, 1:pos .

  std::atomic<bool> zero_force_drag_enable_{false};
  std::atomic<bool> impedance_controller_enable_{false};
  std::atomic<bool> gravity_compensator_enable_{false};
  std::atomic<bool> friction_compensator_enable_{false};

  std::atomic<double> friction_compensation_coeff_{0};
};

}  // namespace controller
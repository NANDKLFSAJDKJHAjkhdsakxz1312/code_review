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
  void updateModelParam();                                          // 模型参数更新
  void runSinTorque(const double amp, const double freq) noexcept;  // 力矩正弦测试

  [[nodiscard]] bool enableController(bool cmd);
  void enableImpedanceController(bool cmd);
  void enableGravityCompensator(bool cmd);
  void enableFrictionCompensator(bool cmd);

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

  bool startThread();
  void startJointImpedanceThread();

  inline void sendControlCmd();
  inline bool setControlCmd();

 public:
  std::array<std::atomic<double>, NUM_OF_JOINTS> gravity_value_;     // 重力输出
  std::array<std::atomic<double>, NUM_OF_JOINTS> friction_value_;    // 摩擦力输出
  std::array<std::atomic<double>, NUM_OF_JOINTS> impedance_torque_;  // 阻抗输出
  std::array<std::atomic<double>, NUM_OF_JOINTS> m_;                 // 质量
  std::array<std::atomic<double>, NUM_OF_JOINTS> r_x_;               // 质心(x方向)
  // std::array<std::atomic<double>, NUM_OF_JOINTS> phi_g_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> fc_;       // 库仑摩擦力
  std::array<std::atomic<double>, NUM_OF_JOINTS> k_gains_;  // 刚度
  std::array<std::atomic<double>, NUM_OF_JOINTS> d_gains_;  // 阻尼

  std::array<std::atomic<double>, NUM_OF_JOINTS> p_g_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> p_f_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> p_out_;

  std::atomic<double> b_g{0.0};
  std::atomic<double> fv{0.0};

 private:
  // std::unique_ptr<SelfRobotModel> model_;
  std::unique_ptr<Controller> controller_;

  std::array<double, 7> current_q_;

  std::atomic<int> friction_compensation_status_{0};  // -1:neg, 0:stop, 1:pos .

  std::atomic<bool> zero_force_drag_enable_{false};       // 控制器使能标志位
  std::atomic<bool> impedance_controller_enable_{false};  // 阻抗控制使能标志位
  std::atomic<bool> gravity_compensator_enable_{false};   // 重力补偿使能标志位
  std::atomic<bool> friction_compensator_enable_{false};  // 摩擦力补偿使能标志位
  std::atomic<bool> sin_torque_runing_flg_{false};        // 正弦测试使能标志位

  std::atomic<double> friction_compensation_coeff_{0};
};

}  // namespace controller
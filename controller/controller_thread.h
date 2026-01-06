#pragma once

#include <thread>

#include "controller/controller_data.h"
#include "controller/identifier.h"
#include "controller/impedance_controller.h"
#include "controller/my_robot_model.h"
#include "controller/robot_state.h"
#include "controller/zero_force_drag.h"
#include "humanoidrobot.h"
#include "humanoidrobot.h"

namespace controller {

class ControllerThread {
 public:
  explicit ControllerThread(ControllerData& data, RobotState& state);

  ~ControllerThread();

 private:
  void run();
  void not_ready_case();
  void not_enable_case();
  void idel_case();
  void CSP_case();
  void CSV_case();
  void CST_case();
  void updateRobotState();
  void updateModelPosition();

  [[nodiscard]] inline bool checkSignal();
  inline void update();
  inline void sendControlCmd(std::array<double, 7> tau_cmd);

  ControllerData& data_;
  RobotState& robot_state_;

  std::unique_ptr<ZeroForce> zero_force_;
  std::unique_ptr<Identifier> identifier_;
  std::unique_ptr<HumanoidRobot> humanoid_robot_;

  std::unique_ptr<Robot> robot_;
  std::unique_ptr<SelfRobotModel> robot_model_;

  bool cst_test_is_runing_{false};
  static constexpr std::array<double, 7>  TAU_LIMIT{100, 100, 100, 100, 30, 30, 20};
};

}  // namespace controller
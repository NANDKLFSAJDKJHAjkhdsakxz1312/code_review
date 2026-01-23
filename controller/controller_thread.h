#pragma once

#include <thread>
#include <array>
#include <string>
#include <memory>

#include "controller/controller_data.h"
#include "controller/identifier.h"
#include "controller/impedance_controller.h"
#include "controller/robot_model_base.h"
#include "controller/robot_state.h"
#include "controller/zero_force_drag.h"
#include "controller/jog_control.hpp"
#include "controller/return_zero_control.hpp"
#include "humanoidrobot.h"

namespace controller {

class ControllerThread {
 public:
  explicit ControllerThread(ControllerData& data);

  ~ControllerThread();

 private:
  void run();
  void not_ready_case();
  void not_enable_case();
  void CSP_case();
  void CSV_case();
  bool defaultOpBehavior();
  void updateRobotState();
  void setDefaultHRData();
  void resetMission();

  void CST_case();
  [[nodiscard]] const std::array<double, JOINT_SIZE> zeroForceDrag();
  inline void sendTauCmd(std::array<double, JOINT_SIZE>& tau_cmd);

  [[nodiscard]] inline bool checkSignal();
  inline void update();
  std::string readUrdfFile(const std::string& filepath);

  ControllerData& data_;
  RobotState& robot_state_;

  std::unique_ptr<ZeroForce> zero_force_;
  std::unique_ptr<Identifier> identifier_;
  std::unique_ptr<HumanoidRobot> humanoid_robot_;
  std::unique_ptr<JogControl> jog_controller_;
  std::unique_ptr<ReturnZeroControl> return_zero_controller_;

  std::unique_ptr<Robot> robot_;
  std::unique_ptr<RobotModelBase> robot_model_;

  uint print_count = 0;
  bool print_sig = false;

  bool cst_test_is_runing_{false};

  static constexpr std::array<double, JOINT_SIZE>
      TAU_LIMIT{60, 60, 60, 60, 30, 30, 20, 60, 60, 60, 60, 30, 30, 20};  // N*m, (right, left)
  static constexpr double cutoff_frequency_ = 100.0;
  static constexpr double delta_t_           = 0.001;
};

}  // namespace controller
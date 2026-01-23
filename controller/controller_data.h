#pragma once

#include <array>
#include <atomic>

#include "controller/robot_state.h"
#include "humanoidrobot_data.h"
#include "inc/basic_struct.h"
#include "controller/controller_api.h"

namespace controller {
  
constexpr int JOINT_SIZE = 14;

enum MODE { NOT_READY = 0, NOT_ENABLE = 1, IDEL = 2, CSP = 3, CSV = 4, CST = 5 };

enum class CurrentModeLocal { kNotReady, kNotEnable, kCSP, kCSV, kCST, kHoming };

enum class RequsetMode { kCSP, kCSV, kCST };

struct ControllerData {
  struct ArmData {
    std::array<std::atomic<double>, 7> q_zero;
    std::array<std::atomic<double>, 7> q_save;
    std::array<std::atomic<double>, 7> m;                  // 质量
    std::array<std::atomic<double>, 7> r_x;                // 质心(x方向)
    std::array<std::atomic<double>, 7> fc;                 // 库仑摩擦力
    std::array<std::atomic<double>, 7> joint_k_gains;      // 关节刚度
    std::array<std::atomic<double>, 7> joint_d_gains;      // 关节阻尼
    std::array<std::atomic<double>, 7> cartesian_k_gains;  // 关节刚度
    std::array<std::atomic<double>, 7> cartesian_d_gains;  // 关节阻尼
  };

  ArmData left_arm;
  ArmData right_arm;

  std::atomic<bool> model_parameter_is_up_to_data{false};

  // 状态机
  std::atomic<CurrentModeLocal> current_mode{CurrentModeLocal::kNotReady};
  std::atomic<CurrentMission> current_mission{CurrentMission::kUnavailable};
  std::atomic<RobotArmMode> current_arm_mode{RobotArmMode::kDualArm};

  // 信号传递
  std::atomic<bool> start_sig{false};                                // 启动信号
  std::atomic<bool> stop_sig{false};                                 // 停止信号
  std::atomic<bool> enable_sig{false};                               // 上使能信号
  std::atomic<RequsetMode> enable_mode{RequsetMode::kCSP};           // 上使能模式
  std::atomic<bool> enable_sus{false};                               // 上使能返回
  std::atomic<bool> disable_flg{false};                              // 下使能信号
  std::atomic<JointSelect> jog_joint{JointSelect::kLeftJoint7};      // 点动关节索引
  std::atomic<Direction> jog_direction{Direction::kForward};         // 点动方向
  std::atomic<std::chrono::steady_clock::time_point> jog_last_call;  // 点动时间
  std::atomic<bool> homing_request{false};
  std::atomic<bool> homing_success{true};

  std::atomic<bool> is_ready_for_enable{false};

  std::atomic<bool> controller_error_flg{false};
  std::atomic<bool> controller_end_flg{false};
  std::atomic<bool> gravity_compensator_enable{false};
  std::atomic<bool> friction_compensator_enable{false};

  std::atomic<bool> zero_force_drag_enable{false};
  std::atomic<bool> impedance_enable{false};
  std::atomic<bool> cartesian_impedance_enable{false};
  std::atomic<bool> tau_g_enable{false};
  std::atomic<bool> tau_f_enable{false};
  std::atomic<bool> return_to_zero_flg{false};

  std::atomic<bool> cst_test_enable{false};
  std::atomic<bool> cst_test_is_runing{false};
  std::atomic<double> cst_test_amp{0.0};
  std::atomic<double> cst_test_freq{0.0};
  std::atomic<int> cst_test_joint{0};

  std::atomic<int> cst_enable_status_{0};

  std::array<std::atomic<double>, JOINT_SIZE> tau_impedance{0.0};
  std::array<std::atomic<double>, JOINT_SIZE> tau_gravity{0.0};
  std::array<std::atomic<double>, JOINT_SIZE> tau_friction{0.0};
  std::array<std::atomic<double>, JOINT_SIZE> tau_test{0.0};

  std::shared_ptr<JointPositionsFunction> joint_positions_callback_;
  std::shared_ptr<TorquesFunction> torques_callback_;


  HumanoidRobotData hr_data;

  RobotState state;
};
}  // namespace controller
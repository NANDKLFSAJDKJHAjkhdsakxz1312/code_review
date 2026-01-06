#pragma once

#include <array>
#include <array>
#include <atomic>

#include "inc/basic_struct.h"

namespace controller {
enum MODE { NOT_READY = 0, NOT_ENABLE = 1, IDEL = 2, CSP = 3, CSV = 4, CST = 5 };
  enum class CurrentState {IDEL=0, ENABLED=1, DISABLED=2};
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


  std::atomic<CurrentState> current_state{CurrentState::IDEL};

  std::array<std::atomic<double>, NUM_OF_JOINTS> q_zero;
  std::array<std::atomic<double>, NUM_OF_JOINTS> q_save;
  std::array<std::atomic<double>, NUM_OF_JOINTS> m;        // 质量
  std::array<std::atomic<double>, NUM_OF_JOINTS> r_x;      // 质心(x方向)
  std::array<std::atomic<double>, NUM_OF_JOINTS> fc;       // 库仑摩擦力
  std::array<std::atomic<double>, NUM_OF_JOINTS> k_gains;  // 刚度
  std::array<std::atomic<double>, NUM_OF_JOINTS> d_gains;  // 阻尼
  std::atomic<bool> model_parameter_is_up_to_data{false};

  std::atomic<bool> start_sig{false};
  std::atomic<bool> stop_sig{false};
  std::atomic<bool> is_ready_for_enable{false};
  std::atomic<int> current_mode{0};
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

  std::array<std::atomic<double>, 7> tau_impedance{0.0};
  std::array<std::atomic<double>, 7> tau_gravity{0.0};
  std::array<std::atomic<double>, 7> tau_friction{0.0};
  std::array<std::atomic<double>, 7> tau_test{0.0};

  struct RealtimeData {
    bool has_data     = false;
    long long time_ms = 0;

    std::array<double, NUM_OF_JOINTS> q;
    std::array<double, NUM_OF_JOINTS> dq;
    // std::array<double, 7> ddq;
    std::array<double, NUM_OF_JOINTS> tau;
    std::array<double, NUM_OF_JOINTS> tau_motor;

    std::array<double, 16> O_T_EE;
  };

  std::array<RealtimeData, 2> data_buffers;
  std::atomic<int> current_data_buffer = 0;

  struct ControlCmd {
    std::array<double, NUM_OF_JOINTS> tau_cmd;
    std::array<double, NUM_OF_JOINTS> q_d;
  };

  std::array<ControlCmd, 2> control_cmd;
  std::atomic<int> current_control_cmd;
};

extern ControllerData controller_data;

}  // namespace controller
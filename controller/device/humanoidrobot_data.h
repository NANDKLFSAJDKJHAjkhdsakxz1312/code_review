#pragma once

#include <array>
#include <atomic>

static const size_t NUM_OF_DUAL_ARMS_JOINTS = 14;

struct HumanoidRobotData {
  enum class ControlType { kNotEnable, kCSP, kCSV, kCST, kHoming };

  enum class CurrentArmMode { kDualArm, kLeftArmOnly, kRightArmOnly };
  
  struct RealtimeData {
    bool has_data     = false;
    long long time_ms = 0;

    std::array<double, NUM_OF_DUAL_ARMS_JOINTS> q;
    std::array<double, NUM_OF_DUAL_ARMS_JOINTS> dq;
    std::array<double, NUM_OF_DUAL_ARMS_JOINTS> ddq;
    std::array<double, NUM_OF_DUAL_ARMS_JOINTS> tau;
    std::array<double, NUM_OF_DUAL_ARMS_JOINTS> tau_motor;

    std::array<bool, NUM_OF_DUAL_ARMS_JOINTS> is_joint_overrun;
    std::array<uint16_t, NUM_OF_DUAL_ARMS_JOINTS> status_words;
    std::array<int8_t, NUM_OF_DUAL_ARMS_JOINTS> mode_of_operation;
  };


  struct ControlCmd {
    std::array<double, NUM_OF_DUAL_ARMS_JOINTS> tau_d;
    std::array<double, NUM_OF_DUAL_ARMS_JOINTS> q_d;
    std::array<double, NUM_OF_DUAL_ARMS_JOINTS> dq_d;
  };

  struct StateCmd{
    std::atomic<bool> enable_req{false};
    std::atomic<ControlType> control_type{ControlType::kNotEnable};
    std::atomic<bool> hardware_ready{false};
    std::atomic<CurrentArmMode> current_arm_mode{CurrentArmMode::kDualArm};
  }state_cmd;

  std::array<RealtimeData, 2> data_buffers;
  std::atomic<int> current_data_buffer;

  std::array<ControlCmd, 2> control_cmd;
  std::atomic<int> current_control_cmd;
};
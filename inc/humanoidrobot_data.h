#pragma once

#include <array>
#include <atomic>

struct HumanoidRobotData {

  enum class ControlType{ kNotEnable, kCSP, kCSV, kCST, kHoming };

  struct RealtimeData {
    bool has_data     = false;
    long long time_ms = 0;

    std::array<double, 14> q;
    std::array<double, 14> dq;
    std::array<double, 14> ddq;
    std::array<double, 14> tau;
    std::array<double, 14> tau_motor;
  };

  struct ControlCmd {
    ControlType control_type{ControlType::kNotEnable};
    std::array<double, 14> tau_d;
    std::array<double, 14> q_d;
    std::array<double, 14> dq_d;
  };

  bool allow_enable{false};

  std::array<RealtimeData, 2> data_buffers;
  std::atomic<int> current_data_buffer;

  std::array<ControlCmd, 2> control_cmd;
  std::atomic<int> current_control_cmd;
};
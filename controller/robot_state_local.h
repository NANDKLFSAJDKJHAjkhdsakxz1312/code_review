#pragma once

#include "include/robot_state.h"

#include <algorithm> // std::copy_n

namespace controller {

enum class CurrentModeLocal { kNotReady, kNotEnable, kCSP, kCSV, kCST, kHoming };
struct RobotStateLocal : public RobotState
{
  CurrentModeLocal current_mode_local{CurrentModeLocal::kNotReady};

  bool impedance_enable{false};
  std::array<double, 14> tau_impedance{0.0};
  std::array<double, 14> target_q{0.0};

  [[nodiscard]] std::array<double, 14> getCurrentPos()
  {
    std::array<double, 14> q;
    std::copy_n(left_arm.q.begin(), 7, q.begin());
    std::copy_n(right_arm.q.begin(), 7, q.begin() + 7);
    return q;
  }
};

}  // namespace controller
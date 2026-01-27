#pragma once

#include <spdlog/spdlog.h>

#include <array>
#include <atomic>

#include "controller/robot_state_local.h"

namespace controller {

class JogControl
{
 public:
  explicit JogControl(RobotStateLocal& state) : local_state_(state) {}
  ~JogControl() = default;

  std::array<double, JOINT_SIZE> move(JointSelect joint, Direction dir)
  {
    constexpr double speed_rad_s = 10;      // rad/s
    constexpr double call_freq   = 1000.0;  // 调用频率
    constexpr double offset      = speed_rad_s / call_freq;

    pos_cmd_ = local_state_.getCurrentPos();

    int joint_idx = static_cast<int>(joint);

    double step = 0.0;
    switch (dir)
    {
      case Direction::kForward:
        step = offset;
        break;
      case Direction::kReverse:
        step = -offset;
        break;
      case Direction::kStop:
        step = 0.0;
        break;
    }

    pos_cmd_[joint_idx] += step;

    return pos_cmd_;
  }

  RobotStateLocal& local_state_;
  std::array<double, JOINT_SIZE> pos_cmd_{0.0};
  uint print_count = 0;
};

}  // namespace controller
#pragma once

#include <controller/control_types.h>  // Torques
#include <controller/duration.h>       // Duration
#include <controller/robot_state.h>    // RobotState
#include "controller/my_control_types.h"

#include <cmath>
#include <functional>

namespace controller {

template <typename T>
class ControlLoop {
 public:
  using ControlCallback         = std::function<Torques(const RobotState &, Duration)>;
  using MotionGeneratorCallback = std::function<T(const RobotState &, Duration)>;

  ControlLoop(ControlPDOs *pdos, ControlCallback control_callback, MotionGeneratorCallback motion_callback,
              bool limit_rate, double cutoff_frequency);

  void run();

 protected:
  bool spinControl(const RobotState &robot_state, Duration time_step);
  bool spinMotion(RobotState &robot_state, Duration time_step);

 private:
  // RobotControl& robot_;
  ControlPDOs       *pdos_ = nullptr;
  const MotionGeneratorCallback motion_callback_;
  const ControlCallback         control_callback_;

  const bool   limit_rate_       = false;
  const double cutoff_frequency_ = 100.0;
  uint32_t     motion_id_        = 0;

  void convertMotion(const T &motion, RobotState &robot_state);

  bool initialized_filter_{false};
};

}  // namespace controller

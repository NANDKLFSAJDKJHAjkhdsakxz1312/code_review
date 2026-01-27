#pragma once

#include <controller/control_types_local.h>  // Torques
#include <controller/include/duration.h>       // Duration
#include <controller/robot_state_local.h>    // RobotState
#include "controller/my_control_types.h"
#include "controller/controller_data.h"

#include <cmath>
#include <functional>
#include <memory>

namespace controller {

// ControlLoop 基类
class BaseControlLoop {
public:
    virtual ~BaseControlLoop() = default;
    virtual bool spinOnce() = 0;
};

template <typename T>
class ControlLoop : public BaseControlLoop{
 public:
  using ControlCallback         = std::function<Torques(RobotStateLocal &, Duration)>;
  using MotionGeneratorCallback = std::function<T(RobotStateLocal &, Duration)>;

  ControlLoop(ControlCallback control_callback, MotionGeneratorCallback motion_callback,
              RobotStateLocal& state, bool limit_rate, double cutoff_frequency);

  void run();

  bool spinOnce() override;

 protected:
  bool spinControl(RobotStateLocal &robot_state, Duration time_step);
  bool spinMotion(RobotStateLocal &robot_state, Duration time_step);

 private:
  // ControllerData& data_;
  RobotStateLocal& local_state_;
  const MotionGeneratorCallback motion_callback_;
  const ControlCallback         control_callback_;

  const bool   limit_rate_       = false;
  const double cutoff_frequency_ = 100.0;
  uint32_t     motion_id_        = 0;
  bool is_inited_{false};
  std::chrono::steady_clock::time_point start_time_;
  Duration previous_time_{};

  void convertMotion(const T &motion, RobotStateLocal &robot_state);

  bool initialized_filter_{false};
};

}  // namespace controller

#pragma once
#include <thread>

#include "controller/controller_data.h"
#include "controller/controller_thread.h"
#include "controller/robot_state.h"
#include "controller/controller_interface.hpp"

namespace controller {

class Controller{
 public:
  
  explicit Controller(ControllerData& data)
  {
    if (thread_running_) { return; }
    control_thread_ = std::thread([this, &data]() 
    { ControllerThread controller(data, robot_state_); });
    control_thread_.detach();
    thread_running_.store(true);
  }

  Controller(const Controller&)            = delete;
  Controller& operator=(const Controller&) = delete;

  const bool isThreadRunning() const { return thread_running_; }
  const MODE currentControlMode() const {return MODE::IDEL;}// TODO

  // const RobotState& getRobotState(){}

  bool setControlMode(); //TODO

 private:
  std::thread control_thread_;
  std::atomic<bool> thread_running_{false};

  RobotState robot_state_;
};

}  // namespace controller
#pragma once

#include <thread>

#include "controller/identifier.h"
#include "controller/impedance_controller.h"
#include "controller/robot_state.h"
#include "controller/zero_force_drag.h"
#include "controller/my_robot_model.h"
#include "controller/controller_data.h"

namespace controller {

class ControllerThread {
 public:
  explicit ControllerThread(ControllerData &data)
      : data_(data),
        zero_force_(std::make_unique<ZeroForce>(data)),
        robot_model_(std::make_unique<SelfRobotModel>(data))
  {
    run();
  }

  ~ControllerThread();

 private:
  void run();
  void updateRobotState();
  void updateModelPosition();

  [[nodiscard]] inline bool checkSignal();
  inline void update();
  inline void sendControlCmd(std::array<double, 7> tau_cmd);

  ControllerData &data_;
  RobotState robot_state_;

  std::unique_ptr<ZeroForce> zero_force_;
  std::unique_ptr<Controller> controller_;
  std::unique_ptr<Identifier> identifier_;
  std::unique_ptr<SelfRobotModel> robot_model_;

  bool cst_test_is_runing_{false};
};

class ControllerInterface {
 public:
  explicit ControllerInterface(ControllerData &data)
  {
    if (thread_running_)
    {
      return;
    }
    control_thread_ = std::thread([&data]() { ControllerThread controller(data); });
    control_thread_.detach();
    thread_running_.store(true);
  }

  // 禁止拷贝
  ControllerInterface(const ControllerInterface &)            = delete;
  ControllerInterface &operator=(const ControllerInterface &) = delete;

  const bool isThreadRunning() const { return thread_running_; }

 private:
  std::thread control_thread_;
  std::atomic<bool> thread_running_{false};
};

}  // namespace controller
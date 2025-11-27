#pragma once

#include <atomic>
#include <deque>

#include "GlobalData.h"
#include "controller/my_robot_model.h"
#include "controller/impedance_controller.h"

namespace controller {

class ZeroForce {
 public:
  ZeroForce();
  ~ZeroForce() = default;
  void updateModelParam();
  void startThread();
  void startJointImpedanceThread();

  inline void setGravity(int value)
  {
    for (auto &g : gravity_value_)
    {
      g.store(value);
    }
  }

  inline void setGravity(std::array<double, NUM_OF_JOINTS> values)
  {
    for (auto i = 0; i < NUM_OF_JOINTS; ++i)
    {
      gravity_value_.at(i).store(values.at(i));
    }
  }

  inline void setFriction(int value)
  {
    for (auto &f : friction_value_)
    {
      f.store(value);
    }
  }

  inline void setFriction(std::array<double, NUM_OF_JOINTS> values)
  {
    for (auto i = 0; i < NUM_OF_JOINTS; ++i)
    {
      friction_value_.at(i).store(values.at(i));
    }
  }

  std::atomic<bool> zero_force_drag_enable_{false};
  std::atomic<bool> gravity_compensator_enable_{false};
  std::atomic<bool> friction_compensator_enable_{false};

  std::array<std::atomic<double>, NUM_OF_JOINTS> gravity_value_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> friction_value_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> a_g_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> r_x_;
  // std::array<std::atomic<double>, NUM_OF_JOINTS> phi_g_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> fc_;

  std::array<std::atomic<double>, NUM_OF_JOINTS> p_g_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> p_f_;
  std::array<std::atomic<double>, NUM_OF_JOINTS> p_out_;

  std::atomic<double> b_g{0.0};
  std::atomic<double> fv{0.0};

 private:
  void run();
  void loadParameters();
  void gravityCompensator();
  void frictionCompensator();

  inline void sendControlCmd();

  void setGravityCompensator();
  void setFrictionCompensator();

  inline bool setControlCmd();

  void updateModelPosition();

  std::atomic<bool> impedance_enabled_ = false;
  std::array<double, 7>                  current_q_;

  static constexpr std::array<double, 7> q_offset_{0.337, 5.703, 1.549, 4.699, 4.762, 1.605, 6.128};

  void updateTauDeque(std::array<std::deque<double>, NUM_OF_JOINTS> &tau_deque, int &delay_count);

  std::atomic<int>    friction_compensation_status_{0};  // -1:neg, 0:stop, 1:pos .
  std::atomic<double> friction_compensation_coeff_{0};

  std::unique_ptr<SelfRobotModel> model_;
  std::unique_ptr<Controller> controller_;
};

}  // namespace controller
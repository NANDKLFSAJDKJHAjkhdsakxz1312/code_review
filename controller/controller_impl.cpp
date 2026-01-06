#include "controller/controller_impl.h"

#include <spdlog/spdlog.h>

#include "controller/controller_api.h"

namespace controller {

[[nodiscard]] std::unique_ptr<ControllerInterface> createController()
{
  return std::make_unique<Controller>();
}

// 外部构造，使用类内ControllerData
Controller::Controller()
{
  if (thread_running_) { return; }
  control_thread_ = std::thread([this]() { ControllerThread controller(data_, robot_state_); });
  control_thread_.detach();
  thread_running_.store(true);
}

// 内部构造，使用引用ControllerData
Controller::Controller(ControllerData& data)
{
  if (thread_running_) { return; }
  control_thread_ = std::thread([this, &data]() { ControllerThread controller(data, robot_state_); });
  control_thread_.detach();
  thread_running_.store(true);
}

inline const bool Controller::checkIdel() const
{
  if (data_.current_state.load() == CurrentState::IDEL) { return true; }
  else
  {
    return false;
  }
}

void Controller::quit()
{
  data_.controller_end_flg.store(true);
}

void Controller::start()
{
  if (data_.current_mode.load() == MODE::NOT_READY)
  {
    data_.start_sig.store(true);
    spdlog::info("启动信号已发送");
  }
  else
  {
    spdlog::warn("已启动，请勿重复发送启动信号");
  }
}

void Controller::stop()
{
  if (data_.current_mode.load() != MODE::NOT_READY)
  {
    data_.stop_sig.store(true);
    spdlog::info("停止信号已发送");
  }
  else
  {
    spdlog::warn("已停止，请勿重复发送停止信号");
  }
}

void Controller::enable(const OperationMode mode)
{
  auto current_mode = data_.current_mode.load();
  if (current_mode == MODE::NOT_READY) { spdlog::warn("当前任务未启动"); }
  else if (current_mode == MODE::NOT_ENABLE)
  {
    if (mode == OperationMode::kCSP) {}
    else if (mode == OperationMode::kCST) {}
  }
  else
  {
    spdlog::warn("已使能，请勿重复使能");
  }
}

void Controller::disable() {}

void Controller::setZeroPosition() {}

void Controller::setEndEffector() {}

void Controller::setDistanceBetweenArm(const double dis) {}

void Controller::setCollisionBehavior() {}

void Controller::setJointImpedance(const std::array<double, 7>& K_x)
{
  for (auto i = 0; i < 7; ++i)
  {
    data_.left_arm.joint_k_gains.at(i)  = K_x.at(i);
    data_.right_arm.joint_k_gains.at(i) = K_x.at(i);
  }
}

void Controller::setJointImpedance(const std::array<double, 7>& K_x, const std::array<double, 7>& D_x)
{
  for (auto i = 0; i < 7; ++i)
  {
    data_.left_arm.joint_k_gains.at(i)  = K_x.at(i);
    data_.left_arm.joint_d_gains.at(i)  = D_x.at(i);
    data_.right_arm.joint_k_gains.at(i) = K_x.at(i);
    data_.right_arm.joint_d_gains.at(i) = D_x.at(i);
  }
}

void Controller::setCartesianImpedance(const std::array<double, 6>& K_x)
{
  for (auto i = 0; i < 6; ++i)
  {
    data_.left_arm.cartesian_k_gains.at(i)  = K_x.at(i);
    data_.right_arm.cartesian_d_gains.at(i) = K_x.at(i);
  }
}

void Controller::setCartesianImpedance(const std::array<double, 6>& K_x, const std::array<double, 6>& D_x)
{
  for (auto i = 0; i < 6; ++i)
  {
    data_.left_arm.cartesian_k_gains.at(i)  = K_x.at(i);
    data_.left_arm.cartesian_d_gains.at(i)  = D_x.at(i);
    data_.right_arm.cartesian_k_gains.at(i) = K_x.at(i);
    data_.right_arm.cartesian_d_gains.at(i) = D_x.at(i);
  }
}

const bool Controller::runCycleJointMotion(JointPositionsFunction motion_generator_callback)
{
  return false;
}

const bool Controller::runCycleJointVelocities(JointVelocitiesFunction vel_generator_callback)
{
  return false;
}

const bool Controller::runCycleForce(TorquesFunction control_callback)
{
  return false;
}

const bool Controller::runTargetJointMotion(const std::array<double, 7> q_goal, const double vel)
{
  if (!checkIdel()) { return false; }
  return true;
}

const bool Controller::runZeroForceDrag()
{
  if (!checkIdel()) { return false; }
  return true;
}

const bool Controller::runJointImpedance()
{
  if (!checkIdel()) { return false; }

  data_.impedance_enable.store(true);
  return true;
}

const bool Controller::runCartesianImpedance()
{
  if (!checkIdel()) { return false; }

  data_.cartesian_impedance_enable.store(true);
  return true;
}

const bool Controller::returnToZero()
{
  if (!checkIdel()) { return false; }

  data_.return_to_zero_flg.store(true);
  return true;
}

const bool Controller::playTraj()
{
  if (!checkIdel()) { return false; }
  return true;
}

}  // namespace controller

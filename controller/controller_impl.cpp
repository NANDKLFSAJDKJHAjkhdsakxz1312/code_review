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
  control_thread_ = std::thread([this]() { ControllerThread controller(data_); });
  control_thread_.detach();
  thread_running_.store(true);
}

// 内部构造，使用引用ControllerData
Controller::Controller(ControllerData& data)
{
  if (thread_running_) { return; }
  control_thread_ = std::thread([this, &data]() { ControllerThread controller(data_); });
  control_thread_.detach();
  thread_running_.store(true);
}

inline const bool Controller::checkIdel() const
{
  if (data_.current_state.load() == ControllerState::kIdle) { return true; }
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
  if (data_.current_mode.load() == CurrentMode::kNotReady)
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
  if (data_.current_mode.load() != CurrentMode::kNotReady)
  {
    data_.stop_sig.store(true);
    spdlog::info("停止信号已发送");
  }
  else
  {
    spdlog::warn("已停止，请勿重复发送停止信号");
  }
}

bool Controller::enable(const OperationMode mode)
{
  auto main_case = [&]() {
    data_.enable_sig.store(true);
    if (mode == OperationMode::kCSP) { data_.enable_mode.store(RequsetMode::kCSP); }
    else if (mode == OperationMode::kCST)
    {
      printf("Controller::enable CST\n");
      data_.enable_mode.store(RequsetMode::kCST);
    }
    else
    {
      spdlog::warn("当前模式不支持");
    }
  };

  data_.enable_sus.store(false);
  auto current_mode = data_.current_mode.load();
  switch (current_mode)
  {
    case CurrentMode::kNotEnable:
      main_case();
      break;

    default:
      spdlog::warn("禁止使能,当前运行模式: {}", static_cast<int>(current_mode));
      break;
  }

  if (!data_.enable_sus.load()) { return false; }
  return true;
}

void Controller::disable()
{
  // printf("current mode: %d\n", static_cast<int>(data_.current_mode.load()));
  auto main_case = [&]() {
    data_.disable_flg.store(true);
    // printf("data_.disable_flg:%d\n", data_.disable_flg.load());
  };

  auto current_mode = data_.current_mode.load();
  switch (current_mode)
  {
    case CurrentMode::kCSP:
      main_case();
      break;

    case CurrentMode::kCSV:
      main_case();
      break;

    case CurrentMode::kCST:
      main_case();
      break;

    default:
      spdlog::warn("运行状态错误，禁止使能");
      break;
  }
}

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

void Controller::jogControl(JointSelect joint, Direction dir)
{
  if (data_.current_mode != CurrentMode::kCSP)
  {
    spdlog::warn("请在CSP模式下使用点动功能!");
    return;
  }
  if (!checkIdel())
  {
    spdlog::warn("其他任务正在运行，禁止点动!");
    return;
  }

  // printf("点动已请求\n");
  data_.jog_sig.store(true);
  data_.jog_joint.store(joint);
  data_.jog_direction.store(dir);
  data_.jog_last_call.store(std::chrono::steady_clock::now());
}

}  // namespace controller

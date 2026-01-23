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
  if (thread_running_)
  {
    return;
  }
  control_thread_ = std::thread([this]() { ControllerThread controller(data_); });
  control_thread_.detach();
  thread_running_.store(true);
}

// 内部构造，使用引用ControllerData
Controller::Controller(ControllerData& data)
{
  if (thread_running_)
  {
    return;
  }
  control_thread_ = std::thread([this, &data]() { ControllerThread controller(data_); });
  control_thread_.detach();
  thread_running_.store(true);
}

inline const bool Controller::checkIdel() const
{
  if (data_.current_mission.load() == CurrentMission::kIdle)
  {
    return true;
  }
  else
  {
    spdlog::warn("非空闲状态，禁止设置");
    return false;
  }
}

void Controller::quit()
{
  data_.controller_end_flg.store(true);
}

void Controller::start(RobotArmMode mode)
{
  if (data_.current_mode.load() == CurrentModeLocal::kNotReady)
  {
    data_.current_arm_mode.store(mode);
    data_.start_sig.store(true);
    data_.state.left_arm  = RobotState::ArmState{};
    data_.state.right_arm = RobotState::ArmState{};

    spdlog::info("启动信号已发送，臂型选择：{}", static_cast<int>(mode));
  }
  else
  {
    spdlog::warn("已启动，请勿重复发送启动信号");
  }
}

void Controller::stop()
{
  if (data_.current_mode.load() != CurrentModeLocal::kNotReady)
  {
    data_.stop_sig.store(true);
    spdlog::info("停止信号已发送");
  }
  else
  {
    spdlog::warn("已停止，请勿重复发送停止信号");
  }
}

bool Controller::enable(const RequestMode mode)
{
  auto main_case = [&]() {
    data_.enable_sig.store(true);
    if (mode == RequestMode::kCSP)
    {
      data_.enable_mode.store(RequsetMode::kCSP);
    }
    else if (mode == RequestMode::kCST)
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
    case CurrentModeLocal::kNotEnable:
      main_case();
      break;

    default:
      spdlog::warn("禁止使能,当前运行模式: {}", static_cast<int>(current_mode));
      break;
  }

  if (!data_.enable_sus.load())
  {
    return false;
  }
  return true;
}

void Controller::disable()
{
  auto main_case = [&]() { data_.disable_flg.store(true); };

  auto current_mode = data_.current_mode.load();
  switch (current_mode)
  {
    default:
      main_case();
      break;
  }
}

void Controller::setZeroPosition()
{
  if (data_.current_mission != CurrentMission::kUnavailable)
  {
    spdlog::warn("运行状态错误，禁止设置零位");
    return;
  }
  auto main_case = [&]() {
    data_.current_mission.store(CurrentMission::kHoming);
    data_.homing_request.store(true);
  };

  auto current_mode = data_.current_mode.load();
  switch (current_mode)
  {
    case CurrentModeLocal::kNotEnable:
      main_case();
      break;

    default:
      spdlog::warn("运行模式错误，禁止设置零位");
      break;
  }
}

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
  if (!checkIdel())
  {
    return false;
  }
  std::atomic_store(&data_.joint_positions_callback_,
                    std::make_shared<JointPositionsFunction>(motion_generator_callback));
  return false;
}

// const bool Controller::runCycleJointVelocities(JointVelocitiesFunction vel_generator_callback)
// {
//   return false;
// }

const bool Controller::runCycleForce(TorquesFunction control_callback)
{
  if (!checkIdel())
  {
    return false;
  }
  std::atomic_store(&data_.torques_callback_, std::make_shared<TorquesFunction>(control_callback));
  return false;
}

// const bool Controller::runTargetJointMotion(const std::array<double, 7> q_goal, const double vel)
// {
//   if (!checkIdel()) { return false; }
//   return true;
// }

const bool Controller::runZeroForceDrag()
{
  if (!checkIdel())
  {
    return false;
  }

  if (data_.current_mode != CurrentModeLocal::kCST)
  {
    spdlog::warn("非CST模式, 禁止使用拖动功能");
    return false;
  }

  data_.current_mission.store(CurrentMission::kDrag);
  data_.state.current_misiion = CurrentMission::kDrag;
  return true;
}

const bool Controller::runJointImpedance()
{
  if (!checkIdel())
  {
    return false;
  }

  data_.impedance_enable.store(true);
  return true;
}

const bool Controller::runCartesianImpedance()
{
  if (!checkIdel())
  {
    return false;
  }

  data_.cartesian_impedance_enable.store(true);
  return true;
}

const bool Controller::returnToZero()
{
  if (!checkIdel())
  {
    return false;
  }

  auto main_case = [&]() {
    // data_.return_to_zero_flg.store(true);
    data_.current_mission.store(CurrentMission::kReturnToZero);
    data_.state.current_misiion = CurrentMission::kReturnToZero;
    printf("returnToZero request\n");
  };

  auto current_mode = data_.current_mode.load();
  switch (current_mode)
  {
    case CurrentModeLocal::kCSP:
      main_case();
      break;

    default:
      spdlog::warn("运行模式错误，禁止设置零位");
      break;
  }

  return true;
}

void Controller::jogControl(JointSelect joint, Direction dir)
{
  if (data_.current_mode != CurrentModeLocal::kCSP)
  {
    spdlog::warn("请在CSP模式下使用点动功能!");
    return;
  }

  auto current_mission = data_.current_mission.load();
  switch (current_mission)
  {
    case CurrentMission::kIdle: {
      if (dir == Direction::kStop)
      {
        spdlog::warn("dir == Direction::kStop");
        break;
      }

      data_.jog_joint.store(joint);
      data_.jog_direction.store(dir);
      data_.current_mission.store(CurrentMission::kJog);
      data_.state.current_misiion = CurrentMission::kJog;
      break;
    }

    case CurrentMission::kJog: {
      if (dir != Direction::kStop)
      {
        spdlog::warn("dir != Direction::kStop");
        break;
      }

      data_.jog_joint.store(joint);
      data_.jog_direction.store(dir);
      data_.current_mission.store(CurrentMission::kIdle);
      data_.state.current_misiion = CurrentMission::kIdle;
      break;
    }

    default:
      break;
  }
}

void Controller::stopCurrentMisiion()
{
  if (data_.current_mission.load() == CurrentMission::kUnavailable)
  {
    return;
  }

  data_.current_mission.store(CurrentMission::kIdle);
  data_.state.current_misiion = CurrentMission::kIdle;
  spdlog::info("任务已停止");
}

}  // namespace controller
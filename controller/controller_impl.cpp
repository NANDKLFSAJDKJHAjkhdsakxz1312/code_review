#include "controller/controller_impl.h"

#include <spdlog/spdlog.h>

#include "controller/include/controller_api.h"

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

void Controller::emergencyStop()
{
  data_.e_stop_sig.store(true);
}

void Controller::start(StartConfig config)
{
  if (data_.current_mode.load() == CurrentModeLocal::kNotReady)
  {
    data_.current_arm_mode.store(config.arm_mode);
    data_.config = config;
    data_.start_sig.store(true);

    spdlog::info("启动信号已发送，臂型选择：{}", static_cast<int>(config.arm_mode));
  }
  else
  {
    spdlog::warn("已启动，请勿重复发送启动信号");
  }
}

void Controller::stop()
{
  if (data_.current_mode.load() == CurrentModeLocal::kNotEnable)
  {
    data_.stop_sig.store(true);
    spdlog::info("停止信号已发送");
  }
  else
  {
    spdlog::warn("当前状态禁止发送停止信号");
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
  auto main_case = [&]() {
    data_.disable_flg.store(true);
    data_.mission_start_sig.store(false);
    data_.cartesian_impedance_enable.store(false);
    data_.joint_impedance_enable.store(false);
  };

  auto current_mode = data_.current_mode.load();
  switch (current_mode)
  {
    case CurrentModeLocal::kCSP:
      main_case();
      break;
    case CurrentModeLocal::kCSV:
      main_case();
      break;
    case CurrentModeLocal::kCST:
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

const bool Controller::runCycleJointMotion(JointPositionsFunction motion_generator_callback)
{
  if (data_.current_mode != CurrentModeLocal::kCSP)
  {
    printf("非CSP模式!!");
    return false;
  }
  if (!checkIdel())
  {
    return false;
  }

  std::atomic_store(&data_.joint_positions_callback_,
                    std::make_shared<JointPositionsFunction>(motion_generator_callback));

  data_.mission_start_sig.store(true);
  data_.current_mission.store(CurrentMission::kUserCSP);

  data_.user_csp_sig.store(true);
  return true;
}

// const bool Controller::runCycleJointVelocities(JointVelocitiesFunction vel_generator_callback)
// {
//   return false;
// }

const bool Controller::runCycleTorque(TorquesFunction control_callback)
{
  if (data_.current_mode != CurrentModeLocal::kCST)
  {
    printf("非CST模式!!");
    return false;
  }
  if (!checkIdel())
  {
    return false;
  }
  std::atomic_store(&data_.torques_callback_, std::make_shared<TorquesFunction>(control_callback));

  data_.mission_start_sig.store(true);
  data_.current_mission.store(CurrentMission::kUserCST);

  data_.user_cst_sig.store(true);
  return true;
}

// const bool Controller::runTargetJointMotion(const std::array<double, 7> q_goal, const double vel)
// {
//   if (!checkIdel()) { return false; }
//   return true;
// }

const void Controller::setZeroForceDrag(bool status)
{
  data_.zero_force_drag_enable.store(status);
}

const bool Controller::runJointImpedance(const JointImpedanceParameter& p)
{
  const auto current_mission = data_.current_mission.load();
  if (current_mission != CurrentMission::kIdle && current_mission != CurrentMission::kDrag)
  {
    spdlog::warn("非空闲/拖动状态，禁止设置");
    return false;
  }

  data_.left_arm.joint_k_gains  = p.left_arm_stiffness;   // 刚度 → k_gains
  data_.left_arm.joint_d_gains  = p.left_arm_damping;     // 阻尼 → d_gains
  data_.right_arm.joint_k_gains = p.right_arm_stiffness;  // 刚度 → k_gains
  data_.right_arm.joint_d_gains = p.right_arm_damping;    // 阻尼 → d_gains

  data_.mission_start_sig.store(true);
  data_.current_mission.store(CurrentMission::kJointImpedance);

  return true;
}

const bool Controller::runCartesianImpedance(const CartesianImpedanceParameter& p)
{
  const auto current_mission = data_.current_mission.load();
  if (current_mission != CurrentMission::kIdle && current_mission != CurrentMission::kDrag)
  {
    spdlog::warn("非空闲/拖动状态，禁止设置");
    return false;
  }

  data_.left_arm.stiffness  = p.left_arm_stiffness;   // 刚度 → k_gains
  data_.left_arm.damping    = p.left_arm_damping;     // 阻尼 → d_gains
  data_.right_arm.stiffness = p.right_arm_stiffness;  // 刚度 → k_gains
  data_.right_arm.damping   = p.right_arm_damping;    // 阻尼 → d_gains

  data_.mission_start_sig.store(true);
  data_.current_mission.store(CurrentMission::kCartImpedance);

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
  data_.stop_mission_sig.store(true);
}

const RobotState& Controller::getRobotState()
{
  if (data_.e_stop_sig.load())
  {
    state_                 = RobotState{};
    state_.current_mode    = CurrentMode::kOther;
    state_.current_mission = CurrentMission::kUnavailable;
    state_.current_errors  = RobotError::kEmergencyStop;
    return state_;
  }
  data_.ui_bridge_.read(state_);
  auto current_mode = data_.current_mode.load();
  switch (current_mode)
  {
    // enum class CurrentMode { kNotStart, kNotEnable, kCSP, kCST };
    // CurrentModeLocal::kNotReady, kNotEnable, kCSP, kCSV, kCST, kHoming
    case CurrentModeLocal::kNotReady:
      state_.current_mode = CurrentMode::kNotStart;
      break;

    case CurrentModeLocal::kNotEnable:
      state_.current_mode = CurrentMode::kNotEnable;
      break;

    case CurrentModeLocal::kCSP:
      state_.current_mode = CurrentMode::kCSP;
      break;

    case CurrentModeLocal::kCST:

      state_.current_mode = CurrentMode::kCST;
      break;

    default:
      state_.current_mode = CurrentMode::kOther;
      break;
  }
  return state_;
}  // G1

}  // namespace controller
#include "robot_fsm.h"

// === 常量定义 ===
const std::vector<uint16_t> RobotFSM::ENABLE_SEQUENCE_Ti5 =
    {0x0080, 0x0006, 0x0086, 0x0086, 0x0006, 0x0007, 0x000F, 0x001F};

const std::vector<uint16_t> RobotFSM::ENABLE_SEQUENCE_SELF = {0x0080, 0x0006, 0x0007, 0x000F};

const uint16_t RobotFSM::DISABLE_TI5_MODULE  = 0x0040;
const uint16_t RobotFSM::DISABLE_SELF_MODULE = 0x0002;

RobotFSM::RobotFSM(DeviceManager* device_manager) : dm_(device_manager)
{
  reset();
}

void RobotFSM::reset()
{
  current_state_   = FsmState::IDLE;
  current_op_mode_ = 0;
  reset_counters();
}

void RobotFSM::reset_counters()
{
  state_timer_   = 0;
  sequence_step_ = 0;
  // Homing 变量重置
  homing_sequence_step_ = 0;
  homing_joint_index_   = 0;
}

// =============================================================
// 主循环 Update
// =============================================================
void RobotFSM::update(const FsmCommand& cmd)
{
  check_transitions(cmd);
  run_state_actions(cmd);
}

// =============================================================
// 1. 状态跳转检查 (Check Transitions)
// =============================================================
void RobotFSM::check_transitions(const FsmCommand& cmd)
{
  // 1. 全局最高优先级：下使能/急停
  if (cmd.disable_req)
  {
    if (current_state_ != FsmState::IDLE && current_state_ != FsmState::DISABLING)
    {
      spdlog::info("FSM: Disable Requested. Switching to DISABLING.");
      current_state_ = FsmState::DISABLING;
      reset_counters();
      return;
    }
  }

  // 2. 状态机内部跳转
  switch (current_state_)
  {
    case FsmState::IDLE:
      if (cmd.enable_req)
      {
        if (is_hardware_ready())
        {
          spdlog::info("FSM: Enable Requested. Switching to ENABLING.");
          current_state_ = FsmState::ENABLING;
          reset_counters();
        }
        else
        {
          // 可以在这里做降频日志，避免刷屏
          static int log_cnt = 0;
          if (log_cnt++ % 1000 == 0) spdlog::warn("FSM: Hardware not ready, ignoring enable request.");
        }
      }
      break;

    case FsmState::ACTIVE:
      // Active 状态下不再跳转到 HOMING 状态
      // 而是停留在 ACTIVE，由 run_state_actions 根据 operation_mode 决定行为
      break;

    case FsmState::ERROR:
      if (cmd.reset_err_req)
      {
        // 添加复位逻辑
      }
      break;

    default:
      break;
  }
}

// =============================================================
// 2. 状态动作执行 (Run Actions)
// =============================================================
void RobotFSM::run_state_actions(const FsmCommand& cmd)
{
  switch (current_state_)
  {
    case FsmState::IDLE:
      action_idle();
      break;
    case FsmState::ENABLING:
      action_enabling(cmd);
      break;
    case FsmState::ACTIVE:
      action_active(cmd);  // 核心：在这里分发 CSP 或 Homing
      break;
    case FsmState::DISABLING:
      action_disabling();
      break;
    case FsmState::ERROR:
      action_error();
      break;
  }
}

// =============================================================
// 具体逻辑实现
// =============================================================

void RobotFSM::action_idle()
{
  // 待机，发送全0或保持静默
}

void RobotFSM::action_enabling(const FsmCommand& cmd)
{
  // 降频执行
  state_timer_++;
  if (state_timer_ % 20 != 0) return;

  JointBrand brand = dm_->getJointManager().getPrimaryBrand();
  const std::vector<uint16_t>* seq =
      (brand == JointBrand::TI5) ? &ENABLE_SEQUENCE_Ti5 : &ENABLE_SEQUENCE_SELF;

  // --- 序列结束检查 ---
  if (sequence_step_ >= seq->size())
  {
    spdlog::info("FSM: Enable Sequence Complete. Entering ACTIVE with Mode {}.", cmd.operation_mode);

    // [关键] 进入 Active 前，初始化模式和状态
    set_operation_mode(static_cast<int8_t>(cmd.operation_mode));

    // 强制重置 Homing 逻辑变量，确保如果是 Homing 模式能从头开始
    homing_sequence_step_ = 0;
    homing_joint_index_   = 0;

    // 辅助动作
    dm_->getJointManager().forEachJoint([&](Joint& joint, size_t index) {
      joint.is_enabled = true;
      if (joint.brand == JointBrand::SELF &&
          cmd.operation_mode != OP_MODE::Homing /*Homing*/)  // 这里用宏定义更好
      {
        dm_->getJointManager().unlockBrake(index);
      }
    });
    helper_hand_enable();

    current_state_ = FsmState::ACTIVE;
    return;
  }

  // --- 执行序列 ---
  uint16_t cw = (*seq)[sequence_step_];
  dm_->getJointManager().setControlWord(cw);

  // 锁当前位置防止飞车
  dm_->getJointManager().forEachJoint(
      [&](Joint& joint, size_t index) { dm_->getJointManager().fixActualPosition(static_cast<int>(index)); });

  sequence_step_++;
}

// =============================================================
// [核心重构] Active 状态：模式调度器
// =============================================================
void RobotFSM::action_active(const FsmCommand& cmd)
{
  int8_t target_mode = static_cast<int8_t>(cmd.operation_mode);

  // 1. 模式守卫 (Mode Guard): 检测模式变化
  if (target_mode != current_op_mode_)
  {
    spdlog::info("FSM [Active]: Switching Mode {} -> {}", current_op_mode_, target_mode);

    // 下发新的 0x6060
    set_operation_mode(target_mode);

    // [重要] 切换模式时，重置子任务的逻辑计数器
    homing_sequence_step_ = 0;
    homing_joint_index_   = 0;

    // [可选] 可以在切换瞬间发送 0x0F，确保 ControlWord 状态干净
    // dm_->getJointManager().setControlWord(0x0F);
  }

  // 2. 根据当前确认的模式，分发任务
  switch (current_op_mode_)
  {
    case 0x06:  // Homing Mode
      action_active_homing();
      break;

    case 0x08:  // CSP
    case 0x09:  // CSV
    case 0x0A:  // CST
      action_active_running();
      break;

    default:
      // 未知模式，保持 Enabled (ControlWord = 0x0F)
      dm_->getJointManager().setControlWord(0x0F);
      break;
  }
}

// --- Active 子任务: 回零 (SDO + 触发) ---
void RobotFSM::action_active_homing()
{
  // 使用 homing_sequence_step_ 确保有序执行

  // Step 0: 确保 ControlWord 为 0x0F (Enable, Homing Bit 4 = 0)
  // 这是为了制造 Bit 4 的上升沿 (Rising Edge)
  if (homing_sequence_step_ == 0)
  {
    dm_->getJointManager().setControlWord(0x0F);
    homing_sequence_step_++;
    return;  // 等待下一个周期
  }

  // Step 1: 执行 SDO 配置 (非阻塞)
  if (homing_sequence_step_ == 1)
  {
    int num_joints = dm_->getJointManager().getJointCount();

    if (homing_joint_index_ >= num_joints)
    {
      // 所有关节 SDO 配置完成
      homing_sequence_step_++;
      return;
    }

    auto joint = dm_->getJointManager().getJointById(homing_joint_index_);
    if (!joint)
    {
      homing_joint_index_++;
      return;
    }

    // SDO 状态机
    if (joint->sdo.homing_method.is_success())
    {
      spdlog::info("FSM: Joint {} Homing SDO Success.", homing_joint_index_);
      homing_joint_index_++;
    }
    else if (joint->sdo.homing_method.is_error())
    {
      spdlog::error("FSM: Joint {} Homing SDO Failed!", homing_joint_index_);
      homing_joint_index_++;  // 出错也跳过，防止卡死
    }
    else if (!joint->sdo.homing_method.is_busy())
    {
      // 发送写请求 (Method 35: 直接设零点)
      joint->sdo.homing_method.write(35);
    }
    // if busy, return and wait next cycle
    return;
  }

  // Step 2: 触发 Homing Start (Bit 4: 0 -> 1)
  if (homing_sequence_step_ == 2)
  {
    // 发送 0x1F (0001 1111)
    dm_->getJointManager().setControlWord(0x1F);
    spdlog::info("FSM: All SDOs done. Triggering Homing Start (0x1F).");
    homing_sequence_step_++;
  }

  // Step 3: 保持/等待
  if (homing_sequence_step_ == 3)
  {
    // 保持 0x1F，或者检查 StatusWord Bit 12 (Homing Attained)
    // 对于 Method 35，通常瞬间完成
    dm_->getJointManager().setControlWord(0x1F);
  }
}

// --- Active 子任务: 正常运行 (CSP/CSV/CST) ---
void RobotFSM::action_active_running()
{
  // 在这些模式下，FSM 只需要维持驱动器处于 "Operation Enabled" 状态
  // 具体的 target_position/velocity 由 taskCycleCallback 计算并下发

  // 通常保持 0x0F 即可，如果需要 0x1F 也行（取决于驱动器定义）
  // 标准 CiA 402 中，CSP 模式下 Bit 4 通常无定义或作为 New Setpoint (Profile Mode)
  // 为了安全，建议维持 0x0F
  dm_->getJointManager().setControlWord(0x1F);
}

// =============================================================
// 下使能与错误处理
// =============================================================

void RobotFSM::action_disabling()
{
  state_timer_++;
  if (state_timer_ % 5 != 0) return;

  // 1. 锁定位置 & 清零
  dm_->getJointManager().forEachJoint([&](Joint& joint, size_t index) {
    joint.is_enabled = false;

    if (joint.brand == JointBrand::SELF) dm_->getJointManager().lockBrake(index);
  });

  // 2. 发送下使能 CW
  JointBrand brand = dm_->getJointManager().getPrimaryBrand();
  uint16_t cw      = (brand == JointBrand::TI5) ? DISABLE_TI5_MODULE : DISABLE_SELF_MODULE;
  dm_->getJointManager().setControlWord(cw);

  helper_hand_disable();

  sequence_step_++;
  if (sequence_step_ >= 5)
  {
    spdlog::info("FSM: Disabled. Switching to IDLE.");
    current_state_ = FsmState::IDLE;
    // 退出前重置模式记录，确保下次上电能正确触发模式切换逻辑
    current_op_mode_ = 0;
  }
}

void RobotFSM::action_error()
{
  dm_->getJointManager().setControlWord(0x0000);  // Disable Voltage
}

// =============================================================
// 辅助函数
// =============================================================

void RobotFSM::set_operation_mode(int8_t mode)
{
  current_op_mode_ = mode;
  // 假设 setOperationWord 是写入 PDO 映射的变量
  // 这样在下一次 PDO 通信周期就会发给驱动器
  dm_->getJointManager().setOperationWord(mode);
}

void RobotFSM::helper_hand_enable()
{
  dm_->getHandManager().forEachHand([&](Hand& hand, size_t index) {
    if (hand.data.control_word)
    {
      *hand.data.control_word = 0xC2;
      // ... (其他参数设置保持不变) ...
    }
  });
}

void RobotFSM::helper_hand_disable()
{
  dm_->getHandManager().forEachHand([&](Hand& hand, size_t index) {
    if (hand.data.control_word) *hand.data.control_word = 0x00;
  });
}

bool RobotFSM::is_hardware_ready()
{
  // 1. 防御性检查：如果连关节数量都是0，那肯定是不就绪
  if (dm_->getJointManager().getJointCount() == 0)
  {
    return false;
  }

  // 2. 策略：默认它是就绪的 (Optimistic)
  bool all_ready = true;

  dm_->getJointManager().forEachJoint([&](const Joint& joint, size_t index) {
    // 3. 只要发现一个“坏”的，整个标志位就置为 false
    if (joint.data.status_word == 0)
    {
      all_ready = false;
      // 可选：为了调试方便，可以打印是哪个关节没准备好
      // spdlog::warn("Joint {} hardware NOT ready (status_word == 0)", index);
    }
  });

  spdlog::debug("hardware check result: {}", all_ready ? "READY" : "NOT READY");
  return all_ready;
}
#if !defined(COMPILE_IGH_PDO_STATIC) && !defined(COMPILE_IGH_PDO_DYNAMIC)
#define COMPILE_IGH_PDO_STATIC
#endif

#include "humanoidrobot.h"

#include <sched.h>    /* sched_setscheduler() */
#include <sys/mman.h> /* mlockall() */

// #include <QDebug>
// #include <QThread>
#include <algorithm>  // 必须包含这个以使用 std::clamp
#include <csignal>
#include <iomanip>
#include <iostream>

#include "get_controller_config.hpp"
// 在 HumanoidRobot.cpp 顶部或作为私有辅助函数
int mapControlTypeToOpMode(HumanoidRobotData::ControlType type)
{
  using CT = HumanoidRobotData::ControlType;
  switch (type)
  {
    case CT::kCSP:
      return OP_MODE::CSP_Mode;  // 假设 CSP_Mode 是 0x08
    case CT::kCSV:
      return OP_MODE::CSV_Mode;  // 假设 CSV_Mode 是 0x09
    case CT::kCST:
      return OP_MODE::CST_Mode;  // 假设 CST_Mode 是 0x0A
    case CT::kHoming:
      return OP_MODE::Homing;  // Homing 0x06
    default:
      return 0;
  }
}
// 全局静态指针，用于信号处理函数访问任务对象
// static ecmaster *task_ptr          = nullptr;
static GlobalData* global_data_ptr = nullptr;

HumanoidRobot::HumanoidRobot(HumanoidRobotData& data)
    : m_globalData(GlobalData::getInstance()),
      csv_saver_(std::make_unique<controller::CsvSaver<15>>("/home/root/traj_test_data.csv")),
      data_(data),
      mainTask(nullptr),
      fsm_(std::make_unique<RobotFSM>(&m_deviceManager))
{
  lockMemoryForRealtime();
  global_data_ptr = &m_globalData;
  // spdlog::info("starting_init_myrobot");

  std::array<std::string, 15> headers{"time(s)",
                                      "q1(deg)",
                                      "qd1(deg)",
                                      "q2(deg)",
                                      "qd2(deg)",
                                      "q3(deg)",
                                      "qd3(deg)",
                                      "q4(deg)",
                                      "qd4(deg)",
                                      "q5(deg)",
                                      "qd5(deg)",
                                      "q6(deg)",
                                      "qd6(deg)",
                                      "q7(deg)",
                                      "qd7(deg)"};
  csv_saver_->writeHeaders(headers);
}

HumanoidRobot::~HumanoidRobot()
{
  // 1. 自动停止任务 (利用 taskStop 的幂等性)
  taskStop();

  // 先尝试移除可能存在的日志器
  try
  {
    auto logger = spdlog::get("ecat-task01");
    if (logger)
    {
      spdlog::drop("ecat-task01");  // 从注册表中移除日志器
    }
  } catch (const std::exception& e)
  {
    spdlog::warn("Failed to remove logger: {}", e.what());
  }
}

bool HumanoidRobot::init_devicemanager(const std::string& configPath)
{
  // 调用DeviceManager的loadFromYaml方法来加载所有设备配置（包括关节和手部）
  bool result = m_deviceManager.loadFromYaml(configPath);

  if (result)
  {
    // 加载成功后打印调试信息
    // m_deviceManager.debugAllDeviceStatus();
  }

  return result;
}

void HumanoidRobot::taskInit()
{
  if (!taskInfo_Set())
  {
    // 如果初始化失败，直接抛出异常，通知 UI 层停止
    throw std::runtime_error("Robot task initialization failed");
  }
  taskConfigCallback_set();
  taskReceiveCallback_set();
  taskCycleCallback_set();
  taskTestCallback_set();

  taskStart();
}

bool HumanoidRobot::taskInfo_Set()
{
  try
  {
    // ... 加载配置 ...
    config::CurrentArmMode arm_mode;
    switch (data_.state_cmd.current_arm_mode.load())
    {
      case HumanoidRobotData::CurrentArmMode::kDualArm:
        arm_mode = config::CurrentArmMode::kDualArm;
        break;
      case HumanoidRobotData::CurrentArmMode::kLeftArmOnly:
        arm_mode = config::CurrentArmMode::kLeftArmOnly;
        break;
      case HumanoidRobotData::CurrentArmMode::kRightArmOnly:
        arm_mode = config::CurrentArmMode::kRightArmOnly;
        break;
    }
    auto config = ecmaster::loadConfig(config::getMasterConfig(arm_mode));
    if (!config)
    {
      spdlog::error("Failed to load configuration");
      return false;
    }

    // 1. 创建对象
    mainTask = std::make_unique<ecmaster>(std::move(config));

    // 2. 尝试初始化
    if (!mainTask->initialize())
    {
      spdlog::error("Failed to initialize EtherCAT master");

      mainTask.reset();  // 自动释放
      return false;
    }
    return true;
  } catch (const std::exception& e)
  {
    spdlog::error("Fatal error: {}", e.what());
    // 发生异常时也要清理
    if (mainTask)
    {
      mainTask.reset();
    }
    return false;
  }
}

void HumanoidRobot::taskStart()
{
  if (mainTask)
  {
    // 启动任务
    spdlog::info("EtherCAT主站任务已启动");
    mainTask->start();
  }
  else
  {
    spdlog::error("无法启动任务: mainTask指针为空");
  }
}

void HumanoidRobot::taskStop()
{
  // 1. 幂等性检查：如果任务指针为空，说明已经停止了，直接返回，不打印警告
  if (!mainTask)
  {
    return;
  }

  // 2. 尝试下使能 (业务逻辑)
  if (global_data_ptr)
  {
    EnableState currentState = global_data_ptr->low_freq.getEnableState();
    if (currentState == EnableState::ENABLED || currentState == EnableState::ENABLING)
    {
      spdlog::info("Task stopping: Requesting DISABLE state...");
      global_data_ptr->low_freq.setEnableState(EnableState::DISABLING);

      // 等待状态机响应 (100ms)
      struct timespec ts = {0, 100000000L};
      nanosleep(&ts, NULL);
    }
  }

  mainTask->stop();
  mainTask.reset();

  spdlog::info("EtherCAT主站任务已停止");
}
void HumanoidRobot::taskConfigCallback_set()
{
  spdlog::debug("set_config_callback!!!");
  // 注册Config回调
  mainTask->set_config_callback([this]() {
    m_deviceManager.getJointManager().forEachJoint([&](Joint& joint, size_t index) {
      if (joint.getSlaveId() < 0)
      {
        spdlog::error("关节 {} 具有无效的从站 ID: {}", joint.getId(), joint.getSlaveId());
        return;
      }
      if (!joint.isValid())
      {
        spdlog::error("关节 {} 无效", joint.getId());
        return;
      }
      if (joint.getSlaveId() < 0)
      {
        spdlog::error("关节 {} 具有无效的从站 ID: {}", joint.getId(), joint.getSlaveId());
        return;
      }
      if (!joint.isValid())
      {
        spdlog::error("关节 {} 无效", joint.getId());
        return;
      }

      bool success = true;

      // 计算PDO地址偏移量，使用uint32_t避免溢出
      uint32_t pdo_offset = static_cast<uint32_t>(joint.sub_id) * 0x800;

#ifdef COMPILE_IGH_PDO_STATIC
      success &= mainTask->register_static_pdo(joint.data.control_word,
                                               joint.getSlaveId(),
                                               {static_cast<uint16_t>(0x6040 + pdo_offset), 0, 16});
      success &= mainTask->register_static_pdo(joint.data.error_code,
                                               joint.getSlaveId(),
                                               {static_cast<uint16_t>(0x603F + pdo_offset), 0, 16});
      success &= mainTask->register_static_pdo(joint.data.status_word,
                                               joint.getSlaveId(),
                                               {static_cast<uint16_t>(0x6041 + pdo_offset), 0, 16});
      success &= mainTask->register_static_pdo(joint.data.mode_of_operation,
                                               joint.getSlaveId(),
                                               {static_cast<uint16_t>(0x6060 + pdo_offset), 0, 8});

      success &= mainTask->register_static_pdo(
          joint.data.target_position,
          joint.getSlaveId(),
          {static_cast<uint16_t>(0x607a + pdo_offset), 0, 32});  // int32_t 地址需完整计算
      success &= mainTask->register_static_pdo(joint.data.target_velocity,
                                               joint.getSlaveId(),
                                               {static_cast<uint16_t>(0x60FF + pdo_offset), 0, 32});
      success &= mainTask->register_static_pdo(joint.data.target_torque,
                                               joint.getSlaveId(),
                                               {static_cast<uint16_t>(0x6071 + pdo_offset), 0, 16});
      success &= mainTask->register_static_pdo(joint.data.torque_motor_value,
                                               joint.getSlaveId(),
                                               {static_cast<uint16_t>(0x6077 + pdo_offset), 0, 16});

      success &= mainTask->register_static_pdo(joint.data.position_actual_value,
                                               joint.getSlaveId(),
                                               {static_cast<uint16_t>(0x6064 + pdo_offset), 0, 32});
      success &= mainTask->register_static_pdo(joint.data.velocity_actual_value,
                                               joint.getSlaveId(),
                                               {static_cast<uint16_t>(0x606C + pdo_offset), 0, 32});

      if (joint.brand == JointBrand::SELF)
      {
        success &= mainTask->register_static_pdo(joint.data.torque_actual_value,
                                                 joint.card_slave_id,
                                                 {static_cast<uint16_t>(joint.torque_addr), 0, 16});
        spdlog::debug("torque_addr PDO for : 0x{:04x}", joint.torque_addr);

        success &= mainTask->register_static_pdo(joint.data.brake_ctrl,
                                                 joint.card_slave_id,
                                                 {static_cast<uint16_t>(joint.brake_addr), 0, 16});
        spdlog::debug("brake_addr PDO for : 0x{:04x}", joint.brake_addr);
      }
      else if (joint.brand == JointBrand::TI5)
      {
        success &= mainTask->register_static_pdo(joint.data.torque_actual_value,
                                                 joint.getSlaveId(),
                                                 {static_cast<uint16_t>(0x6077 + pdo_offset), 0, 16});
      }

#endif  // COMPILE_IGH_PDO_STATIC
#ifdef COMPILE_IGH_PDO_DYNAMIC
      success &= mainTask->register_dynamic_pdo(joint.data.control_word,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x6040 + pdo_offset), 0, 16},
                                                false);
      success &= mainTask->register_dynamic_pdo(joint.data.error_code,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x603F + pdo_offset), 0, 16},
                                                true);
      success &= mainTask->register_dynamic_pdo(joint.data.status_word,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x6041 + pdo_offset), 0, 16},
                                                true);
      success &= mainTask->register_dynamic_pdo(joint.data.mode_of_operation,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x6060 + pdo_offset), 0, 8},
                                                false);

      success &= mainTask->register_dynamic_pdo(joint.data.target_position,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x607a + pdo_offset), 0, 32},
                                                false);  // int32_t 地址需完整计算
      success &= mainTask->register_dynamic_pdo(joint.data.target_velocity,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x60FF + pdo_offset), 0, 32},
                                                false);
      success &= mainTask->register_dynamic_pdo(joint.data.target_torque,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x6071 + pdo_offset), 0, 16},
                                                false);
      success &= mainTask->register_dynamic_pdo(joint.data.torque_motor_value,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x6077 + pdo_offset), 0, 16},
                                                true);

      success &= mainTask->register_dynamic_pdo(joint.data.position_actual_value,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x6064 + pdo_offset), 0, 32},
                                                true);
      success &= mainTask->register_dynamic_pdo(joint.data.velocity_actual_value,
                                                joint.getSlaveId(),
                                                {static_cast<uint16_t>(0x606C + pdo_offset), 0, 32},
                                                true);

      if (joint.brand == JointBrand::SELF)
      {
        success &= mainTask->register_dynamic_pdo(joint.data.torque_actual_value,
                                                  joint.card_slave_id,
                                                  {static_cast<uint16_t>(joint.torque_addr), 0, 16},
                                                  true);
        spdlog::debug("torque_addr PDO for : 0x{:04x}", joint.torque_addr);

        success &= mainTask->register_dynamic_pdo(joint.data.brake_ctrl,
                                                  joint.card_slave_id,
                                                  {static_cast<uint16_t>(joint.brake_addr), 0, 16},
                                                  false);
        spdlog::debug("brake_addr PDO for : 0x{:04x}", joint.brake_addr);
      }
      else if (joint.brand == JointBrand::TI5)
      {
        success &= mainTask->register_dynamic_pdo(joint.data.torque_actual_value,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6077 + pdo_offset), 0, 16},
                                                  true);
      }
#endif  // COMPILE_IGH_PDO_DYNAMIC

      if (!success)
      {
        spdlog::error("PDO注册失败 for 关节: {}-从站 ID: {}", joint.getId(), joint.getSlaveId());
      }

      else
      {
        spdlog::debug("PDO注册成功 for 关节: {}-从站 ID: {}", joint.getId(), joint.getSlaveId());
      }

      // === SDO 绑定配置 ===
      // 1. 绑定详细错误码 (0x603F:00, uint32)
      bool sdo_ok = true;
      sdo_ok &= mainTask->bind_sdo(joint.sdo.error_code, joint.getSlaveId(), 0x603F, 0x00);

      // 2. 绑定最大正向力矩 (0x6072:00, int16/int32 根据字典)
      sdo_ok &= mainTask->bind_sdo(joint.sdo.max_torque, joint.getSlaveId(), 0x60E0, 0x00);

      sdo_ok &= mainTask->bind_sdo(joint.sdo.homing_method,
                                   joint.getSlaveId(),
                                   static_cast<uint16_t>(0x6098 + pdo_offset),
                                   00);

      if (!sdo_ok)
      {
        spdlog::error("Joint {} SDO bind failed!", joint.getId());
      }
    });

    // m_deviceManager.getHandManager().forEachHand([&](Hand& hand, size_t index) {
    //   if (hand.getSlaveId() < 0)
    //   {
    //     spdlog::error("手 {} 具有无效的从站 ID: {}", hand.getId(), hand.getSlaveId());
    //   }
    //   bool success = true;

    //   success &= mainTask->try_register_pdo_entry(hand.data.control_word, hand.getSlaveId(), {0x2003, 0});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointActualPosition1, hand.getSlaveId(), {0x2201, 1});

    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTargetPosition1, hand.getSlaveId(), {0x2000, 1});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTargetPosition1, hand.getSlaveId(), {0x2000, 1});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTargetPosition2, hand.getSlaveId(), {0x2000, 2});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTargetPosition3, hand.getSlaveId(), {0x2000, 3});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTargetPosition4, hand.getSlaveId(), {0x2000, 4});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTargetPosition5, hand.getSlaveId(), {0x2000, 5});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTargetPosition6, hand.getSlaveId(), {0x2000, 6});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTargetPosition7, hand.getSlaveId(), {0x2000, 7});

    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit1, hand.getSlaveId(), {0x2001, 1});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit2, hand.getSlaveId(), {0x2001, 2});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit3, hand.getSlaveId(), {0x2001, 3});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit4, hand.getSlaveId(), {0x2001, 4});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit5, hand.getSlaveId(), {0x2001, 5});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit6, hand.getSlaveId(), {0x2001, 6});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit7, hand.getSlaveId(), {0x2001, 7});

    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting1, hand.getSlaveId(), {0x2002,
    //       1});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting2, hand.getSlaveId(), {0x2002,
    //       2});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting3, hand.getSlaveId(), {0x2002,
    //       3});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting4, hand.getSlaveId(), {0x2002,
    //       4});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting5, hand.getSlaveId(), {0x2002,
    //       5});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting6, hand.getSlaveId(), {0x2002,
    //       6});
    //   success &=
    //       mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting7, hand.getSlaveId(), {0x2002,
    //       7});

    //   if (!success)
    //   {
    //     spdlog::error("PDO注册失败 for 手掌: {}-从站 ID: {}", hand.getId(), hand.getSlaveId());
    //   }
    //   else
    //   {
    //     spdlog::info("PDO注册成功 for 手掌: {}-从站 ID: {}", hand.getId(), hand.getSlaveId());
    //   }
    // });

    // 更新关节参数到共享数据区,
    updateJointParamsToGlobal();
  });
}

void HumanoidRobot::taskReceiveCallback_set()
{
  spdlog::debug("set_receive_callback!!!");
  static int stopSig_count = 0;
  // 读取状态字状态，如果有错误码，则打印，并进行急停
  mainTask->set_receive_callback([this]() {
    // handleEnableSequence();

    updateAllJointDataToGlobal();

    // handlePositionCheck();

    updateControllerData();

    // handleSdoTest();

    // handleHomingSequence();
  });
}

void HumanoidRobot::taskCycleCallback_set()
{
  mainTask->set_cycle_callback([this]() {
    if (!this) return;

    // 1. 获取指令索引
    int cmd_idx = data_.current_control_cmd.load();
    if (cmd_idx < 0 || cmd_idx >= 2) cmd_idx = 0;

    const auto& ctl_cmd = data_.control_cmd[cmd_idx];
    auto& sta_cmd       = data_.state_cmd;

    // 2. 构建 FSM 指令
    FsmCommand fsm_cmd;
    fsm_cmd.enable_req  = sta_cmd.enable_req;
    fsm_cmd.disable_req = !sta_cmd.enable_req;

    fsm_cmd.operation_mode = mapControlTypeToOpMode(sta_cmd.control_type.load());

    // 3. 更新状态机
    if (fsm_)
    {
      fsm_->update(fsm_cmd);
    }
    else
    {
      spdlog::warn("fsm_指针为空");
      return;
    }

    if (fsm_->is_hardware_ready())
    {
      sta_cmd.hardware_ready.store(true);
    }

    // 4. 执行运动控制 (仅处理数据下发)
    // FSM 负责 ControlWord (启停/模式)，这里负责 Setpoints (位置/速度/力矩)
    bool is_active = (fsm_->getCurrentState() == FsmState::ACTIVE);

    if (is_active)
    {
      int validNum = m_deviceManager.getJointManager().getJointCount();
      switch (data_.state_cmd.control_type.load())
      {
        case HumanoidRobotData::ControlType::kCSP:
          for (int i = 0; i < NUM_OF_DUAL_ARMS_JOINTS && i < validNum; ++i)
          {
            m_deviceManager.getJointManager().setTargetPosition_RAD(i, ctl_cmd.q_d[i]);

            // static int log_limit = 0;
            // if (log_limit++ % 1000 == 0)
            // {
            //   spdlog::info("error_code is {}",
            //                *m_deviceManager.getJointManager().getJoint(0)->data.error_code);
            // }
          }
          break;

        case HumanoidRobotData::ControlType::kCSV:
          for (int i = 0; i < NUM_OF_DUAL_ARMS_JOINTS && i < validNum; ++i)
          {
            m_deviceManager.getJointManager().setTargetVelocity_RAD(i, ctl_cmd.dq_d[i]);
          }
          break;

        case HumanoidRobotData::ControlType::kCST:
          for (int i = 0; i < NUM_OF_DUAL_ARMS_JOINTS && i < validNum; ++i)
          {
            m_deviceManager.getJointManager().setTargetTorque_NM(i, ctl_cmd.tau_d[i]);
          }
          break;

        case HumanoidRobotData::ControlType::kHoming:
          // [修改] 什么都不用做！
          // 原因：
          break;

        default:
          break;
      }
    }

    updateControllerData();
  });
}
void HumanoidRobot::taskTestCallback_set()
{
  // 暂未使用
  spdlog::debug("set_send_callback!!!");
  mainTask->set_test_callback([this]() {

  });
}

void HumanoidRobot::lockMemoryForRealtime()
{
  // 锁定所有当前和未来的内存页面
  if (mlockall(MCL_CURRENT | MCL_FUTURE) == -1)
  {
    spdlog::warn("mlockall failed: {}", strerror(errno));
  }
  else
  {
    spdlog::info("成功锁定内存页面");
  }

  // 设置实时调度策略
  struct sched_param param;
  param.sched_priority = 98;  // 设置合适的优先级
  if (sched_setscheduler(1, SCHED_FIFO, &param) == -1)
  {
    spdlog::warn("设置实时调度策略失败: {}", strerror(errno));
  }
  else
  {
    spdlog::info("成功设置实时调度策略，优先级: {}", param.sched_priority);
  }
}

static size_t counter = 0;
void HumanoidRobot::updateAllJointDataToGlobal()
{
  std::array<GlobalData::MidFreqData::JointDataDisplay, MAX_NUM_OF_JOINTS> allJointData;

  // 收集所有关节数据
  for (int i = 0; i < MAX_NUM_OF_JOINTS; ++i)
  {
    const Joint* joint = m_deviceManager.getJointManager().getJointById(i);
    if (joint)
    {
      allJointData[i] = GlobalData::MidFreqData::JointDataDisplay(*joint);
    }
  }
  // spdlog::info("update to window once");
  // 批量更新到全局数据
  m_globalData.mid_freq.updateAllJointData(allJointData);
}

void HumanoidRobot::handleSliderControlUpdates()
{
  // 处理滑条控制更新
  for (size_t i = 0; i < MAX_NUM_OF_JOINTS; i++)
  {
    if (m_globalData.low_freq.getSliderPositionUpdatedStatus(i))
    {
      m_deviceManager.getJointManager().setTargetPosition_CNT(
          i,
          m_globalData.low_freq.getSliderTargetPosition(i));
      m_globalData.low_freq.setSliderPositionUpdatedStatus(i, false);
      spdlog::debug("滑条控制_关节{}: 目标位置: {}", i, m_globalData.low_freq.getSliderTargetPosition(i));

      // 如果在回零过程中手动操作滑条，取消回零状态

      if (m_globalData.low_freq.m_returnToZeroInProgress.load())
      {
        m_globalData.low_freq.m_returnToZeroInProgress.store(false);
        spdlog::warn("检测到手动操作，取消回零状态");
      }
    }
  }
}

void HumanoidRobot::handleTrajectoryDataUpdates()
{
  // 轨迹数据-发送 - 只进行简单的内存复制和EtherCAT通信，都是Static型
  static double positions[MAX_NUM_OF_JOINTS];
  static double velocities[MAX_NUM_OF_JOINTS];
  static double accelerations[MAX_NUM_OF_JOINTS];
  static double timestamp;
  static uint32_t lastSeqID;
  std::array<double, 15> row_data{};

  // 传入数组头部指针，尝试获取更新数据，若没有则跳过
  if (m_globalData.high_freq.getData(positions, velocities, accelerations, timestamp, lastSeqID))
  {
    // bool save_flg = false;
    // if (csv_counter_++ == 10)
    // {
    //   save_flg     = true;
    //   csv_counter_ = 0;
    //   row_data[0]  = timestamp;
    // }

    // 关节测试时，修改此处的for循环范围即可
    for (int i = 0; i < MAX_NUM_OF_JOINTS; ++i)
    {
      // 测量设置目标位置代码的执行时长
      // auto start_time = std::chrono::high_resolution_clock::now();
      if (m_deviceManager.getJointManager().getJoint(i)->params.round_flag == true)
      {
        m_deviceManager.getJointManager().setTargetPosition_DEG(
            i,
            positions[i] * 1 + m_deviceManager.getJointManager().getZeroPosition_DEG(i));
      }
      else
      {
        m_deviceManager.getJointManager().setTargetPosition_DEG(
            i,
            positions[i] * -1 + m_deviceManager.getJointManager().getZeroPosition_DEG(i));
      }

      // if (save_flg)
      // {
      //   row_data[i * 2 + 1] = positions[i] * 1 + m_deviceManager.getJointManager().getZeroPosition_DEG(i);
      //   row_data[i * 2 + 2] = m_deviceManager.getJointManager().getJointPosRad(i) * 180 / M_PI;
      // }

      // m_deviceManager.getJointManager().setTargetPosition_DEG(i, positions[i]);
      //  auto end_time = std::chrono::high_resolution_clock::now();

      // 计算执行时间
      // auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - start_time);

      // 记录执行时间和目标位置
      // spdlog::debug("关节:{}_发送目标角度: {}, 执行时长: {} 纳秒", i, positions[i], duration.count());
    }
    // if (save_flg)
    // {
    //   csv_saver_->writeRow(row_data);
    // }
  }
}

void HumanoidRobot::handleSinusoidalData()
{
  int joint_id = 0;
  // 检查是否选择了正弦测试
  if (!m_globalData.low_freq.m_sinusoidalTestEnabled.load())
  {
    m_deviceManager.getJointManager().setTargetVelocity_RAD(joint_id, 0);
    return;
  }

  // 获取测试参数
  double amplitude = m_globalData.low_freq.getSinusoidalAmplitude();
  double frequency = m_globalData.low_freq.getSinusoidalFrequency();

  // 获取当前时间（以秒为单位）
  static auto start_time = std::chrono::steady_clock::now();
  auto current_time      = std::chrono::steady_clock::now();
  double elapsed_time    = std::chrono::duration<double>(current_time - start_time).count();

  // 计算正弦波值: amplitude * sin(2*PI*frequency*time)
  double sine_value_rad_per_sec = amplitude * sin(2.0 * M_PI * frequency * elapsed_time);

  // 使用已有的setTargetVelocity函数发送速度值
  m_deviceManager.getJointManager().setTargetVelocity_RAD(joint_id, sine_value_rad_per_sec);
}

void HumanoidRobot::handlePositionCheck()
{
  // 控制输出频率为1秒一次
  static auto last_output_time = std::chrono::steady_clock::now();
  auto current_time            = std::chrono::steady_clock::now();
  auto elapsed_time =
      std::chrono::duration_cast<std::chrono::milliseconds>(current_time - last_output_time).count();

  // 如果距离上次输出不到1000毫秒，则跳过本次检查
  if (elapsed_time < 1000)
  {
    return;
  }

  // 更新上次输出时间为当前时间
  last_output_time = current_time;

  // 使用固定大小的数组存储超出限位的关节信息，避免动态内存分配
  std::array<std::tuple<int, double, double, double>, MAX_NUM_OF_JOINTS> exceeded_joints;
  size_t exceeded_count = 0;

  m_deviceManager.getJointManager().forEachJoint([&](Joint& joint, size_t index) {
    if (!joint.is_enabled)
    {
      return;
    }

    if (joint.data.position_actual_value)
    {
      int32_t actual_position = *joint.data.position_actual_value;

      // 判断实际位置是否超出限位范围
      if (m_deviceManager.getJointManager().isPositionExceedingLimits(static_cast<int>(index),
                                                                      actual_position))
      {
        // 将实际位置转换为角度值
        double actual_position_deg =
            m_deviceManager.getJointManager().convertCNTToDeg(&joint, actual_position);

        // 使用关节自带的角度限位值
        double lower_limit_deg_abs = joint.params.lower_limit_deg + joint.params.zero_position_deg;
        double upper_limit_deg_abs = joint.params.upper_limit_deg + joint.params.zero_position_deg;

        // 保存超出限位的关节信息：关节ID，实际位置角度，下限角度，上限角度
        if (exceeded_count < MAX_NUM_OF_JOINTS)
        {
          exceeded_joints[exceeded_count] = std::make_tuple(static_cast<int>(index),
                                                            actual_position_deg,
                                                            lower_limit_deg_abs,
                                                            upper_limit_deg_abs);
          exceeded_count++;
        }
      }
    }
  });

  // 如果有关节超出限位，则输出警告信息
  if (exceeded_count > 0 && m_globalData.low_freq.m_enable_state.load() == EnableState::ENABLED)
  {
    // 直接使用spdlog输出，避免创建临时字符串
    spdlog::warn("周期检测:发现{}个超出角度限位的关节", exceeded_count);
    for (size_t i = 0; i < exceeded_count; i++)
    {
      int joint_id       = std::get<0>(exceeded_joints[i]);
      double actual_pos  = std::get<1>(exceeded_joints[i]);
      double lower_limit = std::get<2>(exceeded_joints[i]);
      double upper_limit = std::get<3>(exceeded_joints[i]);

      // spdlog::warn("关节{}: 实际角度{:.2f}° 超出限位范围[{:.2f}°, {:.2f}°]",
      //              joint_id,
      //              actual_pos,
      //              lower_limit,
      //              upper_limit);
    }
  }
}

void HumanoidRobot::updateJointParamsToGlobal()
{
  m_deviceManager.getJointManager().forEachJoint([&](const Joint& joint, size_t index) {
    m_globalData.low_freq.setJointParam(static_cast<int>(index),
                                        joint.zero_position_CNT,
                                        joint.params.ratio,
                                        joint.params.round_flag

    );
    // spdlog::debug("更新关节 {} 参数到共享数据区: offset={}, ratio={}, round_flag={}", index,
    // joint.zero_position_CNT,
    //               joint.params.ratio, joint.params.round_flag);
  });
}

// ************************ Zhang Fan **************************

void HumanoidRobot::updateControllerData()
{
  // spdlog::info("start updateControllerData");
  auto& g = data_;
  using namespace controller;
  int write_idx                      = 1 - g.current_data_buffer.load();
  g.data_buffers[write_idx].has_data = true;
  const auto& start_time             = m_globalData.high_freq.start_time;
  const auto& current_time           = std::chrono::steady_clock::now();
  const long long elapsed_time =
      std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
  g.data_buffers[write_idx].time_ms = std::move(elapsed_time);
  // spdlog::info("tring for loop");
  int validNum = m_deviceManager.getJointManager().getJointCount();
  for (size_t i = 0; i < validNum; ++i)
  {
    g.data_buffers[write_idx].q.at(i) = m_deviceManager.getJointManager().getJointPosRad(i);
    // spdlog::info("posRad");
    g.data_buffers[write_idx].dq.at(i) = m_deviceManager.getJointManager().getJointVelRad(i);
    // spdlog::info("velrad");
    g.data_buffers[write_idx].tau.at(i) = m_deviceManager.getJointManager().getJointTau(i);
    // spdlog::info("jointtau");
    g.data_buffers[write_idx].tau_motor.at(i) = m_deviceManager.getJointManager().getJointTauMotor(i);
    // spdlog::info("taumotor");
    g.data_buffers[write_idx].status_words.at(i) = m_deviceManager.getJointManager().getStatusWords().at(i);

    g.data_buffers[write_idx].mode_of_operation.at(i) =
        *m_deviceManager.getJointManager().getJoint(i)->data.mode_of_operation;
  }

  g.current_data_buffer.store(write_idx);  // 切换缓冲区
  // spdlog::info("end updateControllerData");
}

void HumanoidRobot::runIdentifitionTraj()
{
  for (int i = 0; i < MAX_NUM_OF_JOINTS; ++i)
  {
    if (!m_globalData.low_freq.joint_control_status.at(i)) continue;
    double vel = m_globalData.high_freq.target_vel_rad.at(i);
    // if(vel != 0.0f)
    // {
    //     printf("~joint:%d vel:%.3f\n",i,vel);
    // }

    m_deviceManager.getJointManager().setTargetVelocity_RAD(i, vel);
  }
}

void HumanoidRobot::handleTorque()
{
  auto& g = data_;
  if (m_globalData.low_freq.m_torqueTestEnabled.load())
  {
    printf("\n\033[31mm_torqueTestEnabled!\033[0m\n");
    return;
  }

  const auto cmds = g.control_cmd[g.current_control_cmd.load()].tau_d;
  // printf("\n\033[31mrunZeroForceDrag!\033[0m\n");
  for (size_t i = 0; i < MAX_NUM_OF_JOINTS; ++i)
  {
    m_deviceManager.getJointManager().setTargetTorque_NM(i, cmds.at(i));
  }
}

#include "humanoidrobot.h"

#include <sched.h>    /* sched_setscheduler() */
#include <sys/mman.h> /* mlockall() */

#include <QDebug>
#include <QThread>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <sys/mman.h> /* mlockall() */
#include <sched.h>    /* sched_setscheduler() */
#include "config/get_config.hpp"

// 全局静态指针，用于信号处理函数访问任务对象
static ecmaster *task_ptr          = nullptr;
static GlobalData *global_data_ptr = nullptr;

// In implementation file
static void stop(int sig)
{
  spdlog::info("static void stop(int sig) start:", sig);
  if (task_ptr)
  {
    if (global_data_ptr)
    {
      // 获取当前使能状态
      EnableState currentState = global_data_ptr->low_freq.getEnableState();
      if (currentState == EnableState::ENABLED || currentState == EnableState::ENABLING)
      {
        // 若当前已使能，设置为去使能状态
        global_data_ptr->low_freq.setEnableState(EnableState::DISABLING);
      }
    }

    // 使用异步信号安全的睡眠函数等待100ms, 等待状态机响应
    struct timespec ts;
    ts.tv_sec  = 0;
    ts.tv_nsec = 100000000L;  // 100ms
    nanosleep(&ts, NULL);
    task_ptr->stop();
    task_ptr = nullptr;

    spdlog::info("EtherCAT主站任务已停止, 信号: {}", sig);
  }
  else
  {
    spdlog::warn("无法停止任务: taskPtr指针为空, 信号: {}", sig);
  }

  // 对于崩溃信号，记录错误并退出
  if (sig == SIGSEGV || sig == SIGABRT || sig == SIGFPE || sig == SIGBUS || sig == SIGILL)
  {
    spdlog::critical("程序因信号 {} 崩溃，已执行清理操作", sig);
    // 重新发送信号以确保程序终止
    std::raise(sig);
  }
  spdlog::info("static void stop(int sig) finished");
}

HumanoidRobot::HumanoidRobot() : m_globalData(GlobalData::getInstance())
{
  lockMemoryForRealtime();
  global_data_ptr = &m_globalData;
  spdlog::info("starting_init_myrobot");
}

HumanoidRobot::~HumanoidRobot()
{
  // 先尝试移除可能存在的日志器
  try
  {
    auto logger = spdlog::get("ecat-task01");
    if (logger)
    {
      spdlog::drop("ecat-task01");  // 从注册表中移除日志器
    }
  } catch (const std::exception &e)
  {
    spdlog::warn("Failed to remove logger: {}", e.what());
  }

  // 然后再删除主任务对象
  delete mainTask;
  mainTask = nullptr;
  task_ptr = nullptr;  // 同时清空全局指针
}

bool HumanoidRobot::init_devicemanager(const std::string &configPath)
{
  // 调用DeviceManager的loadFromYaml方法来加载所有设备配置（包括关节和手部）
  bool result = m_deviceManager.loadFromYaml(configPath);

  if (result)
  {
    // 加载成功后打印调试信息
    m_deviceManager.debugAllDeviceStatus();
  }

  return result;
}

void HumanoidRobot::taskInfo_Set()
{
  try
  {
    // 0. 绑定退出信号处理函数
    // std::signal(SIGINT, &stop);
    // std::signal(SIGTERM, &stop);

        // 1. 加载配置
        // auto config = ConfigParser::loadMasterConfigFromFile("../config/config_master.yaml");
        auto config = ConfigParser::loadMasterConfigFromFile(config::getMasterConfig());
        if (!config)
        {
            spdlog::error("Failed to load configuration");
            return;
        }

    // 2. 创建主站实例
    mainTask = new ecmaster(std::move(config));
    task_ptr = mainTask;

    // 3. 初始化
    if (!mainTask->initialize())
    {
      spdlog::error("Failed to initialize EtherCAT master");
      return;
    }
  } catch (const std::exception &e)
  {
    spdlog::error("Fatal error: {}", e.what());
    return;
  }
}

void HumanoidRobot::taskConfigCallback_set()
{
  spdlog::debug("set_config_callback!!!");
  // 注册Config回调
  mainTask->set_config_callback([this]() {
    m_deviceManager.getJointManager().forEachJoint([&](Joint &joint, size_t index) {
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

      success &= mainTask->try_register_pdo_entry(joint.data.control_word, joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6040 + pdo_offset), 0});
      success &= mainTask->try_register_pdo_entry(joint.data.error_code, joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x603F + pdo_offset), 0});
      success &= mainTask->try_register_pdo_entry(joint.data.status_word, joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6041 + pdo_offset), 0});
      success &= mainTask->try_register_pdo_entry(joint.data.mode_of_operation, joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6060 + pdo_offset), 0});

      success &=
          mainTask->try_register_pdo_entry(joint.data.target_position, joint.getSlaveId(),
                                           {static_cast<uint16_t>(0x607a + pdo_offset), 0});  // int32_t 地址需完整计算
      success &= mainTask->try_register_pdo_entry(joint.data.target_velocity, joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x60FF + pdo_offset), 0});
      success &= mainTask->try_register_pdo_entry(joint.data.target_torque, joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6071 + pdo_offset), 0});
      success &= mainTask->try_register_pdo_entry(joint.data.torque_motor_value, joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6077 + pdo_offset), 0});

      success &= mainTask->try_register_pdo_entry(joint.data.position_actual_value, joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6064 + pdo_offset), 0});
      success &= mainTask->try_register_pdo_entry(joint.data.velocity_actual_value, joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x606C + pdo_offset), 0});

      if (joint.brand == JointBrand::SELF)
      {
        success &= mainTask->try_register_pdo_entry(joint.data.torque_actual_value, joint.card_slave_id,
                                                    {static_cast<uint16_t>(joint.torque_addr), 0});
        spdlog::debug("torque_addr PDO for : 0x{:04x}", joint.torque_addr);

        success &= mainTask->try_register_pdo_entry(joint.data.brake_ctrl, joint.card_slave_id,
                                                    {static_cast<uint16_t>(joint.brake_addr), 0});
        spdlog::debug("brake_addr PDO for : 0x{:04x}", joint.brake_addr);
      }
      else if (joint.brand == JointBrand::TI5)
      {
        success &= mainTask->try_register_pdo_entry(joint.data.torque_actual_value, joint.getSlaveId(),
                                                    {static_cast<uint16_t>(0x6077 + pdo_offset), 0});
      }

      if (!success)
      {
        spdlog::error("PDO注册失败 for 关节: {}-从站 ID: {}", joint.getId(), joint.getSlaveId());
      }
      else
      {
        spdlog::debug("PDO注册成功 for 关节: {}-从站 ID: {}", joint.getId(), joint.getSlaveId());
      }
    });

    m_deviceManager.getHandManager().forEachHand([&](Hand &hand, size_t index) {
      if (hand.getSlaveId() < 0)
      {
        spdlog::error("手 {} 具有无效的从站 ID: {}", hand.getId(), hand.getSlaveId());
      }
      bool success = true;

      success &= mainTask->try_register_pdo_entry(hand.data.control_word, hand.getSlaveId(), {0x2003, 0});
      success &= mainTask->try_register_pdo_entry(hand.data.jointActualPosition1, hand.getSlaveId(), {0x2201, 1});

      success &= mainTask->try_register_pdo_entry(hand.data.jointTargetPosition1, hand.getSlaveId(), {0x2000, 1});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTargetPosition1, hand.getSlaveId(), {0x2000, 1});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTargetPosition2, hand.getSlaveId(), {0x2000, 2});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTargetPosition3, hand.getSlaveId(), {0x2000, 3});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTargetPosition4, hand.getSlaveId(), {0x2000, 4});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTargetPosition5, hand.getSlaveId(), {0x2000, 5});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTargetPosition6, hand.getSlaveId(), {0x2000, 6});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTargetPosition7, hand.getSlaveId(), {0x2000, 7});

      success &= mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit1, hand.getSlaveId(), {0x2001, 1});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit2, hand.getSlaveId(), {0x2001, 2});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit3, hand.getSlaveId(), {0x2001, 3});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit4, hand.getSlaveId(), {0x2001, 4});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit5, hand.getSlaveId(), {0x2001, 5});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit6, hand.getSlaveId(), {0x2001, 6});
      success &= mainTask->try_register_pdo_entry(hand.data.jointTorqueLimit7, hand.getSlaveId(), {0x2001, 7});

      success &= mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting1, hand.getSlaveId(), {0x2002, 1});
      success &= mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting2, hand.getSlaveId(), {0x2002, 2});
      success &= mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting3, hand.getSlaveId(), {0x2002, 3});
      success &= mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting4, hand.getSlaveId(), {0x2002, 4});
      success &= mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting5, hand.getSlaveId(), {0x2002, 5});
      success &= mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting6, hand.getSlaveId(), {0x2002, 6});
      success &= mainTask->try_register_pdo_entry(hand.data.jointVelocitySetting7, hand.getSlaveId(), {0x2002, 7});

      if (!success)
      {
        spdlog::error("PDO注册失败 for 手掌: {}-从站 ID: {}", hand.getId(), hand.getSlaveId());
      }
      else
      {
        spdlog::info("PDO注册成功 for 手掌: {}-从站 ID: {}", hand.getId(), hand.getSlaveId());
      }
    });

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
    handleEnableSequence();

    updateAllJointDataToGlobal();

    // handlePositionCheck();

    updateControllerData();
  });
}

void HumanoidRobot::taskCycleCallback_set()
{
  spdlog::debug("set_cycle_callback!!!");

  mainTask->set_cycle_callback([this]() {
    // spdlog::info("in cycle call back");
    switch (m_globalData.low_freq.m_mode.load())
    {
      case CSP_Mode:
        // 处理零点返回
        handleReturnToZero();

        // 处理滑条控制更新
        handleSliderControlUpdates();

        // 处理轨迹数据更新
        handleTrajectoryDataUpdates();

        break;

      case CSV_Mode:
        // 处理正弦数据-测试
        handleSinusoidalData();

        runIdentifitionTraj();

        break;

      case CST_Mode:
        // 处理力矩数据-待开发测试
        if (cstDefaultOutput())
          break;

        handleTorque();

        runZeroForceDrag();

        break;

      default:
        // spdlog::info("Not_Init, wrong operation mode");
        break;
    }

    switch (m_globalData.low_freq.m_handPose.load())
    {
      case 0:
        // spdlog::info("try using pose ZERO");
        m_deviceManager.getHandManager().forEachHand([&](Hand &hand, size_t index) {
          *hand.data.jointTargetPosition1 = 0xFF;
          *hand.data.jointTargetPosition2 = 0x00;
          *hand.data.jointTargetPosition3 = 0xFF;
          *hand.data.jointTargetPosition4 = 0xFF;
          *hand.data.jointTargetPosition5 = 0xFF;
          *hand.data.jointTargetPosition6 = 0xFF;
          *hand.data.jointTargetPosition7 = 0xFF;
          // spdlog::info("joint 1 position: 0x{:02x}", *hand.data.jointActualPosition1);
          // spdlog::info("can_status: 0x{:02x}", *hand.data.can_status);
        });
        break;
      case 1:
        // spdlog::info("try using pose grab bottle");
        m_deviceManager.getHandManager().forEachHand([&](Hand &hand, size_t index) {
          *hand.data.jointTargetPosition1 = 0xb0;
          *hand.data.jointTargetPosition2 = 0x00;
          *hand.data.jointTargetPosition3 = 0xb0;
          *hand.data.jointTargetPosition4 = 0xb0;
          *hand.data.jointTargetPosition5 = 0xb0;
          *hand.data.jointTargetPosition6 = 0xb0;
          *hand.data.jointTargetPosition7 = 0xff;
          // spdlog::info("can_status: 0x{:02x}", *hand.data.can_status);
        });
        break;
      case 2:
        break;
    }
  });
}

void HumanoidRobot::taskTestCallback_set()
{
  // 暂未使用
  spdlog::debug("set_send_callback!!!");
  mainTask->set_test_callback([this]() {

  });
}

void HumanoidRobot::taskStart()
{
  if (mainTask)
  {
    // 启动任务
    spdlog::info("EtherCAT主站任务已启动");
    // setTaskRunning(true);
    mainTask->start();
  }
  else
  {
    spdlog::error("无法启动任务: mainTask指针为空");
  }
}

void HumanoidRobot::taskInit()
{
  // computethreadPreCreate();
  taskInfo_Set();
  taskConfigCallback_set();
  taskReceiveCallback_set();
  taskCycleCallback_set();
  taskTestCallback_set();
  taskStart();
}

void HumanoidRobot::taskStop()
{
  stop(SIGTERM);
  mainTask->stop();
  // if (currentDataFile.is_open()) {
  //     currentDataFile.close();
  //     spdlog::info("电流数据文件已关闭: {}", currentDataFilename);
  // }
}

/**
 * @brief 锁定内存并设置实时调度策略
 *
 * 该函数用于将进程内存锁定到物理内存中，并设置实时调度策略，
 * 以确保机器人控制的实时性和确定性。主要包含两个操作：
 * 1. 使用mlockall锁定当前和未来的内存页面，防止内存交换
 * 2. 设置SCHED_FIFO实时调度策略并提高进程优先级
 *
 * @note 该函数不接受任何参数
 * @note 该函数没有返回值
 */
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

// 外部触发接口
void HumanoidRobot::resetEnableCounter()
{
  enable_sequence_index = 0;
  enable_cycle_counter  = 0;

  // 重置下使能计数器
  disable_cycle_counter = 0;
  disable_attempts      = 0;
}

// 下使能请求（整合急停功能）
void HumanoidRobot::requestDisable()
{
  // 立即转换到下使能状态
  m_globalData.low_freq.setEnableState(EnableState::DISABLING);
  resetEnableCounter();
}

// 在1kHz周期任务中调用
void HumanoidRobot::handleEnableSequence()
{
  // 根据当前状态处理
  switch (m_globalData.low_freq.getEnableState())
  {
    case EnableState::DISABLING:
      handleDisableProgress();
      handleHandDisable();
      break;
    case EnableState::ENABLING:
      handleEnableProgress();
      handleHandEnable();
      break;
    default:
      // DISABLED 和 ENABLED 状态不需要特殊处理
      break;
  }
}

void HumanoidRobot::handleEnableProgress()
{
  // 每20个周期处理一次
  if (++enable_cycle_counter < 20)
    return;
  enable_cycle_counter = 0;

  JointBrand brand = m_deviceManager.getJointManager().getPrimaryBrand();
  spdlog::info("current brand of joint is {}", brand == JointBrand::SELF ? "self" : "Ti5");

  // 确定使用哪个序列和序列长度
  const uint16_t *enable_sequence;
  uint8_t sequence_size;

  if (brand == JointBrand::TI5)
  {
    enable_sequence = ENABLE_SEQUENCE_Ti5.data();
    sequence_size   = ENABLE_SEQUENCE_Ti5.size();
  }
  else if (brand == JointBrand::SELF)
  {
    enable_sequence = ENABLE_SEQUENCE_SELF.data();
    sequence_size   = ENABLE_SEQUENCE_SELF.size();
  }
  spdlog::info("sequence_size = {}", sequence_size);

  uint8_t index = enable_sequence_index;

  if (index >= sequence_size)
  {
    m_globalData.low_freq.setEnableState(EnableState::ENABLED);

    m_deviceManager.getJointManager().setOperationWord(m_globalData.low_freq.m_mode.load());

    int8_t mode = m_globalData.low_freq.m_mode.load();
    spdlog::info("发送操作模式: 0x{:04x}", mode);
    m_deviceManager.getJointManager().forEachJoint([&](Joint &joint, size_t index) {
      joint.is_enabled = true;

      if (joint.brand == JointBrand::SELF)
      {
        if (joint.data.brake_ctrl != nullptr)
        {
          *joint.data.brake_ctrl = 0x1;
          spdlog::info("成功向关节 {} 发送抱闸释放信号", index);
        }
        else
        {
          spdlog::error("关节 {} 的 brake_ctrl 指针为空，无法解抱闸", index);
        }
      }
    });

    resetEnableCounter();
    return;
  }

  // 发送当前控制字
  m_deviceManager.getJointManager().setControlWord(enable_sequence[index]);
  spdlog::debug("发送控制字: 0x{:04x}", enable_sequence[index]);

  // 此处为了防止初始化完成后电机突然回到默认的目标位置0，所以要把实际位置发送到目标位置，防止跳动
  for (int i = 0; i < NUM_OF_JOINTS; ++i)
  {
    auto joint = m_deviceManager.getJointManager().getJointById(i);
    if (joint != nullptr)
    {
      m_deviceManager.getJointManager().setActualPosition(i);
    }
  }
  enable_sequence_index++;
}

void HumanoidRobot::handleDisableProgress()
{
  // 每 5 周期处理一次
  if (++disable_cycle_counter < 5)
    return;
  disable_cycle_counter = 0;
  m_deviceManager.getJointManager().forEachJoint([&](Joint &joint, size_t index) {
    joint.is_enabled            = false;
    *joint.data.target_position = *joint.data.position_actual_value;
    if (joint.data.brake_ctrl != nullptr)
    {
      *joint.data.brake_ctrl      = 0;
      *joint.data.target_torque   = 0;
      *joint.data.target_velocity = 0;
    }
    spdlog::debug("成功向关节 {} 发送下使能信号，锁定位置", index);
  });

  JointBrand brand = m_deviceManager.getJointManager().getPrimaryBrand();
  if (brand == JointBrand::TI5)
  {
    m_deviceManager.getJointManager().setControlWord(DISABLE_TI5_MODULE);
  }

  else if (brand == JointBrand::SELF)
  {
    // 发送急停信号
    m_deviceManager.getJointManager().setControlWord(DISABLE_SELF_MODULE);
  }

  disable_attempts++;

  // 检查是否完成5次发送
  if (disable_attempts >= 5)
  {
    m_globalData.low_freq.setEnableState(EnableState::DISABLED);
    resetEnableCounter();
  }
}

void HumanoidRobot::handleEnableError()
{
  // 错误处理逻辑 - 转换为下使能状态
  requestDisable();
  spdlog::error("Enable sequence failed at step {%d}", enable_sequence_index.load());
}

void HumanoidRobot::handleHandEnable()
{
  // 给手控制字发送响应信号
  // clang-format off
    m_deviceManager.getHandManager().forEachHand([&](Hand &hand, size_t index)
        {
            if (hand.data.control_word != nullptr) {
                *hand.data.control_word = 0xC2;

                *hand.data.jointTorqueLimit1= 77;
                *hand.data.jointTorqueLimit2= 77;
                *hand.data.jointTorqueLimit3= 77;
                *hand.data.jointTorqueLimit4= 77;
                *hand.data.jointTorqueLimit5= 77;
                *hand.data.jointTorqueLimit6= 77;
                *hand.data.jointTorqueLimit7= 77;

                *hand.data.jointVelocitySetting1= 170;
                *hand.data.jointVelocitySetting2= 170;
                *hand.data.jointVelocitySetting3= 170;
                *hand.data.jointVelocitySetting4= 170;
                *hand.data.jointVelocitySetting5= 170;
                *hand.data.jointVelocitySetting6= 170;
                *hand.data.jointVelocitySetting7= 170;

                spdlog::debug("成功向手 {} 发送使能信号", index);
            } else {
                spdlog::error("手 {} 的 control_word 指针为空，无法发送使能信号", index);
            }
        }
    );
  // clang-format on
}

void HumanoidRobot::handleHandDisable()
{
  // 给手控制字发送信号
  // clang-format off
    m_deviceManager.getHandManager().forEachHand([&](Hand &hand, size_t index)
        {
            if (hand.data.control_word != nullptr) {
                *hand.data.control_word = 0x00;
                spdlog::debug("成功向手 {} 发送下使能信号", index);
            } else {
                spdlog::error("手 {} 的 control_word 指针为空，无法发送下使能信号", index);
            }
        });
  // clang-format on
}

static size_t counter = 0;
void HumanoidRobot::updateAllJointDataToGlobal()
{
  std::array<GlobalData::MidFreqData::JointDataDisplay, NUM_OF_JOINTS> allJointData;

  // 收集所有关节数据
  for (int i = 0; i < NUM_OF_JOINTS; ++i)
  {
    const Joint *joint = m_deviceManager.getJointManager().getJointById(i);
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
  for (size_t i = 0; i < NUM_OF_JOINTS; i++)
  {
    if (m_globalData.low_freq.getSliderPositionUpdatedStatus(i))
    {
      m_deviceManager.getJointManager().setTargetPosition_CNT(i, m_globalData.low_freq.getSliderTargetPosition(i));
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
  static double positions[NUM_OF_JOINTS];
  static double velocities[NUM_OF_JOINTS];
  static double accelerations[NUM_OF_JOINTS];
  static double timestamp;
  static uint32_t lastSeqID;

  // 传入数组头部指针，尝试获取更新数据，若没有则跳过
  if (m_globalData.high_freq.getData(positions, velocities, accelerations, timestamp, lastSeqID))
  {
    for (int i = 0; i < NUM_OF_JOINTS; ++i)
    {
      // 测量设置目标位置代码的执行时长
      // auto start_time = std::chrono::high_resolution_clock::now();
      if (m_deviceManager.getJointManager().getJoint(i)->params.round_flag == true)
      {
        m_deviceManager.getJointManager().setTargetPosition_DEG(
            i, positions[i] * 1 + m_deviceManager.getJointManager().getZeroPosition_DEG(i));
      }
      else
      {
        m_deviceManager.getJointManager().setTargetPosition_DEG(
            i, positions[i] * -1 + m_deviceManager.getJointManager().getZeroPosition_DEG(i));
      }
      // m_deviceManager.getJointManager().setTargetPosition_DEG(i, positions[i]);
      //  auto end_time = std::chrono::high_resolution_clock::now();

      // 计算执行时间
      // auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - start_time);

      // 记录执行时间和目标位置
      // spdlog::debug("关节:{}_发送目标角度: {}, 执行时长: {} 纳秒", i, positions[i], duration.count());
    }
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

// void HumanoidRobot::handlePositionCheck()
// {
//   // spdlog::info("checking position");
//   m_deviceManager.getJointManager().forEachJoint([&](Joint &joint, size_t index) {
//     if (joint.data.status_word == 0x0000)
//     {
//       return;
//     }

//     if (joint.data.position_actual_value && joint.data.target_position)
//     {
//       int32_t actual_position = *joint.data.position_actual_value;

//       // 判断实际位置是否超出限位范围
//       if (m_deviceManager.getJointManager().isPositionExceedingLimits(static_cast<int>(index), actual_position))
//       {
//         // 实际位置超出限位范围，将目标位置设为最近的边界值
//         int32_t limited_target =
//             m_deviceManager.getJointManager().limitTargetPosition_CNT(static_cast<int>(index), actual_position);

//         m_deviceManager.getJointManager().setTargetPosition_CNT(static_cast<int>(index), limited_target);

//         if (m_globalData.low_freq.m_enable_state.load() == EnableState::ENABLED)
//         {
//           spdlog::warn("周期检测:关节 {} 实际位置 {} 超出限位范围，目标位置已设为边界值 {}", index, actual_position,
//                        limited_target);
//         }
//       }
//     }
//   });
// }

void HumanoidRobot::handleVelocityDataUpdates() {}

void HumanoidRobot::handleTorque()
{
  using namespace controller;
  if (!m_globalData.low_freq.m_torqueTestEnabled.load())
  {
    // m_deviceManager.getJointManager().setTargetTorque(joint_id, 0);
    return;
  }

  if (controller_data.zero_force_drag_enable.load())
  {
    spdlog::warn("zero_force_drag_enable!!");
    return;
  }

  auto &torque_array = m_globalData.low_freq.m_torqueValue;
  for (int i = 0; i < NUM_OF_JOINTS; ++i)
  {
    m_deviceManager.getJointManager().setTargetTorque_NM(i, torque_array.at(i).load());
  }
}

void HumanoidRobot::handleReturnToZero()
{
  // 检查是否有回零请求
  if (m_globalData.low_freq.isReturnToZeroRequested())
  {
    // 执行回零操作初始化
    executeReturnToZero();
    // 清除请求标志
    m_globalData.low_freq.m_returnToZeroRequested.store(false);
    // for (size_t i = 0; i < NUM_OF_JOINTS; i++)
    // {
    //   Joint *joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
    //   if (joint != nullptr)
    //   {
    //     auto offset =
    //         controller::controller_data.q_zero.at(i).load() * FULL_ROTATION_PULSES * joint->params.ratio / (2 *
    //         M_PI);
    //     joint->zero_position_CNT = static_cast<int32_t>(offset);
    //     spdlog::info("joint{} new zero_position:{}", i, offset);
    //   }
    //   else
    //   {
    //     spdlog::info("joint ptr is null");
    //   }
    // }
  }

  // 如果正在进行回零操作，则逐步向零点移动
  if (m_globalData.low_freq.isReturnToZeroInProgress() && !m_globalData.low_freq.isReturnToZeroRequested())
  {
    // 更新回零过程中的目标位置
    updateReturnToZeroProgress();

    // 检查回零是否完成
    if (isReturnToZeroCompleted())
    {
      m_globalData.low_freq.setReturnToZeroCompleted();
      m_globalData.low_freq.m_returnToZeroInProgress.store(false);
      spdlog::info("回零操作已完成");
    }
  }
}

void HumanoidRobot::executeReturnToZero()
{
  // 标记开始回零操作
  m_globalData.low_freq.m_returnToZeroInProgress.store(true);
  m_globalData.low_freq.resetReturnToZeroCounter();  // 重置回零计数器

  // spdlog::info("ready to return 0");
  // 初始化回零过程 - 保存当前实际位置作为起始位置
  for (size_t i = 0; i < NUM_OF_JOINTS; i++)
  {
    const Joint *joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
    if (joint && joint->data.position_actual_value)
    {
      int32_t actualPos = *joint->data.position_actual_value;
      // 将初始位置保存到回零目标位置变量中（作为起始位置）
      m_globalData.low_freq.setOriginnalPosition(static_cast<int>(i), actualPos);
      spdlog::debug("回零操作初始化_关节{}: 起始位置={}, 目标零点位置={}", i, actualPos, joint->zero_position_CNT);
    }
  }
}

static const double TOTAL_TIME = 3.0;                                        // 总共需要5秒完成回零
static const double CYCLE_TIME = 1.0 / 1000.0;                               // 周期时间
static const int TOTAL_CYCLES  = static_cast<int>(TOTAL_TIME / CYCLE_TIME);  // 总周期数
void HumanoidRobot::updateReturnToZeroProgress()
{
  // 获取当前周期计数
  int currentCycle = m_globalData.low_freq.getReturnToZeroCycleCount();

  // spdlog::info("current cycle count {}", currentCycle);
  //  检查是否已完成所有周期

  if (currentCycle >= TOTAL_CYCLES)
  {
    // 确保所有关节都到达零点位置, 最后发送一次零点位置
    for (size_t i = 0; i < NUM_OF_JOINTS; i++)
    {
      const Joint *joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
      if (joint)
      {
        int32_t zeroPos = joint->zero_position_CNT;
        m_deviceManager.getJointManager().setTargetPosition_CNT(i, zeroPos);
      }
    }
    return;
  }

  // 计算进度比例 (使用平滑的S形曲线)
  double t = static_cast<double>(currentCycle) / static_cast<double>(TOTAL_CYCLES);
  // 使用S形曲线使运动更加平滑: s(t) = 3t² - 2t³
  double progressRatio = 3.0 * t * t - 2.0 * t * t * t;

  // 更新每个关节的目标位置
  for (size_t i = 0; i < NUM_OF_JOINTS; i++)
  {
    const Joint *joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
    if (joint && joint->data.position_actual_value)
    {
      int32_t actualPos = *joint->data.position_actual_value;
      int32_t zeroPos   = joint->zero_position_CNT;  // 零点位置

      // 获取回零操作开始时的初始位置
      int32_t initialPos = m_globalData.low_freq.getOriginnalPosition(static_cast<int>(i));

      // 计算当前位置 (线性插值)
      int32_t currentTarget = initialPos + static_cast<int32_t>((zeroPos - initialPos) * progressRatio);

      // 更新目标位置
      m_deviceManager.getJointManager().setTargetPosition_CNT(i, currentTarget);

      // spdlog::debug("回零过程_关节{}: 当前位置={}, 起始位置={}, 零点位置={}, 目标位置={}, 进度={:.1f}%",
      //              i, actualPos, initialPos, zeroPos, currentTarget, progressRatio * 100.0);
    }
  }

  // 增加周期计数器
  m_globalData.low_freq.incrementReturnToZeroCounter();
}

bool HumanoidRobot::isReturnToZeroCompleted()
{
  const double angleTolerance = 0.3;  // 角度容差，0.3度

  if (m_globalData.low_freq.getReturnToZeroCycleCount() < TOTAL_CYCLES)
  {
    // spdlog::debug("回零未完成，周期计数: {} < {}",
    //               m_globalData.low_freq.getReturnToZeroCycleCount(), TOTAL_CYCLES);
    return false;  // 还没完成所有周期
  }

  // 检查所有关节是否都到达零点位置附近
  for (size_t i = 0; i < NUM_OF_JOINTS; i++)
  {
    const Joint *joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
    if (joint && joint->data.position_actual_value)
    {
      int32_t actualPos = *joint->data.position_actual_value;
      int32_t targetPos = joint->zero_position_CNT;

      // 将脉冲差值转换为角度差值进行比较
      double pulseDiff = std::abs(static_cast<double>(actualPos - targetPos));
      double angleDiff = (pulseDiff / static_cast<double>(joint->roundNum_CNT)) * FULL_CIRCLE_DEG;

      // 检查角度差值是否大于容差
      if (angleDiff > angleTolerance)
      {
        // spdlog::debug("关节 {} 未到达零点: 实际位置={}, 目标位置={}, 脉冲差值={}, 角度差值={}°", i, actualPos,
        //               targetPos, pulseDiff, angleDiff);
        return false;  // 至少有一个关节未到达零点
      }
    }
    else
    {
      spdlog::debug("关节 {} 无效或位置指针为空", i);
    }
  }

  spdlog::info("所有关节均已回到零点位置，回零完成");
  return true;  // 所有关节都已到达零点附近且完成所有周期
}

void HumanoidRobot::updateJointParamsToGlobal()
{
  m_deviceManager.getJointManager().forEachJoint([&](const Joint &joint, size_t index) {
    m_globalData.low_freq.setJointParam(
        static_cast<int>(index), joint.zero_position_CNT, joint.params.ratio, joint.params.round_flag

    );
    spdlog::debug("更新关节 {} 参数到共享数据区: offset={}, ratio={}, round_flag={}", index, joint.zero_position_CNT,
                 joint.params.ratio, joint.params.round_flag);
  });
}

// ************************ Zhang Fan **************************

bool HumanoidRobot::cstDefaultOutput()
{
  auto& g = controller::controller_data;
  if (g.cst_enable_status_.load() == 0)
  {
    for (size_t i = 0; i < NUM_OF_JOINTS; i++)
    {
      m_deviceManager.getJointManager().setTargetTorque_NM(i, 0);
    }
    return true;
  }
  return false;
}

void HumanoidRobot::updateControllerData()
{
  // spdlog::info("start updateControllerData");
  auto &g = controller::controller_data;
  using namespace controller;
  int write_idx                      = 1 - g.current_data_buffer.load();
  g.data_buffers[write_idx].has_data = true;
  const auto &start_time             = m_globalData.high_freq.start_time;
  const auto &current_time           = std::chrono::steady_clock::now();
  const long long elapsed_time =
      std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
  g.data_buffers[write_idx].time_ms = std::move(elapsed_time);
  // spdlog::info("tring for loop");
  for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
  {
    g.data_buffers[write_idx].q.at(i) = m_deviceManager.getJointManager().getJointPosRad(i);
    // spdlog::info("posRad");
    g.data_buffers[write_idx].dq.at(i) = m_deviceManager.getJointManager().getJointVelRad(i);
    // spdlog::info("velrad");
    // if(i == 0)
    // {
    //   printf("%.3f\n",g.data_buffers[write_idx].dq.at(i));
    // }
    g.data_buffers[write_idx].tau.at(i) = m_deviceManager.getJointManager().getJointTau(i);
    // spdlog::info("jointtau");
    g.data_buffers[write_idx].tau_motor.at(i) = m_deviceManager.getJointManager().getJointTauMotor(i);
    // spdlog::info("taumotor");
  }

  g.current_data_buffer.store(write_idx);  // 切换缓冲区
                                           // spdlog::info("end updateControllerData");
}

void HumanoidRobot::runIdentifitionTraj()
{
  for (int i = 0; i < NUM_OF_JOINTS; ++i)
  {
    if (!m_globalData.low_freq.joint_control_status.at(i))
      continue;
    double vel = m_globalData.high_freq.target_vel_rad.at(i);
    // if(vel != 0.0f)
    // {
    //     printf("~joint:%d vel:%.3f\n",i,vel);
    // }

    m_deviceManager.getJointManager().setTargetVelocity_RAD(i, vel);
  }
}

void HumanoidRobot::runZeroForceDrag()
{
  auto& g = controller::controller_data;
  if (g.cst_enable_status_ != 2 && g.cst_enable_status_ != 3)
  {
    return;
  }

  const auto cmds = g.control_cmd[g.current_control_cmd.load()].tau_cmd;
  // printf("\n\033[31mrunZeroForceDrag!\033[0m\n");
  for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
  {
    m_deviceManager.getJointManager().setTargetTorque_NM(i, cmds.at(i));
  }
}

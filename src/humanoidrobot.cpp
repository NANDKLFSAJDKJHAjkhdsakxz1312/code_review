#include "humanoidrobot.h"

#include <sched.h>    /* sched_setscheduler() */
#include <sys/mman.h> /* mlockall() */

#include <QDebug>
#include <QThread>
#include <algorithm>  // 必须包含这个以使用 std::clamp
#include <csignal>
#include <iomanip>
#include <iostream>

#include "config/get_config.hpp"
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

// In implementation file
// static void stop(int sig)
// {
//   spdlog::info("接收到信号: {}", sig);
//   if (task_ptr)
//   {
//     if (global_data_ptr)
//     {
//       // 获取当前使能状态
//       EnableState currentState = global_data_ptr->low_freq.getEnableState();
//       if (currentState == EnableState::ENABLED || currentState == EnableState::ENABLING)
//       {
//         // 若当前已使能，设置为去使能状态
//         global_data_ptr->low_freq.setEnableState(EnableState::DISABLING);
//       }
//     }

//     // 使用异步信号安全的睡眠函数等待100ms, 等待状态机响应
//     struct timespec ts;
//     ts.tv_sec  = 0;
//     ts.tv_nsec = 100000000L;  // 100ms
//     nanosleep(&ts, NULL);
//     task_ptr->stop();
//     task_ptr = nullptr;

//     spdlog::info("EtherCAT主站任务已停止, 信号: {}", sig);
//   }
//   else
//   {
//     spdlog::warn("无法停止任务: taskPtr指针为空, 信号: {}", sig);
//   }

//   // 对于崩溃信号，记录错误并退出
//   if (sig == SIGSEGV || sig == SIGABRT || sig == SIGFPE || sig == SIGBUS || sig == SIGILL)
//   {
//     spdlog::critical("程序因信号 {} 崩溃，已执行清理操作", sig);
//     // 重新发送信号以确保程序终止
//     std::raise(sig);
//   }
// }

HumanoidRobot::HumanoidRobot(HumanoidRobotData& data)
    : m_globalData(GlobalData::getInstance()),
      csv_saver_(std::make_unique<controller::CsvSaver<15>>("/home/root/traj_test_data.csv")),
      data_(data),
      mainTask(nullptr),
      fsm_(std::make_unique<RobotFSM>(&m_deviceManager))
{
  lockMemoryForRealtime();
  global_data_ptr = &m_globalData;
  spdlog::info("starting_init_myrobot");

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
    auto config = ecmaster::loadConfig(config::getMasterConfig());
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

      success &= mainTask->try_register_pdo_entry(joint.data.control_word,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6040 + pdo_offset), 0, 16},
                                                  false);
      success &= mainTask->try_register_pdo_entry(joint.data.error_code,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x603F + pdo_offset), 0, 16},
                                                  true);
      success &= mainTask->try_register_pdo_entry(joint.data.status_word,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6041 + pdo_offset), 0, 16},
                                                  true);
      success &= mainTask->try_register_pdo_entry(joint.data.mode_of_operation,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6060 + pdo_offset), 0, 8},
                                                  false);

      success &= mainTask->try_register_pdo_entry(joint.data.target_position,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x607a + pdo_offset), 0, 32},
                                                  false);  // int32_t 地址需完整计算
      success &= mainTask->try_register_pdo_entry(joint.data.target_velocity,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x60FF + pdo_offset), 0, 32},
                                                  false);
      success &= mainTask->try_register_pdo_entry(joint.data.target_torque,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6071 + pdo_offset), 0, 16},
                                                  false);
      success &= mainTask->try_register_pdo_entry(joint.data.torque_motor_value,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6077 + pdo_offset), 0, 16},
                                                  true);

      success &= mainTask->try_register_pdo_entry(joint.data.position_actual_value,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x6064 + pdo_offset), 0, 32},
                                                  true);
      success &= mainTask->try_register_pdo_entry(joint.data.velocity_actual_value,
                                                  joint.getSlaveId(),
                                                  {static_cast<uint16_t>(0x606C + pdo_offset), 0, 32},
                                                  true);

      if (joint.brand == JointBrand::SELF)
      {
        success &= mainTask->try_register_pdo_entry(joint.data.torque_actual_value,
                                                    joint.card_slave_id,
                                                    {static_cast<uint16_t>(joint.torque_addr), 0, 16},
                                                    true);
        spdlog::debug("torque_addr PDO for : 0x{:04x}", joint.torque_addr);

        success &= mainTask->try_register_pdo_entry(joint.data.brake_ctrl,
                                                    joint.card_slave_id,
                                                    {static_cast<uint16_t>(joint.brake_addr), 0, 16},
                                                    false);
        spdlog::debug("brake_addr PDO for : 0x{:04x}", joint.brake_addr);
      }
      else if (joint.brand == JointBrand::TI5)
      {
        success &= mainTask->try_register_pdo_entry(joint.data.torque_actual_value,
                                                    joint.getSlaveId(),
                                                    {static_cast<uint16_t>(0x6077 + pdo_offset), 0, 16},
                                                    true);
      }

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

// void HumanoidRobot::taskCycleCallback_set()
// {
//   spdlog::debug("set_cycle_callback!!!");

//   mainTask->set_cycle_callback([this]() {

//     if (!data_.is_controller_enabled)
//     {  // spdlog::info("in cycle call back");
//       switch (m_globalData.low_freq.m_mode.load())
//       {
//         case CSP_Mode:
//           // 处理零点返回
//           handleReturnToZero();

//           // 处理滑条控制更新
//           handleSliderControlUpdates();

//           // 处理轨迹数据更新
//           handleTrajectoryDataUpdates();

//           break;

//         case CSV_Mode:
//           // 处理正弦数据-测试
//           handleSinusoidalData();

//           runIdentifitionTraj();

//           break;

//         case CST_Mode:
//           // 处理力矩数据-待开发测试
//           // if (cstDefaultOutput()) break;

//           handleTorque();

//           // runZeroForceDrag();

//           break;

//         default:
//           // spdlog::info("Not_Init, wrong operation mode");
//           break;
//       }

//       switch (m_globalData.low_freq.m_handPose.load())
//       {
//         case 0:  // 回到原位
//           // spdlog::info("try using pose ZERO");
//           m_deviceManager.getHandManager().forEachHand([&](Hand& hand, size_t index) {
//             *hand.data.jointTargetPosition1 = 0xFF;
//             *hand.data.jointTargetPosition2 = 0xFF;
//             *hand.data.jointTargetPosition3 = 0xFF;
//             *hand.data.jointTargetPosition4 = 0xFF;
//             *hand.data.jointTargetPosition5 = 0xFF;
//             *hand.data.jointTargetPosition6 = 0xFF;
//             *hand.data.jointTargetPosition7 = 0xFF;
//             // spdlog::info("joint 1 position: 0x{:02x}", *hand.data.jointActualPosition1);
//             // spdlog::info("can_status: 0x{:02x}", *hand.data.can_status);
//           });
//           break;
//         case 1:  // 抓握水瓶
//           // spdlog::info("try using pose grab bottle");
//           m_deviceManager.getHandManager().forEachHand([&](Hand& hand, size_t index) {
//             *hand.data.jointTargetPosition1 = 0xb0;
//             *hand.data.jointTargetPosition2 = 0x00;
//             *hand.data.jointTargetPosition3 = 0xb0;
//             *hand.data.jointTargetPosition4 = 0xb0;
//             *hand.data.jointTargetPosition5 = 0xb0;
//             *hand.data.jointTargetPosition6 = 0xb0;
//             *hand.data.jointTargetPosition7 = 0xff;
//             // spdlog::info("can_status: 0x{:02x}", *hand.data.can_status);
//           });
//           break;
//         case 2:  // 在线运动
//         {
//           // 静态变量，保持跨循环状态
//           static std::array<HAND_DATA_TYPE, HAND_JOINTS_NUM> rightHandData;
//           static std::array<HAND_DATA_TYPE, HAND_JOINTS_NUM> leftHandData;
//           static uint32_t lastHandSeqID = 0;  // 记录上次处理的数据版本号

//           // 尝试获取新数据
//           // 如果没有新数据 (30Hz 还没来)，这里瞬间返回 false，不会阻塞，也不会执行后续的 if 块
//           if (m_globalData.getNewHandData(rightHandData, leftHandData, lastHandSeqID))
//           {
//             // === 只有当有新数据帧时，才执行以下代码 ===
//             // clamp 限制范围在 0.0 到 255.0 之间，防止溢出
//             auto safeCast = [](HAND_DATA_TYPE val) -> uint8_t {
//               // 假设输入已经是 0-255 的数值。如果是 0-1 或 弧度，需要在这里乘以系数。
//               return static_cast<uint8_t>(std::clamp(val, 0.0, 255.0));
//             };

//             // --- 处理右手 ---
//             Hand* rightHand = m_deviceManager.getHandManager().getHand(0);
//             if (rightHand != nullptr)
//             {
//               *rightHand->data.jointTargetPosition1 = safeCast(rightHandData[0]);
//               *rightHand->data.jointTargetPosition2 = safeCast(rightHandData[1]);
//               *rightHand->data.jointTargetPosition3 = safeCast(rightHandData[2]);
//               *rightHand->data.jointTargetPosition4 = safeCast(rightHandData[3]);
//               *rightHand->data.jointTargetPosition5 = safeCast(rightHandData[4]);
//               *rightHand->data.jointTargetPosition6 = safeCast(rightHandData[5]);
//               *rightHand->data.jointTargetPosition7 = safeCast(rightHandData[6]);
//             }

//             // --- 处理左手 ---
//             Hand* leftHand = m_deviceManager.getHandManager().getHand(1);
//             if (leftHand != nullptr)
//             {
//               *leftHand->data.jointTargetPosition1 = safeCast(leftHandData[0]);
//               *leftHand->data.jointTargetPosition2 = safeCast(leftHandData[1]);
//               *leftHand->data.jointTargetPosition3 = safeCast(leftHandData[2]);
//               *leftHand->data.jointTargetPosition4 = safeCast(leftHandData[3]);
//               *leftHand->data.jointTargetPosition5 = safeCast(leftHandData[4]);
//               *leftHand->data.jointTargetPosition6 = safeCast(leftHandData[5]);
//               *leftHand->data.jointTargetPosition7 = safeCast(leftHandData[6]);
//             }
//             // 测试用，证明进入了手部数据处理的部分
//             static int logCounter = 0;
//             if (++logCounter >= 30)
//             {
//               spdlog::info("Hand data streaming... SeqID: {}", lastHandSeqID);
//               logCounter = 0;
//             }
//           }
//         }
//         break;
//         case 3:  // 周期运动 (Periodic Motion Test)
//         {
//           // === 频率控制: 1000Hz -> 50Hz ===
//           // 使用 static 变量保存计数，每 20ms 进入一次逻辑
//           static uint32_t tick_counter = 0;
//           if (++tick_counter % 20 != 0)
//           {
//             // 如果不是第20次tick，直接跳出，维持上一帧数据或不做操作
//             // 注意：若这里直接 break，需要确保硬件有看门狗或保持功能。
//             // 如果需要每一毫秒都发指令，可以将下面的发送逻辑移到 if 外面，但计算逻辑在里面。
//             // 这里假设 deviceManager 会缓存上一帧数据或仅需 50Hz 更新。
//             break;
//           }

//           // === 运动逻辑参数 ===
//           // 设定每个动作周期的帧数
//           const int FRAMES_PER_STAGE = 200;
//           const int TOTAL_STAGES     = 3;
//           const double PI            = 3.14159265358979323846;

//           // 静态变量记录当前帧位置
//           static uint32_t frame_index = 0;

//           // 计算当前处于哪个阶段 (0:四指+旋转, 1:拇指弯曲, 2:拇指横摆)
//           int current_stage = (frame_index / FRAMES_PER_STAGE) % TOTAL_STAGES;

//           // 计算当前阶段内的进度 (0 ~ FRAMES_PER_STAGE)
//           int stage_progress = frame_index % FRAMES_PER_STAGE;

//           // === 生成正弦波数据 ===
//           // 目标：从 0xFF(全开) -> 0x00(全闭) -> 0xFF(全开)
//           // 使用 cos 函数: cos(0)=1, cos(pi)=-1, cos(2pi)=1
//           // 映射关系: angle 从 0 到 2*PI
//           double angle = (double)stage_progress / (double)FRAMES_PER_STAGE * 2.0 * PI;

//           // 计算值: (cos(angle) + 1) * 127.5
//           // 结果范围: [0, 255] -> [0x00, 0xFF]
//           // 加上 static_cast 强转
//           uint8_t wave_value = static_cast<uint8_t>(117.5 * (std::cos(angle) + 1.0) + 20);

//           // 默认所有关节复位到 0xFF (原点)
//           uint8_t pos[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};  // 索引0不用，1-7对应关节

//           // 根据阶段赋值
//           switch (current_stage)
//           {
//             case 0:  // 阶段1: 四指(3,4,5,6) + 拇指(1)
//               pos[3] = wave_value;
//               pos[4] = wave_value;
//               pos[5] = wave_value;
//               pos[6] = wave_value;
//               pos[1] = wave_value;
//               break;

//             case 1:  // 阶段2: 拇指rotate(7)
//               pos[7] = wave_value;
//               break;

//             case 2:  // 阶段3: 拇指横摆(2)
//               pos[2] = wave_value;
//               break;
//           }

//           // === 下发数据 ===
//           m_deviceManager.getHandManager().forEachHand([&](Hand& hand, size_t index) {
//             *hand.data.jointTargetPosition1 = pos[1];
//             *hand.data.jointTargetPosition2 = pos[2];
//             *hand.data.jointTargetPosition3 = pos[3];
//             *hand.data.jointTargetPosition4 = pos[4];
//             *hand.data.jointTargetPosition5 = pos[5];
//             *hand.data.jointTargetPosition6 = pos[6];
//             *hand.data.jointTargetPosition7 = pos[7];
//           });

//           // 为了调试，可以每秒(50帧)打印一次日志
//           // if (frame_index % 50 == 0) {
//           //     spdlog::info("Periodic Test: Stage {}, Value {}, Freq check {}", current_stage,
//           wave_value,
//           //     tick_counter);
//           // }

//           // 推进帧数
//           frame_index++;

//           // 防止溢出 (可选，虽然 uint32 很大)
//           if (frame_index >= FRAMES_PER_STAGE * TOTAL_STAGES) { frame_index = 0; }
//         }
//         break;
//       }
//     }
//     else
//     { auto cmd = data_.control_cmd[data_.current_control_cmd.load()];
//       switch (cmd.control_type)
//       {
//         case HumanoidRobotData::ControlType::kNotEnable:

//           break;
//         case HumanoidRobotData::ControlType::kCSP:
//           for (int i = 0; i < NUM_OF_DUAL_ARMS_JOINTS; ++i)
//           {
//             m_deviceManager.getJointManager().setTargetPosition_RAD(i,
//                                                                     data_.control_cmd[cur_index].q_d.at(i));
//           }
//           break;
//         case HumanoidRobotData::ControlType::kCSV:
//           for (int i = 0; i < NUM_OF_DUAL_ARMS_JOINTS; ++i)
//           {
//             m_deviceManager.getJointManager().setTargetVelocity_RAD(i,
//                                                                     data_.control_cmd[cur_index].dq_d.at(i));
//           }
//           break;
//         case HumanoidRobotData::ControlType::kCST:
//           for (int i = 0; i < NUM_OF_DUAL_ARMS_JOINTS; ++i)
//           {
//             m_deviceManager.getJointManager().setTargetTorque_NM(i,
//             data_.control_cmd[cur_index].tau_d.at(i));
//           }
//           break;
//         case HumanoidRobotData::ControlType::kHoming:

//           break;
//         default:
//           break;
//       }
//     }
//     // if (need_switch_mode)
//     // {
//     //   if (!mode_op_sdo->is_busy())
//     //   {
//     //     mode_op_sdo->write_async(9);  // CSV Mode
//     //     need_switch_mode = false;
//     //   }
//     // }

//     // // --- 读取示例 ---
//     // // 比如：每 1000 个周期查一次错误码
//     // static int count = 0;
//     // if (count++ > 1000)
//     // {
//     //   count = 0;
//     //   error_code_sdo->read_async();  // 仅仅发起请求，不阻塞
//     // }

//     // // 检查读取结果
//     // if (error_code_sdo->get_state() == SdoState::Success)
//     // {
//     //   uint32_t err = error_code_sdo->get_value();
//     //   if (err != 0)
//     //   {
//     //     // 处理报警...
//     //   }
//     // }
//   });
// }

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

// // ==========================================
// // 1. 对外接口部分 (Trigger Logic)
// // ==========================================
// void HumanoidRobot::handleSdoTest()
// {
//   // 假设周期为 1ms，则 2000 代表 2秒一个测试大循环
//   static uint32_t cycle_counter = 0;

//   // 当前周期在 0~1999 之间的位置
//   uint32_t phase = cycle_counter % 2000;

//   // 用于切换写入值的变量 (偶数次循环写1000，奇数次写2000)
//   static int32_t value_to_write = 1000;
//   if (phase == 0) { value_to_write = (value_to_write == 1000) ? 2000 : 1000; }

//   m_deviceManager.getJointManager().forEachJoint([&](Joint& joint, size_t index) {
//     if (!joint.getId() == 0) { return; }
//     // 获取 max_torque 的引用，方便操作
//     auto& sdo_obj = joint.sdo.max_torque;

//     // ==========================================================
//     // 阶段 1: 发起写入 (Write Request) - 时间点: 0ms
//     // ==========================================================
//     if (phase == 0)
//     {
//       if (!sdo_obj.is_busy())
//       {
//         sdo_obj.write(value_to_write);
//         spdlog::info("[SDO Check] Joint {} -> WRITE Request sent: {}", joint.getId(), value_to_write);
//       }
//       else
//       {
//         spdlog::warn("[SDO Check] Joint {} -> WRITE Busy (Skipped)", joint.getId());
//       }
//     }

//     // ==========================================================
//     // 阶段 2: 检查写入结果 (Check Write) - 时间点: 200ms
//     // ==========================================================
//     if (phase == 200)
//     {
//       if (sdo_obj.is_success())
//       {
//         spdlog::info("[SDO Check] Joint {} -> WRITE Confirmed Success.", joint.getId());
//       }
//       else if (sdo_obj.is_error())
//       {
//         // 记得看 dmesg
//         spdlog::error("[SDO Check] Joint {} -> WRITE Failed!", joint.getId());
//       }
//       else if (sdo_obj.is_busy())
//       {
//         spdlog::warn("[SDO Check] Joint {} -> WRITE Still Busy after 200ms!", joint.getId());
//       }
//     }

//     // ==========================================================
//     // 阶段 3: 发起回读 (Read Request) - 时间点: 1000ms
//     // ==========================================================
//     if (phase == 1000)
//     {
//       if (!sdo_obj.is_busy())
//       {
//         sdo_obj.request_read();
//         spdlog::info("[SDO Check] Joint {} -> READ Request sent", joint.getId());
//       }
//       else
//       {
//         spdlog::warn("[SDO Check] Joint {} -> READ Busy (Skipped)", joint.getId());
//       }
//     }

//     // ==========================================================
//     // 阶段 4: 检查回读结果 (Check Read) - 时间点: 1200ms
//     // ==========================================================
//     if (phase == 1200)
//     {
//       if (sdo_obj.is_success())
//       {
//         // 读取回来的值
//         int32_t read_val = sdo_obj.read();

//         if (read_val == value_to_write)
//         {
//           spdlog::info("[SDO Check] Joint {} -> READ Success. Value: {} (MATCHED)", joint.getId(),
//           read_val);
//         }
//         else
//         {
//           spdlog::warn("[SDO Check] Joint {} -> READ Success. Value: {} (MISMATCH, Expected: {})",
//                        joint.getId(),
//                        read_val,
//                        value_to_write);
//         }
//       }
//       else if (sdo_obj.is_error()) { spdlog::error("[SDO Check] Joint {} -> READ Failed!", joint.getId());
//       }
//     }
//   });

//   cycle_counter++;
// }

// // ==========================================
// // 1. 对外触发接口
// // ==========================================
// bool HumanoidRobot::requestHoming()
// {
//   // 1. 检查当前控制模式是否正确
//   if (m_globalData.low_freq.m_mode.load() != OP_MODE::Homing)
//   {
//     spdlog::warn("Request homing failed: Robot is not in Homing Mode (0x06).");
//     return false;
//   }

//   // 2. 检查是否已经在执行中
//   if (m_is_homing_configuring)
//   {
//     spdlog::warn("Homing sequence is already in progress.");
//     return true;
//   }

//   // 3. 初始化回原序列状态机
//   m_homing_joint_index    = 0;
//   m_is_homing_configuring = true;
//   spdlog::info("Homing sequence requested. Starting sequential SDO configuration.");

//   return true;
// }

// ==========================================
// 2. 周期执行逻辑 (1kHz Cycle)
// ==========================================
// void HumanoidRobot::handleHomingSequence()
// {
//   // 如果没有触发回原配置，直接返回
//   if (!m_is_homing_configuring) return;

//   // 获取关节总数
//   int num_joints = m_deviceManager.getJointManager().getJointCount();

//   // 1. 检查是否所有关节都已配置完成
//   if (m_homing_joint_index >= num_joints)
//   {
//     spdlog::info("All joints SDO configured. Starting actual homing (PDO triggering).");

//     // 【下一步操作】所有SDO配置完成后，这里可以通过PDO同时触发所有电机的控制字Bit 0
//     // m_deviceManager.getJointManager().forEachJoint([&](Joint& joint, size_t idx) {
//     //     if (joint.data.control_word) *joint.data.control_word |= 0x01;
//     // });

//     // 配置流程结束
//     m_is_homing_configuring = false;
//     return;
//   }

//   // 2. 获取当前需要配置的关节
//   auto joint = m_deviceManager.getJointManager().getJointById(m_homing_joint_index);
//   if (!joint)
//   {
//     m_homing_joint_index++;  // 跳过无效关节
//     return;
//   }

//   // 3. 处理当前关节的 SDO 读写状态机
//   if (joint->sdo.homing_method.is_success())
//   {
//     // 成功，移动到下一个关节
//     spdlog::info("Joint {} Homing Method SDO configured successfully.", m_homing_joint_index);
//     m_homing_joint_index++;
//   }
//   else if (!joint->sdo.homing_method.is_busy())
//   {
//     // 发送写请求：写入 35 到 0x6098
//     joint->sdo.homing_method.write(35);
//     spdlog::debug("Sending Homing Method SDO (35) to Joint {}", m_homing_joint_index);
//   }
//   // else: 如果 is_busy() 为 true，说明EtherCAT主站正在处理，直接等待下一周期
// }

// bool HumanoidRobot::requestEnable(OP_MODE mode)
// {
//   // // 1. 设置允许使能标志，FSM 会在 taskCycleCallback 中读取此标志并触发 ENABLING 状态
//   // data_.enable_req = true;

//   // // 2. 注意：ControllerThread 也需要负责将 control_cmd 设置为对应的模式
//   // // 这里仅作为简单的触发开关

//   // spdlog::info("Legacy requestEnable called. Set enable_req = true.");
//   // return true;
// }

// void HumanoidRobot::requestDisable()
// {
//   // // 设置禁止标志，FSM 会检测到并切换到 DISABLING 状态
//   // data_.enable_req = false;

//   // spdlog::info("Legacy requestDisable called. Set enable_req = false.");
// }

// ==========================================
// 2. 内部辅助逻辑
// ==========================================

// bool HumanoidRobot::isHardwareReady()
// {
//   // 检查是否有任何电机状态码为0x0000
//   const auto& jointDataArray = m_globalData.mid_freq.getAllJointData();
//   for (const auto& jointData : jointDataArray)
//   {
//     if (jointData.status_word == 0x0000)
//     {
//       spdlog::warn("Joint detection failed: status_word is 0x0000.");
//       return false;
//     }
//   }
//   return true;
// }

// void HumanoidRobot::resetEnableCounter()
// {
//   enable_sequence_index = 0;
//   enable_cycle_counter  = 0;
//   disable_cycle_counter = 0;
//   disable_attempts      = 0;
// }

// ==========================================
// 3. 循环执行逻辑 (Cycle Logic )
// ==========================================
// void HumanoidRobot::handleEnableSequence()
// {
//   // 根据当前状态处理
//   switch (m_globalData.low_freq.getEnableState())
//   {
//     case EnableState::DISABLING:
//       handleDisableProgress();
//       handleHandDisable();
//       break;
//     case EnableState::ENABLING:
//       handleEnableProgress();
//       handleHandEnable();
//       break;
//     default:
//       // DISABLED 和 ENABLED 状态不需要特殊处理
//       break;
//   }
// }

// void HumanoidRobot::handleEnableProgress()
// {
//   // 每20个周期处理一次
//   if (++enable_cycle_counter < 20) return;
//   enable_cycle_counter = 0;

//   JointBrand brand = m_deviceManager.getJointManager().getPrimaryBrand();
//   spdlog::debug("current brand of joint is {}", brand == JointBrand::SELF ? "self" : "Ti5");

//   // 确定使用哪个序列和序列长度
//   const uint16_t* enable_sequence;
//   uint8_t sequence_size;

//   if (brand == JointBrand::TI5)
//   {
//     enable_sequence = ENABLE_SEQUENCE_Ti5.data();
//     sequence_size   = ENABLE_SEQUENCE_Ti5.size();
//   }
//   else if (brand == JointBrand::SELF)
//   {
//     enable_sequence = ENABLE_SEQUENCE_SELF.data();
//     sequence_size   = ENABLE_SEQUENCE_SELF.size();
//   }
//   spdlog::debug("sequence_size = {}", sequence_size);

//   uint8_t index = enable_sequence_index;

//   if (index >= sequence_size)
//   {
//     m_globalData.low_freq.setEnableState(EnableState::ENABLED);

//     m_deviceManager.getJointManager().setOperationWord(m_globalData.low_freq.m_mode.load());

//     int8_t mode = m_globalData.low_freq.m_mode.load();
//     spdlog::debug("发送操作模式: 0x{:04x}", mode);
//     m_deviceManager.getJointManager().forEachJoint([&](Joint& joint, size_t index) {
//       joint.is_enabled = true;

//       if (joint.brand == JointBrand::SELF)
//       {
//         if (joint.data.brake_ctrl != nullptr)
//         {
//           *joint.data.brake_ctrl = 0x1;
//           spdlog::debug("成功向关节 {} 发送抱闸释放信号", index);
//         }
//         else
//         {
//           spdlog::error("关节 {} 的 brake_ctrl 指针为空，无法解抱闸", index);
//         }
//       }
//     });

//     resetEnableCounter();
//     return;
//   }

//   // 发送当前控制字
//   m_deviceManager.getJointManager().setControlWord(enable_sequence[index]);
//   spdlog::debug("发送控制字: 0x{:04x}", enable_sequence[index]);

//   // 此处为了防止初始化完成后电机突然回到默认的目标位置0，所以要把实际位置发送到目标位置，防止跳动
//   for (int i = 0; i < NUM_OF_JOINTS; ++i)
//   {
//     auto joint = m_deviceManager.getJointManager().getJointById(i);
//     if (joint != nullptr) { m_deviceManager.getJointManager().fixActualPosition(i); }
//   }
//   enable_sequence_index++;
// }

// void HumanoidRobot::handleDisableProgress()
// {
//   // 每 5 周期处理一次
//   if (++disable_cycle_counter < 5) return;
//   disable_cycle_counter = 0;
//   m_deviceManager.getJointManager().forEachJoint([&](Joint& joint, size_t index) {
//     joint.is_enabled            = false;
//     *joint.data.target_position = *joint.data.position_actual_value;
//     if (joint.data.brake_ctrl != nullptr)
//     {
//       *joint.data.brake_ctrl      = 0;
//       *joint.data.target_torque   = 0;
//       *joint.data.target_velocity = 0;
//     }
//     spdlog::debug("成功向关节 {} 发送下使能信号，锁定位置", index);
//   });

//   JointBrand brand = m_deviceManager.getJointManager().getPrimaryBrand();
//   if (brand == JointBrand::TI5) { m_deviceManager.getJointManager().setControlWord(DISABLE_TI5_MODULE); }

//   else if (brand == JointBrand::SELF)
//   {
//     // 发送急停信号
//     m_deviceManager.getJointManager().setControlWord(DISABLE_SELF_MODULE);
//   }

//   disable_attempts++;

//   // 检查是否完成5次发送
//   if (disable_attempts >= 5)
//   {
//     m_globalData.low_freq.setEnableState(EnableState::DISABLED);
//     resetEnableCounter();
//   }
// }

// void HumanoidRobot::handleEnableError()
// {
//   // 错误处理逻辑 - 转换为下使能状态
//   requestDisable();
//   spdlog::error("Enable sequence failed at step {%d}", enable_sequence_index.load());
// }

// void HumanoidRobot::handleHandEnable()
// {
//   // 给手控制字发送响应信号
//   // clang-format off
//     m_deviceManager.getHandManager().forEachHand([&](Hand &hand, size_t index)
//         {
//             if (hand.data.control_word != nullptr) {
//                 *hand.data.control_word = 0xC2;

//                 *hand.data.jointTorqueLimit1= 0XAA;
//                 *hand.data.jointTorqueLimit2= 0XAA;
//                 *hand.data.jointTorqueLimit3= 0XAA;
//                 *hand.data.jointTorqueLimit4= 0XAA;
//                 *hand.data.jointTorqueLimit5= 0XAA;
//                 *hand.data.jointTorqueLimit6= 0XAA;
//                 *hand.data.jointTorqueLimit7= 0XAA;

//                 *hand.data.jointVelocitySetting1= 0XB0;
//                 *hand.data.jointVelocitySetting2= 0XB0;
//                 *hand.data.jointVelocitySetting3= 0XB0;
//                 *hand.data.jointVelocitySetting4= 0XB0;
//                 *hand.data.jointVelocitySetting5= 0XB0;
//                 *hand.data.jointVelocitySetting6= 0XB0;
//                 *hand.data.jointVelocitySetting7= 0XB0;

//                 spdlog::debug("成功向手 {} 发送使能信号", index);
//             } else {
//                 spdlog::error("手 {} 的 control_word 指针为空，无法发送使能信号", index);
//             }
//         }
//     );
//   // clang-format on
// }

// void HumanoidRobot::handleHandDisable()
// {
//   // 给手控制字发送信号
//   // clang-format off
//     m_deviceManager.getHandManager().forEachHand([&](Hand &hand, size_t index)
//         {
//             if (hand.data.control_word != nullptr) {
//                 *hand.data.control_word = 0x00;
//                 spdlog::debug("成功向手 {} 发送下使能信号", index);
//             } else {
//                 spdlog::error("手 {} 的 control_word 指针为空，无法发送下使能信号", index);
//             }
//         });
//   // clang-format on
// }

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
    bool save_flg = false;
    if (csv_counter_++ == 10)
    {
      save_flg     = true;
      csv_counter_ = 0;
      row_data[0]  = timestamp;
    }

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

      if (save_flg)
      {
        row_data[i * 2 + 1] = positions[i] * 1 + m_deviceManager.getJointManager().getZeroPosition_DEG(i);
        row_data[i * 2 + 2] = m_deviceManager.getJointManager().getJointPosRad(i) * 180 / M_PI;
      }

      // m_deviceManager.getJointManager().setTargetPosition_DEG(i, positions[i]);
      //  auto end_time = std::chrono::high_resolution_clock::now();

      // 计算执行时间
      // auto duration = std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - start_time);

      // 记录执行时间和目标位置
      // spdlog::debug("关节:{}_发送目标角度: {}, 执行时长: {} 纳秒", i, positions[i], duration.count());
    }
    if (save_flg)
    {
      csv_saver_->writeRow(row_data);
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

      spdlog::warn("关节{}: 实际角度{:.2f}° 超出限位范围[{:.2f}°, {:.2f}°]",
                   joint_id,
                   actual_pos,
                   lower_limit,
                   upper_limit);
    }
  }
}

// void HumanoidRobot::handleVelocityDataUpdates()
// {}

// void HumanoidRobot::handleTorque()
// {
//   using namespace controller;
//   if (!m_globalData.low_freq.m_torqueTestEnabled.load())
//   {
//     // m_deviceManager.getJointManager().setTargetTorque(joint_id, 0);
//     return;
//   }

//   auto& torque_array = m_globalData.low_freq.m_torqueValue;
//   for (int i = 0; i < NUM_OF_JOINTS; ++i)
//   {
//     m_deviceManager.getJointManager().setTargetTorque_NM(i, torque_array.at(i).load());
//   }
// }

// void HumanoidRobot::handleReturnToZero()
// {
//   // 检查是否有回零请求
//   if (m_globalData.low_freq.isReturnToZeroRequested())
//   {
//     // 执行回零操作初始化
//     executeReturnToZero();
//     // 清除请求标志
//     m_globalData.low_freq.m_returnToZeroRequested.store(false);
//     // for (size_t i = 0; i < NUM_OF_JOINTS; i++)
//     // {
//     //   Joint *joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
//     //   if (joint != nullptr)
//     //   {
//     //     auto offset =
//     //         controller::controller_data.q_zero.at(i).load() * FULL_ROTATION_PULSES * joint->params.ratio /
//     //         (2 * M_PI);
//     //     joint->zero_position_CNT = static_cast<int32_t>(offset);
//     //     spdlog::info("joint{} new zero_position:{}", i, offset);
//     //   }
//     //   else
//     //   {
//     //     spdlog::info("joint ptr is null");
//     //   }
//     // }
//   }

//   // 如果正在进行回零操作，则逐步向零点移动
//   if (m_globalData.low_freq.isReturnToZeroInProgress() && !m_globalData.low_freq.isReturnToZeroRequested())
//   {
//     // 更新回零过程中的目标位置
//     updateReturnToZeroProgress();

//     // 检查回零是否完成
//     if (isReturnToZeroCompleted())
//     {
//       m_globalData.low_freq.setReturnToZeroCompleted();
//       m_globalData.low_freq.m_returnToZeroInProgress.store(false);
//       spdlog::info("回零操作已完成");
//     }
//   }
// }

// void HumanoidRobot::executeReturnToZero()
// {
//   // 标记开始回零操作
//   m_globalData.low_freq.m_returnToZeroInProgress.store(true);
//   m_globalData.low_freq.resetReturnToZeroCounter();  // 重置回零计数器

//   // spdlog::info("ready to return 0");
//   // 初始化回零过程 - 保存当前实际位置作为起始位置
//   for (size_t i = 0; i < MAX_NUM_OF_JOINTS; i++)
//   {
//     const Joint* joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
//     if (joint && joint->data.position_actual_value)
//     {
//       int32_t actualPos = *joint->data.position_actual_value;
//       // 将初始位置保存到回零目标位置变量中（作为起始位置）
//       m_globalData.low_freq.setOriginnalPosition(static_cast<int>(i), actualPos);
//       spdlog::debug("回零操作初始化_关节{}: 起始位置={}, 目标零点位置={}",
//                     i,
//                     actualPos,
//                     joint->zero_position_CNT);
//     }
//   }
// }

// static const double TOTAL_TIME = 3.0;                                        // 总共回零时间
// static const double CYCLE_TIME = 1.0 / 1000.0;                               // 周期时间
// static const int TOTAL_CYCLES  = static_cast<int>(TOTAL_TIME / CYCLE_TIME);  // 总周期数
// void HumanoidRobot::updateReturnToZeroProgress()
// {
//   // 获取当前周期计数
//   int currentCycle = m_globalData.low_freq.getReturnToZeroCycleCount();

//   // spdlog::info("current cycle count {}", currentCycle);
//   //  检查是否已完成所有周期

//   if (currentCycle >= TOTAL_CYCLES)
//   {
//     // 确保所有关节都到达零点位置, 最后发送一次零点位置
//     for (size_t i = 0; i < MAX_NUM_OF_JOINTS; i++)
//     {
//       const Joint* joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
//       if (joint)
//       {
//         int32_t zeroPos = joint->zero_position_CNT;
//         m_deviceManager.getJointManager().setTargetPosition_CNT(i, zeroPos);
//       }
//     }
//     return;
//   }

//   // 计算进度比例 (使用平滑的S形曲线)
//   double t = static_cast<double>(currentCycle) / static_cast<double>(TOTAL_CYCLES);
//   // 使用S形曲线使运动更加平滑: s(t) = 3t² - 2t³
//   double progressRatio = 3.0 * t * t - 2.0 * t * t * t;

//   // 更新每个关节的目标位置
//   for (size_t i = 0; i < MAX_NUM_OF_JOINTS; i++)
//   {
//     const Joint* joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
//     if (joint && joint->data.position_actual_value)
//     {
//       int32_t actualPos = *joint->data.position_actual_value;
//       int32_t zeroPos   = joint->zero_position_CNT;  // 零点位置

//       // 获取回零操作开始时的初始位置
//       int32_t initialPos = m_globalData.low_freq.getOriginnalPosition(static_cast<int>(i));

//       // 计算当前位置 (线性插值)
//       int32_t currentTarget = initialPos + static_cast<int32_t>((zeroPos - initialPos) * progressRatio);

//       // 更新目标位置
//       m_deviceManager.getJointManager().setTargetPosition_CNT(i, currentTarget);

//       // spdlog::debug("回零过程_关节{}: 当前位置={}, 起始位置={}, 零点位置={}, 目标位置={}, 进度={:.1f}%",
//       //              i, actualPos, initialPos, zeroPos, currentTarget, progressRatio * 100.0);
//     }
//   }

//   // 增加周期计数器
//   m_globalData.low_freq.incrementReturnToZeroCounter();
// }

// bool HumanoidRobot::isReturnToZeroCompleted()
// {
//   const double angleTolerance = 0.3;  // 角度容差，0.3度

//   if (m_globalData.low_freq.getReturnToZeroCycleCount() < TOTAL_CYCLES)
//   {
//     // spdlog::debug("回零未完成，周期计数: {} < {}",
//     //               m_globalData.low_freq.getReturnToZeroCycleCount(), TOTAL_CYCLES);
//     return false;  // 还没完成所有周期
//   }

//   // 检查所有关节是否都到达零点位置附近
//   for (size_t i = 0; i < MAX_NUM_OF_JOINTS; i++)
//   {
//     const Joint* joint = m_deviceManager.getJointManager().getJointById(static_cast<int>(i));
//     if (joint && joint->data.position_actual_value)
//     {
//       int32_t actualPos = *joint->data.position_actual_value;
//       int32_t targetPos = joint->zero_position_CNT;

//       // 将脉冲差值转换为角度差值进行比较
//       double pulseDiff = std::abs(static_cast<double>(actualPos - targetPos));
//       double angleDiff = (pulseDiff / static_cast<double>(joint->roundNum_CNT)) * FULL_CIRCLE_DEG;

//       // 检查角度差值是否大于容差
//       if (angleDiff > angleTolerance)
//       {
//         // spdlog::debug("关节 {} 未到达零点: 实际位置={}, 目标位置={}, 脉冲差值={}, 角度差值={}°", i,
//         // actualPos,
//         //               targetPos, pulseDiff, angleDiff);
//         return false;  // 至少有一个关节未到达零点
//       }
//     }
//     else
//     {
//       spdlog::debug("关节 {} 无效或位置指针为空", i);
//     }
//   }

//   spdlog::info("所有关节均已回到零点位置，回零完成");
//   return true;  // 所有关节都已到达零点附近且完成所有周期
// }

void HumanoidRobot::updateJointParamsToGlobal()
{
  m_deviceManager.getJointManager().forEachJoint([&](const Joint& joint, size_t index) {
    m_globalData.low_freq.setJointParam(static_cast<int>(index),
                                        joint.zero_position_CNT,
                                        joint.params.ratio,
                                        joint.params.round_flag

    );
    spdlog::info("更新关节 {} 参数到共享数据区: offset={}, ratio={}, round_flag={}",
                 index,
                 joint.zero_position_CNT,
                 joint.params.ratio,
                 joint.params.round_flag);
  });
}

// ************************ Zhang Fan **************************

// bool HumanoidRobot::cstDefaultOutput()
// {

//   if (!m_globalData.low_freq.m_torqueTestEnabled.load() && !g.zero_force_drag_enable.load())
//   {
//     for (size_t i = 0; i < NUM_OF_JOINTS; i++)
//     {
//       m_deviceManager.getJointManager().setTargetTorque_NM(i, 0);
//     }
//     return true;
//   }
//   return false;
// }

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

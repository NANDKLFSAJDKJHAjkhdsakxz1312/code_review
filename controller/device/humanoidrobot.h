#ifndef HUMANOIDROBOT_H
#define HUMANOIDROBOT_H

#include <signal.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>

#include "GlobalData.h"
#include "controller/csv_saver.hpp"
#include "device/device_manager.h"
#include "ecmaster/config_parser.h"
#include "ecmaster/ecmaster.h"

#include "device/robot_fsm.h"
#include "controller/csv_saver.hpp"
#include "humanoidrobot_data.h"

class HumanoidRobot {
 public:
  HumanoidRobot(HumanoidRobotData& data);
  ~HumanoidRobot();
  bool init_devicemanager(const std::string& configPath);

 private:
  void executeReturnToZero();
  bool isReturnToZeroCompleted();
  void updateJointParamsToGlobal();
  


 public:
  void requestReturnToZero();  // 请求回零操作
  bool isReturnToZeroInProgress() const
  {
    return m_globalData.low_freq.m_returnToZeroInProgress.load();
  }  // 获取回零状态

 private:
  std::unique_ptr<ecmaster> mainTask;
  DeviceManager m_deviceManager;  // 设备管理器
  std::unique_ptr<RobotFSM> fsm_; // 唯一的 FSM 实例
  GlobalData& m_globalData;       // 指向全局数据的指针
  void lockMemoryForRealtime();   // 锁定内存，保证任务在运行时，不会被其他进程打断

  // 每个周期的顺序:receive->cycle->send【手册-快速入门指南-p5】
  bool taskInfo_Set();
  void taskConfigCallback_set();
  void taskReceiveCallback_set();

  void taskCycleCallback_set();
  void taskTestCallback_set();

  void updateAllJointDataToGlobal();

  void handleSliderControlUpdates();
  void handleTrajectoryDataUpdates();
  void handleSinusoidalData();
  void handlePositionCheck();
  void handleTorque();
  //void handleVelocityDataUpdates();
  void handleReturnToZero();
  void updateReturnToZeroProgress();
  //void handleSdoTest();

 public:
  void taskStart();  // 启动任务，启动主站
  void taskStop();   // 停止任务，关闭任务

  void resetEnableCounter();
  void taskInit();

  // // 【新接口】请求上使能
  // // 返回值: true 表示成功进入使能序列，false 表示硬件未准备好（如电机离线）
  // bool requestEnable(OP_MODE mode);

  // // 【新接口】请求下使能（急停）
  // void requestDisable();

 private:
  // std::atomic<uint8_t> enable_sequence_index{0};
  // std::atomic<uint8_t> enable_cycle_counter{0};   // 上使能周期计数器
  // std::atomic<uint8_t> disable_cycle_counter{0};  // 下使能周期计数器
  // std::atomic<uint8_t> disable_attempts{0};       // 下使能发送次数

  // void handleEnableSequence();
  // void handleEnableProgress();
  // void handleDisableProgress();
  // void handleEnableError();
  // void handleHandEnable();
  // void handleHandDisable();

  // 检查硬件是否具备使能条件 (原 UI 中的 check)
  //bool isHardwareReady();

 public:
  // 【新接口】外部请求触发回原
  //bool requestHoming();

  // 在 1kHz 周期中调用，处理回原状态机
  //void handleHomingSequence();

 private:
  // 回原状态机变量
  bool m_is_homing_configuring = false;  // 是否正在进行SDO配置
  int m_homing_joint_index     = 0;      // 当前正在配置的关节索引
 public:
  bool isRunning() const { return mainTask != nullptr; }

  // *********** Zhang Fan *************
 public:
  void saveZeroPosition() { m_deviceManager.saveZeroPosition(); }

  [[nodiscard]] const std::array<double, MAX_NUM_OF_JOINTS> getZeroPositionRAD()
  {
    return m_deviceManager.getZeroPositionRAD();
  }

 private:
  bool cstDefaultOutput();
  void runIdentifitionTraj();
  void runZeroForceDrag();
  void updateControllerData();

  std::unique_ptr<controller::CsvSaver<15>> csv_saver_;
  int csv_counter_{0};
  HumanoidRobotData& data_;
};

#endif  // HUMANOIDROBOT_H

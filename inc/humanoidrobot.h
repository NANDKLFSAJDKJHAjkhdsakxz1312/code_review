#ifndef HUMANOIDROBOT_H
#define HUMANOIDROBOT_H

#include <signal.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <mutex>

#include "GlobalData.h"
#include "device/device_manager.h"
#include "ecmaster/config_parser.h"
#include "ecmaster/ecmaster.h"
#include "joint_data_saver.h"

class HumanoidRobot {
 public:
  HumanoidRobot();
  ~HumanoidRobot();
  bool init_devicemanager(const std::string &configPath);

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
  ecmaster *mainTask;
  DeviceManager m_deviceManager;  // 设备管理器
  GlobalData &m_globalData;       // 指向全局数据的指针
  void lockMemoryForRealtime();   // 锁定内存，保证任务在运行时，不会被其他进程打断

  // 每个周期的顺序:receive->cycle->send【手册-快速入门指南-p5】
  void taskInfo_Set();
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
  void handleVelocityDataUpdates();
  void handleReturnToZero();
  void updateReturnToZeroProgress();
  void handleSdoTest();

  void handleHoming();

 public:
  void taskStart();  // 启动任务，启动主站
  void taskStop();   // 停止任务，关闭任务

  void resetEnableCounter();
  void requestDisable();
  void handleEnableSequence();

  void taskInit();  // 将以上几个set函数一次性设置并启动任务,可以由窗口调用

  // static void stop(int sig, HumanoidRobot* robot = nullptr);

 private:
  std::atomic<uint8_t> enable_sequence_index{0};
  std::atomic<uint8_t> enable_cycle_counter{0};   // 上使能周期计数器
  std::atomic<uint8_t> disable_cycle_counter{0};  // 下使能周期计数器
  std::atomic<uint8_t> disable_attempts{0};       // 下使能发送次数

  void handleEnableProgress();
  void handleDisableProgress();
  void handleEnableError();
  void handleHandEnable();
  void handleHandDisable();

  // private:
  //     // 添加以下成员变量
  //     std::ofstream currentDataFile;
  //     std::chrono::steady_clock::time_point startTime;
  //     int cycleCount;
  //     bool isRecording;
  //     std::string currentDataFilename;

  //     // 辅助函数：生成带时间戳的文件名
  //     std::string generateTimestampFilename(const std::string &baseName, const std::string &extension)
  //     {
  //         auto now = std::chrono::system_clock::now();
  //         auto in_time_t = std::chrono::system_clock::to_time_t(now);

  //         std::stringstream ss;
  //         ss << std::put_time(std::localtime(&in_time_t), "%Y%m%d_%H%M%S");
  //         return baseName + "_" + ss.str() + "." + extension;
  //     }

// *********** Zhang Fan *************
 public:
  void saveZeroPosition() 
  { 
    m_deviceManager.saveZeroPosition();
  }

  [[nodiscard]] const std::array<double, NUM_OF_JOINTS> getZeroPositionRAD()
  {
    return m_deviceManager.getZeroPositionRAD();
  }

 private:
  bool cstDefaultOutput();
  void runIdentifitionTraj();
  void runZeroForceDrag();
  void updateControllerData();
};

#endif  // HUMANOIDROBOT_H

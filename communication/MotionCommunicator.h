#pragma once

#include <atomic>
#include <mutex>
#include <thread>

#include "GlobalData.h"  // 包含你的数据结构定义
#include "communication/MotionProtocol.h"
// 通信模式枚举
enum class CommMode { None, TCP, UDP };

class MotionCommunicator {
 public:
  explicit MotionCommunicator(GlobalData &globalDataRef);
  ~MotionCommunicator();

  // ==========================================
  // 界面按键对应的接口
  // ==========================================
  void startTCP();  // 对应界面 "Start TCP" 按钮
  void startUDP();  // 对应界面 "Start UDP" 按钮
  void stop();      // 对应界面 "Stop" 按钮

  bool isRunning() const { return m_com_running.load(); }
  CommMode getCurrentMode() const { return m_currentMode; }

 private:
  // 通用辅助
  int setupTCPServerSocket(int port);
  int setupUDPSocket(int port);
  int recvExact(int fd, char *buf, int len);

  // ==========================================
  // 线程执行体 - TCP 版本
  // ==========================================
  void receiveLoopBody_TCP();
  void receiveLoopHand_TCP();

  // ==========================================
  // 线程执行体 - UDP 版本
  // ==========================================
  void receiveLoopBody_UDP();
  void receiveLoopHand_UDP();

 private:
  GlobalData &m_globalData;
  std::atomic<bool> m_com_running{false};
  CommMode m_currentMode{CommMode::None};

  // 线程句柄
  std::thread m_threadBody;
  std::thread m_threadHand;

  // 管道用于中断 select (通用)
  int m_shutdownPipe[2];

  // ==========================================
  // TCP 相关资源
  // ==========================================
  int m_tcpServerFdBody = -1;
  int m_tcpClientFdBody = -1;
  int m_tcpServerFdHand = -1;
  int m_tcpClientFdHand = -1;

  // ==========================================
  // UDP 相关资源
  // ==========================================
  int m_udpFdBody = -1;
  int m_udpFdHand = -1;
};
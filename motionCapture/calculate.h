#pragma once

#include <pthread.h>

#include <Eigen/Dense>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "GlobalData.h"
#include "excute_motion_capture_data.h"

// 状态定义
enum SegmentType { CUBIC_SEGMENT, QUINTIC_BRIDGE };
enum motion_mode { MODE_OFFLINE, MODE_ONLINE_LEGACY, MODE_ONLINE_SLIDING_WINDOW };
enum filter_type { FILTER_NONE, FILTER_LOW_PASS, FILTER_ONE_EURO };
struct RuntimeState {
  double localTime        = 0.0;  // 当前片段已播放时长
  double currentDuration  = 0.0;  // 当前片段总时长
  double lastBatchEndTime = 0.0;  // 上一个 Batch 的结束时间
  int currentCubicIndex   = 0;    // 当前Batch内的第几段三次样条
  SegmentType currentType = CUBIC_SEGMENT;

  // 当前使用的系数缓存 (6维向量，统一计算接口: [0,0,a,b,c,d] or [a,b,c,d,e,f])
  std::vector<Eigen::Matrix<double, 6, 1>> currentCoeffs;

  RuntimeState() { currentCoeffs.resize(BODY_JOINTS_NUM, Eigen::Matrix<double, 6, 1>::Zero()); }
};

class CalculateClass {
 public:
  CalculateClass();
  ~CalculateClass();

  // 显式启动接口
  void startOffline(const std::string& filePath);
  void startOnline();
  void startOnline_sw();

 private:
  // 线程入口函数 (静态包装器)
  static void* producerThreadFunc(void* arg);
  static void* consumerThreadFunc(void* arg);

  // 实际执行逻辑
  void runProducer();
  void runConsumer();

  // 业务逻辑核心
  void upSample();
  void calculatePolynomials(double t, bool forceZeroVelAcc);
  bool loadNextSegment();
  void switchToQuinticBridge();
  void switchToCubicSegment(int segmentIdx);

  // 系统辅助
  void setRealtimePriority();

 private:
  // 引用全局数据
  GlobalData& m_globalData;

  // 核心数据对象
  excute_motion_capture_data* m_trajectoryData = nullptr;
  BatchSplineCoefficients* m_batchCoeffs       = nullptr;  // 消费者使用的当前Batch缓存
  RuntimeState m_state;

  // 线程句柄
  pthread_t m_producerThread = 0;
  pthread_t m_consumerThread = 0;

  // 控制标志位
  std::atomic<bool> m_isRunning{false};    // 总运行开关 (兼作 CancelToken)
  std::atomic<bool> m_isDataReady{false};  // 生产者数据是否就绪
  std::atomic<int> m_runMode{-1};          // 模式标记
  std::atomic<int> m_filterType{-1};       // 滤波器类型
  std::atomic<bool> m_isPlaybackFinished{false};
  std::string m_offlineFilePath;

  // 输出数据缓存
  double m_jointPosition[BODY_JOINTS_NUM];
  double m_jointVelocity[BODY_JOINTS_NUM];
  double m_jointAcceleration[BODY_JOINTS_NUM];
  double m_t_global = 0.0;

  // 【优化1】预分配的临时容器，避免在 loadNextSegment 中反复 malloc
  BatchSplineCoefficients m_tempBatchCoeffs;

  // 【优化2】设置线程亲和性的辅助函数
  void setThreadAffinity(int coreId);
};
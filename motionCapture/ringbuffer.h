#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <Eigen/Dense>
#include <Eigen/Eigen>
#include <condition_variable>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "basic_struct.h"
// =============================================================
// 定义固定大小的数学类型，避免 Eigen 动态分配
// =============================================================
using RT_Vector6d = Eigen::Matrix<double, 6, 1>;  // 用于五次样条系数
// using RT_Vector4d = Eigen::Matrix<double, 4, 1>; // 用于三次样条系数
using RT_VectorXd = Eigen::VectorXd;  // 离线数据仍可用动态，但在构造时定容

// =============================================================
// 数据结构定义
// =============================================================

// 单关节系数 (预分配内存友好)
struct JointSplineCoefficients {
  RT_VectorXd cubicCoeffs;    // [a, b, c, d]
  RT_Vector6d quinticCoeffs;  // [a, b, c, d, e, f]
  int jointIndex = -1;

  // 显式默认构造，初始化为0
  JointSplineCoefficients()
  {
    cubicCoeffs.setZero();
    quinticCoeffs.setZero();
  }
};

// 一帧（或一小段）所有关节的系数
struct BatchSplineCoefficients {
  // 使用 std::vector 但在初始化时 resize，运行时不增删
  std::vector<JointSplineCoefficients> jointCoeffs;

  long batchIndex  = 0;
  int batchSize    = 0;  // 离线可能多点，在线固定为 2
  double startTime = 0.0;
  double endTime   = 0.0;

  double quinticDuration = 0.0;

  // 离线模式可能需要存多个段的时长，预分配足够大
  std::vector<double> segmentDurations;

  BatchSplineCoefficients(int numJoints = BODY_JOINTS_NUM)
  {
    jointCoeffs.resize(numJoints);
    segmentDurations.reserve(100);  // 预留一些空间
  }

  // 辅助函数：深度拷贝数据而不改变内存布局
  void copyFrom(const BatchSplineCoefficients& src)
  {
    batchIndex      = src.batchIndex;
    batchSize       = src.batchSize;
    startTime       = src.startTime;
    endTime         = src.endTime;
    quinticDuration = src.quinticDuration;

    // 只有 vector 大小一致时才安全拷贝，否则忽略或报错
    if (jointCoeffs.size() == src.jointCoeffs.size())
    {
      jointCoeffs = src.jointCoeffs;  // Vector assign 是拷贝
    }

    segmentDurations = src.segmentDurations;
  }
};

// =============================================================
// 专门为 RT 优化的无锁/定容环形缓冲区
// =============================================================
class SplineCoefficientsRingBuffer {
 private:
  static const size_t BUFFER_SIZE = 32;  // 稍微大一点
  std::vector<BatchSplineCoefficients> buffer;

  std::atomic<size_t> readIndex{0};
  std::atomic<size_t> writeIndex{0};
  std::atomic<bool> m_cancelRequested{false};

  // 即使是 RingBuffer，为了线程同步通知，还是需要 condition_variable
  // 但我们会尽量减少锁的持有时间
  std::mutex mutex;
  std::condition_variable cv_data;
  std::condition_variable cv_space;

 public:
  SplineCoefficientsRingBuffer(int numJoints = BODY_JOINTS_NUM);

  // 预分配内存
  void preallocate(int numJoints);
  void clear();
  void cancel();

  // 生产者：零分配推送
  bool push_rt(BatchSplineCoefficients& coeffs);  // 去掉 const

  // 消费者：非阻塞/零分配弹出
  bool try_pop_rt(BatchSplineCoefficients& target);

  bool isEmpty() const;
  bool isFull() const;
};

#endif

#ifndef excute_motion_capture_data_H
#define excute_motion_capture_data_H

#include <Eigen/Dense>
#include <Eigen/Eigen>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "GlobalData.h"
#include "communication/MotionProtocol.h"
#include "spdlog/async.h"
#include "spdlog/sinks/basic_file_sink.h"
#include "spdlog/spdlog.h"

// 添加环形缓冲区相关的头文件
#include <atomic>
#include <condition_variable>
#include <mutex>

// 定义曲线系数结构体（单个关节）
struct JointSplineCoefficients {
  // 三次样条系数 (4个系数: a, b, c, d for ax³ + bx² + cx + d)
  Eigen::VectorXd cubicCoeffs;
  // 五次样条系数 (6个系数: a, b, c, d, e, f for ax⁵ + bx⁴ + cx³ + dx² + ex + f)
  Eigen::VectorXd quinticCoeffs;
  int jointIndex;  // 关节索引

  JointSplineCoefficients() : jointIndex(-1) {}
};

// 定义一段中所有关节的系数集合
struct BatchSplineCoefficients {
  std::vector<JointSplineCoefficients> jointCoeffs;  // 所有关节的系数
  int batchIndex;                                    // 段索引
  int batchSize;                                     // 段大小
  double startTime;                                  // 段开始时间
  double endTime;                                    // 段结束时间
  // bool isQuintic;   // 是否为五次样条

  BatchSplineCoefficients(int numJoints = 17)
      : jointCoeffs(numJoints), batchIndex(-1), batchSize(0), startTime(0.0), endTime(0.0)
  {}
};

// 环形缓冲区类实现
class SplineCoefficientsRingBuffer {
 private:
  static const size_t BUFFER_SIZE = 4;
  std::vector<BatchSplineCoefficients> buffer;
  std::atomic<size_t> readIndex;
  std::atomic<size_t> writeIndex;
  std::atomic<bool> full;
  mutable std::mutex mutex;
  std::condition_variable dataAvailable;
  std::condition_variable spaceAvailable;
  std::atomic<bool> finished;
  std::atomic<bool> m_cancelRequested{false};

 public:
  SplineCoefficientsRingBuffer(int numJoints = 17)
      : buffer(BUFFER_SIZE, BatchSplineCoefficients(numJoints)),
        readIndex(0),
        writeIndex(0),
        full(false),
        finished(false)
  {}

  ~SplineCoefficientsRingBuffer() = default;

  // 生产者线程调用：推送数据到缓冲区（一次推送所有关节的一段参数）
  bool push(const BatchSplineCoefficients &coeffs)
  {
    std::unique_lock<std::mutex> lock(mutex);

    // 修改等待条件，检查取消请求
    spaceAvailable.wait(lock, [this] { return !isFull() || finished || m_cancelRequested.load(); });

    if (finished || m_cancelRequested.load())
    {
      return false;
    }
    spdlog::info("Pushed coefficients: {}", coeffs.batchIndex);
    spdlog::info("Write index: {}", writeIndex.load());
    buffer[writeIndex] = coeffs;
    writeIndex         = (writeIndex + 1) % BUFFER_SIZE;
    spdlog::info("new_Write index: {}", writeIndex.load());
    if (writeIndex == readIndex)
    {
      full = true;
    }

    lock.unlock();
    dataAvailable.notify_one();
    return true;
  }

  // 消费者线程调用：从缓冲区读取数据
  bool pop(BatchSplineCoefficients &coeffs)
  {
    std::unique_lock<std::mutex> lock(mutex);

    // 修改等待条件，检查取消请求
    dataAvailable.wait(lock, [this] { return !isEmpty() || finished || m_cancelRequested.load(); });

    if (isEmpty() && (finished || m_cancelRequested.load()))
    {
      return false;
    }

    spdlog::info("Read index: {}", readIndex.load());
    coeffs = buffer[readIndex];
    spdlog::info("Popped coefficients: {}", coeffs.batchIndex);
    readIndex = (readIndex + 1) % BUFFER_SIZE;
    spdlog::info("new_Read index: {}", readIndex.load());
    full = false;

    lock.unlock();
    spaceAvailable.notify_one();
    return true;
  }

  bool isEmpty() const { return (!full && (readIndex == writeIndex)); }

  bool isFull() const { return full; }
  // 添加获取读写索引的公共方法
  size_t getReadIndex() const { return readIndex.load(); }

  size_t getWriteIndex() const { return writeIndex.load(); }

  void finish()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      finished = true;
    }
    dataAvailable.notify_all();
    spaceAvailable.notify_all();
  }
  void cancel()
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      m_cancelRequested.store(true);
    }
    // 通知所有等待的线程
    dataAvailable.notify_all();
    spaceAvailable.notify_all();
  }
  void resetCancel()
  {
    std::lock_guard<std::mutex> lock(mutex);
    m_cancelRequested.store(false);
  }
};
static const int pointNumOfOneCubicSplineSerie = 4;
class excute_motion_capture_data {
 private:
  // Add these as class members
  std::vector<Eigen::VectorXd> filteredDataForAllJoints;
  std::vector<Eigen::MatrixXd> coefficientsOfCubicSplineSeriesExceptTheLastOne;
  std::vector<Eigen::VectorXd> coefficientsOfTheLastCubicSplineSerie;
  std::vector<Eigen::MatrixXd> temp_coefficentsOfFifthOrderSplineSeries;
  int pointNum;
  int cubicSplineSeriesNum;

 public:
  excute_motion_capture_data(std::string &_motion_captrue_data_path);
  ~excute_motion_capture_data();

  std::vector<Eigen::VectorXd> data;
  int jointNum;
  Eigen::VectorXd timeStamp;
  std::vector<Eigen::VectorXd> viaPoints;

  // 三次、五次样条插值参数
  std::vector<Eigen::VectorXd> coefficentsOfCubicSplineSeries;
  std::vector<Eigen::VectorXd> coefficentsOfFifthOrderSplineSeries;

  // 1000Hz升采样得到的位置、速度、加速度
  double k = 1.0;  // 设置速度系数k，k>1表示加速播放，k<1表示慢速播放
  std::vector<Eigen::VectorXd> position;
  std::vector<Eigen::VectorXd> velocity;
  std::vector<Eigen::VectorXd> acceleration;

  bool start_excute_flag;

  // 添加环形缓冲区指针
  SplineCoefficientsRingBuffer *ringBuffer;
  // 添加获取环形缓冲区的方法
  SplineCoefficientsRingBuffer *getRingBuffer() { return ringBuffer; }

  void getJointDataFromTxt(std::string &_motion_captrue_data_path);
  Eigen::VectorXd filter(const Eigen::VectorXd &input);
  // void mixtrueOfCubicAndFifthOrderPathInterporlation(Eigen::VectorXd timeStamp, Eigen::VectorXd filteredViaPoints);
  // void coefficentsCompute();
  void coefficentsCompute(const std::atomic<bool> &cancelRequested);

  void coefficentsCompute_realtime(const std::atomic<bool> &cancelRequested);

  // void coefficentsCompute(Eigen::VectorXd timeStamp, Eigen::VectorXd dataForOneJoint);
  Eigen::VectorXd pathSegmentInterpolation_cubicSplines(const Eigen::VectorXd &viaPointSeries_position,
                                                        const Eigen::VectorXd &timeStampSeries,
                                                        double startPoint_velocity, double endPoint_velocity);
  void upSamplingToGetPVAwithK(Eigen::VectorXd timeStamp, const double k, int jointNum,
                               std::vector<Eigen::VectorXd> &position, std::vector<Eigen::VectorXd> &velocity,
                               std::vector<Eigen::VectorXd> &acceleration);

  // 新增：重置实时计算状态（当切换文件或重新开始时调用）
  void resetRealtimeState();

  // 新增：尝试从全局数据中处理一个Batch
  // 返回值：true 表示成功处理了一批数据，false 表示数据不足
  bool processRealtimeBatch(GlobalData &globalData);

 private:
  // --- 内部辅助函数 ---
  Eigen::VectorXd flattenJointData(const BodyData &body, const HandData &hands);

  // --- 实时计算的状态保持变量 ---
  const int BATCH_SIZE     = 4;
  const int BODY_JOINT_NUM = 22;  // 22 个body关节

  bool isFirstBatch = true;

  // 保存上一批次结束时的状态
  std::vector<Eigen::VectorXd> prevCubicCoeffs;  // [JOINT_NUM],其实长度应当是固定的，但暂时先用动态的
  Eigen::VectorXd prevBatchEndPos;               // [JOINT_NUM]
  double prevBatchEndTime             = 0.0;
  double prevBatchLastSegmentDuration = 0.01;
};

#endif  // excute_motion_capture_data_H

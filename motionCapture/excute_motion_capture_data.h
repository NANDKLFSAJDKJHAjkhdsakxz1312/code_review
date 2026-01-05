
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
#include "motionCapture/MotionFIlter.h"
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
  int batchSize;                                     // 该段包含的数据点数
  double startTime;                                  // 段开始时间（绝对时间，用于日志或调试）
  double endTime;                                    // 段结束时间

  // --- [新增/修改] ---
  // 1. 五次样条桥接时长 (上一段末尾到本段开头的时长)
  //    在线/离线通用。由生产者计算好填入。
  double quinticDuration = 0.0;

  // 2. 三次样条各分段时长
  //    离线模式不再查全局timeStamp，而是查这个vector。
  //    大小应该是 batchSize - 1 (或者是三次样条段的个数)
  std::vector<double> segmentDurations;

  BatchSplineCoefficients(int numJoints = BODY_JOINTS_NUM)
      : jointCoeffs(numJoints), batchIndex(-1), batchSize(0), startTime(0.0), endTime(0.0)
  {}
};

// 环形缓冲区类实现
class SplineCoefficientsRingBuffer {
 private:
  static const size_t BUFFER_SIZE = 16;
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
  SplineCoefficientsRingBuffer(int numJoints = BODY_JOINTS_NUM)
      : buffer(BUFFER_SIZE, BatchSplineCoefficients(numJoints)),
        readIndex(0),
        writeIndex(0),
        full(false),
        finished(false)
  {}

  // 获取当前缓冲区内待处理的数据包数量
  int getAvailableCount() const
  {
    // 不加锁读取原子变量是安全的近似值，用于日志打印足够了
    // 如果需要严格精确，可以使用 std::lock_guard<std::mutex> lock(mutex);

    if (full.load())
      return BUFFER_SIZE;

    size_t w = writeIndex.load();
    size_t r = readIndex.load();

    if (w >= r)
    {
      return w - r;
    }
    else
    {
      return BUFFER_SIZE + w - r;
    }
  }
  void clear()
  {
    std::lock_guard<std::mutex> lock(mutex);
    readIndex.store(0);
    writeIndex.store(0);
    full.store(false);
    // 同时也应该重置结束标志，防止状态卡死
    finished.store(false);
    m_cancelRequested.store(false);
  }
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
  // 在 SplineCoefficientsRingBuffer 类 public 部分添加
  // 非阻塞 pop: 尝试获取数据，如果为空则立即返回 false，不等待
  bool try_pop(BatchSplineCoefficients &coeffs)
  {
    std::unique_lock<std::mutex> lock(mutex);

    if (isEmpty())
    {
      return false;  // 不等待，直接返回失败
    }

    // spdlog::info("Read index: {}", readIndex.load());
    coeffs = buffer[readIndex];
    // spdlog::info("Popped coefficients: {}", coeffs.batchIndex);
    readIndex = (readIndex + 1) % BUFFER_SIZE;
    // spdlog::info("new_Read index: {}", readIndex.load());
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
static const int BATCH_SIZE = 3;
#include <Eigen/Dense>
#include <cmath>

// ------------------------------------------------------------
// 简单的向量低通滤波器
// 公式: y[i] = alpha * x[i] + (1 - alpha) * y[i-1]
// alpha 由截止频率和 dt 动态计算
// ------------------------------------------------------------
class VectorLowPassFilter {
 public:
  VectorLowPassFilter() : initialized(false) {}

  // 重置滤波器状态
  void reset() { initialized = false; }

  /**
   * @brief 执行滤波
   * @param rawInput      当前帧的原始数据 (VectorXd)
   * @param dt            距离上一帧的时间间隔 (秒)
   * @param cutoffFreq    截止频率 (Hz)。值越小越平滑但延迟越高，值越大越灵敏但抖动越多。
   *                      推荐值: 动捕一般在 2.0 ~ 10.0 Hz 之间。
   */
  Eigen::VectorXd update(const Eigen::VectorXd &rawInput, double dt, double cutoffFreq)
  {
    // 1. 如果是第一帧数据，直接初始化
    if (!initialized)
    {
      prevOutput  = rawInput;
      initialized = true;
      return rawInput;
    }

    // 2. 计算 Alpha 系数
    // RC = 1 / (2 * pi * fc)
    // alpha = dt / (RC + dt)
    if (dt <= 0.0)
      dt = 0.001;  // 保护

    double rc    = 1.0 / (2.0 * M_PI * cutoffFreq);
    double alpha = dt / (rc + dt);

    // 限制 alpha 在 [0, 1] 之间
    if (alpha > 1.0)
      alpha = 1.0;
    if (alpha < 0.0)
      alpha = 0.0;

    // 3. 滤波公式: out = prev + alpha * (raw - prev)
    Eigen::VectorXd output = prevOutput + alpha * (rawInput - prevOutput);

    // 4. 更新状态
    prevOutput = output;

    return output;
  }

 private:
  bool initialized;
  Eigen::VectorXd prevOutput;
};
class excute_motion_capture_data {
 private:
  // Add these as class members
  std::vector<Eigen::VectorXd> filteredDataForAllJoints;
  std::vector<Eigen::MatrixXd> coefficientsOfCubicSplineSeriesExceptTheLastOne;
  std::vector<Eigen::VectorXd> coefficientsOfTheLastCubicSplineSerie;
  std::vector<Eigen::MatrixXd> temp_coefficentsOfFifthOrderSplineSeries;
  int pointNum;
  int BATCH_NUM;
  // [新增] 用于记录在线模式 Batch 序号的成员变量
  int m_realtimeBatchIndex = 0;

 public:
  // 构造函数：参数变为 const string&，且允许为空
  explicit excute_motion_capture_data(const std::string &_motion_capture_data_path = "");
  ~excute_motion_capture_data();

  // [新增] 专门用于离线模式的数据加载函数
  void loadOfflineData(const std::string &_path);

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

  void getJointDataFromTxt(const std::string &_motion_captrue_data_path);
  Eigen::VectorXd filter(const Eigen::VectorXd &input);
  // void mixtrueOfCubicAndFifthOrderPathInterporlation(Eigen::VectorXd timeStamp, Eigen::VectorXd filteredViaPoints);
  // void coefficentsCompute();
  void coefficentsCompute(const std::atomic<bool> &cancelRequested);

  // void coefficentsCompute(Eigen::VectorXd timeStamp, Eigen::VectorXd dataForOneJoint);
  Eigen::VectorXd pathSegmentInterpolation_cubicSplines(const Eigen::VectorXd &viaPointSeries_position,
                                                        const Eigen::VectorXd &timeStampSeries,
                                                        double startPoint_velocity, double endPoint_velocity);
  Eigen::VectorXd calculateQuinticSplineCoefficients(double startPos, double endPos, double duration,
                                                     const Eigen::Vector4d &prevCubicCoeffs, double prevDuration,
                                                     const Eigen::Vector4d &nextCubicCoeffs);
  void upSamplingToGetPVAwithK(Eigen::VectorXd timeStamp, const double k, int jointNum,
                               std::vector<Eigen::VectorXd> &position, std::vector<Eigen::VectorXd> &velocity,
                               std::vector<Eigen::VectorXd> &acceleration);

  // 新增：重置实时计算状态（当切换文件或重新开始时调用）
  void resetRealtimeState();

  // 新增：尝试从全局数据中处理一个Batch
  // 返回值：true 表示成功处理了一批数据，false 表示数据不足
  bool processRealtimeBatch(GlobalData &globalData);

 private:
  struct RawBatchData {
    std::vector<double> timeStamps;
    std::vector<Eigen::VectorXd> jointPositions;
  };

  // 缓存队列：存储从GlobalData取出但尚未处理的Batch
  std::deque<RawBatchData> pendingBatches;

  // 记录上一段的信息（用于计算五次样条和当前段的起始速度）
  bool hasProcessedFirstBatch = false;

  // 上一段计算出的三次样条系数（存整个vector或只存最后一段的4个系数均可，这里为了方便对接五次样条函数，存整个）
  std::vector<Eigen::VectorXd> prevBatchCubicCoeffs;

  // 上一段最后一段三次样条的“局部”时长 (deltaT)
  double prevBatchLastSegmentDuration = 0.0;

  // 上一段结束的“绝对”时间
  double prevBatchEndTime = 0.0;

  // 上一段结束的位置 [JointNum]
  Eigen::VectorXd prevBatchEndPos;

 private:
  // --- 滑动窗口专用变量 (Sliding Window Variables) ---
  std::deque<RawBatchData> sw_pointBuffer;    // 缓存单点数据的队列
  RawBatchData sw_lastProcessedPoint;         // 记录上一个处理过的点 (即当前段的起点)
  std::vector<double> sw_lastExitVelocities;  // 记录上一段的末端速度 (保证C1连续)
  long sw_batchIndexCounter = 0;              // 独立的计数器
  bool sw_isInitialized     = false;          // 初始化标志

  int m_minBufferStartLevel = 3;     // 启动水位：攒够才开始发数据
  bool sw_isBuffering       = true;  // 是否处于缓冲蓄水状态

 public:
  // --- 滑动窗口专用函数 ---
  void sw_resetRealtimeState();
  bool sw_processRealtimeMotion(GlobalData &globalData);

 public:
  // [新增] 供 Producer 调用的配置接口
  void setRealtimeFilter(FilterType type, double param1, double param2 = 0.0)
  {
    FilterConfig config;

    // 参数映射逻辑
    if (type == FilterType::LowPass)
    {
      config.min_cutoff = param1;  // 对于LPF，param1 是截止频率
    }
    else if (type == FilterType::OneEuro)
    {
      config.min_cutoff = param1;  // 最小截止频率 (稳态抗抖)
      config.beta       = param2;  // 速度系数 (动态响应)
      config.d_cutoff   = 1.0;     // 默认速度滤波1Hz通常够用
    }

    // 线程安全注意：最好在 Producer 初始化阶段调用，
    // 或者加个互斥锁保护 m_filter。这里假设初始化时调用。
    m_filter = CreateFilter(type, config);

    spdlog::info("Filter updated. Type: {}, P1: {}, P2: {}", (int)type, param1, param2);
  }
  void updateFilterParams(double min_cutoff, double beta = 0.0)
  {
    if (m_filter)
    {
      FilterConfig config;
      config.min_cutoff = min_cutoff;
      config.beta       = beta;
      config.d_cutoff   = 1.0;  // 这里的 d_cutoff 通常固定为 1.0 即可，不需要经常调

      m_filter->setConfig(config);
    }
  }

 private:
  // [新增] 滤波器智能指针
  std::unique_ptr<MotionFilterBase> m_filter;
};

#endif  // excute_motion_capture_data_H

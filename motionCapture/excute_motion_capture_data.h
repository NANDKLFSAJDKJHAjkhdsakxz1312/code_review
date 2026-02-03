
#ifndef excute_motion_capture_data_H
#define excute_motion_capture_data_H

#include <Eigen/Dense>
#include <Eigen/Eigen>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include "GlobalData.h"
#include "communication/MotionProtocol.h"
#include "motionCapture/MotionFIlter.h"
#include "ringbuffer.h"
#include "spdlog/async.h"
#include "spdlog/sinks/basic_file_sink.h"
#include "spdlog/spdlog.h"

static const int BATCH_SIZE = 3;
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
  explicit excute_motion_capture_data(const std::string& _motion_capture_data_path = "");
  ~excute_motion_capture_data();

  // [新增] 专门用于离线模式的数据加载函数
  void loadOfflineData(const std::string& _path);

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
  SplineCoefficientsRingBuffer* ringBuffer;
  // 添加获取环形缓冲区的方法
  SplineCoefficientsRingBuffer* getRingBuffer() { return ringBuffer; }

  void getJointDataFromTxt(const std::string& _motion_captrue_data_path);
  Eigen::VectorXd filter(const Eigen::VectorXd& input);
  // void mixtrueOfCubicAndFifthOrderPathInterporlation(Eigen::VectorXd timeStamp, Eigen::VectorXd
  // filteredViaPoints); void offlineCom();
  void offlineCom(const std::atomic<bool>& cancelRequested);

  // void offlineCom(Eigen::VectorXd timeStamp, Eigen::VectorXd dataForOneJoint);
  Eigen::VectorXd pathSegmentInterpolation_cubicSplines(const Eigen::VectorXd& viaPointSeries_position,
                                                        const Eigen::VectorXd& timeStampSeries,
                                                        double startPoint_velocity, double endPoint_velocity);
  Eigen::VectorXd calculateQuinticSplineCoefficients(double startPos, double endPos, double duration,
                                                     const Eigen::Vector4d& prevCubicCoeffs,
                                                     double prevDuration,
                                                     const Eigen::Vector4d& nextCubicCoeffs);
  void upSamplingToGetPVAwithK(Eigen::VectorXd timeStamp, const double k, int jointNum,
                               std::vector<Eigen::VectorXd>& position, std::vector<Eigen::VectorXd>& velocity,
                               std::vector<Eigen::VectorXd>& acceleration);

  // 新增：重置实时计算状态（当切换文件或重新开始时调用）
  void resetRealtimeState();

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
  bool sw_processRealtimeMotion(GlobalData& globalData);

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

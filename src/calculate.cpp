#include "calculate.h"

#include <chrono>
#include <csignal>

// 添加静态变量用于保存CalculateClass实例
static CalculateClass *g_calculateInstance = nullptr;

// 添加静态信号处理函数
static void signalHandler(int signal)
{
  if (g_calculateInstance)
  {
    g_calculateInstance->safeStopThreads();
  }
}

CalculateClass::CalculateClass()
    : trajectoryData(nullptr),
      batchCoeffs(nullptr),
      computationActive(false),
      transThreadRunning(false),
      coeffsThreadRunning_offline(false),
      t_global(0.0),
      splineNum(1),
      speedFactor(1.0),
      hasInitialCoeffs(false),
      hasCurrentCoeffs(false),
      curBatchIndex(-1),
      curBatchSize(0),
      curBatchStartTime(0.0),
      curBatchEndTime(0.0),
      fileChanged(false),
      m_globalData(GlobalData::getInstance())
{
  // 初始化同步原语
  pthread_mutex_init(&fileMutex, nullptr);
  pthread_mutex_init(&startMutex, nullptr);
  pthread_cond_init(&startCond, nullptr);

  // 预分配系数存储
  currentCubicCoeffs.resize(JOINTS_NUM);
  currentQuinticCoeffs.resize(JOINTS_NUM);

  // 初始化数组
  for (int i = 0; i < JOINTS_NUM; ++i)
  {
    jointPosition[i]        = 0.0;
    jointVelocity[i]        = 0.0;
    jointAcceleration[i]    = 0.0;
    currentCubicCoeffs[i]   = Eigen::VectorXd::Zero(4 * 34);
    currentQuinticCoeffs[i] = Eigen::VectorXd::Zero(6);
  }
  for (int i = 0; i < NUM_OF_JOINTS; ++i)
  {
    motorPositions[i]     = 0;
    motorVelocities[i]    = 0;
    motorAccelerations[i] = 0;
  }

  // 创建计算资源
  batchCoeffs = new BatchSplineCoefficients();

  // 注册信号处理函数
  std::signal(SIGINT, signalHandler);
  std::signal(SIGTERM, signalHandler);
}

CalculateClass::~CalculateClass()
{
  spdlog::debug("CalculateClass析构函数开始");

  // 清除全局实例指针
  g_calculateInstance = nullptr;
  // 确保线程已停止
  safeStopThreads();

  // 清理同步原语
  pthread_mutex_destroy(&fileMutex);
  pthread_mutex_destroy(&startMutex);
  pthread_cond_destroy(&startCond);

  // 清理计算资源
  if (trajectoryData)
  {
    delete trajectoryData;
    trajectoryData = nullptr;
  }
  if (batchCoeffs)
  {
    delete batchCoeffs;
    batchCoeffs = nullptr;
  }

  spdlog::debug("CalculateClass析构函数完成");
}

bool CalculateClass::creatThreads(const std::string &file_path)
{
  if (computationActive.load())
  {
    spdlog::warn("计算任务已在运行中");
    return false;
  }

  // 设置新文件路径
  changeDataFileAndSet(file_path);

  // 重置计算状态
  resetComputationState();

  // 创建新的计算资源
  initializeNewComputation();

  // 启动线程
  computationActive.store(true);
  transThreadRunning.store(true);
  coeffsThreadRunning_offline.store(true);
  // coeffsThreadRunning_online.store(true);

  // 创建离线计算线程
  if (pthread_create(&coeffsThread_offline, nullptr, &CalculateClass::coeffsThreadFunc_offline, this) != 0)
  {
    spdlog::error("无法创建离线系数计算线程");
    return false;
  }

//   // 创建在线计算线程
//   if (pthread_create(&coeffsThread_online, nullptr, &CalculateClass::coeffsThreadFunc_online, this) != 0)
//   {
//     spdlog::error("无法创建在线系数计算线程");
//     return false;
//   }

  // 创建转换线程
  if (pthread_create(&transThread, nullptr, &CalculateClass::transThreadFunc, this) != 0)
  {
    spdlog::error("无法创建脉冲转换线程");
    coeffsThreadRunning_offline.store(false);
    return false;
  }

  // 注意：不立即发送开始信号，等待 m_startProc_offline 被设置为 true
  // 线程会等待 startCond 信号才开始实际工作

  spdlog::info("计算任务线程已创建，文件: {}，等待启动信号", currentFilePath);
  return true;
}

void CalculateClass::startComputation()
{
  pthread_mutex_lock(&startMutex);
  m_globalData.low_freq.m_startProc_offline.store(true);
  pthread_cond_broadcast(&startCond);
  pthread_mutex_unlock(&startMutex);

  spdlog::info("计算启动，通知线程");
}

void CalculateClass::stopComputation()
{
  pthread_mutex_lock(&startMutex);
  m_globalData.low_freq.m_startProc_offline.store(false);
  pthread_cond_broadcast(&startCond);
  pthread_mutex_unlock(&startMutex);

  safeStopThreads();
  spdlog::info("计算任务已停止");
}

void CalculateClass::changeDataFileAndSet(const std::string &new_file_path)
{
  pthread_mutex_lock(&fileMutex);

  // 检查是否与当前文件相同
  if (currentFilePath == new_file_path)
  {
    pthread_mutex_unlock(&fileMutex);
    return;
  }

  // 标记文件需要变更
  fileChanged.store(true);

  // 停止当前计算
  safeStopThreads();

  // 更新文件路径
  currentFilePath = new_file_path;

  // 重置计算状态
  resetComputationState();

  pthread_mutex_unlock(&fileMutex);
  spdlog::debug("数据文件已更换为: {}", new_file_path);
}

void CalculateClass::safeStopThreads()
{
  if (!computationActive.load())
    return;

  spdlog::debug("开始安全停止线程");

  // 设置停止标志
  computationActive.store(false);
  transThreadRunning.store(false);
  coeffsThreadRunning_offline.store(false);
  coeffsThreadRunning_online.store(false);
  m_cancelRequested.store(true);  // 设置取消请求标志

  // 取消环形缓冲区中的任何等待操作
  if (trajectoryData && trajectoryData->getRingBuffer())
  {
    trajectoryData->getRingBuffer()->cancel();
  }

  // 通知所有等待的线程
  pthread_cond_broadcast(&startCond);

  // 等待转换线程退出
  if (transThread)
  {
    spdlog::debug("safeStopThreads:等待转换线程退出");
    struct timespec timeout;
    clock_gettime(CLOCK_REALTIME, &timeout);
    timeout.tv_sec += 2;  // 2秒超时

    int join_result = pthread_timedjoin_np(transThread, nullptr, &timeout);
    if (join_result != 0)
    {
      spdlog::warn("转换线程join超时或失败: {}", join_result);
      // 不再强制取消，而是记录警告
    }
    else
    {
      spdlog::debug("safeStopThreads:转换线程已退出");
    }
    transThread = 0;
  }

  // 等待系数计算线程退出
  if (coeffsThread_offline)
  {
    spdlog::debug("safeStopThreads:等待离线系数计算线程退出");
    struct timespec timeout;
    clock_gettime(CLOCK_REALTIME, &timeout);
    timeout.tv_sec += 3;  // 超时

    int join_result = pthread_timedjoin_np(coeffsThread_offline, nullptr, &timeout);
    if (join_result != 0)
    {
      spdlog::warn("离线系数计算线程join超时或失败: {}", join_result);
    }
    else
    {
      spdlog::debug("safeStopThreads:离线系数计算线程已退出");
    }
    coeffsThread_offline = 0;
  }
//   // 等待实时的在线系数计算线程退出
//   if (coeffsThread_online)
//   {
//     spdlog::debug("等待在线系数计算线程退出");
//     struct timespec timeout;
//     clock_gettime(CLOCK_REALTIME, &timeout);
//     timeout.tv_sec += 3;  // 超时

//     int join_result = pthread_timedjoin_np(coeffsThread_online, nullptr, &timeout);
//     if (join_result != 0)
//     {
//       spdlog::warn("在线系数计算线程join超时或失败: {}", join_result);
//     }
//     else
//     {
//       spdlog::info("在线系数计算线程已退出");
//     }
//     coeffsThread_online = 0;
//   }

  // 重置取消请求标志
  m_cancelRequested.store(false);

  // 重置环形缓冲区的取消状态
  if (trajectoryData && trajectoryData->getRingBuffer())
  {
    trajectoryData->getRingBuffer()->resetCancel();
  }

  
  resetComputationState();
  spdlog::info("safeStopThreads:所有线程已安全停止");
}

void CalculateClass::resetComputationState()
{
  t_global.store(0.0);
  splineNum.store(1);
  hasInitialCoeffs  = false;
  hasCurrentCoeffs  = false;
  curBatchIndex     = -1;
  curBatchSize      = 0;
  curBatchStartTime = 0.0;
  curBatchEndTime   = 0.0;
  fileChanged.store(false);

  m_globalData.low_freq.m_startProc_offline.store(false);

  // 重置系数存储
  for (int i = 0; i < JOINTS_NUM; ++i)
  {
    currentCubicCoeffs[i].setZero();
    currentQuinticCoeffs[i].setZero();
  }
}

void CalculateClass::initializeNewComputation()
{
  // 清理旧资源
  if (trajectoryData)
  {
    delete trajectoryData;
    trajectoryData = nullptr;
  }

  // 创建新的计算资源
  try
  {
    trajectoryData = new excute_motion_capture_data(currentFilePath);
    spdlog::info("成功加载新的数据文件: {}", currentFilePath);
  } catch (const std::exception &e)
  {
    spdlog::error("加载数据文件失败: {}", e.what());
    // 处理错误状态...
  }
}
void CalculateClass::setRealtimePriority()
{
  // 1. 设置调度策略为 SCHED_FIFO (先进先出实时调度)
  // 这能确保你的线程比所有普通进程（浏览器、系统更新等）优先级都高
  struct sched_param param;
  param.sched_priority = 80;  // 优先级 1-99，越高越优先

  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0)
  {
    spdlog::error("无法设置实时优先级！请使用 sudo 运行程序。");
  }
}
void CalculateClass::transLoop()
{
  setRealtimePriority();
  spdlog::debug("转换线程开始运行");

  pthread_mutex_lock(&startMutex);
  while (!m_globalData.low_freq.m_startProc_offline.load() && transThreadRunning.load())
  {
    pthread_cond_wait(&startCond, &startMutex);
  }
  pthread_mutex_unlock(&startMutex);

  struct timespec interval = {0, 8000000};
  struct timespec next;
  clock_gettime(CLOCK_MONOTONIC, &next);

  // 允许最大滞后 20ms (约2.5个周期)
  const long MAX_LAG_NS = 20000000;

  int lag_counter = 0;

  while (transThreadRunning.load() && m_globalData.low_freq.m_startProc_offline.load())
  {
    if (m_cancelRequested.load())
      break;

    if (fileChanged.load())
    {
      // 这里可以用 debug，因为发生频率极低
      spdlog::debug("检测到文件变更，重置计算状态");
      resetComputationState();
      fileChanged.store(false);
    }

    computeTrajectory();

    // 1. 计算期望时间
    next.tv_nsec += interval.tv_nsec;
    if (next.tv_nsec >= 1000000000)
    {
      next.tv_sec++;
      next.tv_nsec -= 1000000000;
    }

    // 2. 获取当前时间
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    // 3. 计算滞后
    long long diff_ns = (now.tv_sec - next.tv_sec) * 1000000000LL + (now.tv_nsec - next.tv_nsec);

    // 4. 防抖处理
    if (diff_ns > MAX_LAG_NS)
    {
      lag_counter++;

      // 重置基准！
      // 放弃追赶，将下一次唤醒时间设为 "现在 + 1个周期"
      next = now;
    }

    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
  }

  if (lag_counter > 0)
  {
    // 只有在停止时才打印警告
    spdlog::warn("转换线程运行期间发生了 {} 次严重滞后重置（防抖触发）", lag_counter);
  }
  spdlog::debug("转换线程已停止");
}
void CalculateClass::coeffsLoop()
{
  setRealtimePriority();
  spdlog::debug("系数计算线程开始运行");

  // 等待处理启动信号
  pthread_mutex_lock(&startMutex);
  while (!m_globalData.low_freq.m_startProc_offline.load() && coeffsThreadRunning_offline.load())
  {
    pthread_cond_wait(&startCond, &startMutex);
  }
  pthread_mutex_unlock(&startMutex);

  while (coeffsThreadRunning_offline.load() && m_globalData.low_freq.m_startProc_offline.load())
  {
    // 检查取消请求
    if (m_cancelRequested.load())
    {
      spdlog::debug("系数线程收到取消请求，准备退出");
      break;
    }

    // 检查文件是否变更
    if (fileChanged.load())
    {
      spdlog::debug("系数线程检测到文件变更，准备重置");
      // 等待转换线程处理变更
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      continue;
    }

    try
    {
      if (trajectoryData)
      {
        // 传递取消标志给系数计算函数
        trajectoryData->coefficentsCompute(m_cancelRequested);
      }

      // 检查取消请求
      if (m_cancelRequested.load())
      {
        spdlog::info("系数线程收到取消请求，退出计算");
        break;
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    } catch (const std::exception &e)
    {
      spdlog::error("系数计算错误: {}", e.what());
      // 发生错误时也检查取消请求
      if (m_cancelRequested.load())
      {
        break;
      }
    }
  }
  spdlog::info("系数线程已停止");
}

void CalculateClass::coeffsLoopRealtime()
{
  setRealtimePriority();
  spdlog::info("系数计算线程启动");

  // 等待处理启动信号
  pthread_mutex_lock(&startMutex);
  while (!m_globalData.low_freq.m_startProc_offline.load() && coeffsThreadRunning_offline.load())
  {
    pthread_cond_wait(&startCond, &startMutex);
  }
  pthread_mutex_unlock(&startMutex);

  // 1. 初始化
  // 确保从第一帧开始算
  trajectoryData->resetRealtimeState();

  while (coeffsThreadRunning_offline.load())
  {
    if (m_cancelRequested.load())
      break;

    // 2. 核心调用：只有一行
    // processRealtimeBatch 会自己去 GlobalData 里拿数据
    // 如果成功处理了一批，返回 true；如果数据不够，返回 false
    bool processed = trajectoryData->processRealtimeBatch(m_globalData);

    if (!processed)
    {
      // 数据不够时，稍微休眠，避免死循环占用 100% CPU
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    // 可以在这里处理其他逻辑，比如监控状态
  }

  spdlog::info("系数计算线程停止");
}

void CalculateClass::computeTrajectory()
{
  // Early return if file changed
  if (fileChanged.load())
    return;

  constexpr double kTimeStep = 0.008;

  double currentSpeedFactor = m_globalData.low_freq.m_speedFactor.load();
  t_global.store(t_global.load() + kTimeStep * currentSpeedFactor);

  const size_t totalNumOfSpline = trajectoryData->timeStamp.size() - 1;

  // 循环查找样条段
  while (t_global > trajectoryData->timeStamp[splineNum])
  {
    splineNum++;

    // 边界处理
    if (splineNum > static_cast<int>(totalNumOfSpline))
    {
      // spdlog::info("------已经完成一轮循环------"); // 注释掉高频日志
      splineNum = 1;
      t_global  = 0;
      if (trajectoryData->getRingBuffer()->pop(*batchCoeffs))
      {
        updateSegmentCoefficients(*batchCoeffs);
      }
      break;
    }

    if (t_global >= curBatchEndTime)
    {
      if (trajectoryData->getRingBuffer()->pop(*batchCoeffs))
      {
        updateSegmentCoefficients(*batchCoeffs);
      }
    }
  }

  const double tInSpline = t_global - trajectoryData->timeStamp[splineNum - 1];

  const bool useFifthOrder =
      (splineNum % pointNumOfOneCubicSplineSerie == 0) && (pointNumOfOneCubicSplineSerie > 0) &&
      (splineNum <= pointNumOfOneCubicSplineSerie *
                        (static_cast<int>(trajectoryData->timeStamp.size()) / pointNumOfOneCubicSplineSerie - 1));

  if (useFifthOrder)
  {
    const double t2 = tInSpline * tInSpline;
    const double t3 = t2 * tInSpline;
    const double t4 = t3 * tInSpline;
    const double t5 = t4 * tInSpline;

    // Vector6d 等价于 Matrix<double, 6, 1>
    Eigen::Matrix<double, 6, 1> posVec;
    posVec << t5, t4, t3, t2, tInSpline, 1.0;
    Eigen::Matrix<double, 6, 1> velVec;
    velVec << 5 * t4, 4 * t3, 3 * t2, 2 * tInSpline, 1.0, 0;
    Eigen::Matrix<double, 6, 1> accVec;
    accVec << 20 * t3, 12 * t2, 6 * tInSpline, 2.0, 0, 0;

    for (int i = 0; i < JOINTS_NUM; i++)
    {
      // currentQuinticCoeffs 最好也是 vector of Vector6d，如果是 VectorXd 这里会有一次转换
      const Eigen::VectorXd &fifthCoeffs = currentQuinticCoeffs[i];
      jointPosition[i]                   = posVec.dot(fifthCoeffs);
      jointVelocity[i]                   = velVec.dot(fifthCoeffs);
      jointAcceleration[i]               = accVec.dot(fifthCoeffs);
    }
  }
  else
  {
    int cubicCoeffsIndex = splineNum - (curBatchIndex * pointNumOfOneCubicSplineSerie);

    const double t2 = tInSpline * tInSpline;
    const double t3 = t2 * tInSpline;

    // 用定长矩阵
    Eigen::Matrix<double, 4, 1> posVec;
    posVec << t3, t2, tInSpline, 1.0;
    Eigen::Matrix<double, 4, 1> velVec;
    velVec << 3 * t2, 2 * tInSpline, 1.0, 0;
    Eigen::Matrix<double, 4, 1> accVec;
    accVec << 6 * tInSpline, 2.0, 0, 0;

    for (int i = 0; i < JOINTS_NUM; i++)
    {
      // .segment() 返回的是临时对象，这里赋值给定长 vector 会触发拷贝，比 malloc 好
      // 如果 currentCubicCoeffs 能改造成 Matrix<double, 4, N> 这种块存储会更快
      Eigen::Matrix<double, 4, 1> cubicCoeffs = currentCubicCoeffs[i].segment<4>(4 * (cubicCoeffsIndex - 1));

      jointPosition[i]     = posVec.dot(cubicCoeffs);
      jointVelocity[i]     = velVec.dot(cubicCoeffs);
      jointAcceleration[i] = accVec.dot(cubicCoeffs);
    }
  }

  // convertToMotorPositions();
  m_globalData.high_freq.updateData(jointPosition, jointVelocity, jointAcceleration, t_global);
}

void *CalculateClass::transThreadFunc(void *arg)
{
  CalculateClass *self = static_cast<CalculateClass *>(arg);
  // 等待处理启动信号
  pthread_mutex_lock(&self->startMutex);
  while (!self->m_globalData.low_freq.m_startProc_offline.load() && self->transThreadRunning.load())
  {
    pthread_cond_wait(&self->startCond, &self->startMutex);
  }
  pthread_mutex_unlock(&self->startMutex);

  if (self->transThreadRunning.load())
  {
    spdlog::info("start transLoop");
    self->transLoop();
  }
  return nullptr;
}

void *CalculateClass::coeffsThreadFunc_offline(void *arg)
{
  CalculateClass *self = static_cast<CalculateClass *>(arg);

  // 设置线程取消状态
  pthread_setcancelstate(PTHREAD_CANCEL_ENABLE, nullptr);
  pthread_setcanceltype(PTHREAD_CANCEL_DEFERRED, nullptr);

  // 设置CPU亲和性，绑定到大核7上
  cpu_set_t cpuset;
  CPU_ZERO(&cpuset);
  CPU_SET(7, &cpuset);  // 绑定到CPU核心7
  if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0)
  {
    spdlog::warn("设置系数计算线程的CPU亲和性失败");
  }
  else
  {
    spdlog::info("系数计算线程已绑定至CPU核心7");
  }

  // 等待处理启动信号
  pthread_mutex_lock(&self->startMutex);
  while (!self->m_globalData.low_freq.m_startProc_offline.load() && self->coeffsThreadRunning_offline.load())
  {
    pthread_cond_wait(&self->startCond, &self->startMutex);
  }
  pthread_mutex_unlock(&self->startMutex);

  if (self->coeffsThreadRunning_offline.load())
  {
    spdlog::info("start coeffsLoop");
    self->coeffsLoop();
  }
  return nullptr;
}
void *CalculateClass::coeffsThreadFunc_online(void *arg)
{
  CalculateClass *self = static_cast<CalculateClass *>(arg);

  // 设置线程取消状态
  pthread_setcancelstate(PTHREAD_CANCEL_ENABLE, nullptr);
  pthread_setcanceltype(PTHREAD_CANCEL_DEFERRED, nullptr);

  // 设置CPU亲和性，绑定到大核7上
  cpu_set_t cpuset;
  CPU_ZERO(&cpuset);
  CPU_SET(7, &cpuset);  // 绑定到CPU核心7
  if (pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset) != 0)
  {
    spdlog::warn("设置系数计算线程的CPU亲和性失败");
  }
  else
  {
    spdlog::info("系数计算线程已绑定至CPU核心7");
  }

  // 等待处理启动信号
  pthread_mutex_lock(&self->startMutex);
  while (!self->m_globalData.low_freq.m_startProc_online.load() && self->coeffsThreadRunning_online.load())
  {
    pthread_cond_wait(&self->startCond, &self->startMutex);
  }
  pthread_mutex_unlock(&self->startMutex);

  if (self->coeffsThreadRunning_online.load())
  {
    spdlog::info("start coeffsLoopRealTime");
    self->coeffsLoopRealtime();
  }
  return nullptr;
}
void CalculateClass::updateSegmentCoefficients(const BatchSplineCoefficients &batchCoeffs)
{
  // 更新当前段系数
  for (size_t i = 0; i < batchCoeffs.jointCoeffs.size() && i < JOINTS_NUM; ++i)
  {
    // 更新三次样条系数 - 根据实际的batchSize进行判断
    // 每个点需要4个系数，batchSize个点减去1个连接点，共需要4*(batchSize-1)个系数
    if (batchCoeffs.jointCoeffs[i].cubicCoeffs.size() == 4 * (batchCoeffs.batchSize - 1))
    {
      // 确保currentCubicCoeffs有足够的空间
      if (currentCubicCoeffs[i].size() != 4 * (batchCoeffs.batchSize - 1))
      {
        currentCubicCoeffs[i].resize(4 * (batchCoeffs.batchSize - 1));
      }
      currentCubicCoeffs[i] = batchCoeffs.jointCoeffs[i].cubicCoeffs;
    }
    // 更新五次样条系数 - 通常只有6个系数（一个段）
    if (batchCoeffs.jointCoeffs[i].quinticCoeffs.size() == 6)
    {
      currentQuinticCoeffs[i] = batchCoeffs.jointCoeffs[i].quinticCoeffs;
    }
  }

  // 更新状态标记
  hasCurrentCoeffs  = true;
  curBatchIndex     = batchCoeffs.batchIndex;
  curBatchSize      = batchCoeffs.batchSize;
  curBatchStartTime = batchCoeffs.startTime;
  curBatchEndTime   = batchCoeffs.endTime;

  spdlog::warn("更新段系数: batchIndex={}, batchSize:{}, startTime={}, endTime={}, jointCount={}",
               batchCoeffs.batchIndex, batchCoeffs.batchSize, batchCoeffs.startTime, batchCoeffs.endTime,
               batchCoeffs.jointCoeffs.size());
}
// void CalculateClass::convertToMotorPositions()
// {
//   // spdlog::info("----关节参数转换前----");
//   // for (int i = 0; i < NUM_OF_JOINTS; ++i)
//   // {
//   //     spdlog::info("Joint {}: Position={:.3f}, Velocity={:.3f}, Acceleration={:.3f}",
//   //                  i, jointPosition[i], jointVelocity[i], jointAcceleration[i]);
//   // }
//   // 将关节角度转换为电机位置
//   // 这里使用现有的calMotorPos等函数逻辑，需要修改可以直接编辑
//   for (int i = 0; i < NUM_OF_JOINTS; ++i)
//   {
//     // 从共享数据区获取关节参数
//     int  offset     = m_globalData.low_freq.getJointOffset(i);
//     int  ratio      = m_globalData.low_freq.getJointRatio(i);
//     bool round_flag = m_globalData.low_freq.getJointRoundFlag(i);

//     motorPositions[i]     = calMotorPos(jointPosition[i], round_flag, offset);
//     // motorVelocities[i]    = calMotorVel(jointVelocity[i], round_flag, ratio);
//     // motorAccelerations[i] = calMotorAcl(jointAcceleration[i], round_flag, ratio);
//   }
// }

// int CalculateClass::calMotorPos(const double &jointAng, bool &roundFlag, int &offset)
// {
//   // Calculate common term once
//   double  positionRatio = ((jointAng + ANGLE_OFFSET) / FULL_CIRCLE_DEG) * FULL_ROTATION_PULSES;
//   int32_t motorPos;

//   if (roundFlag)
//   {
//     motorPos = static_cast<int32_t>((offset - HALF_ROTATION_OFFSET) + positionRatio + 0.5);  // +0.5 for rounding
//   }
//   else
//   {
//     motorPos = static_cast<int32_t>((offset + HALF_ROTATION_OFFSET) - positionRatio + 0.5);  // +0.5 for rounding
//   }

//   return static_cast<int>(motorPos);
// }

// int CalculateClass::calMotorVel(const double &jointVel, bool &roundFlag, int &ratio)
// {
//   double  velocityRatio = (jointVel / FULL_CIRCLE_DEG) * FULL_ROTATION_PULSES;
//   int32_t motorVel;

//   if (roundFlag)
//   {
//     motorVel = static_cast<int32_t>(velocityRatio + 0.5);  // +0.5 for rounding
//   }
//   else
//   {
//     motorVel = static_cast<int32_t>(-velocityRatio + 0.5);  // +0.5 for rounding
//   }

//   return static_cast<int>(motorVel);
// }

// int CalculateClass::calMotorAcl(const double &jointAcl, bool &roundFlag, int &ratio)
// {
//   double  accelerationRatio = (jointAcl / FULL_CIRCLE_DEG) * FULL_ROTATION_PULSES;
//   int32_t motorAcl;

//   if (roundFlag)
//   {
//     motorAcl = static_cast<int32_t>(accelerationRatio + 0.5);  // +0.5 for rounding
//   }
//   else
//   {
//     motorAcl = static_cast<int32_t>(-accelerationRatio + 0.5);  // +0.5 for rounding
//   }

//   return static_cast<int>(motorAcl);
// }
// 其他工具函数保持不变...
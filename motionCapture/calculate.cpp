#include "calculate.h"

#include <spdlog/spdlog.h>

#include <chrono>

CalculateClass::CalculateClass() : m_globalData(GlobalData::getInstance())
{
  m_batchCoeffs = new BatchSplineCoefficients();

  // 1. 重置关节数据
  for (int i = 0; i < BODY_JOINTS_NUM; ++i)
  {
    m_jointPosition[i]     = 0.0;
    m_jointVelocity[i]     = 0.0;
    m_jointAcceleration[i] = 0.0;
  }

  // 2. 【关键】重置内部状态结构体
  // 假设 m_state 是一个 struct，将其内容清零
  m_state.localTime         = 0.0;
  m_state.currentDuration   = 0.0;
  m_state.currentCubicIndex = -1;
  m_state.currentType       = CUBIC_SEGMENT;  // 或初始状态
  m_state.lastBatchEndTime  = 0.0;
  // 清空系数
  for (int i = 0; i < BODY_JOINTS_NUM; ++i)
  {
    m_state.currentCoeffs[i].setZero();
  }

  // 3. 重置全局时间
  m_t_global = 0.0;

  m_isRunning.store(false);
  m_isDataReady.store(false);
}

CalculateClass::~CalculateClass()
{
  spdlog::info("CalculateClass 析构开始...");

  // 1. 发出停止信号
  m_isRunning.store(false);

  // 2. 强制唤醒 RingBuffer 阻塞 (防止 Producer 卡在 push)
  if (m_trajectoryData && m_trajectoryData->getRingBuffer())
  {
    m_trajectoryData->getRingBuffer()->cancel();
  }

  // 3. 等待线程结束
  if (m_producerThread)
  {
    pthread_join(m_producerThread, nullptr);
    m_producerThread = 0;
  }
  if (m_consumerThread)
  {
    pthread_join(m_consumerThread, nullptr);
    m_consumerThread = 0;
  }

  // 4. 资源清理
  if (m_trajectoryData)
  {
    delete m_trajectoryData;
    m_trajectoryData = nullptr;
  }
  if (m_batchCoeffs)
  {
    delete m_batchCoeffs;
    m_batchCoeffs = nullptr;
  }

  // =========================================================
  // 【关键修改】清空 GlobalData 单例中的残留数据
  // =========================================================
  // 如果不清空，下次启动时，生产者会读到上次没处理完的数据
  spdlog::info("正在清空 GlobalData 输入缓存...");

  // 假设 GlobalData 有 clearBodyData() 方法
  m_globalData.clearAllMotionData();

  // m_globalData.high_freq.reset();

  spdlog::info("CalculateClass 资源已彻底销毁");
}
void CalculateClass::startOffline(const std::string &filePath)
{
  if (m_isRunning.load())
    return;  // 防止重复启动

  m_offlineFilePath = filePath;
  m_runMode         = MODE_OFFLINE;

  // 必须先置 true，线程才能运行
  m_isRunning.store(true);
  m_isDataReady.store(false);

  pthread_create(&m_producerThread, nullptr, &CalculateClass::producerThreadFunc, this);
  pthread_create(&m_consumerThread, nullptr, &CalculateClass::consumerThreadFunc, this);
}

void CalculateClass::startOnline()
{
  if (m_isRunning.load())
    return;

  m_runMode = MODE_ONLINE_LEGACY;

  m_isRunning.store(true);
  m_isDataReady.store(false);

  pthread_create(&m_producerThread, nullptr, &CalculateClass::producerThreadFunc, this);
  pthread_create(&m_consumerThread, nullptr, &CalculateClass::consumerThreadFunc, this);
}

void CalculateClass::startOnline_sw()
{
  if (m_isRunning.load())
    return;

  m_runMode = MODE_ONLINE_SLIDING_WINDOW;

  m_isRunning.store(true);
  m_isDataReady.store(false);

  pthread_create(&m_producerThread, nullptr, &CalculateClass::producerThreadFunc, this);
  pthread_create(&m_consumerThread, nullptr, &CalculateClass::consumerThreadFunc, this);
}

void *CalculateClass::producerThreadFunc(void *arg)
{
  static_cast<CalculateClass *>(arg)->runProducer();
  return nullptr;
}

void *CalculateClass::consumerThreadFunc(void *arg)
{
  static_cast<CalculateClass *>(arg)->runConsumer();
  return nullptr;
}

// --------------------------------------------------------
// 生产者线程：负责数据加载、计算和流式处理
// --------------------------------------------------------
void CalculateClass::runProducer()
{
  setRealtimePriority();
  spdlog::info("Producer 线程启动");

  try
  {
    // -----------------------------------------------------------------
    // 1. 对象初始化阶段 (根据模式创建不同的对象)
    // -----------------------------------------------------------------
    if (m_trajectoryData)
    {
      delete m_trajectoryData;
      m_trajectoryData = nullptr;
    }

    if (m_runMode == MODE_OFFLINE)
    {
      spdlog::info("模式: [离线文件播放]");
      m_trajectoryData = new excute_motion_capture_data(m_offlineFilePath);
    }
    else
    {
      spdlog::info("模式: [在线实时流] Mode ID: {}", m_runMode.load());
      m_trajectoryData = new excute_motion_capture_data("");

      // 如果是滑动窗口模式，建议先重置一下状态
      if (m_runMode == MODE_ONLINE_SLIDING_WINDOW)
      {
        m_trajectoryData->sw_resetRealtimeState();
      }
      else
      {
        m_trajectoryData->resetRealtimeState();
      }
    }

    // -----------------------------------------------------------------
    // 2. 消费者解锁 (告诉消费者线程对象已就绪，可以去 RingBuffer 等数据了)
    // -----------------------------------------------------------------
    std::atomic_thread_fence(std::memory_order_release);
    m_isDataReady.store(true);
    spdlog::info("数据对象已创建，消费者解锁");

    // -----------------------------------------------------------------
    // 3. 执行循环 (Switch Case 分流)
    // -----------------------------------------------------------------
    int currentFilterType = -1;

    while (m_isRunning.load())
    {
      // =================================================================
      if (m_trajectoryData && m_runMode != MODE_OFFLINE)
      {
        // 1. 读取全局配置
        // 【注意】枚举是在 GlobalData 类内定义的，如果没提取出来，需要加作用域 GlobalData::
        int targetType = m_globalData.filter_params.type.load();
        double cutoff  = m_globalData.filter_params.min_cutoff.load();
        double beta    = m_globalData.filter_params.beta.load();

        // 2. 检测类型是否改变 (Factory Pattern 重建滤波器)
        if (targetType != currentFilterType)
        {
          switch (targetType)
          {
            case GlobalData::FILTER_UI_NONE:  // 使用 GlobalData:: 作用域
              m_trajectoryData->setRealtimeFilter(FilterType::None, 0.0);
              spdlog::info("切换滤波器: 无滤波");
              break;
            case GlobalData::FILTER_UI_LOW_PASS:
              // 初始创建时传入当前 cutoff
              m_trajectoryData->setRealtimeFilter(FilterType::LowPass, cutoff);
              spdlog::info("切换滤波器: 低通 (Initial Cutoff: {})", cutoff);
              break;
            case GlobalData::FILTER_UI_ONE_EURO:
              // 初始创建时传入当前 cutoff 和 beta
              m_trajectoryData->setRealtimeFilter(FilterType::OneEuro, cutoff, beta);
              spdlog::info("切换滤波器: OneEuro (Initial Cutoff: {}, Beta: {})", cutoff, beta);
              break;
          }
          currentFilterType = targetType;
        }

        // 3. 实时更新参数 (每一帧都同步，确保拖动滑条实时生效)
        // updateFilterParams 内部也是轻量的，可以直接调用
        m_trajectoryData->updateFilterParams(cutoff, beta);
      }
      // =================================================================
      switch (m_runMode)
      {
        // Case 0: 离线模式
        case MODE_OFFLINE: {
          m_trajectoryData->coefficentsCompute(m_isRunning);

          if (m_isRunning.load())
          {
            spdlog::info("播放完一轮...");
          }
          break;
        }

        // Case 1: 在线旧版 (Batch处理)
        case MODE_ONLINE_LEGACY: {
          // processRealtimeBatch 内部逻辑比较重，可能需要攒点
          bool hasProcessed = m_trajectoryData->processRealtimeBatch(m_globalData);

          // if (!hasProcessed)
          // {
          //   // 旧版逻辑：如果没有处理任何数据，睡一会
          //   std::this_thread::sleep_for(std::chrono::microseconds(100));
          // }
          break;
        }

        // Case 2: 在线新版 (滑动窗口，低延迟)
        case MODE_ONLINE_SLIDING_WINDOW: {
          bool hasProcessed = m_trajectoryData->sw_processRealtimeMotion(m_globalData);

          if (!hasProcessed)
          {
            // 没生成新轨迹：可能是没数据，也可能是在蓄水
            // 稍微睡一会，避免 CPU 100%
            std::this_thread::sleep_for(std::chrono::microseconds(500));
          }
          else
          {
            // 生成了轨迹：说明可能有一批数据积压，或者 Buffer 很充裕
            // 不要 sleep，立即 yield 回去继续处理，确保 RingBuffer 尽快填满
            std::this_thread::yield();
          }
          break;
        }

        default:
          spdlog::error("未知的运行模式: {}", m_runMode.load());
          m_isRunning.store(false);
          break;
      }
    }
  } catch (const std::exception &e)
  {
    spdlog::error("Producer 异常: {}", e.what());
    m_isRunning.store(false);
  }

  spdlog::info("Producer 线程退出");
}
// --------------------------------------------------------
// 消费者线程：高频实时控制 (RT Loop)
// --------------------------------------------------------
void CalculateClass::runConsumer()
{
  setRealtimePriority();
  spdlog::info("Consumer 线程启动");

  // 1. 等待生产者初始化完成
  while (m_isRunning.load() && !m_isDataReady.load())
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  if (!m_isRunning.load())
    return;

  // 2. 初始化定时器
  struct timespec next_period;
  clock_gettime(CLOCK_MONOTONIC, &next_period);
  const long PERIOD_NS = 1000000;  // 1ms

  while (m_isRunning.load())
  {
    // 执行上采样计算
    upSample();

    // ----------------------------------------------------------------
    // 2. 稳健的实时定时器逻辑 (防止刷屏)
    // ----------------------------------------------------------------
    // 计算下一个唤醒时刻
    next_period.tv_nsec += PERIOD_NS;
    while (next_period.tv_nsec >= 1000000000)
    {
      next_period.tv_nsec -= 1000000000;
      next_period.tv_sec++;
    }

    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);

    // 【关键修复】：检查是否超时（Overrun）
    // 如果“现在”已经超过了“计划唤醒时间”，说明我们太慢了，或者刚才卡住了
    // 此时不要 sleep，也不要让 next 停留在过去，而是直接把 next 拉到现在
    if (now.tv_sec > next_period.tv_sec || (now.tv_sec == next_period.tv_sec && now.tv_nsec > next_period.tv_nsec))
    {
      // 发生超时：重置时间基准，不再追赶
      // 可选：打印一条警告，证明 Loop 负载过高或刚才打印太多 Log
      // spdlog::warn("Consumer missed deadline! Resetting timer.");
      next_period = now;
    }
    else
    {
      // 正常情况：还没到时间，睡到指定时刻
      clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next_period, NULL);
    }
  }
  spdlog::info("Consumer 线程退出");
}

void CalculateClass::setRealtimePriority()
{
  struct sched_param param;
  param.sched_priority = 80;
  if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0)
  {
    spdlog::error("无法设置实时优先级，请检查权限 (sudo)");
  }
}

// --------------------------------------------------------
// 核心插值逻辑 (完善版)
// --------------------------------------------------------
void CalculateClass::upSample()
{
  // 使用 static 变量来控制日志频率和状态
  static bool wasStarved = false;

  if (!m_trajectoryData)
    return;

  // 1. 时间步进 (这部分逻辑不变)
  constexpr double kTimeStep = 0.001;  // 消费者是 1000Hz
  double currentSpeedFactor  = m_globalData.low_freq.m_speedFactor.load();
  double dt                  = kTimeStep * currentSpeedFactor;
  m_state.localTime += dt;
  m_t_global += dt;

  // 2. 状态机跳转: 检查是否需要加载下一段
  while (m_state.localTime >= m_state.currentDuration)
  {
    m_state.localTime -= m_state.currentDuration;

    bool hasNext = loadNextSegment();  // 内部会调用 try_pop
    if (!hasNext)
    {
      // 【关键修改】：数据耗尽 (Buffer Underrun)
      // 保持在当前段的末尾，直到有新数据进来
      m_state.localTime = m_state.currentDuration;

      if (!wasStarved)
      {
        // 仅在第一次进入饥饿状态时打印 Error
        spdlog::error("[Consumer] Buffer EMPTY! Holding last position.");
        wasStarved = true;
      }

      // 直接跳出 while 循环，进入后续的“保持”计算
      goto CALCULATE_OUTPUT;
    }
  }

  // 如果之前是饥饿状态，现在恢复了，打印一条 Info
  if (wasStarved)
  {
    spdlog::info("[Consumer] Buffer Recovered. Resuming motion.");
    wasStarved = false;
  }

CALCULATE_OUTPUT:
  // 3. 计算多项式输出
  // wasStarved 标志会告诉 calculatePolynomials 是否要强制速度为0
  calculatePolynomials(m_state.localTime, wasStarved);

  // 4. 更新全局高频数据
  m_globalData.high_freq.updateData(m_jointPosition, m_jointVelocity, m_jointAcceleration, m_t_global);
}

bool CalculateClass::loadNextSegment()
{
  // 如果当前 Batch 中还有未播放的段，则直接切换
  if (!m_batchCoeffs->segmentDurations.empty())
  {
    if (m_state.currentType == QUINTIC_BRIDGE)
    {
      switchToCubicSegment(0);
      return true;
    }

    int totalSegments = static_cast<int>(m_batchCoeffs->segmentDurations.size());
    if (m_state.currentCubicIndex < totalSegments - 1)
    {
      switchToCubicSegment(m_state.currentCubicIndex + 1);
      return true;
    }
  }

  // 当前 Batch 已播放完毕，需要从 RingBuffer 获取新的 Batch
  // -----------------------------------------------------------

  BatchSplineCoefficients nextBatch;

  // 【关键修改】：使用非阻塞的 try_pop
  if (m_trajectoryData->getRingBuffer()->try_pop(nextBatch))
  {
    *m_batchCoeffs            = nextBatch;  // 成功获取，拷贝到本地缓存
    m_state.currentCubicIndex = -1;

    if (m_batchCoeffs->jointCoeffs.size() != BODY_JOINTS_NUM)
    {
      spdlog::error("Joint size mismatch in new batch!");
      return false;
    }

    // 根据新 Batch 的类型决定是进入 Quintic 还是 Cubic
    if (m_batchCoeffs->batchIndex > 0 && m_batchCoeffs->quinticDuration > 1e-6)
    {
      switchToQuinticBridge();
    }
    else
    {
      switchToCubicSegment(0);
    }
    return true;
  }

  // 如果 try_pop 失败，说明 RingBuffer 空了
  return false;
}

// 辅助函数：将计算逻辑提取出来
void CalculateClass::calculatePolynomials(double t, bool forceZeroVelAcc)
{
  const double t2 = t * t;
  const double t3 = t2 * t;
  const double t4 = t3 * t;
  const double t5 = t4 * t;

  Eigen::Matrix<double, 6, 1> posBasis;
  posBasis << t5, t4, t3, t2, t, 1.0;

  // 如果强制停车，就不算速度基函数了，省点 CPU
  Eigen::Matrix<double, 6, 1> velBasis;
  Eigen::Matrix<double, 6, 1> accBasis;

  if (!forceZeroVelAcc)
  {
    velBasis << 5 * t4, 4 * t3, 3 * t2, 2 * t, 1.0, 0.0;
    accBasis << 20 * t3, 12 * t2, 6 * t, 2.0, 0.0, 0.0;
  }

  for (int i = 0; i < BODY_JOINTS_NUM; i++)
  {
    const auto &coeffs = m_state.currentCoeffs[i];

    m_jointPosition[i] = posBasis.dot(coeffs);

    if (forceZeroVelAcc)
    {
      // 【关键修改 2】: 断流保护，防止急停冲击
      m_jointVelocity[i]     = 0.0;
      m_jointAcceleration[i] = 0.0;
    }
    else
    {
      m_jointVelocity[i]     = velBasis.dot(coeffs);
      m_jointAcceleration[i] = accBasis.dot(coeffs);
    }
  }
}

void CalculateClass::switchToQuinticBridge()
{
  m_state.currentType = QUINTIC_BRIDGE;
  m_state.localTime   = 0.0;

  double duration = m_batchCoeffs->quinticDuration;

  // 容错处理
  if (duration <= 1e-6)
    duration = 0.01;
  m_state.currentDuration = duration;

  for (int i = 0; i < BODY_JOINTS_NUM; i++)
  {
    // Quintic Coeffs 已经是 6 维
    m_state.currentCoeffs[i] = m_batchCoeffs->jointCoeffs[i].quinticCoeffs;
  }
}

void CalculateClass::switchToCubicSegment(int segmentIdx)
{
  m_state.currentType       = CUBIC_SEGMENT;
  m_state.currentCubicIndex = segmentIdx;
  m_state.localTime         = 0.0;

  // 获取时长
  if (segmentIdx < (int)m_batchCoeffs->segmentDurations.size())
  {
    m_state.currentDuration = m_batchCoeffs->segmentDurations[segmentIdx];
  }
  else
  {
    spdlog::error("Segment index out of range!");
    m_state.currentDuration = 0.01;
  }

  // 提取并转换系数
  for (int i = 0; i < BODY_JOINTS_NUM; i++)
  {
    const auto &srcVec = m_batchCoeffs->jointCoeffs[i].cubicCoeffs;
    int startIndex     = 4 * segmentIdx;

    if (startIndex + 4 > (int)srcVec.size())
    {
      m_state.currentCoeffs[i].setZero();
      continue;
    }

    Eigen::Vector4d cubic = srcVec.segment<4>(startIndex);
    // 映射到 6 维基底: [t^5, t^4, t^3, t^2, t, 1]
    // 三次样条: 0, 0, a, b, c, d
    m_state.currentCoeffs[i] << 0.0, 0.0, cubic(0), cubic(1), cubic(2), cubic(3);
  }
}
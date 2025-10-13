#include "calculate.h"
CalculateClass::CalculateClass()
    : trajectoryData(nullptr), batchCoeffs(nullptr),
      computationActive(false), transThreadRunning(false), coeffsThreadRunning(false),
      t_global(0.0), splineNum(1), speedFactor(1.0), hasInitialCoeffs(false),
      hasCurrentCoeffs(false), curBatchIndex(-1), curBatchSize(0),
      curBatchStartTime(0.0), curBatchEndTime(0.0), fileChanged(false), m_globalData(global_data_instance)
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
        jointPosition[i] = 0.0;
        jointVelocity[i] = 0.0;
        jointAcceleration[i] = 0.0;
        currentCubicCoeffs[i] = Eigen::VectorXd::Zero(4 * 34);
        currentQuinticCoeffs[i] = Eigen::VectorXd::Zero(6);
    }
    for (int i = 0; i < NUM_OF_JOINTS; ++i)
    {
        motorPositions[i] = 0;
        motorVelocities[i] = 0;
        motorAccelerations[i] = 0;
    }
    
    // 创建计算资源
    batchCoeffs = new BatchSplineCoefficients();
}

CalculateClass::~CalculateClass()
{
    spdlog::debug("CalculateClass析构函数开始");
    
    // 确保线程已停止
    safeStopThreads();

    // 清理同步原语
    pthread_mutex_destroy(&fileMutex);
    pthread_mutex_destroy(&startMutex);
    pthread_cond_destroy(&startCond);

    // 清理计算资源
    if (trajectoryData) {
        delete trajectoryData;
        trajectoryData = nullptr;
    }
    if (batchCoeffs) {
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
    coeffsThreadRunning.store(true);

    // 创建系数计算线程
    if (pthread_create(&coeffsThread, nullptr, &CalculateClass::coeffsThreadFunc, this) != 0)
    {
        spdlog::error("无法创建系数计算线程");
        return false;
    }

    // 创建转换线程
    if (pthread_create(&transThread, nullptr, &CalculateClass::transThreadFunc, this) != 0)
    {
        spdlog::error("无法创建脉冲转换线程");
        coeffsThreadRunning.store(false);
        return false;
    }

    // 注意：不立即发送开始信号，等待 m_startProcessing 被设置为 true
    // 线程会等待 startCond 信号才开始实际工作

    spdlog::info("计算任务线程已创建，文件: {}，等待启动信号", currentFilePath);
    return true;
}

void CalculateClass::startComputation()
{
    
    pthread_mutex_lock(&startMutex);
    m_globalData.low_freq.m_startProcessing.store(true);
    pthread_cond_broadcast(&startCond);  
    pthread_mutex_unlock(&startMutex);

    spdlog::info("计算启动，通知线程");
}

void CalculateClass::stopComputation()
{
    pthread_mutex_lock(&startMutex);
    m_globalData.low_freq.m_startProcessing.store(false);  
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
    coeffsThreadRunning.store(false);
    m_cancelRequested.store(true); // 设置取消请求标志
    
    // 取消环形缓冲区中的任何等待操作
    if (trajectoryData && trajectoryData->getRingBuffer()) {
        trajectoryData->getRingBuffer()->cancel();
    }
    
    // 通知所有等待的线程
    pthread_cond_broadcast(&startCond);

    // 等待转换线程退出（最多等待2秒）
    if (transThread) {
        spdlog::debug("等待转换线程退出");
        struct timespec timeout;
        clock_gettime(CLOCK_REALTIME, &timeout);
        timeout.tv_sec += 2; // 2秒超时
        
        int join_result = pthread_timedjoin_np(transThread, nullptr, &timeout);
        if (join_result != 0) {
            spdlog::warn("转换线程join超时或失败: {}", join_result);
            // 不再强制取消，而是记录警告
        } else {
            spdlog::info("转换线程已退出");
        }
        transThread = 0;
    }

    // 等待系数计算线程退出（最多等待5秒）
    if (coeffsThread) {
        spdlog::debug("等待系数计算线程退出");
        struct timespec timeout;
        clock_gettime(CLOCK_REALTIME, &timeout);
        timeout.tv_sec += 5; // 5秒超时
        
        int join_result = pthread_timedjoin_np(coeffsThread, nullptr, &timeout);
        if (join_result != 0) {
            spdlog::warn("系数计算线程join超时或失败: {}", join_result);

        } else {
            spdlog::info("系数计算线程已退出");
        }
        coeffsThread = 0;
    }

    // 重置取消请求标志
    m_cancelRequested.store(false);
    
    // 重置环形缓冲区的取消状态
    if (trajectoryData && trajectoryData->getRingBuffer()) {
        trajectoryData->getRingBuffer()->resetCancel();
    }
    
    spdlog::debug("所有线程已安全停止");
    resetComputationState();
}


void CalculateClass::resetComputationState()
{
    t_global.store(0.0);
    splineNum.store(1);
    hasInitialCoeffs = false;
    hasCurrentCoeffs = false;
    curBatchIndex = -1;
    curBatchSize = 0;
    curBatchStartTime = 0.0;
    curBatchEndTime = 0.0;
    fileChanged.store(false);

    m_globalData.low_freq.m_startProcessing.store(false);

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
    }
    catch (const std::exception &e)
    {
        spdlog::error("加载数据文件失败: {}", e.what());
        // 处理错误状态...
    }
}

void CalculateClass::transLoop()
{
    spdlog::debug("转换线程开始运行");
    
    // 等待处理启动信号
    pthread_mutex_lock(&startMutex);
    while (!m_globalData.low_freq.m_startProcessing.load() && transThreadRunning.load())
    {
        pthread_cond_wait(&startCond, &startMutex);
    }
    pthread_mutex_unlock(&startMutex);

    // 纳秒级同步时钟
    struct timespec interval = {0, 8000000}; // 125Hz
    struct timespec next;
    clock_gettime(CLOCK_MONOTONIC, &next);

    while (transThreadRunning.load() && m_globalData.low_freq.m_startProcessing.load())
    {
        // 检查取消请求
        if (m_cancelRequested.load()) {
            spdlog::debug("转换线程收到取消请求，准备退出");
            break;
        }
        
        // 检查文件是否变更
        if (fileChanged.load())
        {
            spdlog::debug("检测到文件变更，重置计算状态");
            resetComputationState();
            fileChanged.store(false);
        }

        // 执行计算
        computeTrajectory();

        // 精确定时到下一个周期点
        next.tv_nsec += interval.tv_nsec;
        if (next.tv_nsec >= 1000000000)
        {
            next.tv_sec++;
            next.tv_nsec -= 1000000000;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        
        // 检查取消请求
        if (m_cancelRequested.load()) {
            break;
        }
    }
    spdlog::debug("转换线程已停止");
}

void CalculateClass::coeffsLoop()
{
    spdlog::debug("系数计算线程开始运行");
    
    // 等待处理启动信号
    pthread_mutex_lock(&startMutex);
    while (!m_globalData.low_freq.m_startProcessing.load() && coeffsThreadRunning.load())
    {
        pthread_cond_wait(&startCond, &startMutex);
    }
    pthread_mutex_unlock(&startMutex);

    while (coeffsThreadRunning.load() && m_globalData.low_freq.m_startProcessing.load())
    {
        // 检查取消请求
        if (m_cancelRequested.load()) {
            spdlog::debug("系数线程收到取消请求，准备退出");
            break;
        }
        
        // 检查文件是否变更
        if (fileChanged.load())
        {
            spdlog::debug("系数线程检测到文件变更，准备重置");
            // 等待转换线程处理变更
            usleep(10000); // 10ms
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
            if (m_cancelRequested.load()) {
                spdlog::info("系数线程收到取消请求，退出计算");
                break;
            }
            
            usleep(10000); // 避免过度占用CPU
        }
        catch (const std::exception &e)
        {
            spdlog::error("系数计算错误: {}", e.what());
            // 发生错误时也检查取消请求
            if (m_cancelRequested.load()) {
                break;
            }
        }
    }
    spdlog::info("系数线程已停止");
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

    // Handle spline number update
    while (t_global > trajectoryData->timeStamp[splineNum])
    {
        splineNum++;

        if (splineNum > static_cast<int>(totalNumOfSpline))
        {
            spdlog::info("------已经完成一轮循环------");
            splineNum = 1;
            t_global = 0;
            if (trajectoryData->getRingBuffer()->pop(*batchCoeffs))
            {
                updateSegmentCoefficients(*batchCoeffs);
                spdlog::debug("----超过batch的结束时间, 使用pop更新到下一个batch的参数----");
            }
            break;
        }

        if (t_global >= curBatchEndTime)
        {
            if (trajectoryData->getRingBuffer()->pop(*batchCoeffs))
            {
                updateSegmentCoefficients(*batchCoeffs);
                spdlog::debug("----超过batch的结束时间, 使用pop更新到下一个batch的参数----");
            }
        }
    }

    const double tInSpline = t_global - trajectoryData->timeStamp[splineNum - 1];

    // Logging (consider reducing frequency or level in production)
    spdlog::debug("cur_t_gloabal:{}", t_global);
    spdlog::debug("t_local In Spline={}", tInSpline);
    spdlog::debug("cur_batchIndex:{}", curBatchIndex);
    spdlog::debug("cur_batchSize:{}", curBatchSize);
    spdlog::debug("cur_batchStartTime:{}", curBatchStartTime);
    spdlog::debug("cur_batchEndTime:{}", curBatchEndTime);
    spdlog::debug("cur_splineEndTime:{}", trajectoryData->timeStamp[splineNum]);
    spdlog::debug("cur_splineNum:{}", splineNum);
    spdlog::debug("totalNumOfSpline:{}", totalNumOfSpline);

    // Use fifth-order spline if condition is met
    const bool useFifthOrder = (splineNum % pointNumOfOneCubicSplineSerie == 0) &&
                               (pointNumOfOneCubicSplineSerie > 0) &&
                               (splineNum <= pointNumOfOneCubicSplineSerie *
                                                 (static_cast<int>(trajectoryData->timeStamp.size()) / pointNumOfOneCubicSplineSerie - 1));

    if (useFifthOrder)
    {
        spdlog::debug("使用五次样条计算");
        const double t2 = tInSpline * tInSpline;
        const double t3 = t2 * tInSpline;
        const double t4 = t3 * tInSpline;
        const double t5 = t4 * tInSpline;

        const Eigen::VectorXd posVec = (Eigen::VectorXd(6) << t5, t4, t3, t2, tInSpline, 1.0).finished();
        const Eigen::VectorXd velVec = (Eigen::VectorXd(6) << 5 * t4, 4 * t3, 3 * t2, 2 * tInSpline, 1.0, 0).finished();
        const Eigen::VectorXd accVec = (Eigen::VectorXd(6) << 20 * t3, 12 * t2, 6 * tInSpline, 2.0, 0, 0).finished();

        for (int i = 0; i < JOINTS_NUM; i++)
        {
            const Eigen::VectorXd &fifthCoeffs = currentQuinticCoeffs[i];
            jointPosition[i] = posVec.dot(fifthCoeffs);
            jointVelocity[i] = velVec.dot(fifthCoeffs);
            jointAcceleration[i] = accVec.dot(fifthCoeffs);
        }
    }
    else
    {
        spdlog::debug("使用三次样条计算");

        int cubicCoeffsIndex = splineNum - (curBatchIndex * pointNumOfOneCubicSplineSerie);
        spdlog::warn("cur_cubicCoeffsIndex:{}", cubicCoeffsIndex);

        const double t2 = tInSpline * tInSpline;
        const double t3 = t2 * tInSpline;

        const Eigen::VectorXd posVec = (Eigen::VectorXd(4) << t3, t2, tInSpline, 1.0).finished();
        const Eigen::VectorXd velVec = (Eigen::VectorXd(4) << 3 * t2, 2 * tInSpline, 1.0, 0).finished();
        const Eigen::VectorXd accVec = (Eigen::VectorXd(4) << 6 * tInSpline, 2.0, 0, 0).finished();

        for (int i = 0; i < JOINTS_NUM; i++)
        {
            const Eigen::VectorXd cubicCoeffs = currentCubicCoeffs[i].segment(4 * (cubicCoeffsIndex - 1), 4);
            jointPosition[i] = posVec.dot(cubicCoeffs);
            jointVelocity[i] = velVec.dot(cubicCoeffs);
            jointAcceleration[i] = accVec.dot(cubicCoeffs);
        }
    }

    // Convert to motor positions
    convertToMotorPositions();

    // Update shared data
    m_globalData.high_freq.updateData(motorPositions, motorVelocities, motorAccelerations, t_global);
    spdlog::warn("----计算线程-发送一次运动数据----\n");
}

void *CalculateClass::transThreadFunc(void *arg)
{
    CalculateClass *self = static_cast<CalculateClass *>(arg);
    // 等待处理启动信号
    pthread_mutex_lock(&self->startMutex);
    while (!self->m_globalData.low_freq.m_startProcessing.load() && self->transThreadRunning.load())
    {
        pthread_cond_wait(&self->startCond, &self->startMutex);
    }
    pthread_mutex_unlock(&self->startMutex);

    if (self->transThreadRunning.load()) {
        spdlog::info("start transLoop");
        self->transLoop();
    }
    return nullptr;
}

void *CalculateClass::coeffsThreadFunc(void *arg)
{
    CalculateClass *self = static_cast<CalculateClass *>(arg);
    
    // 设置线程取消状态
    pthread_setcancelstate(PTHREAD_CANCEL_ENABLE, nullptr);
    pthread_setcanceltype(PTHREAD_CANCEL_DEFERRED, nullptr);
    
    // 等待处理启动信号
    pthread_mutex_lock(&self->startMutex);
    while (!self->m_globalData.low_freq.m_startProcessing.load() && self->coeffsThreadRunning.load())
    {
        pthread_cond_wait(&self->startCond, &self->startMutex);
    }
    pthread_mutex_unlock(&self->startMutex);

    if (self->coeffsThreadRunning.load()) {
        spdlog::info("start coeffsLoop");
        self->coeffsLoop();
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
    hasCurrentCoeffs = true;
    curBatchIndex = batchCoeffs.batchIndex;
    curBatchSize = batchCoeffs.batchSize;
    curBatchStartTime = batchCoeffs.startTime;
    curBatchEndTime = batchCoeffs.endTime;

    spdlog::warn("更新段系数: batchIndex={}, batchSize:{}, startTime={}, endTime={}, jointCount={}",
                 batchCoeffs.batchIndex,
                 batchCoeffs.batchSize,
                 batchCoeffs.startTime,
                 batchCoeffs.endTime,
                 batchCoeffs.jointCoeffs.size());
}
void CalculateClass::convertToMotorPositions()
{
    // spdlog::info("----关节参数转换前----");
    // for (int i = 0; i < NUM_OF_JOINTS; ++i)
    // {
    //     spdlog::info("Joint {}: Position={:.3f}, Velocity={:.3f}, Acceleration={:.3f}",
    //                  i, jointPosition[i], jointVelocity[i], jointAcceleration[i]);
    // }
    // 将关节角度转换为电机位置
    // 这里使用现有的calMotorPos等函数逻辑，需要修改可以直接编辑
    for (int i = 0; i < NUM_OF_JOINTS; ++i)
    {
        // 从共享数据区获取关节参数
        int offset = m_globalData.low_freq.getJointOffset(i);
        int ratio = m_globalData.low_freq.getJointRatio(i);
        bool round_flag = m_globalData.low_freq.getJointRoundFlag(i);

        motorPositions[i] = calMotorPos(jointPosition[i], round_flag, offset);
        motorVelocities[i] = calMotorVel(jointVelocity[i], round_flag, ratio);
        motorAccelerations[i] = calMotorAcl(jointAcceleration[i], round_flag, ratio);
    }
}

int CalculateClass::calMotorPos(const double &jointAng, bool &roundFlag, int &offset)
{
    // Calculate common term once
    double positionRatio = ((jointAng + ANGLE_OFFSET) / FULL_CIRCLE_DEG) * FULL_ROTATION_PULSES;
    int32_t motorPos;

    if (roundFlag)
    {
        motorPos = static_cast<int32_t>((offset - HALF_ROTATION_OFFSET) + positionRatio + 0.5); // +0.5 for rounding
    }
    else
    {
        motorPos = static_cast<int32_t>((offset + HALF_ROTATION_OFFSET) - positionRatio + 0.5); // +0.5 for rounding
    }

    return static_cast<int>(motorPos);
}

int CalculateClass::calMotorVel(const double &jointVel, bool &roundFlag, int &ratio)
{
    double velocityRatio = (jointVel / FULL_CIRCLE_DEG) * FULL_ROTATION_PULSES;
    int32_t motorVel;

    if (roundFlag)
    {
        motorVel = static_cast<int32_t>(velocityRatio + 0.5); // +0.5 for rounding
    }
    else
    {
        motorVel = static_cast<int32_t>(-velocityRatio + 0.5); // +0.5 for rounding
    }

    return static_cast<int>(motorVel);
}

int CalculateClass::calMotorAcl(const double &jointAcl, bool &roundFlag, int &ratio)
{
    double accelerationRatio = (jointAcl / FULL_CIRCLE_DEG) * FULL_ROTATION_PULSES;
    int32_t motorAcl;

    if (roundFlag)
    {
        motorAcl = static_cast<int32_t>(accelerationRatio + 0.5); // +0.5 for rounding
    }
    else
    {
        motorAcl = static_cast<int32_t>(-accelerationRatio + 0.5); // +0.5 for rounding
    }

    return static_cast<int>(motorAcl);
}
// 其他工具函数保持不变...
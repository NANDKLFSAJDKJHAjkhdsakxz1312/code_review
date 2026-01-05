#include "excute_motion_capture_data.h"

// 使用系统定义的关节数 (假设在 GlobalData.h 或其他地方定义了)
// 如果没有全局定义，请取消下面的注释

excute_motion_capture_data::excute_motion_capture_data(const std::string &_motion_capture_data_path)
{
  start_excute_flag = false;

  // 1. 初始化通用资源 (无论在线还是离线都需要缓冲区)
  // 强制使用系统定义的关节数量，防止文件数据列数不对导致后续越界
  jointNum   = BODY_JOINTS_NUM;
  ringBuffer = new SplineCoefficientsRingBuffer(jointNum);

  // 2. 根据路径判断模式
  if (_motion_capture_data_path.empty())
  {
    // --- 在线模式 ---
    spdlog::info("excute_motion_capture_data 初始化为 [在线模式]");
    // 初始化在线状态变量
    resetRealtimeState();

    // 在线模式下不需要预分配庞大的系数矩阵，
    // 因为它们是在 processRealtimeBatch 中动态计算并推入 RingBuffer 的
  }
  else
  {
    // --- 离线模式 ---
    spdlog::info("excute_motion_capture_data 初始化为 [离线模式], 加载文件: {}", _motion_capture_data_path);
    try
    {
      loadOfflineData(_motion_capture_data_path);
    } catch (const std::exception &e)
    {
      spdlog::error("离线数据加载失败: {}", e.what());
      // 即使加载失败，对象也已构造，析构函数会安全清理 RingBuffer
    }
  }

  // 默认创建一个直通滤波器 (或者 LowPass) 防止空指针
  FilterConfig defaultConfig;
  defaultConfig.min_cutoff = 5.0;
  m_filter                 = CreateFilter(FilterType::LowPass, defaultConfig);
}

excute_motion_capture_data::~excute_motion_capture_data()
{
  if (ringBuffer)
  {
    delete ringBuffer;
    ringBuffer = nullptr;
  }
}

void excute_motion_capture_data::loadOfflineData(const std::string &_path)
{
  // 1. 读取TXT文件
  // 注意：getJointDataFromTxt 内部会修改 this->data, this->timeStamp 等
  getJointDataFromTxt(_path);

  // [重要] 再次确认 jointNum
  // getJointDataFromTxt 会根据文件列数设置 jointNum (例如 16)
  // 但系统可能需要 17。这里我们保持 jointNum 为系统常量，但在处理数据时要注意防越界
  // (之前的 coefficentsCompute 修复版已经处理了这个问题)

  // 2. 预先对所有关节进行滤波处理
  // 注意：filter函数需要根据实际文件读取的列数(data.size 或 viaPoints.size)来循环
  // 而不是根据 MOTION_BODY_JOINTS_NUM，否则 viaPoints[i] 可能越界
  int loadedJoints = viaPoints.size();
  filteredDataForAllJoints.resize(loadedJoints);

  for (int i = 0; i < loadedJoints; i++)
  {
    filteredDataForAllJoints[i] = filter(viaPoints[i]);
  }

  // 3. 计算段数
  if (filteredDataForAllJoints.empty() || filteredDataForAllJoints[0].size() == 0)
  {
    throw std::runtime_error("Filtered data is empty");
  }

  pointNum  = filteredDataForAllJoints[0].size();
  BATCH_NUM = pointNum / BATCH_SIZE;
  spdlog::info("离线数据加载完毕: pointNum={}, BATCH_NUM={}", pointNum, BATCH_NUM);

  // 4. 预分配所有内存 (仅离线模式需要这些大矩阵)
  // 使用系统关节数分配，确保消费者读取时不越界
  int allocNum = BODY_JOINTS_NUM;

  coefficentsOfCubicSplineSeries.resize(allocNum);
  coefficentsOfFifthOrderSplineSeries.resize(allocNum);

  // 预分配中间计算所需的存储空间
  coefficientsOfCubicSplineSeriesExceptTheLastOne.resize(allocNum);
  coefficientsOfTheLastCubicSplineSerie.resize(allocNum);
  temp_coefficentsOfFifthOrderSplineSeries.resize(allocNum);

  // 初始化存储矩阵
  if (BATCH_NUM >= 2)
  {
    for (int jointIdx = 0; jointIdx < allocNum; jointIdx++)
    {
      // 只有 batchNum - 1 个中间段
      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].resize((BATCH_SIZE - 1) * 4, BATCH_NUM - 1);
      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].setZero();

      coefficientsOfTheLastCubicSplineSerie[jointIdx].resize((pointNum - 1 - BATCH_SIZE * (BATCH_NUM - 1)) * 4);
      coefficientsOfTheLastCubicSplineSerie[jointIdx].setZero();

      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].resize(6, BATCH_NUM - 1);
      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].setZero();
    }
  }
}

void excute_motion_capture_data::getJointDataFromTxt(const std::string &_motion_capture_data_path)
{
  std::string fileName = _motion_capture_data_path;
  std::ifstream file(fileName);
  if (!file.is_open())
  {
    std::cerr << "Error opening file: " << fileName << std::endl;
  }

  std::string line;
  int totalColumns = 0;
  std::vector<std::vector<double>> columnBuffers;  // 列式缓存

  while (std::getline(file, line))
  {
    if (line.empty())
      continue;

    std::istringstream iss(line);
    std::vector<double> rowBuffer;
    double value;

    // 读取整行数据
    while (iss >> value)
    {
      rowBuffer.push_back(value);
    }

    // 初始化列缓存,获取关节角数目（第一列是时间）
    if (columnBuffers.empty())
    {
      totalColumns = rowBuffer.size();
      jointNum     = totalColumns - 1;
      columnBuffers.resize(totalColumns);
    }

    // 列数校验
    if (rowBuffer.size() != totalColumns)
    {
      std::cerr << "Column count mismatch at line: " << data[0].size() + 1 << " (expected " << totalColumns << ", got "
                << rowBuffer.size() << ")" << std::endl;
      continue;
    }

    // 按列存储
    for (int col = 0; col < totalColumns; ++col)
    {
      columnBuffers[col].push_back(rowBuffer[col]);
    }
  }
  file.close();

  // 转换为Eigen格式
  data.reserve(totalColumns);
  for (auto &col : columnBuffers)
  {
    data.push_back(Eigen::Map<Eigen::VectorXd>(col.data(), col.size()));
  }

  // 前置检查（重要！防止空容器访问）
  if (data.empty())
  {
    throw std::runtime_error("Data container is empty!");
  }

  // 提取时间戳（深拷贝）
  timeStamp = data[0];

  // 提取路径点（高效构造）
  viaPoints.reserve(data.size() -
                    1);  // 因为后面用的insert，所以这里不能用resize，只能用reserve，不然会超出resize限制报错
  viaPoints.insert(viaPoints.end(), data.begin() + 1, data.end());
}

Eigen::VectorXd excute_motion_capture_data::filter(const Eigen::VectorXd &input)
{
  if (input.size() == 0)
    return input;

  // 滤波器系数
  const Eigen::VectorXd b = Eigen::Map<const Eigen::VectorXd>(
      std::vector<double>{0.004824343357716, 0.019297373430865, 0.028946060146297, 0.019297373430865, 0.004824343357716}
          .data(),
      5);
  const Eigen::VectorXd a = Eigen::Map<const Eigen::VectorXd>(
      std::vector<double>{1.0, -2.369513007182036, 2.313988414415877, -1.054665405878565, 0.187379492368184}.data(), 5);

  const int filter_order = b.size() - 1;

  // [优化] 初始化历史状态为输入的第一个值 (稳态假设)
  // 这样可以避免硬编码值带来的初始跳变
  double initial_val = input[0];

  Eigen::VectorXd x_history = Eigen::VectorXd::Constant(filter_order + 1, initial_val);
  Eigen::VectorXd y_history =
      Eigen::VectorXd::Constant(filter_order + 1, initial_val);  // 假设输入输出稳态一致(增益为1)

  Eigen::VectorXd via_points(input.size());

  // 主滤波循环
  for (int i = 0; i < input.size(); ++i)
  {
    // 移位更新历史
    x_history.tail(filter_order) = x_history.head(filter_order);
    y_history.tail(filter_order) = y_history.head(filter_order);
    x_history[0]                 = input[i];

    // 计算输出
    double y = b.dot(x_history) - a.tail(filter_order).dot(y_history.tail(filter_order));
    y /= a[0];

    // 更新输出历史
    y_history[0]  = y;
    via_points[i] = y;
  }
  return via_points;
}

void excute_motion_capture_data::coefficentsCompute(const std::atomic<bool> &isRunning)
{
  if (!isRunning.load())
  {
    spdlog::info("系数计算被取消");
    return;
  }

  // 假设系统定义的标准关节数 (例如 17)
  // 如果你有全局宏 BODY_JOINTS_NUM 最好，没有则写死或作为成员变量
  const int SYSTEM_JOINT_NUM = BODY_JOINTS_NUM;

  if (BATCH_NUM >= 2)
  {
    // ----------------------------------------------------------------
    // 1. 预分配内存 (保持原有逻辑，用于跨 Batch 存储历史系数)
    // ----------------------------------------------------------------
    for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
    {
      if (!isRunning.load())
        return;

      // 重置存储矩阵
      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].resize((BATCH_SIZE - 1) * 4, BATCH_NUM - 1);
      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].setZero();

      coefficientsOfTheLastCubicSplineSerie[jointIdx].resize((pointNum - 1 - BATCH_SIZE * (BATCH_NUM - 1)) * 4);
      coefficientsOfTheLastCubicSplineSerie[jointIdx].setZero();

      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].resize(6, BATCH_NUM - 1);
      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].setZero();
    }

    // ----------------------------------------------------------------
    // 2. 循环处理每一个 Batch
    // ----------------------------------------------------------------
    for (int batchIdx = 0; batchIdx < BATCH_NUM; batchIdx++)
    {
      if (!isRunning.load())
        return;

      spdlog::info("computing_cur_batchIdx: {}", batchIdx);

      // [关键修改] 使用系统关节数初始化，防止越界
      BatchSplineCoefficients batchCoeffs(SYSTEM_JOINT_NUM);
      batchCoeffs.batchIndex = batchIdx;

      // 计算当前 Batch 的起止索引
      int startIdx = BATCH_SIZE * batchIdx;
      int currentBatchSize;  // 当前 Batch 的点数

      if (batchIdx == (BATCH_NUM - 1))
      {
        currentBatchSize = pointNum - startIdx;
      }
      else
      {
        currentBatchSize = BATCH_SIZE;
      }

      batchCoeffs.batchSize = currentBatchSize;
      batchCoeffs.startTime = timeStamp(startIdx);
      batchCoeffs.endTime   = timeStamp(startIdx + currentBatchSize - 1);

      // [新增] 填充五次样条桥接时长 (Quintic Duration)
      // 如果不是第一段，五次样条时长 = 当前段起点时间 - 上一段终点时间
      if (batchIdx > 0)
      {
        batchCoeffs.quinticDuration = timeStamp(startIdx) - timeStamp(startIdx - 1);
      }
      else
      {
        batchCoeffs.quinticDuration = 0.0;
      }

      // [新增] 填充三次样条分段时长 (Segment Durations)
      // 这里的逻辑与 pathSegmentInterpolation_cubicSplines 中的 deltaT 对应
      batchCoeffs.segmentDurations.reserve(currentBatchSize - 1);
      for (int k = 0; k < currentBatchSize - 1; ++k)
      {
        double dt = timeStamp(startIdx + k + 1) - timeStamp(startIdx + k);
        batchCoeffs.segmentDurations.push_back(dt);
      }

      // --------------------------------------------------------------
      // 3. 处理每个关节的数据
      // --------------------------------------------------------------
      for (int jointIdx = 0; jointIdx < SYSTEM_JOINT_NUM; jointIdx++)
      {
        // 1. 循环开始前检查取消
        if (!isRunning.load())
        {
          spdlog::info("计算被取消，退出循环 (Batch {})", batchIdx);
          return;
        }
        // A. 如果是缺失的关节数据 (比如文件只有16列，但系统要17列)
        // 填充 0 并跳过计算
        if (jointIdx >= jointNum)
        {
          batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs   = Eigen::VectorXd::Zero((currentBatchSize - 1) * 4);
          batchCoeffs.jointCoeffs[jointIdx].quinticCoeffs = Eigen::VectorXd::Zero(6);
          batchCoeffs.jointCoeffs[jointIdx].jointIndex    = jointIdx;
          continue;
        }

        // B. 正常关节计算

        // --- 3.1 计算三次样条系数 ---
        double velocityOfLeftStart, velocityOfRightEnd;

        if (batchIdx == (BATCH_NUM - 1))  // 最后一段
        {
          velocityOfLeftStart =
              (filteredDataForAllJoints[jointIdx](startIdx + 1) - filteredDataForAllJoints[jointIdx](startIdx - 1)) /
              (timeStamp(startIdx + 1) - timeStamp(startIdx - 1));
          velocityOfRightEnd = 0;

          // 计算
          coefficientsOfTheLastCubicSplineSerie[jointIdx] = pathSegmentInterpolation_cubicSplines(
              filteredDataForAllJoints[jointIdx].tail(currentBatchSize), timeStamp.tail(currentBatchSize),
              velocityOfLeftStart, velocityOfRightEnd);

          // 保存
          batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs = coefficientsOfTheLastCubicSplineSerie[jointIdx];
        }
        else  // 中间段或第一段
        {
          if (batchIdx == 0)
            velocityOfLeftStart = 0;
          else
            velocityOfLeftStart =
                (filteredDataForAllJoints[jointIdx](startIdx + 1) - filteredDataForAllJoints[jointIdx](startIdx - 1)) /
                (timeStamp(startIdx + 1) - timeStamp(startIdx - 1));

          // 注意：这里取 startIdx + BATCH_SIZE 是为了利用下一段的开头来计算边界速度
          velocityOfRightEnd = (filteredDataForAllJoints[jointIdx](startIdx + BATCH_SIZE) -
                                filteredDataForAllJoints[jointIdx](startIdx + BATCH_SIZE - 2)) /
                               (timeStamp(startIdx + BATCH_SIZE) - timeStamp(startIdx + BATCH_SIZE - 2));

          // 计算
          coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(batchIdx) =
              pathSegmentInterpolation_cubicSplines(filteredDataForAllJoints[jointIdx].segment(startIdx, BATCH_SIZE),
                                                    timeStamp.segment(startIdx, BATCH_SIZE), velocityOfLeftStart,
                                                    velocityOfRightEnd);

          // 保存
          batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs =
              coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(batchIdx);
        }

        batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;

        // --- 3.2 计算五次样条系数 (仅当不是第一段时) ---
        if (batchIdx > 0)
        {
          // 准备 calculateQuinticSplineCoefficients 所需参数

          // 位置
          double pos_start = filteredDataForAllJoints[jointIdx](startIdx - 1);
          double pos_end   = filteredDataForAllJoints[jointIdx](startIdx);
          double gap_dur   = batchCoeffs.quinticDuration;

          // 获取上一段三次样条的最后一段系数
          // 它的时长是 timeStamp(startIdx-1) - timeStamp(startIdx-2)
          double prev_last_seg_duration = timeStamp(startIdx - 1) - timeStamp(startIdx - 2);

          Eigen::Vector4d prevCubicCoeffs = coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].block<4, 1>(
              coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].rows() - 4, batchIdx - 1);

          // 获取当前三次样条的第一段系数
          Eigen::Vector4d nextCubicCoeffs = batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs.head(4);

          // 调用 Helper 函数
          Eigen::VectorXd quintic = calculateQuinticSplineCoefficients(pos_start, pos_end, gap_dur, prevCubicCoeffs,
                                                                       prev_last_seg_duration, nextCubicCoeffs);

          // 保存到临时存储和 Batch
          temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1) = quintic;
          batchCoeffs.jointCoeffs[jointIdx].quinticCoeffs                      = quintic;

          // 调试日志 (仅针对最后一段)
          if (batchIdx == (BATCH_NUM - 1) && jointIdx == 0)  // 减少日志量，只打第0个关节
          {
            spdlog::info("Last Batch Quintic Joint 0: {},{},{},{},{},{}", quintic(0), quintic(1), quintic(2),
                         quintic(3), quintic(4), quintic(5));
          }
        }
      }  // end joint loop

      // 4. 推送到缓冲区
      ringBuffer->push(batchCoeffs);

      if (!isRunning.load())
      {
        spdlog::info("检测到取消信号，在 Push 后立即退出 (Batch {})", batchIdx);
        return;
      }
    }  // end batch loop
  }
  else
  {
    // ----------------------------------------------------------------
    // 情况：数据点过少，只有一段 (BatchNum < 2)
    // ----------------------------------------------------------------
    spdlog::warn("Data points too few for batch processing. Treating as single cubic spline.");

    BatchSplineCoefficients batchCoeffs(SYSTEM_JOINT_NUM);
    batchCoeffs.batchIndex      = 0;
    batchCoeffs.startTime       = timeStamp(0);
    batchCoeffs.endTime         = timeStamp(timeStamp.size() - 1);
    batchCoeffs.quinticDuration = 0.0;

    // 填充段时长
    batchCoeffs.segmentDurations.reserve(timeStamp.size() - 1);
    for (int k = 0; k < timeStamp.size() - 1; ++k)
    {
      batchCoeffs.segmentDurations.push_back(timeStamp(k + 1) - timeStamp(k));
    }

    for (int jointIdx = 0; jointIdx < SYSTEM_JOINT_NUM; jointIdx++)
    {
      if (!isRunning.load())
        return;

      if (jointIdx >= jointNum)
      {
        // 填充空数据
        batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs = Eigen::VectorXd::Zero((timeStamp.size() - 1) * 4);
        continue;
      }

      coefficentsOfCubicSplineSeries[jointIdx] =
          pathSegmentInterpolation_cubicSplines(filteredDataForAllJoints[jointIdx], timeStamp, 0.0, 0.0);

      batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs = coefficentsOfCubicSplineSeries[jointIdx];
      batchCoeffs.jointCoeffs[jointIdx].jointIndex  = jointIdx;
    }
    ringBuffer->push(batchCoeffs);
  }
}

Eigen::VectorXd excute_motion_capture_data::pathSegmentInterpolation_cubicSplines(
    const Eigen::VectorXd &viaPointSeries_position, const Eigen::VectorXd &timeStampSeries, double startPoint_velocity,
    double endPoint_velocity)
{
  const int pointNum              = viaPointSeries_position.size();
  const int cubicSplineFittingNum = pointNum - 1;
  const int systemSize            = 4 * cubicSplineFittingNum;

  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(systemSize, systemSize);
  Eigen::VectorXd b = Eigen::VectorXd::Zero(systemSize);

  // 处理第一个点约束
  // 位置约束: a1*0^3 + b1*0^2 + c1*0 + d1 = p1
  A(0, 3) = 1.0;  // t0=0
  b(0)    = viaPointSeries_position[0];

  // 速度约束: 3a1*0^2 + 2b1*0 + c1 = v_start
  A(1, 2) = 1.0;  // v0=0
  b(1)    = startPoint_velocity;

  // 中间点约束
  for (int i = 1; i < cubicSplineFittingNum; ++i)
  {                               // 原MATLAB i=2:(pointNum-1)
    const int splineIdx = i - 1;  // 当前处理第i段样条
    const double deltaT = timeStampSeries[i] - timeStampSeries[i - 1];

    // 当前位置约束 (左侧样条终点)
    const int rowPos = 2 + 4 * (i - 1);
    A.block(rowPos, 4 * splineIdx, 1, 4) << pow(deltaT, 3), pow(deltaT, 2), deltaT, 1.0;
    b[rowPos] = viaPointSeries_position[i];

    // 下一位置约束 (右侧样条起点)
    A.block(rowPos + 1, 4 * (splineIdx + 1), 1, 4) << 0.0, 0.0, 0.0, 1.0;
    b[rowPos + 1] = viaPointSeries_position[i];

    // 速度连续约束
    const int rowVel = rowPos + 2;
    A.block(rowVel, 4 * splineIdx, 1, 3) << 3 * pow(deltaT, 2), 2 * deltaT, 1.0;
    A.block(rowVel, 4 * (splineIdx + 1), 1, 3) << -0.0, -0.0, -1.0;

    // 加速度连续约束
    const int rowAcc = rowPos + 3;
    A.block(rowAcc, 4 * splineIdx, 1, 2) << 6 * deltaT, 2.0;
    A.block(rowAcc, 4 * (splineIdx + 1), 1, 2) << -0.0, -2.0;
  }

  // 处理最后一个点约束
  const int lastSplineIdx  = cubicSplineFittingNum - 1;
  const double finalDeltaT = timeStampSeries[pointNum - 1] - timeStampSeries[pointNum - 2];

  // 位置约束
  const int lastPosRow = systemSize - 2;
  A.block(lastPosRow, 4 * lastSplineIdx, 1, 4) << pow(finalDeltaT, 3), pow(finalDeltaT, 2), finalDeltaT, 1.0;
  b[lastPosRow] = viaPointSeries_position[pointNum - 1];

  // 速度约束
  A.block(lastPosRow + 1, 4 * lastSplineIdx, 1, 3) << 3 * pow(finalDeltaT, 2), 2 * finalDeltaT, 1.0;
  b[lastPosRow + 1] = endPoint_velocity;

  // 求解线性方程组
  Eigen::VectorXd coefficients = A.inverse() * b;

  // 验证求解结果
  if ((A * coefficients - b).norm() > 1e-6)
  {
    throw std::runtime_error("Cubic spline solution accuracy not acceptable");
  }
  return coefficients;
}

/**
 * @brief 计算连接两点的五次样条曲线系数 (Ax=b 求解)
 *
 * 数学模型: q(t) = a*t^5 + b*t^4 + c*t^3 + d*t^2 + e*t + f
 * 返回系数向量: [a, b, c, d, e, f]
 *
 * @param startPos          当前段起点位置 (上一段的终点位置)
 * @param endPos            当前段终点位置 (下一段的起点位置)
 * @param duration          当前五次样条段的时间长度 (Delta T)
 * @param prevCubicCoeffs   前一段三次样条的系数 [a, b, c, d] (对应 a*t^3 + ...)
 * @param prevDuration      前一段三次样条的时间长度 (用于计算上一段末尾的速度和加速度)
 * @param nextCubicCoeffs   后一段三次样条的系数 [a, b, c, d] (用于计算下一段开头的速度和加速度)
 * @return Eigen::VectorXd  大小为6的向量，包含五次样条系数
 */
Eigen::VectorXd excute_motion_capture_data::calculateQuinticSplineCoefficients(double startPos, double endPos,
                                                                               double duration,
                                                                               const Eigen::Vector4d &prevCubicCoeffs,
                                                                               double prevDuration,
                                                                               const Eigen::Vector4d &nextCubicCoeffs)
{
  // 初始化 Ax = b
  // 五次样条有6个系数，所以矩阵大小为 6x6
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(6, 6);
  Eigen::VectorXd b = Eigen::VectorXd::Zero(6);

  // ---------------------------------------------------------
  // 1. 计算边界条件 (Boundary Conditions)
  // ---------------------------------------------------------

  // 上一段(Previous Cubic)在 t = prevDuration 时的速度和加速度
  // Cubic V(t) = 3at^2 + 2bt + c
  // Cubic Acc(t) = 6at + 2b
  // prevCubicCoeffs 顺序为 [a, b, c, d]
  double v_start =
      3 * prevCubicCoeffs(0) * pow(prevDuration, 2) + 2 * prevCubicCoeffs(1) * prevDuration + prevCubicCoeffs(2);

  double a_start = 6 * prevCubicCoeffs(0) * prevDuration + 2 * prevCubicCoeffs(1);

  // 下一段(Next Cubic)在 t = 0 时的速度和加速度
  // 因为是局部时间 t=0，计算简化
  // V(0) = c
  // Acc(0) = 2b
  double v_end = nextCubicCoeffs(2);
  double a_end = 2 * nextCubicCoeffs(1);

  // ---------------------------------------------------------
  // 2. 构建矩阵 A 和 向量 b
  // ---------------------------------------------------------
  // 五次多项式: P(t) = at^5 + bt^4 + ct^3 + dt^2 + et + f
  // 速度:      V(t) = 5at^4 + 4bt^3 + 3ct^2 + 2dt + e
  // 加速度:    A(t) = 20at^3 + 12bt^2 + 6ct + 2d

  // --- 位置约束 ---

  // Row 0: 起点位置 (t=0) => f = startPos
  A(0, 5) = 1.0;
  b(0)    = startPos;

  // Row 1: 终点位置 (t=duration)
  A.row(1) << pow(duration, 5), pow(duration, 4), pow(duration, 3), pow(duration, 2), duration, 1.0;
  b(1) = endPos;

  // --- 速度约束 ---

  // Row 2: 起点速度 (t=0) => e = v_start
  A(2, 4) = 1.0;
  b(2)    = v_start;

  // Row 3: 终点速度 (t=duration)
  A.row(3) << 5 * pow(duration, 4), 4 * pow(duration, 3), 3 * pow(duration, 2), 2 * duration, 1.0, 0.0;
  b(3) = v_end;

  // --- 加速度约束 ---

  // Row 4: 起点加速度 (t=0) => 2d = a_start
  A(4, 3) = 2.0;
  b(4)    = a_start;

  // Row 5: 终点加速度 (t=duration)
  A.row(5) << 20 * pow(duration, 3), 12 * pow(duration, 2), 6 * duration, 2.0, 0.0, 0.0;
  b(5) = a_end;

  // ---------------------------------------------------------
  // 3. 求解
  // ---------------------------------------------------------
  // 使用 ColPivHouseholderQR 求解比 inverse() 更快且数值更稳定
  Eigen::VectorXd coefficients = A.colPivHouseholderQr().solve(b);

  return coefficients;
}

void excute_motion_capture_data::upSamplingToGetPVAwithK(Eigen::VectorXd timeStamp, double k, int jointId,
                                                         std::vector<Eigen::VectorXd> &position,
                                                         std::vector<Eigen::VectorXd> &velocity,
                                                         std::vector<Eigen::VectorXd> &acceleration)
{
  const int BATCH_NUM  = timeStamp.size() / BATCH_SIZE;
  const double endTime = timeStamp[timeStamp.size() - 1] / k;

  // 生成升采样时间序列 (0.001秒间隔)
  // const double step = 0.001;
  const double step   = 0.01;
  const int numPoints = static_cast<int>((endTime - 0.0) / step) + 1;
  Eigen::VectorXd t   = Eigen::VectorXd::LinSpaced(numPoints, 0.0, endTime);

  // 初始化输出容器
  Eigen::VectorXd p_upsampling = Eigen::VectorXd::Zero(numPoints);
  Eigen::VectorXd v_upsampling = Eigen::VectorXd::Zero(numPoints);
  Eigen::VectorXd a_upsampling = Eigen::VectorXd::Zero(numPoints);

  int currentSplineIndex = 0;
  const int totalSplines = timeStamp.size() - 1;

  for (int i = 0; i < numPoints; ++i)
  {
    // 更新当前样条段索引
    while (currentSplineIndex < totalSplines && t[i] > timeStamp[currentSplineIndex + 1] / k)
    {
      ++currentSplineIndex;
    }

    const double currentT = t[i] - timeStamp[currentSplineIndex] / k;

    // 判断样条类型
    if (BATCH_NUM >= 2)
    {
      const int cubicSeriesThreshold = (BATCH_NUM - 1) * BATCH_SIZE - 1;

      // 五次样条段判断
      if ((currentSplineIndex % BATCH_SIZE) == 34 && currentSplineIndex <= cubicSeriesThreshold)
      {
        const int fifthSplineIdx = currentSplineIndex / BATCH_SIZE;
        const int coeffStart     = fifthSplineIdx * 6;

        if (coeffStart + 6 > coefficentsOfFifthOrderSplineSeries[jointId].size())
        {
          throw std::runtime_error("Fifth order coefficients index out of range");
        }

        Eigen::VectorXd fifthCoeffs = coefficentsOfFifthOrderSplineSeries[jointId].segment(coeffStart, 6);

        // 计算五次多项式
        const double t5 = pow(k, 5) * pow(currentT, 5);
        const double t4 = pow(k, 4) * pow(currentT, 4);
        const double t3 = pow(k, 3) * pow(currentT, 3);
        const double t2 = pow(k, 2) * pow(currentT, 2);

        p_upsampling[i] = (Eigen::VectorXd(6) << t5, t4, t3, t2, k * currentT, 1.0).finished().dot(fifthCoeffs);
        v_upsampling[i] =
            (Eigen::VectorXd(6) << 5 * t4, 4 * t3, 3 * t2, 2 * k * currentT, 1.0, 0.0).finished().dot(fifthCoeffs);
        a_upsampling[i] =
            (Eigen::VectorXd(6) << 20 * t3, 12 * t2, 6 * k * currentT, 2.0, 0.0, 0.0).finished().dot(fifthCoeffs);
      }
      // 最后的三次样条段
      else if (currentSplineIndex > cubicSeriesThreshold)
      {
        const int lastSplineStartIdx = (BATCH_NUM - 1) * (BATCH_SIZE - 1) * 4 - 1;
        const int batchIdx           = currentSplineIndex - cubicSeriesThreshold - 1;
        const int coeffStart         = lastSplineStartIdx + batchIdx * 4;

        if (coeffStart + 4 > coefficentsOfCubicSplineSeries[jointId].size())
        {
          throw std::runtime_error("Last cubic coefficients index out of range");
        }

        Eigen::Vector4d cubicCoeffs = coefficentsOfCubicSplineSeries[jointId].segment(coeffStart, 4);
        const double kt             = k * currentT;

        p_upsampling[i] =
            cubicCoeffs[0] * pow(kt, 3) + cubicCoeffs[1] * pow(kt, 2) + cubicCoeffs[2] * kt + cubicCoeffs[3];
        v_upsampling[i] = (3 * cubicCoeffs[0] * pow(kt, 2) + 2 * cubicCoeffs[1] * kt + cubicCoeffs[2]) * k;
        a_upsampling[i] = (6 * cubicCoeffs[0] * kt + 2 * cubicCoeffs[1]) * pow(k, 2);
      }
      // 中间三次样条段
      else
      {
        const int splineSeriesIdx = currentSplineIndex / BATCH_SIZE;
        const int segmentInSeries = currentSplineIndex % BATCH_SIZE;
        const int coeffStart      = (splineSeriesIdx * (BATCH_SIZE - 1) + segmentInSeries) * 4;

        if (coeffStart + 4 > coefficentsOfCubicSplineSeries[jointId].size())
        {
          throw std::runtime_error("Cubic coefficients index out of range");
        }

        Eigen::Vector4d cubicCoeffs = coefficentsOfCubicSplineSeries[jointId].segment(coeffStart, 4);
        const double kt             = k * currentT;

        p_upsampling[i] =
            cubicCoeffs[0] * pow(kt, 3) + cubicCoeffs[1] * pow(kt, 2) + cubicCoeffs[2] * kt + cubicCoeffs[3];
        v_upsampling[i] = (3 * cubicCoeffs[0] * pow(kt, 2) + 2 * cubicCoeffs[1] * kt + cubicCoeffs[2]) * k;
        a_upsampling[i] = (6 * cubicCoeffs[0] * kt + 2 * cubicCoeffs[1]) * pow(k, 2);
      }
    }
    // 单个三次样条序列情况
    else
    {
      const int coeffStart = currentSplineIndex * 4;

      if (coeffStart + 4 > coefficentsOfCubicSplineSeries[jointId].size())
      {
        throw std::runtime_error("Single cubic coefficients index out of range");
      }

      Eigen::Vector4d cubicCoeffs = coefficentsOfCubicSplineSeries[jointId].segment(coeffStart, 4);
      const double kt             = k * currentT;

      p_upsampling[i] =
          cubicCoeffs[0] * pow(kt, 3) + cubicCoeffs[1] * pow(kt, 2) + cubicCoeffs[2] * kt + cubicCoeffs[3];
      v_upsampling[i] = (3 * cubicCoeffs[0] * pow(kt, 2) + 2 * cubicCoeffs[1] * kt + cubicCoeffs[2]) * k;
      a_upsampling[i] = (6 * cubicCoeffs[0] * kt + 2 * cubicCoeffs[1]) * pow(k, 2);
    }
  }

  // 存储结果
  position.push_back(p_upsampling);
  velocity.push_back(v_upsampling);
  acceleration.push_back(a_upsampling);
}

void excute_motion_capture_data::resetRealtimeState()
{
  hasProcessedFirstBatch = false;
  pendingBatches.clear();

  // 1. 重置 Batch 计数器
  m_realtimeBatchIndex = 0;

  // 2. [关键修复] 清空环形缓冲区中的旧数据
  if (ringBuffer)
  {
    ringBuffer->clear();
  }

  // 3. 重置相关记录变量
  prevBatchCubicCoeffs.assign(BODY_JOINTS_NUM, Eigen::VectorXd());
  prevBatchEndPos = Eigen::VectorXd::Zero(BODY_JOINTS_NUM);

  spdlog::info("实时计算状态已重置 (Buffer已清空)");
}

bool excute_motion_capture_data::processRealtimeBatch(GlobalData &globalData)
{
  // ---------------------------------------------------------
  // 1. 数据获取阶段：将新数据读入缓存队列
  // ---------------------------------------------------------
  while (globalData.getBodyBufferSize() >= BATCH_SIZE)
  {
    RawBatchData newBatch;
    // 假设从 globalData 取出数据的方法
    globalData.popBodyBatchData(BATCH_SIZE, newBatch.timeStamps, newBatch.jointPositions);

    if (!newBatch.timeStamps.empty())
    {
      pendingBatches.push_back(newBatch);
    }
  }

  // ---------------------------------------------------------
  // 2. 数据处理阶段
  // ---------------------------------------------------------

  // 定义启动所需的最小缓冲数量 (安全气囊)
  // 3 表示：正在处理第1个，依赖第2个计算导数，同时手里还攥着第3个防抖
  const int STARTUP_BUFFER_THRESHOLD = 3;

  while (pendingBatches.size() >= 2)
  {
    // ============================================================
    // 【关键修改】启动缓冲逻辑 (Jitter Buffer)
    // ============================================================
    if (!hasProcessedFirstBatch)
    {
      if (pendingBatches.size() < STARTUP_BUFFER_THRESHOLD)
      {
        return true;  // 退出函数，等待更多数据
      }
      else
      {
        spdlog::info("缓冲完成 (Size={})，开始平滑处理流", pendingBatches.size());
      }
    }

    RawBatchData &currentBatch = pendingBatches[0];
    RawBatchData &nextBatch    = pendingBatches[1];

    int pointsInCurrent = currentBatch.timeStamps.size();

    // 准备输出结果
    BatchSplineCoefficients batchCoeffs(BODY_JOINTS_NUM);

    // [修改] 使用成员变量，不再使用 static 局部变量
    // 如果是首个Batch，ensure index is 0 (虽然 reset 已经做了，双重保险)
    if (!hasProcessedFirstBatch)
    {
      m_realtimeBatchIndex = 0;
    }
    batchCoeffs.batchIndex = m_realtimeBatchIndex++;

    // --- [新增] Step A0: 填充段内三次样条时长 ---
    batchCoeffs.segmentDurations.reserve(pointsInCurrent - 1);
    for (int i = 0; i < pointsInCurrent - 1; ++i)
    {
      double dt = currentBatch.timeStamps[i + 1] - currentBatch.timeStamps[i];
      if (dt < 1e-6)
        dt = 0.01;  // 保护
      batchCoeffs.segmentDurations.push_back(dt);
    }

    std::vector<Eigen::VectorXd> currentCubicCoeffs(BODY_JOINTS_NUM);

    // --- Step A: 计算当前段的三次样条 ---
    for (int jointIdx = 0; jointIdx < BODY_JOINTS_NUM; jointIdx++)
    {
      Eigen::VectorXd timeVec = Eigen::Map<Eigen::VectorXd>(currentBatch.timeStamps.data(), pointsInCurrent);
      Eigen::VectorXd posVec(pointsInCurrent);
      for (int i = 0; i < pointsInCurrent; i++)
      {
        posVec(i) = currentBatch.jointPositions[i](jointIdx);
      }

      double vStart = 0.0;
      double vEnd   = 0.0;

      // 1. 计算起始速度 vStart
      if (!hasProcessedFirstBatch)
      {
        vStart = 0.0;  // 第一段起始速度为0
      }
      else
      {
        // 规则：本段第二个点 与 上一段最后一个点 的平均速度
        // V_start = (Pos_curr[1] - Pos_prev[End]) / (Time_curr[1] - Time_prev[End])

        double pos_curr_second = currentBatch.jointPositions[1](jointIdx);
        double t_curr_second   = currentBatch.timeStamps[1];

        double pos_prev_end = prevBatchEndPos(jointIdx);
        double t_prev_end   = prevBatchEndTime;

        vStart = (pos_curr_second - pos_prev_end) / (t_curr_second - t_prev_end);
      }

      // 2. 计算末端速度 vEnd
      // 规则：本段倒数第二个点 与 下一段第一个点 的平均速度
      // V_end = (Pos_next[0] - Pos_curr[End-2]) / (Time_next[0] - Time_curr[End-2])

      double pos_next_first = nextBatch.jointPositions[0](jointIdx);
      double t_next_first   = nextBatch.timeStamps[0];

      double pos_curr_second_last = currentBatch.jointPositions[pointsInCurrent - 2](jointIdx);
      double t_curr_second_last   = currentBatch.timeStamps[pointsInCurrent - 2];

      vEnd = (pos_next_first - pos_curr_second_last) / (t_next_first - t_curr_second_last);

      // 3. 执行三次样条插值
      currentCubicCoeffs[jointIdx] = pathSegmentInterpolation_cubicSplines(posVec, timeVec, vStart, vEnd);

      // 存入结果
      batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs = currentCubicCoeffs[jointIdx];
      batchCoeffs.jointCoeffs[jointIdx].jointIndex  = jointIdx;
    }

    batchCoeffs.startTime = currentBatch.timeStamps.front();
    batchCoeffs.endTime   = currentBatch.timeStamps.back();
    batchCoeffs.batchSize = pointsInCurrent;

    // --- Step B: 计算连接五次样条 (Gap Quintic) ---
    if (hasProcessedFirstBatch)
    {
      // 五次样条时长 = 当前段起点时间 - 上一段终点时间
      double gapDuration = currentBatch.timeStamps[0] - prevBatchEndTime;
      if (gapDuration < 1e-5)
        gapDuration = 0.001;  // 防止除零
                              // --- [新增] 记录五次样条时长 ---
      batchCoeffs.quinticDuration = gapDuration;

      for (int jointIdx = 0; jointIdx < BODY_JOINTS_NUM; jointIdx++)
      {
        // 获取系数
        // 1. 上一段三次样条序列中，最后一段多项式的系数 (尾部4个)
        Eigen::Vector4d prevLastSegCoeffs = prevBatchCubicCoeffs[jointIdx].tail(4);

        // 2. 当前段三次样条序列中，第一段多项式的系数 (头部4个)
        Eigen::Vector4d currFirstSegCoeffs = currentCubicCoeffs[jointIdx].head(4);

        // 3. 上一段最后一段的局部时长 (用于计算末端状态)
        double prevLastSegDuration = prevBatchLastSegmentDuration;

        // 4. 位置边界
        double pos_start = prevBatchEndPos(jointIdx);
        double pos_end   = currentBatch.jointPositions[0](jointIdx);

        // 计算五次系数 (利用前后导数)
        batchCoeffs.jointCoeffs[jointIdx].quinticCoeffs = calculateQuinticSplineCoefficients(
            pos_start, pos_end, gapDuration, prevLastSegCoeffs, prevLastSegDuration, currFirstSegCoeffs);
      }
    }

    // --- Step C: 推送结果 ---
    this->ringBuffer->push(batchCoeffs);

    // --- Step D: 更新状态 ---
    prevBatchEndTime = currentBatch.timeStamps.back();
    // 计算当前段最后一段多项式的时长 (用于下一轮的五次样条计算)
    prevBatchLastSegmentDuration =
        currentBatch.timeStamps[pointsInCurrent - 1] - currentBatch.timeStamps[pointsInCurrent - 2];

    for (int i = 0; i < BODY_JOINTS_NUM; ++i)
    {
      prevBatchCubicCoeffs[i] = currentCubicCoeffs[i];
      prevBatchEndPos(i)      = currentBatch.jointPositions.back()(i);
    }

    hasProcessedFirstBatch = true;
    pendingBatches.pop_front();  // 移除当前处理完的batch
  }

  return true;
}

void excute_motion_capture_data::sw_resetRealtimeState()
{
  sw_pointBuffer.clear();
  sw_lastExitVelocities.assign(BODY_JOINTS_NUM, 0.0);
  sw_isInitialized     = false;
  sw_batchIndexCounter = 0;

  // --- [关键] 重置滤波器状态 ---
  if (m_filter)
  {
    m_filter->reset();
  }
  // --------------------------

  if (ringBuffer)
    ringBuffer->clear();
  spdlog::info("[SlidingWindow] State & Filter Reset.");
}

bool excute_motion_capture_data::sw_processRealtimeMotion(GlobalData &globalData)
{
  bool didWork = false;

  // ==============================================================================
  // 阶段 1: 数据摄入 (Ingest) - 尽可能快地把数据拿进来
  // ==============================================================================
  while (globalData.getBodyBufferSize() > 0)
  {
    RawBatchData newPoint;
    // 这里的 1 代表 pop 1 个 batch
    globalData.popBodyBatchData(1, newPoint.timeStamps, newPoint.jointPositions);

    if (!newPoint.timeStamps.empty())
    {
      if (m_filter)
      {
        // 30Hz 数据噪声对速度计算影响很大，必须滤波
        newPoint.jointPositions[0] = m_filter->update(newPoint.jointPositions[0], newPoint.timeStamps[0]);
      }
      sw_pointBuffer.push_back(newPoint);
      // 注意：这里不要置 didWork = true，因为我们还没生成 spline
    }
  }

  // ==============================================================================
  // 阶段 2: 缓冲状态机管理 (Buffering Logic)
  // ==============================================================================

  // 如果还没初始化，或者之前发生过断流导致 buffer 空了，重新进入缓冲状态
  if (!sw_isInitialized || (sw_pointBuffer.empty() && ringBuffer->isEmpty()))
  {
    sw_isBuffering = true;

    // 初始化逻辑：取第一个点作为起点
    if (!sw_isInitialized && !sw_pointBuffer.empty())
    {
      sw_lastProcessedPoint = sw_pointBuffer.front();
      sw_pointBuffer.pop_front();
      std::fill(sw_lastExitVelocities.begin(), sw_lastExitVelocities.end(), 0.0);
      sw_isInitialized     = true;
      sw_batchIndexCounter = 0;
      spdlog::info("[SlidingWindow] Initialized. Waiting for buffer to fill...");
    }
  }

  // 如果处于缓冲状态，检查水位是否达标
  if (sw_isBuffering)
  {
    // 30Hz下，3帧 = 100ms 延迟。
    // 如果你觉得延迟太高，可以改为 2，但绝不能是 0 或 1。
    if (sw_pointBuffer.size() < m_minBufferStartLevel)
    {
      // 水位不够，继续蓄水，不输出任何 spline
      return false;
    }
    else
    {
      sw_isBuffering = false;  // 水位已满，开始泄洪
      spdlog::info("[SlidingWindow] Buffering complete. Resuming stream.");
    }
  }

  // ==============================================================================
  // 阶段 3: 严格的双点插值计算 (Strict Interpolation)
  // 核心原则：只有 Buffer 里至少有 1 个目标点 和 1 个未来参考点 (共>=2个点) 时才计算
  // 这样能保证 Target 点处的切线速度是完全准确的，不是猜的。
  // ==============================================================================

  while (sw_pointBuffer.size() >= 2)
  {
    RawBatchData &targetPoint = sw_pointBuffer[0];  // 当前段的终点
    RawBatchData &nextPoint   = sw_pointBuffer[1];  // 下一段的终点（用于计算切线）
    RawBatchData &startPoint  = sw_lastProcessedPoint;

    BatchSplineCoefficients batchCoeffs(BODY_JOINTS_NUM);
    batchCoeffs.batchIndex = sw_batchIndexCounter++;

    double t_start  = startPoint.timeStamps[0];
    double t_target = targetPoint.timeStamps[0];
    double t_next   = nextPoint.timeStamps[0];

    double dt = t_target - t_start;

    // 异常时间戳保护
    if (dt <= 1e-4)
    {
      // 时间戳重复或回退，丢弃该点，保持起点不变
      spdlog::warn("Duplicate/Invalid timestamp detected. Dropping frame.");
      sw_pointBuffer.pop_front();
      continue;
    }

    batchCoeffs.startTime = t_start;
    batchCoeffs.endTime   = t_target;
    batchCoeffs.batchSize = 2;  // 这里的 size 取决于你的消费者逻辑，通常是2点一线
    batchCoeffs.segmentDurations.push_back(dt);

    for (int jointIdx = 0; jointIdx < BODY_JOINTS_NUM; jointIdx++)
    {
      double p_start  = startPoint.jointPositions[0](jointIdx);
      double p_target = targetPoint.jointPositions[0](jointIdx);
      double p_next   = nextPoint.jointPositions[0](jointIdx);

      // 1. 起始速度：必须继承上一段的结束速度，保证 C1 连续 (无折角)
      double vStart = sw_lastExitVelocities[jointIdx];

      // 2. 结束速度：使用 Target 和 Next 计算 Catmull-Rom 类型的切线
      // 这种算法能保证经过 Target 点时，速度方向是指向 Next 的
      double vEnd     = 0.0;
      double dt_total = t_next - t_start;  // 跨越两段的总时间

      // 在计算 dt 的地方
      double dt = t_target - t_start;

      // 标准帧间隔是 1/30 = 0.0333s
      const double EXPECTED_DT = 0.033333;

      // 如果 dt 偏差超过 20% (即 <26ms 或 >40ms)，打印警告
      if (std::abs(dt - EXPECTED_DT) > (EXPECTED_DT * 0.2))
      {
        spdlog::warn("[Producer] Jittery Timestamp! dt = {:.4f}s (Expect 0.0333)", dt);
      }

      if (dt_total > 1e-4)
      {
        // 标准 Catmull-Rom 速度计算: (P_next - P_start) / (t_next - t_start)
        // 这比单纯用 (P_next - P_target) 更平滑
        vEnd = (p_next - p_start) / dt_total;
      }

      // 【可选优化】为了减少响声，可以限制最大速度变化率（简单的加速度限制）
      // if (abs(vEnd - vStart) > MAX_ACCEL * dt) ...

      // 更新状态
      sw_lastExitVelocities[jointIdx] = vEnd;

      // 3. 构建三次样条 (Cubic Spline)
      // 消费者是 1000Hz，它会根据这些系数每 1ms 计算一个插值
      Eigen::VectorXd posVec(2);
      posVec << p_start, p_target;
      Eigen::VectorXd timeVec(2);
      timeVec << t_start, t_target;

      batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs =
          pathSegmentInterpolation_cubicSplines(posVec, timeVec, vStart, vEnd);
      batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;
    }

    // 推送给 RingBuffer
    if (ringBuffer)
    {
      // 如果 RingBuffer 满了，这里应该有策略（通常是阻塞或丢弃，但在实时系统中尽量避免满）
      ringBuffer->push(batchCoeffs);
      didWork = true;
    }

    // 核心循环推进
    sw_lastProcessedPoint = targetPoint;
    sw_pointBuffer.pop_front();
  }

  return didWork;
}
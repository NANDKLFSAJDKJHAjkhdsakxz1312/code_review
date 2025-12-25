#include "excute_motion_capture_data.h"

excute_motion_capture_data::excute_motion_capture_data(std::string &_motion_capture_data_path)
{
  start_excute_flag = false;
  getJointDataFromTxt(_motion_capture_data_path);
  // 初始化环形缓冲区
  ringBuffer = new SplineCoefficientsRingBuffer(jointNum);

  // 预先对所有关节进行滤波处理
  filteredDataForAllJoints.resize(jointNum);
  for (int i = 0; i < jointNum; i++)
  {
    filteredDataForAllJoints[i] = filter(viaPoints[i]);
  }

  // 计算段数（假设所有关节具有相同的段数）
  pointNum             = filteredDataForAllJoints[0].size();
  cubicSplineSeriesNum = pointNum / pointNumOfOneCubicSplineSerie;
  spdlog::debug("point:{}, cubicSplineSeriesNum: {}", pointNum, cubicSplineSeriesNum);

  // 预先分配所有内存
  coefficentsOfCubicSplineSeries.resize(jointNum);
  coefficentsOfFifthOrderSplineSeries.resize(jointNum);

  // 预分配中间计算所需的存储空间
  coefficientsOfCubicSplineSeriesExceptTheLastOne.resize(jointNum);
  coefficientsOfTheLastCubicSplineSerie.resize(jointNum);
  temp_coefficentsOfFifthOrderSplineSeries.resize(jointNum);

  // 初始化存储矩阵
  if (cubicSplineSeriesNum >= 2)
  {
    for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
    {
      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].resize((pointNumOfOneCubicSplineSerie - 1) * 4,
                                                                       cubicSplineSeriesNum - 1);
      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].setZero();

      coefficientsOfTheLastCubicSplineSerie[jointIdx].resize(
          (pointNum - 1 - pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1)) * 4);
      coefficientsOfTheLastCubicSplineSerie[jointIdx].setZero();

      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].resize(6, cubicSplineSeriesNum - 1);
      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].setZero();
    }
  }
}

excute_motion_capture_data::~excute_motion_capture_data()
{
  if (ringBuffer)
  {
    delete ringBuffer;
    ringBuffer = nullptr;
  }
}

void excute_motion_capture_data::getJointDataFromTxt(std::string &_motion_capture_data_path)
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
{  // 改为常量引用更高效

  // 滤波器系数转换为Eigen格式（提升计算效率）
  const Eigen::VectorXd b = Eigen::Map<const Eigen::VectorXd>(
      std::vector<double>{0.004824343357716, 0.019297373430865, 0.028946060146297, 0.019297373430865, 0.004824343357716}
          .data(),
      5);
  const Eigen::VectorXd a = Eigen::Map<const Eigen::VectorXd>(
      std::vector<double>{1.0, -2.369513007182036, 2.313988414415877, -1.054665405878565, 0.187379492368184}.data(), 5);

  const int filter_order = b.size() - 1;

  // 初始化数据结构
  const int static_initials_num = 10;

  // x[n-k],y[n-k]
  Eigen::VectorXd y_history =
      Eigen::Map<const Eigen::VectorXd>(std::vector<double>{-2.857400340647907, -2.857577512699170, -2.857880628059724,
                                                            -2.858168913453660, -2.858357920549931}
                                            .data(),
                                        5);
  Eigen::VectorXd x_history = Eigen::VectorXd::Zero(filter_order + 1);
  x_history.setConstant(input[0]);

  Eigen::VectorXd via_points;
  via_points.resize(input.size());
  // 主滤波循环优化
  for (int i = 0; i < input.size(); ++i)
  {
    // 历史状态更新（使用Eigen向量操作）
    x_history.tail(filter_order) = x_history.head(filter_order);
    y_history.tail(filter_order) = y_history.head(filter_order);
    x_history[0]                 = input[i];

    // 计算输出（向量化运算）
    double y = b.dot(x_history) - a.tail(filter_order).dot(y_history.tail(filter_order));
    y /= a[0];

    // 更新历史状态
    y_history[0]  = y;
    via_points[i] = y;
  }
  return via_points;
}

// void excute_motion_capture_data::mixtrueOfCubicAndFifthOrderPathInterporlation(Eigen::VectorXd timeStamp,
//                                                                                Eigen::VectorXd dataForOneJoint)
// {

//     const int pointNum = dataForOneJoint.size();
//     const int cubicSplineSeriesNum = pointNum / pointNumOfOneCubicSplineSerie;

//     if (cubicSplineSeriesNum < 2)
//     {
//         // 单段三次样条处理
//         coefficentsOfCubicSplineSeries.push_back(pathSegmentInterpolation_cubicSplines(
//             dataForOneJoint, timeStamp, 0.0, 0.0));
//     }
//     else
//     {
//         // 初始化存储矩阵
//         Eigen::MatrixXd coefficientsOfCubicSplineSeriesExceptTheLastOne = Eigen::MatrixXd::Zero(
//             (pointNumOfOneCubicSplineSerie - 1) * 4, cubicSplineSeriesNum - 1);
//         Eigen::VectorXd coefficientsOfTheLastCubicSplineSerie = Eigen::VectorXd::Zero(
//             (pointNum - 1 - pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1)) * 4);
//         Eigen::MatrixXd temp_coefficentsOfFifthOrderSplineSeries = Eigen::MatrixXd::Zero(
//             6, cubicSplineSeriesNum - 1);

//         // 处理第一段三次样条序列
//         double velocityOfRightEnd = (dataForOneJoint(pointNumOfOneCubicSplineSerie) -
//         dataForOneJoint(pointNumOfOneCubicSplineSerie - 2)) /
//                                     (timeStamp(pointNumOfOneCubicSplineSerie) -
//                                     timeStamp(pointNumOfOneCubicSplineSerie - 2));

//         coefficientsOfCubicSplineSeriesExceptTheLastOne.col(0) =
//             pathSegmentInterpolation_cubicSplines(
//                 dataForOneJoint.head(pointNumOfOneCubicSplineSerie),
//                 timeStamp.head(pointNumOfOneCubicSplineSerie),
//                 0.0,
//                 velocityOfRightEnd);

//         // 处理中间段
//         for (int i = 1; i < cubicSplineSeriesNum - 1; ++i)
//         {
//             const int startIdx = pointNumOfOneCubicSplineSerie * i;

//             // 计算速度边界条件
//             double velocityOfLeftStart = (dataForOneJoint(startIdx + 1) -
//                                           dataForOneJoint(startIdx - 1)) /
//                                          (timeStamp(startIdx + 1) -
//                                           timeStamp(startIdx - 1));

//             double velocityOfRightEnd = (dataForOneJoint(startIdx + pointNumOfOneCubicSplineSerie) -
//                                          dataForOneJoint(startIdx + pointNumOfOneCubicSplineSerie - 2)) /
//                                         (timeStamp(startIdx + pointNumOfOneCubicSplineSerie) -
//                                          timeStamp(startIdx + pointNumOfOneCubicSplineSerie - 2));

//             // 三次样条插值
//             coefficientsOfCubicSplineSeriesExceptTheLastOne.col(i) =
//                 pathSegmentInterpolation_cubicSplines(
//                     dataForOneJoint.segment(startIdx, pointNumOfOneCubicSplineSerie),
//                     timeStamp.segment(startIdx, pointNumOfOneCubicSplineSerie),
//                     velocityOfLeftStart,
//                     velocityOfRightEnd);

//             // 构建五次样条方程
//             Eigen::MatrixXd AOfFifthOrderSpline = Eigen::MatrixXd::Zero(6, 6);
//             Eigen::VectorXd bOfFifthOrderSpline = Eigen::VectorXd::Zero(6);

//             const double deltaT = timeStamp(startIdx) - timeStamp(startIdx - 1);
//             const double deltaTOfPreviousCubicSpline = timeStamp(startIdx - 1) - timeStamp(startIdx - 2);

//             // 填充矩阵A和向量b
//             AOfFifthOrderSpline.row(0) << 0, 0, 0, 0, 0, 1;
//             bOfFifthOrderSpline(0) = dataForOneJoint(startIdx - 1);

//             AOfFifthOrderSpline.row(1) << pow(deltaT, 5), pow(deltaT, 4), pow(deltaT, 3),
//                 pow(deltaT, 2), deltaT, 1;
//             bOfFifthOrderSpline(1) = dataForOneJoint(startIdx);

//             // 速度连续性条件
//             AOfFifthOrderSpline.row(2) << 0, 0, 0, 0, 1, 0;
//             Eigen::Vector4d prevCubicCoeffs = coefficientsOfCubicSplineSeriesExceptTheLastOne
//                                                   .block<4, 1>(coefficientsOfCubicSplineSeriesExceptTheLastOne.rows()
//                                                   - 4, i - 1);
//             bOfFifthOrderSpline(2) = Eigen::Vector3d(3 * pow(deltaTOfPreviousCubicSpline, 2),
//                                                      2 * deltaTOfPreviousCubicSpline, 1)
//                                          .dot(prevCubicCoeffs.head(3));

//             AOfFifthOrderSpline.row(3) << 5 * pow(deltaT, 4), 4 * pow(deltaT, 3), 3 * pow(deltaT, 2),
//                 2 * deltaT, 1, 0;
//             Eigen::Vector4d nextCubicCoeffs = coefficientsOfCubicSplineSeriesExceptTheLastOne
//                                                   .block<4, 1>(0, i);
//             bOfFifthOrderSpline(3) = nextCubicCoeffs[2];

//             // 加速度连续性条件
//             AOfFifthOrderSpline.row(4) << 0, 0, 0, 2, 0, 0;
//             bOfFifthOrderSpline(4) = Eigen::Vector2d(6 * deltaTOfPreviousCubicSpline, 2)
//                                          .dot(prevCubicCoeffs.head(2));

//             AOfFifthOrderSpline.row(5) << 20 * pow(deltaT, 3), 12 * pow(deltaT, 2), 6 * deltaT, 2, 0, 0;
//             bOfFifthOrderSpline(5) = nextCubicCoeffs[1];

//             // 求解系数
//             temp_coefficentsOfFifthOrderSplineSeries.col(i - 1) =
//                 AOfFifthOrderSpline.colPivHouseholderQr().solve(bOfFifthOrderSpline);
//         }

//         // 处理最后一段三次样条
//         const int lastStartIdx = pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1);
//         double velocityOfLeftStart = (dataForOneJoint(lastStartIdx + 1) -
//                                       dataForOneJoint(lastStartIdx - 1)) /
//                                      (timeStamp(lastStartIdx + 1) -
//                                       timeStamp(lastStartIdx - 1));

//         coefficientsOfTheLastCubicSplineSerie =
//             pathSegmentInterpolation_cubicSplines(
//                 dataForOneJoint.tail(pointNum - lastStartIdx),
//                 timeStamp.tail(pointNum - lastStartIdx),
//                 velocityOfLeftStart,
//                 0.0);

//         // 合并所有系数
//         Eigen::VectorXd temp_coefficentsOfCubicSplineSeriesForOneJoint;

//         temp_coefficentsOfCubicSplineSeriesForOneJoint.resize(coefficientsOfCubicSplineSeriesExceptTheLastOne.size()
//         + coefficientsOfTheLastCubicSplineSerie.size());

//         Eigen::Map<Eigen::VectorXd>(temp_coefficentsOfCubicSplineSeriesForOneJoint.data(),
//         coefficientsOfCubicSplineSeriesExceptTheLastOne.size()) =
//         Eigen::Map<Eigen::VectorXd>(coefficientsOfCubicSplineSeriesExceptTheLastOne.data(),
//         coefficientsOfCubicSplineSeriesExceptTheLastOne.size());
//         Eigen::Map<Eigen::VectorXd>(temp_coefficentsOfCubicSplineSeriesForOneJoint.data() +
//         coefficientsOfCubicSplineSeriesExceptTheLastOne.size(), coefficientsOfTheLastCubicSplineSerie.size()) =
//         coefficientsOfTheLastCubicSplineSerie;
//         coefficentsOfCubicSplineSeries.push_back(temp_coefficentsOfCubicSplineSeriesForOneJoint);

//         // 转换五次样条系数存储格式
//         coefficentsOfFifthOrderSplineSeries.push_back(Eigen::Map<Eigen::VectorXd>(temp_coefficentsOfFifthOrderSplineSeries.data(),
//         temp_coefficentsOfFifthOrderSplineSeries.size()));
//     }
// }
// void excute_motion_capture_data::coefficentsCompute()
// {
//         // 按段处理所有关节
//         if (cubicSplineSeriesNum >= 2)
//         {
//             // 初始化存储矩阵
//             for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
//             {
//                 coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].resize(
//                     (pointNumOfOneCubicSplineSerie - 1) * 4, cubicSplineSeriesNum - 1);
//                 coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].setZero();

//                 coefficientsOfTheLastCubicSplineSerie[jointIdx].resize(
//                     (pointNum - 1 - pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1)) * 4);
//                 coefficientsOfTheLastCubicSplineSerie[jointIdx].setZero();

//                 temp_coefficentsOfFifthOrderSplineSeries[jointIdx].resize(6, cubicSplineSeriesNum - 1);
//                 temp_coefficentsOfFifthOrderSplineSeries[jointIdx].setZero();
//             }

//             // 一次循环内处理所有关节的同一段
//             for (int batchIdx = 0; batchIdx < cubicSplineSeriesNum; batchIdx++)
//             {
//                 // 添加取消点，允许线程在此处被安全取消
//                 pthread_testcancel();

//                 spdlog::info("computing_cur_batchIdx: {}", batchIdx);
//                 // 创建该batch所有关节的系数集合
//                 BatchSplineCoefficients batchCoeffs(jointNum);
//                 batchCoeffs.batchIndex = batchIdx;

//                 if (batchIdx == 0)
//                 {
//                     // 处理第一段三次样条序列
//                     for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
//                     {
//                         // 添加取消点，允许线程在此处被安全取消
//                         pthread_testcancel();
//                         double velocityOfRightEnd =
//                         (filteredDataForAllJoints[jointIdx](pointNumOfOneCubicSplineSerie) -
//                                                      filteredDataForAllJoints[jointIdx](pointNumOfOneCubicSplineSerie
//                                                      - 2)) /
//                                                     (timeStamp(pointNumOfOneCubicSplineSerie) -
//                                                     timeStamp(pointNumOfOneCubicSplineSerie - 2));

//                         coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(0) =
//                             pathSegmentInterpolation_cubicSplines(
//                                 filteredDataForAllJoints[jointIdx].head(pointNumOfOneCubicSplineSerie),
//                                 timeStamp.head(pointNumOfOneCubicSplineSerie),
//                                 0.0,
//                                 velocityOfRightEnd);

//                         // 保存三次样条系数到段集合
//                         batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs =
//                         coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(0);
//                         batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;
//                     }
//                     batchCoeffs.batchIndex = batchIdx;
//                     batchCoeffs.batchSize = pointNumOfOneCubicSplineSerie;
//                     batchCoeffs.startTime = timeStamp(0);
//                     batchCoeffs.endTime = timeStamp(pointNumOfOneCubicSplineSerie - 1);
//                 }
//                 else if (batchIdx == cubicSplineSeriesNum - 1)
//                 {
//                     // 添加取消点，允许线程在此处被安全取消
//                     pthread_testcancel();
//                     // 处理最后一段三次样条
//                     const int lastStartIdx = pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1);
//                     for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
//                     {
//                         double velocityOfLeftStart = (filteredDataForAllJoints[jointIdx](lastStartIdx + 1) -
//                                                       filteredDataForAllJoints[jointIdx](lastStartIdx - 1)) /
//                                                      (timeStamp(lastStartIdx + 1) -
//                                                       timeStamp(lastStartIdx - 1));

//                         coefficientsOfTheLastCubicSplineSerie[jointIdx] =
//                             pathSegmentInterpolation_cubicSplines(
//                                 filteredDataForAllJoints[jointIdx].tail(pointNum - lastStartIdx),
//                                 timeStamp.tail(pointNum - lastStartIdx),
//                                 velocityOfLeftStart,
//                                 0.0);

//                         // 保存三次样条系数到段集合
//                         batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs =
//                         coefficientsOfTheLastCubicSplineSerie[jointIdx]; batchCoeffs.jointCoeffs[jointIdx].jointIndex
//                         = jointIdx;
//                     }
//                     batchCoeffs.batchSize = pointNum - lastStartIdx;
//                     batchCoeffs.batchIndex = batchIdx;
//                     batchCoeffs.startTime = timeStamp(lastStartIdx);
//                     batchCoeffs.endTime = timeStamp(pointNum - 1);
//                 }
//                 else // 处理中间段样条序列
//                 {
//                     const int startIdx = pointNumOfOneCubicSplineSerie * batchIdx;
//                     for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
//                     {
//                         // 添加取消点，允许线程在此处被安全取消
//                         pthread_testcancel();
//                         // 计算速度边界条件
//                         double velocityOfLeftStart = (filteredDataForAllJoints[jointIdx](startIdx + 1) -
//                                                       filteredDataForAllJoints[jointIdx](startIdx - 1)) /
//                                                      (timeStamp(startIdx + 1) -
//                                                       timeStamp(startIdx - 1));

//                         double velocityOfRightEnd = (filteredDataForAllJoints[jointIdx](startIdx +
//                         pointNumOfOneCubicSplineSerie) -
//                                                      filteredDataForAllJoints[jointIdx](startIdx +
//                                                      pointNumOfOneCubicSplineSerie - 2)) /
//                                                     (timeStamp(startIdx + pointNumOfOneCubicSplineSerie) -
//                                                      timeStamp(startIdx + pointNumOfOneCubicSplineSerie - 2));

//                         // 三次样条插值
//                         coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(batchIdx) =
//                             pathSegmentInterpolation_cubicSplines(
//                                 filteredDataForAllJoints[jointIdx].segment(startIdx, pointNumOfOneCubicSplineSerie),
//                                 timeStamp.segment(startIdx, pointNumOfOneCubicSplineSerie),
//                                 velocityOfLeftStart,
//                                 velocityOfRightEnd);

//                         // 保存三次样条系数到段集合
//                         batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs =
//                         coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(batchIdx);
//                         batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;
//                     }

//                     // 构建五次样条方程（仅对中间段）
//                     for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
//                     {
//                         // 添加取消点，允许线程在此处被安全取消
//                         pthread_testcancel();
//                         Eigen::MatrixXd AOfFifthOrderSpline = Eigen::MatrixXd::Zero(6, 6);
//                         Eigen::VectorXd bOfFifthOrderSpline = Eigen::VectorXd::Zero(6);

//                         const double deltaT = timeStamp(startIdx) - timeStamp(startIdx - 1);
//                         const double deltaTOfPreviousCubicSpline = timeStamp(startIdx - 1) - timeStamp(startIdx - 2);

//                         // 填充矩阵A和向量b
//                         AOfFifthOrderSpline.row(0) << 0, 0, 0, 0, 0, 1;
//                         bOfFifthOrderSpline(0) = filteredDataForAllJoints[jointIdx](startIdx - 1);

//                         AOfFifthOrderSpline.row(1) << pow(deltaT, 5), pow(deltaT, 4), pow(deltaT, 3),
//                             pow(deltaT, 2), deltaT, 1;
//                         bOfFifthOrderSpline(1) = filteredDataForAllJoints[jointIdx](startIdx);

//                         // 速度连续性条件
//                         AOfFifthOrderSpline.row(2) << 0, 0, 0, 0, 1, 0;
//                         Eigen::Vector4d prevCubicCoeffs = coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx]
//                                                               .block<4,
//                                                               1>(coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].rows()
//                                                               - 4, batchIdx - 1);
//                         bOfFifthOrderSpline(2) = Eigen::Vector3d(3 * pow(deltaTOfPreviousCubicSpline, 2),
//                                                                  2 * deltaTOfPreviousCubicSpline, 1)
//                                                      .dot(prevCubicCoeffs.head(3));

//                         AOfFifthOrderSpline.row(3) << 5 * pow(deltaT, 4), 4 * pow(deltaT, 3), 3 * pow(deltaT, 2),
//                             2 * deltaT, 1, 0;
//                         Eigen::Vector4d nextCubicCoeffs = coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx]
//                                                               .block<4, 1>(0, batchIdx);
//                         bOfFifthOrderSpline(3) = nextCubicCoeffs[2];

//                         // 加速度连续性条件
//                         AOfFifthOrderSpline.row(4) << 0, 0, 0, 2, 0, 0;
//                         bOfFifthOrderSpline(4) = Eigen::Vector2d(6 * deltaTOfPreviousCubicSpline, 2)
//                                                      .dot(prevCubicCoeffs.head(2));

//                         AOfFifthOrderSpline.row(5) << 20 * pow(deltaT, 3), 12 * pow(deltaT, 2), 6 * deltaT, 2, 0, 0;
//                         bOfFifthOrderSpline(5) = nextCubicCoeffs[1];

//                         // 求解系数
//                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1) =
//                             AOfFifthOrderSpline.colPivHouseholderQr().solve(bOfFifthOrderSpline);

//                         // 保存五次样条系数到段集合
//                         batchCoeffs.jointCoeffs[jointIdx].quinticCoeffs =
//                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1);
//                         batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;
//                     }
//                     batchCoeffs.batchIndex = batchIdx;
//                     batchCoeffs.batchSize = pointNumOfOneCubicSplineSerie;
//                     batchCoeffs.startTime = timeStamp(startIdx);
//                     batchCoeffs.endTime = timeStamp(startIdx + pointNumOfOneCubicSplineSerie - 1);
//                 }

//                 // 推送该段所有关节的系数到环形缓冲区
//                 ringBuffer->push(batchCoeffs);
//                 // 添加取消点，允许线程在此处被安全取消
//                 pthread_testcancel();
//                 // 主动释放 CPU 资源，让消费者线程有机会读取数据
//                 std::this_thread::sleep_for(std::chrono::milliseconds(1));
//             }

//             // 合并所有系数
//             for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
//             {
//                 coefficentsOfCubicSplineSeries[jointIdx].resize(coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].size()
//                 + coefficientsOfTheLastCubicSplineSerie[jointIdx].size());

//                 Eigen::Map<Eigen::VectorXd>(coefficentsOfCubicSplineSeries[jointIdx].data(),
//                 coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].size()) =
//                     Eigen::Map<Eigen::VectorXd>(coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].data(),
//                     coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].size());
//                 Eigen::Map<Eigen::VectorXd>(coefficentsOfCubicSplineSeries[jointIdx].data() +
//                 coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].size(),
//                 coefficientsOfTheLastCubicSplineSerie[jointIdx].size()) =
//                     coefficientsOfTheLastCubicSplineSerie[jointIdx];

//                 // 转换五次样条系数存储格式
//                 coefficentsOfFifthOrderSplineSeries[jointIdx].resize(temp_coefficentsOfFifthOrderSplineSeries[jointIdx].size());
//                 Eigen::Map<Eigen::VectorXd>(coefficentsOfFifthOrderSplineSeries[jointIdx].data(),
//                 temp_coefficentsOfFifthOrderSplineSeries[jointIdx].size()) =
//                     Eigen::Map<Eigen::VectorXd>(temp_coefficentsOfFifthOrderSplineSeries[jointIdx].data(),
//                     temp_coefficentsOfFifthOrderSplineSeries[jointIdx].size());
//             }
//         }
//         else
//         {
//             // 点数太少，仅有一段三次样条,单段三次样条处理
//             BatchSplineCoefficients batchCoeffs(jointNum);
//             batchCoeffs.batchIndex = 0;
//             batchCoeffs.startTime = timeStamp(0);
//             batchCoeffs.endTime = timeStamp(timeStamp.size() - 1);

//             for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
//             {
//                 coefficentsOfCubicSplineSeries[jointIdx] = pathSegmentInterpolation_cubicSplines(
//                     filteredDataForAllJoints[jointIdx], timeStamp, 0.0, 0.0);

//                 // 保存三次样条系数到段集合
//                 batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs = coefficentsOfCubicSplineSeries[jointIdx];
//                 batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;
//             }

//             // 推送该段所有关节的系数到环形缓冲区
//             ringBuffer->push(batchCoeffs);
//             // 添加取消点，允许线程在此处被安全取消
//             pthread_testcancel();
//             // 主动释放 CPU 资源，让消费者线程有机会读取数据
//             std::this_thread::sleep_for(std::chrono::milliseconds(1));
//         }

// }

void excute_motion_capture_data::coefficentsCompute(const std::atomic<bool> &cancelRequested)
{
  if (cancelRequested.load())
  {  // 检查取消请求
    spdlog::info("系数计算被取消");
    return;
  }
  if (cubicSplineSeriesNum >= 2)
  {  // 按段处理所有关节
    for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
    {  // 初始化存储矩阵
      if (cancelRequested.load())
      {  // 检查取消请求
        spdlog::info("系数计算被取消");
        return;
      }

      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].resize((pointNumOfOneCubicSplineSerie - 1) * 4,
                                                                       cubicSplineSeriesNum - 1);
      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].setZero();

      coefficientsOfTheLastCubicSplineSerie[jointIdx].resize(
          (pointNum - 1 - pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1)) * 4);
      coefficientsOfTheLastCubicSplineSerie[jointIdx].setZero();

      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].resize(6, cubicSplineSeriesNum - 1);
      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].setZero();
    }

    for (int batchIdx = 0; batchIdx < cubicSplineSeriesNum; batchIdx++)
    {  // 一次循环内处理所有关节的同一段
      if (cancelRequested.load())
      {  // 检查取消请求
        spdlog::info("系数计算被取消");
        return;
      }
      spdlog::info("computing_cur_batchIdx: {}", batchIdx);
      /*
      创建batch（样条序列）内所有关节的角位移样条曲线系数：
      第一个batch只包含第一个三次样条序列，其中左边界速度为零
      中间batch包含一个五次样条序列（先执行）和一个三次样条序列（随后执行）
      最后一个batch包含一个五次样条序列（先执行）和一个不定长的三次样条序列（随后执行），三次样条序列的右边界速度为零
      */
      BatchSplineCoefficients batchCoeffs(jointNum);
      batchCoeffs.batchIndex = batchIdx;

      for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
      {
        // 检查取消请求
        if (cancelRequested.load())
        {
          spdlog::info("系数计算被取消");
          return;
        }

        double velocityOfLeftStart, velocityOfRightEnd;

        if (batchIdx == (cubicSplineSeriesNum - 1))
        {  // 先算最后一段不定长的三次样条序列的系数
          int lastStartIdx    = pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1);
          velocityOfLeftStart = (filteredDataForAllJoints[jointIdx](lastStartIdx + 1) -
                                 filteredDataForAllJoints[jointIdx](lastStartIdx - 1)) /
                                (timeStamp(lastStartIdx + 1) - timeStamp(lastStartIdx - 1));
          velocityOfRightEnd = 0;

          coefficientsOfTheLastCubicSplineSerie[jointIdx] = pathSegmentInterpolation_cubicSplines(
              filteredDataForAllJoints[jointIdx].tail(pointNum - lastStartIdx), timeStamp.tail(pointNum - lastStartIdx),
              velocityOfLeftStart, velocityOfRightEnd);

          // 保存三次样条系数到段集合
          batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs = coefficientsOfTheLastCubicSplineSerie[jointIdx];
          batchCoeffs.jointCoeffs[jointIdx].jointIndex  = jointIdx;
        }
        else
        {  // 再算第一段和中间的定长三次样条序列的系数。
          int startIdx = pointNumOfOneCubicSplineSerie * batchIdx;

          if (batchIdx == 0)
            velocityOfLeftStart = 0;  // 第一段三次样条序列起点的速度为零
          else
            velocityOfLeftStart = (filteredDataForAllJoints[jointIdx](startIdx + 1) -  // 中间三次样条序列起点的速度
                                   filteredDataForAllJoints[jointIdx](startIdx - 1)) /
                                  (timeStamp(startIdx + 1) - timeStamp(startIdx - 1));

          velocityOfRightEnd =
              (filteredDataForAllJoints[jointIdx](
                   startIdx + pointNumOfOneCubicSplineSerie) -  // 第一段和中间的定长三次样条序列的尾部的速度
               filteredDataForAllJoints[jointIdx](startIdx + pointNumOfOneCubicSplineSerie - 2)) /
              (timeStamp(startIdx + pointNumOfOneCubicSplineSerie) -
               timeStamp(startIdx + pointNumOfOneCubicSplineSerie - 2));
          // 三次样条插值
          coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(batchIdx) =
              pathSegmentInterpolation_cubicSplines(
                  filteredDataForAllJoints[jointIdx].segment(startIdx, pointNumOfOneCubicSplineSerie),
                  timeStamp.segment(startIdx, pointNumOfOneCubicSplineSerie), velocityOfLeftStart, velocityOfRightEnd);

          // 保存三次样条系数到段集合
          batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs =
              coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(batchIdx);
          batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;
        }
      }
      if (batchIdx == (cubicSplineSeriesNum - 1))
      {
        int lastStartIdx      = pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1);
        batchCoeffs.batchSize = pointNum - lastStartIdx;
        batchCoeffs.startTime = timeStamp(lastStartIdx);
        batchCoeffs.endTime   = timeStamp(pointNum - 1);
      }
      else
      {
        int startIdx          = pointNumOfOneCubicSplineSerie * batchIdx;
        batchCoeffs.batchSize = pointNumOfOneCubicSplineSerie;
        batchCoeffs.startTime = timeStamp(startIdx);
        batchCoeffs.endTime   = timeStamp(startIdx + pointNumOfOneCubicSplineSerie - 1);
      }

      // 从第二段三次样条曲线序列开始，当前三次样条曲线序列前才会有五次样条打头
      if (batchIdx > 0)
      {  // 计算前后两个三次样条序列中间的五次样条的系数
        for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
        {
          if (cancelRequested.load())
          {  // 检查取消请求
            spdlog::info("系数计算被取消");
            return;
          }

          Eigen::MatrixXd AOfFifthOrderSpline = Eigen::MatrixXd::Zero(6, 6);
          Eigen::VectorXd bOfFifthOrderSpline = Eigen::VectorXd::Zero(6);

          int startIdx                             = pointNumOfOneCubicSplineSerie * batchIdx;
          const double deltaT                      = timeStamp(startIdx) - timeStamp(startIdx - 1);
          const double deltaTOfPreviousCubicSpline = timeStamp(startIdx - 1) - timeStamp(startIdx - 2);

          // 填充矩阵A和向量b
          AOfFifthOrderSpline.row(0) << 0, 0, 0, 0, 0, 1;
          bOfFifthOrderSpline(0) = filteredDataForAllJoints[jointIdx](startIdx - 1);

          AOfFifthOrderSpline.row(1) << pow(deltaT, 5), pow(deltaT, 4), pow(deltaT, 3), pow(deltaT, 2), deltaT, 1;
          bOfFifthOrderSpline(1) = filteredDataForAllJoints[jointIdx](startIdx);

          // 速度连续性条件
          AOfFifthOrderSpline.row(2) << 0, 0, 0, 0, 1, 0;
          Eigen::Vector4d prevCubicCoeffs = coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].block<4, 1>(
              coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].rows() - 4, batchIdx - 1);
          bOfFifthOrderSpline(2) =
              Eigen::Vector3d(3 * pow(deltaTOfPreviousCubicSpline, 2), 2 * deltaTOfPreviousCubicSpline, 1)
                  .dot(prevCubicCoeffs.head(3));

          AOfFifthOrderSpline.row(3) << 5 * pow(deltaT, 4), 4 * pow(deltaT, 3), 3 * pow(deltaT, 2), 2 * deltaT, 1, 0;

          // 五次样条的尾部的系数，需要判断当前batch是否是最后一段（最后一段三次样条序列的长度不一样，系数保存在另一个eigen
          // vector中）
          Eigen::Vector4d nextCubicCoeffs;
          if (batchIdx == (cubicSplineSeriesNum - 1))
            nextCubicCoeffs = coefficientsOfTheLastCubicSplineSerie[jointIdx].head(4);
          else
            nextCubicCoeffs = coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].block<4, 1>(0, batchIdx);

          bOfFifthOrderSpline(3) = nextCubicCoeffs[2];

          // 加速度连续性条件
          AOfFifthOrderSpline.row(4) << 0, 0, 0, 2, 0, 0;
          bOfFifthOrderSpline(4) = Eigen::Vector2d(6 * deltaTOfPreviousCubicSpline, 2).dot(prevCubicCoeffs.head(2));

          AOfFifthOrderSpline.row(5) << 20 * pow(deltaT, 3), 12 * pow(deltaT, 2), 6 * deltaT, 2, 0, 0;
          bOfFifthOrderSpline(5) = 2 * nextCubicCoeffs[1];

          // 求解系数
          temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1) =
              AOfFifthOrderSpline.colPivHouseholderQr().solve(bOfFifthOrderSpline);

          // 保存五次样条系数到段集合
          batchCoeffs.jointCoeffs[jointIdx].quinticCoeffs =
              temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1);
          batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;

          if (batchIdx == (cubicSplineSeriesNum - 1))
          {
            spdlog::info("第{}关节的最后一段五次样条系数{},{},{},{},{},{}", jointIdx,
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(0),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(1),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(2),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(3),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(4),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(5));
            spdlog::info("第{}关节的最后一段五次样条起点和终点的角度值为： {}, {}", jointIdx,
                         filteredDataForAllJoints[jointIdx](startIdx - 1),
                         filteredDataForAllJoints[jointIdx](startIdx));
          }
        }
      }
      ringBuffer->push(batchCoeffs);  // 推送该段所有关节的系数到环形缓冲区
      if (cancelRequested.load())
      {  // 检查取消请求
        spdlog::info("系数计算被取消");
        return;
      }
    }
  }
  else
  {
    if (cancelRequested.load())
    {  // 检查取消请求
      spdlog::info("系数计算被取消");
      return;
    }
    BatchSplineCoefficients batchCoeffs(jointNum);  // 点数太少，仅有一段三次样条,单段三次样条处理
    batchCoeffs.batchIndex = 0;
    batchCoeffs.startTime  = timeStamp(0);
    batchCoeffs.endTime    = timeStamp(timeStamp.size() - 1);
    for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
    {
      if (cancelRequested.load())
      {  // 检查取消请求
        spdlog::info("系数计算被取消");
        return;
      }
      coefficentsOfCubicSplineSeries[jointIdx] =
          pathSegmentInterpolation_cubicSplines(filteredDataForAllJoints[jointIdx], timeStamp, 0.0, 0.0);

      batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs =
          coefficentsOfCubicSplineSeries[jointIdx];  // 保存三次样条系数到段集合
      batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;
    }
    ringBuffer->push(batchCoeffs);  // 推送该段所有关节的系数到环形缓冲区
  }
}
void excute_motion_capture_data::coefficentsCompute_realtime(const std::atomic<bool> &cancelRequested)
{
  if (cancelRequested.load())
  {  // 检查取消请求
    spdlog::info("系数计算被取消");
    return;
  }
  if (cubicSplineSeriesNum >= 2)
  {  // 按段处理所有关节
    for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
    {  // 初始化存储矩阵
      if (cancelRequested.load())
      {  // 检查取消请求
        spdlog::info("系数计算被取消");
        return;
      }

      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].resize((pointNumOfOneCubicSplineSerie - 1) * 4,
                                                                       cubicSplineSeriesNum - 1);
      coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].setZero();

      coefficientsOfTheLastCubicSplineSerie[jointIdx].resize(
          (pointNum - 1 - pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1)) * 4);
      coefficientsOfTheLastCubicSplineSerie[jointIdx].setZero();

      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].resize(6, cubicSplineSeriesNum - 1);
      temp_coefficentsOfFifthOrderSplineSeries[jointIdx].setZero();
    }

    for (int batchIdx = 0; batchIdx < cubicSplineSeriesNum; batchIdx++)
    {  // 一次循环内处理所有关节的同一段
      if (cancelRequested.load())
      {  // 检查取消请求
        spdlog::info("系数计算被取消");
        return;
      }
      spdlog::info("computing_cur_batchIdx: {}", batchIdx);
      /*
      创建batch（样条序列）内所有关节的角位移样条曲线系数：
      第一个batch只包含第一个三次样条序列，其中左边界速度为零
      中间batch包含一个五次样条序列（先执行）和一个三次样条序列（随后执行）
      最后一个batch包含一个五次样条序列（先执行）和一个不定长的三次样条序列（随后执行），三次样条序列的右边界速度为零
      */
      BatchSplineCoefficients batchCoeffs(jointNum);
      batchCoeffs.batchIndex = batchIdx;

      for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
      {
        // 检查取消请求
        if (cancelRequested.load())
        {
          spdlog::info("系数计算被取消");
          return;
        }

        double velocityOfLeftStart, velocityOfRightEnd;

        if (batchIdx == (cubicSplineSeriesNum - 1))
        {  // 先算最后一段不定长的三次样条序列的系数
          int lastStartIdx    = pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1);
          velocityOfLeftStart = (filteredDataForAllJoints[jointIdx](lastStartIdx + 1) -
                                 filteredDataForAllJoints[jointIdx](lastStartIdx - 1)) /
                                (timeStamp(lastStartIdx + 1) - timeStamp(lastStartIdx - 1));
          velocityOfRightEnd = 0;

          coefficientsOfTheLastCubicSplineSerie[jointIdx] = pathSegmentInterpolation_cubicSplines(
              filteredDataForAllJoints[jointIdx].tail(pointNum - lastStartIdx), timeStamp.tail(pointNum - lastStartIdx),
              velocityOfLeftStart, velocityOfRightEnd);

          // 保存三次样条系数到段集合
          batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs = coefficientsOfTheLastCubicSplineSerie[jointIdx];
          batchCoeffs.jointCoeffs[jointIdx].jointIndex  = jointIdx;
        }
        else
        {  // 再算第一段和中间的定长三次样条序列的系数。
          int startIdx = pointNumOfOneCubicSplineSerie * batchIdx;

          if (batchIdx == 0)
            velocityOfLeftStart = 0;  // 第一段三次样条序列起点的速度为零
          else
            velocityOfLeftStart = (filteredDataForAllJoints[jointIdx](startIdx + 1) -  // 中间三次样条序列起点的速度
                                   filteredDataForAllJoints[jointIdx](startIdx - 1)) /
                                  (timeStamp(startIdx + 1) - timeStamp(startIdx - 1));

          velocityOfRightEnd =
              (filteredDataForAllJoints[jointIdx](
                   startIdx + pointNumOfOneCubicSplineSerie) -  // 第一段和中间的定长三次样条序列的尾部的速度
               filteredDataForAllJoints[jointIdx](startIdx + pointNumOfOneCubicSplineSerie - 2)) /
              (timeStamp(startIdx + pointNumOfOneCubicSplineSerie) -
               timeStamp(startIdx + pointNumOfOneCubicSplineSerie - 2));
          // 三次样条插值
          coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(batchIdx) =
              pathSegmentInterpolation_cubicSplines(
                  filteredDataForAllJoints[jointIdx].segment(startIdx, pointNumOfOneCubicSplineSerie),
                  timeStamp.segment(startIdx, pointNumOfOneCubicSplineSerie), velocityOfLeftStart, velocityOfRightEnd);

          // 保存三次样条系数到段集合
          batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs =
              coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].col(batchIdx);
          batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;
        }
      }
      if (batchIdx == (cubicSplineSeriesNum - 1))
      {
        int lastStartIdx      = pointNumOfOneCubicSplineSerie * (cubicSplineSeriesNum - 1);
        batchCoeffs.batchSize = pointNum - lastStartIdx;
        batchCoeffs.startTime = timeStamp(lastStartIdx);
        batchCoeffs.endTime   = timeStamp(pointNum - 1);
      }
      else
      {
        int startIdx          = pointNumOfOneCubicSplineSerie * batchIdx;
        batchCoeffs.batchSize = pointNumOfOneCubicSplineSerie;
        batchCoeffs.startTime = timeStamp(startIdx);
        batchCoeffs.endTime   = timeStamp(startIdx + pointNumOfOneCubicSplineSerie - 1);
      }

      // 从第二段三次样条曲线序列开始，当前三次样条曲线序列前才会有五次样条打头
      if (batchIdx > 0)
      {  // 计算前后两个三次样条序列中间的五次样条的系数
        for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
        {
          if (cancelRequested.load())
          {  // 检查取消请求
            spdlog::info("系数计算被取消");
            return;
          }

          Eigen::MatrixXd AOfFifthOrderSpline = Eigen::MatrixXd::Zero(6, 6);
          Eigen::VectorXd bOfFifthOrderSpline = Eigen::VectorXd::Zero(6);

          int startIdx                             = pointNumOfOneCubicSplineSerie * batchIdx;
          const double deltaT                      = timeStamp(startIdx) - timeStamp(startIdx - 1);
          const double deltaTOfPreviousCubicSpline = timeStamp(startIdx - 1) - timeStamp(startIdx - 2);

          // 填充矩阵A和向量b
          AOfFifthOrderSpline.row(0) << 0, 0, 0, 0, 0, 1;
          bOfFifthOrderSpline(0) = filteredDataForAllJoints[jointIdx](startIdx - 1);

          AOfFifthOrderSpline.row(1) << pow(deltaT, 5), pow(deltaT, 4), pow(deltaT, 3), pow(deltaT, 2), deltaT, 1;
          bOfFifthOrderSpline(1) = filteredDataForAllJoints[jointIdx](startIdx);

          // 速度连续性条件
          AOfFifthOrderSpline.row(2) << 0, 0, 0, 0, 1, 0;
          Eigen::Vector4d prevCubicCoeffs = coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].block<4, 1>(
              coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].rows() - 4, batchIdx - 1);
          bOfFifthOrderSpline(2) =
              Eigen::Vector3d(3 * pow(deltaTOfPreviousCubicSpline, 2), 2 * deltaTOfPreviousCubicSpline, 1)
                  .dot(prevCubicCoeffs.head(3));

          AOfFifthOrderSpline.row(3) << 5 * pow(deltaT, 4), 4 * pow(deltaT, 3), 3 * pow(deltaT, 2), 2 * deltaT, 1, 0;

          // 五次样条的尾部的系数，需要判断当前batch是否是最后一段（最后一段三次样条序列的长度不一样，系数保存在另一个eigen
          // vector中）
          Eigen::Vector4d nextCubicCoeffs;
          if (batchIdx == (cubicSplineSeriesNum - 1))
            nextCubicCoeffs = coefficientsOfTheLastCubicSplineSerie[jointIdx].head(4);
          else
            nextCubicCoeffs = coefficientsOfCubicSplineSeriesExceptTheLastOne[jointIdx].block<4, 1>(0, batchIdx);

          bOfFifthOrderSpline(3) = nextCubicCoeffs[2];

          // 加速度连续性条件
          AOfFifthOrderSpline.row(4) << 0, 0, 0, 2, 0, 0;
          bOfFifthOrderSpline(4) = Eigen::Vector2d(6 * deltaTOfPreviousCubicSpline, 2).dot(prevCubicCoeffs.head(2));

          AOfFifthOrderSpline.row(5) << 20 * pow(deltaT, 3), 12 * pow(deltaT, 2), 6 * deltaT, 2, 0, 0;
          bOfFifthOrderSpline(5) = 2 * nextCubicCoeffs[1];

          // 求解系数
          temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1) =
              AOfFifthOrderSpline.colPivHouseholderQr().solve(bOfFifthOrderSpline);

          // 保存五次样条系数到段集合
          batchCoeffs.jointCoeffs[jointIdx].quinticCoeffs =
              temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1);
          batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;

          if (batchIdx == (cubicSplineSeriesNum - 1))
          {
            spdlog::info("第{}关节的最后一段五次样条系数{},{},{},{},{},{}", jointIdx,
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(0),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(1),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(2),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(3),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(4),
                         temp_coefficentsOfFifthOrderSplineSeries[jointIdx].col(batchIdx - 1)(5));
            spdlog::info("第{}关节的最后一段五次样条起点和终点的角度值为： {}, {}", jointIdx,
                         filteredDataForAllJoints[jointIdx](startIdx - 1),
                         filteredDataForAllJoints[jointIdx](startIdx));
          }
        }
      }
      ringBuffer->push(batchCoeffs);  // 推送该段所有关节的系数到环形缓冲区
      if (cancelRequested.load())
      {  // 检查取消请求
        spdlog::info("系数计算被取消");
        return;
      }
    }
  }
  else
  {
    if (cancelRequested.load())
    {  // 检查取消请求
      spdlog::info("系数计算被取消");
      return;
    }
    BatchSplineCoefficients batchCoeffs(jointNum);  // 点数太少，仅有一段三次样条,单段三次样条处理
    batchCoeffs.batchIndex = 0;
    batchCoeffs.startTime  = timeStamp(0);
    batchCoeffs.endTime    = timeStamp(timeStamp.size() - 1);
    for (int jointIdx = 0; jointIdx < jointNum; jointIdx++)
    {
      if (cancelRequested.load())
      {  // 检查取消请求
        spdlog::info("系数计算被取消");
        return;
      }
      coefficentsOfCubicSplineSeries[jointIdx] =
          pathSegmentInterpolation_cubicSplines(filteredDataForAllJoints[jointIdx], timeStamp, 0.0, 0.0);

      batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs =
          coefficentsOfCubicSplineSeries[jointIdx];  // 保存三次样条系数到段集合
      batchCoeffs.jointCoeffs[jointIdx].jointIndex = jointIdx;
    }
    ringBuffer->push(batchCoeffs);  // 推送该段所有关节的系数到环形缓冲区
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

void excute_motion_capture_data::upSamplingToGetPVAwithK(Eigen::VectorXd timeStamp, double k, int jointId,
                                                         std::vector<Eigen::VectorXd> &position,
                                                         std::vector<Eigen::VectorXd> &velocity,
                                                         std::vector<Eigen::VectorXd> &acceleration)
{
  const int cubicSplineSeriesNum = timeStamp.size() / pointNumOfOneCubicSplineSerie;
  const double endTime           = timeStamp[timeStamp.size() - 1] / k;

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
    if (cubicSplineSeriesNum >= 2)
    {
      const int cubicSeriesThreshold = (cubicSplineSeriesNum - 1) * pointNumOfOneCubicSplineSerie - 1;

      // 五次样条段判断
      if ((currentSplineIndex % pointNumOfOneCubicSplineSerie) == 34 && currentSplineIndex <= cubicSeriesThreshold)
      {
        const int fifthSplineIdx = currentSplineIndex / pointNumOfOneCubicSplineSerie;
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
        const int lastSplineStartIdx = (cubicSplineSeriesNum - 1) * (pointNumOfOneCubicSplineSerie - 1) * 4 - 1;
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
        const int splineSeriesIdx = currentSplineIndex / pointNumOfOneCubicSplineSerie;
        const int segmentInSeries = currentSplineIndex % pointNumOfOneCubicSplineSerie;
        const int coeffStart      = (splineSeriesIdx * (pointNumOfOneCubicSplineSerie - 1) + segmentInSeries) * 4;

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
  isFirstBatch = true;
  prevCubicCoeffs.assign(BODY_JOINT_NUM, Eigen::VectorXd());
  prevBatchEndPos              = Eigen::VectorXd::Zero(BODY_JOINT_NUM);
  prevBatchEndTime             = 0.0;
  prevBatchLastSegmentDuration = 0.01;
  spdlog::info("实时计算状态已重置");
}

Eigen::VectorXd excute_motion_capture_data::flattenJointData(const BodyData &body, const HandData &hands)
{
  Eigen::VectorXd vec(BODY_JOINT_NUM);
  int idx = 0;
  for (int i = 0; i < BODY_JOINT_NUM; ++i)
    vec(idx++) = body.joints[i];
  for (int i = 0; i < HAND_JOINT_NUM; ++i)
    vec(idx++) = hands.leftHand[i];
  for (int i = 0; i < HAND_JOINT_NUM; ++i)
    vec(idx++) = hands.rightHand[i];
  return vec;
}

bool excute_motion_capture_data::processRealtimeBatch(GlobalData &globalData)
{
  // 1. 检查数据量 (直接调用 GlobalData 的接口)
  if (globalData.getBufferSize() < BATCH_SIZE)
  {
    return false;  // 数据不足
  }

  // 2. 取出数据
  std::vector<double> t;
  std::vector<Eigen::VectorXd> q;
  t.reserve(BATCH_SIZE);
  q.reserve(BATCH_SIZE);

  // 假设 GlobalData 有一个 popBatch 方法，如果没有，可以用循环 pop
  // 这里模拟从全局取出并转换的过程
  // 注意：这里的锁在 GlobalData 内部方法里处理
//   for (int i = 0; i < BATCH_SIZE; ++i)
//   {
//     // 你需要在 GlobalData 实现一个线程安全的 popPacket
//     // 或者类似 popRawFrames 的接口
//     MotionNetPacket pkt;
//     if (globalData.popPacket(pkt))
//     {
//       t.push_back(pkt.header.timestamp);
//       q.push_back(flattenJointData(pkt.body, pkt.hands));
//     }
//     else
//     {
//       return false;  // 理论上不会发生
//     }
//   }

  globalData.popBatchData(BATCH_SIZE, t, q);

  // 3. 开始计算
  int pointsInBatch = t.size();
  BatchSplineCoefficients batchCoeffs(BODY_JOINT_NUM);
  static int batchIdxCounter = 0;

  // 如果是重置后的第一帧，重置计数器（可选）
  if (isFirstBatch)
    batchIdxCounter = 0;

  batchCoeffs.batchIndex = batchIdxCounter++;

  std::vector<Eigen::VectorXd> currentCubicCoeffs(BODY_JOINT_NUM);

  // --- Step A: 计算三次样条 ---
  for (int jointIdx = 0; jointIdx < BODY_JOINT_NUM; jointIdx++)
  {
    Eigen::VectorXd timeVec = Eigen::Map<const Eigen::VectorXd>(t.data(), pointsInBatch);
    Eigen::VectorXd posVec(pointsInBatch);
    for (int i = 0; i < pointsInBatch; i++)
      posVec(i) = q[i](jointIdx);

    double vStart = 0;
    double vEnd   = 0;

    if (isFirstBatch)
    {
      vStart = 0;
    }
    else
    {
      // 使用当前Batch前两点差分
      vStart = (posVec(1) - posVec(0)) / (timeVec(1) - timeVec(0));
    }

    vEnd = (posVec(pointsInBatch - 1) - posVec(pointsInBatch - 2)) /
           (timeVec(pointsInBatch - 1) - timeVec(pointsInBatch - 2));

    // 调用类内部已有的插值函数
    currentCubicCoeffs[jointIdx] = pathSegmentInterpolation_cubicSplines(posVec, timeVec, vStart, vEnd);

    batchCoeffs.jointCoeffs[jointIdx].cubicCoeffs = currentCubicCoeffs[jointIdx];
    batchCoeffs.jointCoeffs[jointIdx].jointIndex  = jointIdx;
  }

  batchCoeffs.startTime = t.front();
  batchCoeffs.endTime   = t.back();
  batchCoeffs.batchSize = pointsInBatch;

  // --- Step B: 计算连接五次样条 ---
  if (!isFirstBatch)
  {
    for (int jointIdx = 0; jointIdx < BODY_JOINT_NUM; jointIdx++)
    {
      Eigen::MatrixXd A = Eigen::MatrixXd::Zero(6, 6);
      Eigen::VectorXd b = Eigen::VectorXd::Zero(6);

      double deltaT = t[0] - prevBatchEndTime;
      if (deltaT <= 1e-6)
        deltaT = 0.001;
      double deltaT_prev = prevBatchLastSegmentDuration;

      // 填充 b
      b(0) = prevBatchEndPos(jointIdx);
      b(1) = q[0](jointIdx);

      Eigen::Vector4d prevLastSegCoeffs = prevCubicCoeffs[jointIdx].tail(4);
      b(2) = Eigen::Vector3d(3 * pow(deltaT_prev, 2), 2 * deltaT_prev, 1).dot(prevLastSegCoeffs.head(3));

      Eigen::Vector4d currFirstSegCoeffs = currentCubicCoeffs[jointIdx].head(4);
      b(3)                               = currFirstSegCoeffs[2];

      b(4) = Eigen::Vector2d(6 * deltaT_prev, 2).dot(prevLastSegCoeffs.head(2));
      b(5) = 2 * currFirstSegCoeffs[1];

      // 填充 A
      A.row(0) << 0, 0, 0, 0, 0, 1;
      A.row(1) << pow(deltaT, 5), pow(deltaT, 4), pow(deltaT, 3), pow(deltaT, 2), deltaT, 1;
      A.row(2) << 0, 0, 0, 0, 1, 0;
      A.row(3) << 5 * pow(deltaT, 4), 4 * pow(deltaT, 3), 3 * pow(deltaT, 2), 2 * deltaT, 1, 0;
      A.row(4) << 0, 0, 0, 2, 0, 0;
      A.row(5) << 20 * pow(deltaT, 3), 12 * pow(deltaT, 2), 6 * deltaT, 2, 0, 0;

      batchCoeffs.jointCoeffs[jointIdx].quinticCoeffs = A.colPivHouseholderQr().solve(b);
    }
  }

  // --- Step C: 推送到 RingBuffer ---
  // ringBuffer 是本类的成员变量，直接 push
  this->ringBuffer->push(batchCoeffs);

  // --- Step D: 更新状态 ---
  prevBatchEndTime             = t.back();
  prevBatchLastSegmentDuration = t[pointsInBatch - 1] - t[pointsInBatch - 2];
  for (int i = 0; i < BODY_JOINT_NUM; ++i)
  {
    prevCubicCoeffs[i] = currentCubicCoeffs[i];
    prevBatchEndPos(i) = q.back()(i);
  }
  isFirstBatch = false;

  return true;
}
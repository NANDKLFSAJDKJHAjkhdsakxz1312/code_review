#include "mainwindow.h"

#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QMessageBox>
#include <QThread>
#include <QtConcurrent/QtConcurrentRun>

#include "./ui_mainwindow.h"
#include "config/get_config.hpp"
#include "spdlog/async.h"
#include "spdlog/sinks/basic_file_sink.h"
#include "spdlog/sinks/stdout_color_sinks.h"

// mainwindow.cpp
MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent),
      ui(new Ui::MainWindow),
      myRobot(std::make_unique<HumanoidRobot>()),
      myCalculate(std::make_unique<CalculateClass>()),
      m_globalData(GlobalData::getInstance()),
      statusUpdateTimer(new QTimer(this)),
      sliderUpdateTimer(new QTimer(this)),
      com_handler(GlobalData::getInstance()),
      controller_interface_(std::make_unique<controller::Controller>(controller::controller_data)),
      controller_data_(controller::controller_data)
{
  ui->setupUi(this);
  // cur_PDO_file_path = QCoreApplication::applicationDirPath() + "/../joint_config/pdo_using.xml";
  // cur_motion_data_file_path = QCoreApplication::applicationDirPath() + "/../trajectory_data/copy.txt";
  // config_path = QCoreApplication::applicationDirPath() + "/../config/config_device.yaml";
  config_path_ = QString::fromStdString(config::getDeviceConfig());
  loadFromYaml(config::getDeviceConfig());

  // 设置全局日志级别为 debug（输出所有级别）
  printf("spd_log_level_: %d\n", spd_log_level_);
  spdlog::set_level(static_cast<spdlog::level::level_enum>(spd_log_level_));
  spdlog::set_pattern("%^[%l]%$ %v");

  // 初始化状态表
  init_status_table();
  // 初始化滑条
  init_sliders();
  init_ident();
  // 设置定时器更新状态表
  connect(statusUpdateTimer, &QTimer::timeout, this, &MainWindow::update_status_table_time);
  statusUpdateTimer->start(100);  // 每100ms更新一次（10Hz）
  // 设置定时器更新滑条
  connect(sliderUpdateTimer, &QTimer::timeout, this, &MainWindow::update_sliders_time);
  sliderUpdateTimer->start(100);  // 每100ms更新一次（10Hz）

  // 填充轨迹文件下拉框
  populateTrajectoryFiles();
  ui->combo_trajectory_file->setEnabled(false);
  ui->serverAddressLineEdit->setVisible(false);
  ui->serverLabel->setVisible(false);
  if (is_self_encoder_)
  {
    ui->btn_saving_zero->setEnabled(false);
    ui->btn_return_to_zero->setEnabled(false);
  }
  else
  {
    ui->btn_saving_zero->setVisible(false);
  }
}

MainWindow::~MainWindow()
{
  // 当前已初始化，点击后销毁任务
  try
  {
    spdlog::info("MainWindow::~MainWindow() start");
    myRobot->taskStop();

    controller_data_.controller_end_flg = true;

    // 设置按钮为红色表示未初始化
    ui->chk_task_status->setStyleSheet("QPushButton { background-color: red; color: white; font-weight: bold; }");
    ui->chk_task_status->setText("任务已销毁");

    // 更新UI状态指示
    ui->chk_enable_status->setText("已下使能");
    ui->chk_enable_status->setStyleSheet("background-color: orange; color: black;");

    spdlog::info("机器人任务已销毁");
  } catch (const std::exception& e) { spdlog::error("销毁机器人任务时发生错误: {}", e.what()); }

  delete ui;
  spdlog::info("MainWindow::~MainWindow() finished");
}

void MainWindow::init_status_table()
{
  QTableWidget* statusTable = ui->statusTable;

  if (!statusTable) return;

  // 设置表格行列数
  statusTable->setRowCount(NUM_OF_JOINTS);
  statusTable->setColumnCount(COL_COUNT);

  // 设置表头标签
  QStringList headers;
  headers << "关节ID" << "从站ID" << "错误码" << "控制字" << "状态字" << "模式"
          << "目标位置" << "实际位置" << "实际角度" << "目标速度(rad/s)" << "实际速度(rad/s)" << "目标转矩"
          << "sensor转矩"
          << "motor转矩"
          << "抱闸状态";
  statusTable->setHorizontalHeaderLabels(headers);

  // 设置表头行为适应内容
  statusTable->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  statusTable->verticalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);

  // 初始化行标题（关节ID）
  for (int i = 0; i < NUM_OF_JOINTS; ++i)
  {
    QTableWidgetItem* item = new QTableWidgetItem(QString::number(i));
    statusTable->setVerticalHeaderItem(i, item);
  }

  // 初始化所有单元格
  for (int row = 0; row < NUM_OF_JOINTS; ++row)
  {
    for (int col = 0; col < COL_COUNT; ++col)
    {
      QTableWidgetItem* item = new QTableWidgetItem("");
      statusTable->setItem(row, col, item);
    }
  }
}

void MainWindow::update_status_table_time()
{
  QTableWidget* statusTable = ui->statusTable;

  if (!statusTable) return;

  // 获取所有关节数据
  auto allJointData = m_globalData.mid_freq.getAllJointData();

  // printf("mainwindow->update_status_table_time->tau0=%d\n",allJointData[0].torque_actual_value);

  // printf("mainwindow->update_status_table_time->tau0=%d\n",allJointData[0].torque_actual_value);

  // 更新每一行
  for (int i = 0; i < NUM_OF_JOINTS; ++i)
  {
    update_status_table_row(i, allJointData[i]);
  }

  updateIdStatus();  // fan
}

void MainWindow::update_status_table_row(int jointIndex, const GlobalData::MidFreqData::JointDataDisplay& data)
{
  QTableWidget* statusTable = ui->statusTable;

  if (!statusTable || jointIndex < 0 || jointIndex >= NUM_OF_JOINTS) return;

  statusTable->item(jointIndex, COL_JOINT_ID)->setText(QString::number(jointIndex));

  statusTable->item(jointIndex, COL_SLAVE_ID)->setText(QString::number(data.slave_id));

  statusTable->item(jointIndex, COL_ERROR_CODE)->setText(QString("0x%1").arg(data.error_code, 4, 16, QChar('0')));

  statusTable->item(jointIndex, COL_CONTROL_WORD)->setText(QString("0x%1").arg(data.control_word, 4, 16, QChar('0')));

  statusTable->item(jointIndex, COL_STATUS_WORD)->setText(QString("0x%1").arg(data.status_word, 4, 16, QChar('0')));

  statusTable->item(jointIndex, COL_MODE)->setText(QString::number(data.m_mode));

  statusTable->item(jointIndex, COL_TARGET_POSITION)->setText(QString::number(data.target_position));

  statusTable->item(jointIndex, COL_ACTUAL_POSITION)->setText(QString::number(data.position_actual_value));

  statusTable->item(jointIndex, COL_ACTUAL_DEG)->setText(QString::number(data.position_actual_value_deg));

  // 将目标速度从脉冲数每秒转换为弧度每秒
  // 一圈 = 65536 脉冲 = 2π 弧度
  double targetVelocityRadPerSec = (data.target_velocity * 2.0 * M_PI) / 65536.0;
  statusTable->item(jointIndex, COL_TARGET_VELOCITY)->setText(QString::number(targetVelocityRadPerSec, 'f', 3));

  // statusTable->item(jointIndex, COL_TARGET_VELOCITY)->setText(QString::number(data.target_velocity));
  double actualVelocityRadPerSec = (data.velocity_actual_value * 2.0 * M_PI) / 65536.0 / 101.0f;
  statusTable->item(jointIndex, COL_ACTUAL_VELOCITY)->setText(QString::number(actualVelocityRadPerSec, 'f', 3));

  statusTable->item(jointIndex, COL_TARGET_TORQUE)->setText(QString::number(data.target_torque));

  double torque_corrected = (data.torque_actual_value) / 1000.0;
  statusTable->item(jointIndex, COL_TORQUE_ACTUAL)->setText(QString::number(torque_corrected, 'f', 3));

  double torque_corrected_2 = (data.torque_motor_value) / 100.0;
  statusTable->item(jointIndex, COL_TORQUE_MOTOR)->setText(QString::number(torque_corrected_2, 'f', 3));
  // statusTable->item(jointIndex, COL_TORQUE_MOTOR)->setText(QString::number(data.torque_motor_value));

  statusTable->item(jointIndex, COL_BRAKE_CTRL)->setText(QString::number(data.brake_ctrl));

  // 根据需要添加更多列的更新
  if (jointIndex == identify_joint_idx_)
  {
    ui->id_joint_show->setText(QString(QString("关节%1").arg(jointIndex + 1)));
    ui->id_q_show->setText(QString::number(data.position_actual_value));
    ui->id_dq_show->setText(QString::number(actualVelocityRadPerSec, 'f', 3));
    ui->id_tau_show->setText(QString::number(torque_corrected, 'f', 3));
  }
}

// 初始化滑条
void MainWindow::init_sliders()
{
  // 预分配空间
  jointSliders.reserve(NUM_OF_JOINTS);
  jointLabels.reserve(NUM_OF_JOINTS);

  for (int jointId = 0; jointId < NUM_OF_JOINTS; jointId++)
  {
    // 构造滑条对象名称
    QString sliderName = QString("slider_joint%1").arg(jointId);
    QSlider* slider    = findChild<QSlider*>(sliderName);

    // 构造标签对象名称
    QString labelName = QString("label%1").arg(jointId);
    QLabel* label     = findChild<QLabel*>(labelName);

    // 添加到列表中
    jointSliders.append(slider);
    jointLabels.append(label);

    if (slider)
    {
      // 使用lambda表达式捕获jointId，避免使用objectName
      connect(slider, &QSlider::valueChanged, [this, jointId](int value) { on_slider_moved(jointId, value); });
    }

    // if (label)
    // {
    //     label->setText(QString("JOINT %1: 0").arg(jointId));
    // }
  }
}

// 更新所有滑条位置
void MainWindow::update_sliders_time()
{
  // 检查机器人是否已初始化
  if (!myRobot) return;

  // 获取所有关节数据
  auto allJointData = m_globalData.mid_freq.getAllJointData();

  // 更新每个关节对应的滑条（直接使用存储的指针）
  for (int jointId = 0; jointId < NUM_OF_JOINTS; jointId++)
  {
    // 检查索引有效性
    if (jointId >= jointSliders.size() || jointId >= jointLabels.size()) continue;

    QSlider* slider = jointSliders[jointId];
    QLabel* label   = jointLabels[jointId];

    if (!slider && !label) continue;

    const auto& jointData  = allJointData[jointId];
    int32_t actualPosition = jointData.target_position;

    if (slider && !slider->isSliderDown())  // 只在用户没有拖动滑条时更新
    {
      // 阻止信号发送，避免触发valueChanged事件
      slider->blockSignals(true);
      slider->setValue(actualPosition);
      slider->blockSignals(false);
    }

    if (label)
    {
      // 根据关节ID获取对应的部位名称
      QString jointName;
      if (jointId >= 0 && jointId <= 6) { jointName = QString("右臂 %1").arg(jointId); }
      else if (jointId >= 7 && jointId <= 13) { jointName = QString("左臂 %1").arg(jointId); }
      else if (jointId >= 14 && jointId <= 15) { jointName = QString("脖子 %1").arg(jointId); }
      else
      {
        jointName = QString("关节 %1").arg(jointId);  // 默认情况
      }

      label->setText(QString("%1: %2").arg(jointName).arg(actualPosition));
    }
  }
}

// 滑条值变化处理函数
void MainWindow::on_slider_moved(int jointId, int value)
{
  // 检查索引有效性
  if (jointId >= 0 && jointId < jointLabels.size())
  {
    QLabel* label = jointLabels[jointId];

    if (label) { label->setText(QString("JOINT %1: %2").arg(jointId).arg(value)); }
  }

  // 检查机器人是否已初始化且已使能
  if (myRobot && m_globalData.low_freq.getEnableState() == EnableState::ENABLED)
  {
    // 设置目标位置
    m_globalData.low_freq.setSliderTargetPosition(jointId, value);
    spdlog::info("Joint {} target position updated to: {}", jointId, value);
  }
}

// 任务启动
void MainWindow::on_chk_task_status_stateChanged(int arg1)
{
  // spdlog::info("configPath is {}", cur_PDO_file_path.toStdString().c_str());

  static bool isInitialized = false;

  if (!isInitialized)
  {
    // 当前未初始化，点击后进行初始化
    try
    {
      myRobot->init_devicemanager(config_path_.toStdString().c_str());

      // // 直接使用 TaskInitParams 加载配置
      // TaskInitParams params = loadTaskInitParamsFromYaml(config_path.toStdString());
      myRobot->taskInit();
      if (!is_self_encoder_)
      {
        // TODO fan 读取yaml零点
      }

      // 设置按钮为绿色表示已初始化
      ui->chk_task_status->setStyleSheet("QPushButton { background-color: green; color: white; font-weight: bold; }");
      ui->chk_task_status->setText("任务已启动");

      isInitialized = true;
      spdlog::info("机器人初始化完成");
    } catch (const std::exception& e) { spdlog::error("机器人初始化失败: {}", e.what()); }
  }
  else
  {
    // 当前已初始化，点击后销毁任务
    try
    {
      myRobot->taskStop();

      // 设置按钮为红色表示未初始化
      ui->chk_task_status->setStyleSheet("QPushButton { background-color: red; color: white; font-weight: bold; }");
      ui->chk_task_status->setText("任务已启动");

      isInitialized = false;
      spdlog::info("机器人任务已销毁");
    } catch (const std::exception& e) { spdlog::error("销毁机器人任务时发生错误: {}", e.what()); }
  }
}

// 使能
void MainWindow::on_chk_enable_status_stateChanged(int arg1)
{
  // 检查机器人是否已初始化
  if (!myRobot)
  {
    spdlog::error("Robot not initialized when trying to toggle enable trigger");
    return;
  }

  if (!is_self_encoder_ && !zero_is_read_)
  {
    auto zero = myRobot->getZeroPositionRAD();
    for (auto i = 0; i < NUM_OF_JOINTS; ++i)
    {
      controller_data_.q_zero.at(i).store(zero.at(i));
    }
    spdlog::info("zero is read for controller");
    zero_is_read_ = true;
  }

  // 获取当前使能状态
  EnableState currentState = m_globalData.low_freq.getEnableState();

  if (currentState == EnableState::DISABLED || currentState == EnableState::DISABLING)
  {
    // 检查是否有任何电机状态码为0x0000，这表示从站还没有成功响应
    const auto& jointDataArray = m_globalData.mid_freq.getAllJointData();
    bool hasZeroStatus         = false;

    for (const auto& jointData : jointDataArray)
    {
      if (jointData.status_word == 0x0000)
      {
        hasZeroStatus = true;
        break;
      }
    }

    // 如果有任何状态码是0x0000，不允许使能
    if (hasZeroStatus)
    {
      spdlog::warn("检测到有电机状态码为0x0000, 从站尚未成功响应, 不允许使能");
      ui->chk_enable_status->setCheckState(Qt::Unchecked);  // 重置复选框状态
      return;
    }

    // 当前未使能，设置为使能状态
    myRobot->resetEnableCounter();
    m_globalData.low_freq.setEnableState(EnableState::ENABLING);

    // 记录日志
    spdlog::info("Enable trigger activated");

    // 更新UI状态指示
    if (is_self_encoder_ && !zero_is_set_) { ui->btn_saving_zero->setEnabled(true); }
    if (ui->radioButton_CSP->isChecked())
    {
      controller_data_.current_mode = static_cast<controller::MODE>(controller::MODE::CSP);
    }
    if (ui->radioButton_CSV->isChecked())
    {
      controller_data_.current_mode = static_cast<controller::MODE>(controller::MODE::CSV);
    }
    if (ui->radioButton_CST->isChecked())
    {
      controller_data_.current_mode = static_cast<controller::MODE>(controller::MODE::CST);
    }
    ui->radioButton_CSP->setEnabled(false);
    ui->radioButton_CSV->setEnabled(false);
    ui->radioButton_CST->setEnabled(false);
    ui->chk_enable_status->setText("已上使能");
    ui->chk_enable_status->setStyleSheet("background-color: yellow; color: black;");
  }
  else if (currentState == EnableState::ENABLED || currentState == EnableState::ENABLING)
  {
    // 当前已使能，设置为去使能状态
    m_globalData.low_freq.setEnableState(EnableState::DISABLING);

    // 记录日志
    spdlog::info("Disable trigger activated");

    controller_data_.current_mode = static_cast<controller::MODE>(controller::MODE::IDEL);
    // 更新UI状态指示
    ui->radioButton_CSP->setEnabled(true);
    ui->radioButton_CSV->setEnabled(true);
    ui->radioButton_CST->setEnabled(true);
    ui->chk_enable_status->setText("已下使能");
    ui->chk_enable_status->setStyleSheet("background-color: orange; color: black;");
  }
}

void MainWindow::on_chk_processing_status_stateChanged(int arg1)
{
  // 检查 myCalculate 是否已初始化
  if (!myCalculate)
  {
    spdlog::error("Calculate module not initialized");
    ui->chk_processing_status->setCheckState(Qt::Unchecked);
    return;
  }

  // 检查当前计算状态
  static bool isProcessing = false;

  if (!isProcessing)
  {
    // 当前未在计算，开始计算处理
    try
    {
      myCalculate->startComputation();

      // 更新UI状态
      isProcessing = true;
      ui->chk_processing_status->setText("已启动处理");
      ui->chk_processing_status->setStyleSheet("background-color: green; color: white;");
      spdlog::info("计算处理已开始");
    } catch (const std::exception& e)
    {
      // 发生异常，重置UI状态
      isProcessing = false;
      ui->chk_processing_status->setCheckState(Qt::Unchecked);
      ui->chk_processing_status->setText("无法启动处理");
      ui->chk_processing_status->setStyleSheet("");
      spdlog::error("启动计算处理时发生异常: {}", e.what());
    }
  }
  else
  {
    // 当前正在计算，暂停计算处理
    try
    {
      // 停止处理
      m_globalData.low_freq.m_startProc_offline.store(false);

      // 更新UI状态
      isProcessing = false;
      ui->chk_processing_status->setCheckState(Qt::Unchecked);
      ui->chk_processing_status->setText("计算处理已终止");
      ui->chk_processing_status->setStyleSheet("");
      spdlog::info("计算处理已终止");
      // 重新创建计算对象以确保完全清理所有线程资源
      spdlog::info("重新创建计算对象");
      myCalculate.reset();  // 先释放旧对象
      myCalculate = std::make_unique<CalculateClass>();

      // 获取选中的文件路径
      QString selectedFilePath = ui->combo_trajectory_file->itemData(0).toString();
      QString selectedFileName = ui->combo_trajectory_file->itemText(0);
      // 使用新文件创建计算线程（但不开始计算）
      std::string trajectoryFilePath = cur_motion_data_file_path.toStdString();
      if (myCalculate->creatThreads(trajectoryFilePath))
      {
        spdlog::info("已为文件 {} 创建计算线程", selectedFileName.toStdString());
      }
      else
      {
        spdlog::error("创建计算线程失败");
      }
    } catch (const std::exception& e) { spdlog::error("暂停计算处理时发生异常: {}", e.what()); }
  }
}

void MainWindow::on_combo_trajectory_file_currentIndexChanged(int index)
{
  // 检查索引有效性
  if (index < 0 || index >= ui->combo_trajectory_file->count()) { return; }

  // 获取选中的文件路径
  QString selectedFilePath = ui->combo_trajectory_file->itemData(index).toString();
  QString selectedFileName = ui->combo_trajectory_file->itemText(index);

  // 更新当前轨迹文件路径
  cur_motion_data_file_path = selectedFilePath;

  spdlog::info("选择轨迹文件: {}", selectedFileName.toStdString());

  // 停止当前计算
  if (myCalculate)
  {
    spdlog::info("停止当前计算任务");

    // 在UI线程中处理事件，避免界面卡死
    QApplication::processEvents();

    myCalculate->stopComputation();

    // 等待一段时间确保线程完全停止（最多等待3秒）
    QElapsedTimer timer;
    timer.start();
    while (timer.elapsed() < 3000 && myCalculate->isComputing())
    {
      QApplication::processEvents();  // 处理UI事件，避免界面卡死
      QThread::msleep(10);
    }

    if (myCalculate->isComputing())
    {
      spdlog::warn("计算线程未能及时停止，强制清理");
      // 不再等待，直接重新创建对象
    }
  }

  // 重新创建计算对象以确保完全清理所有线程资源
  spdlog::info("重新创建计算对象");
  myCalculate.reset();  // 先释放旧对象
  myCalculate = std::make_unique<CalculateClass>();

  // 使用新文件创建计算线程（但不开始计算）
  std::string trajectoryFilePath = cur_motion_data_file_path.toStdString();
  if (myCalculate->creatThreads(trajectoryFilePath))
  {
    spdlog::info("已为文件 {} 创建计算线程", selectedFileName.toStdString());
  }
  else
  {
    spdlog::error("创建计算线程失败");
  }
}

void MainWindow::on_btn_return_to_zero_clicked()
{
  // 检查机器人是否已使能
  if (m_globalData.low_freq.getEnableState() != EnableState::ENABLED)
  {
    spdlog::warn("机器人未使能，无法执行回零操作");
    return;
  }

  // 直接设置回零请求标志
  m_globalData.low_freq.requestReturnToZero();
  spdlog::info("回零操作已请求");

  // 禁用 chk_processing_status 复选框，防止在回零过程中被点击
  ui->chk_processing_status->setEnabled(false);

  // 启动一个定时器，在5秒后重新启用 chk_processing_status
  QTimer::singleShot(5000, [this]() {
    ui->chk_processing_status->setEnabled(true);
    spdlog::info("chk_processing_status 已重新启用");
    m_globalData.low_freq.resetReturnToZero();
  });
}

void MainWindow::populateTrajectoryFiles()
{
  // 清空现有项
  ui->combo_trajectory_file->clear();

  // 获取轨迹数据文件夹路径
  QString trajectoryDirPath = QCoreApplication::applicationDirPath() + "/../data";
  QDir trajectoryDir(trajectoryDirPath);

  // 检查目录是否存在
  if (!trajectoryDir.exists())
  {
    spdlog::warn("轨迹数据文件夹不存在: {}", trajectoryDirPath.toStdString());
    return;
  }

  // 设置过滤器，只显示 .txt 文件
  QStringList filters;
  filters << "*.txt";
  trajectoryDir.setNameFilters(filters);

  // 获取所有 txt 文件
  QFileInfoList fileList = trajectoryDir.entryInfoList(QDir::Files, QDir::Name);

  // 添加文件到 ComboBox
  for (const QFileInfo& fileInfo : fileList)
  {
    ui->combo_trajectory_file->addItem(fileInfo.fileName(), fileInfo.absoluteFilePath());
  }

  // 如果有文件，设置默认选择
  if (!fileList.isEmpty())
  {
    // 查找当前使用的文件并设置为默认选择
    QString currentFileName = QFileInfo(cur_motion_data_file_path).fileName();
    int currentIndex        = ui->combo_trajectory_file->findText(currentFileName);
    if (currentIndex != -1) { ui->combo_trajectory_file->setCurrentIndex(currentIndex); }
    else
    {
      ui->combo_trajectory_file->setCurrentIndex(0);
    }
  }

  spdlog::info("已加载 {} 个轨迹文件到下拉框", fileList.size());
}

void MainWindow::on_speedFactorSlider_valueChanged(int value)
{
  // 将滑条值转换为速度因子 (例如: 滑条范围 1-50 对应速度因子 0.1-5.0)
  double speedFactor = static_cast<double>(value) * 0.1;

  // 直接存储到共享数据区的速度因子
  m_globalData.low_freq.m_speedFactor.store(speedFactor);

  // 更新界面显示
  ui->speedFactorLabel->setText(QString("当前速度: %1x").arg(speedFactor, 0, 'f', 1));

  spdlog::info("速度因子已设置为: {}", speedFactor);
}

void MainWindow::on_comboBoxPoseChoose_currentIndexChanged(int index)
{
  QComboBox* comboBox = qobject_cast<QComboBox*>(sender());
  if (comboBox)
  {
    int selectedIndex = comboBox->currentIndex();
    m_globalData.low_freq.m_handPose.store(selectedIndex);
  }
}

void MainWindow::on_checkBoxSineTest_stateChanged(int state)
{
  // 获取当前正弦波测试状态
  bool currentState = m_globalData.low_freq.isSinusoidalTestEnabled();

  // 切换状态
  bool newState = !currentState;

  // 设置新状态
  m_globalData.low_freq.setSinusoidalTestEnabled(newState);

  // 更新UI控件状态以匹配新状态
  if (ui->checkBoxSineTest) { ui->checkBoxSineTest->setChecked(newState); }

  spdlog::info("正弦波测试已{}", newState ? "启用" : "禁用");
}

void MainWindow::on_sliderFreq_valueChanged(int value)
{
  // 将滑条值转换为频率值 (例如: 滑条范围 1-50 对应频率 0.1-5.0 Hz)
  double frequency = static_cast<double>(value) * 0.01;

  // 存储到共享数据区的频率值
  m_globalData.low_freq.setSinusoidalFrequency(frequency);

  // 更新界面显示（如果存在标签）
  // ui->labelFreq->setText(QString("频率: %1 Hz").arg(frequency, 0, 'f', 1));

  spdlog::info("正弦波频率已设置为: {} Hz", frequency);
}

void MainWindow::on_sliderAmp_valueChanged(int value)
{
  // 将滑条值转换为幅度值 (例如: 滑条范围 1-100 对应幅度 1-100)
  double amplitude = static_cast<double>(value) * 0.01;

  // 存储到共享数据区的幅度值
  m_globalData.low_freq.setSinusoidalAmplitude(amplitude);

  // 更新界面显示（如果存在标签）
  // ui->labelAmp->setText(QString("幅度: %1").arg(amplitude, 0, 'f', 0));

  spdlog::info("正弦波幅度已设置为: {}", amplitude);
}

void MainWindow::initLogger()
{
  // 1. 设置异步模式：缓冲区大小 8192，满时丢弃旧日志（block=false）
  // 如果设置为 true，缓冲区满了会阻塞实时线程，必须设为 false！
  spdlog::init_thread_pool(8192, 1);

  // 2. 创建 logger
  auto stdout_sink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
  auto file_sink   = std::make_shared<spdlog::sinks::basic_file_sink_mt>("logs/robot.log", true);

  std::vector<spdlog::sink_ptr> sinks{stdout_sink, file_sink};

  // 关键：使用 async_factory
  auto logger = std::make_shared<spdlog::async_logger>("multi_sink", sinks.begin(), sinks.end(), spdlog::thread_pool(),
                                                       spdlog::async_overflow_policy::overrun_oldest);

  spdlog::set_default_logger(logger);
  spdlog::set_pattern("[%H:%M:%S.%f] [%^%l%$] %v");
}

void MainWindow::start_recv_data()
{
  com_handler.start();
}

// ******************** Zhang Fan Slot*******************************
void MainWindow::on_radioButton_CSP_clicked()
{
  m_globalData.low_freq.m_mode.store(OP_MODE::CSP_Mode);
  spdlog::info("模式已更改为: CSP");
}

void MainWindow::on_radioButton_CSV_clicked()
{
  m_globalData.low_freq.m_mode.store(OP_MODE::CSV_Mode);
  spdlog::info("模式已更改为: CSV");
}

void MainWindow::on_radioButton_CST_clicked()
{
  m_globalData.low_freq.m_mode.store(OP_MODE::CST_Mode);
  spdlog::info("模式已更改为: CST");
}

void MainWindow::on_checkBoxTorque_stateChanged(int state)
{
  // 当其他CST程序运行时，不允许使能
  constexpr int this_cst_idx = 1;
  if (!checkCstStatus(this_cst_idx)) { return; }
  // 获取当前测试状态
  bool currentState = m_globalData.low_freq.m_torqueTestEnabled.load();

  // 切换状态
  bool newState = !currentState;

  // 设置新状态
  m_globalData.low_freq.m_torqueTestEnabled.store(newState);

  // 更新UI控件状态以匹配新状态
  if (ui->checkBoxTorque) { ui->checkBoxTorque->setChecked(newState); }

  spdlog::info("力矩测试已{}", newState ? "启用" : "禁用");
}

void MainWindow::on_sliderTorque_valueChanged(int value)
{
  updateSliderTorque(0, value);
}

void MainWindow::on_sliderTorque_2_valueChanged(int value)
{
  updateSliderTorque(1, value);
}

void MainWindow::on_sliderTorque_3_valueChanged(int value)
{
  updateSliderTorque(2, value);
}

void MainWindow::on_sliderTorque_4_valueChanged(int value)
{
  updateSliderTorque(3, value);
}

void MainWindow::on_sliderTorque_5_valueChanged(int value)
{
  updateSliderTorque(4, value);
}

void MainWindow::on_sliderTorque_6_valueChanged(int value)
{
  updateSliderTorque(5, value);
}

void MainWindow::on_sliderTorque_7_valueChanged(int value)
{
  updateSliderTorque(6, value);
}

void MainWindow::on_id_update_clicked()
{
  // printf("on_id_update_clicked\n");
  updateControllerParam();
}

void MainWindow::on_id_drag_en_stateChanged(int arg1)
{
  // 当其他CST程序运行时，不允许使能
  constexpr int this_cst_idx = 2;
  if (!checkCstStatus(this_cst_idx)) { return; }

  auto& g    = controller::controller_data;
  bool state = ui->id_drag_en->isChecked();
  g.zero_force_drag_enable.store(state);

  if (state)
  {
    ui->id_gq_en->setEnabled(true);
    ui->id_tauf_en->setEnabled(true);
    ui->id_ic_en->setEnabled(true);
  }
  else
  {
    ui->id_gq_en->setEnabled(false);
    ui->id_tauf_en->setEnabled(false);
    ui->id_ic_en->setEnabled(false);
    ui->id_gq_en->setChecked(false);
    ui->id_tauf_en->setChecked(false);
    ui->id_ic_en->setChecked(false);
    int write_idx = 1 - g.current_control_cmd.load();

    g.current_control_cmd.store(write_idx);
  }

  // if (!zero_force_controller->enableController(state))
  // {
  //   printf("\n\033[1;31mzero_force_controller->enableController返回false\033[0m\n");
  //   throw;
  // }

  spdlog::info("零力拖动使能状态:{}", state);
}

void MainWindow::on_id_run_sin_clicked()
{
  // 当其他CST程序运行时，不允许使能
  constexpr int this_cst_idx = 3;
  if (!checkCstStatus(this_cst_idx)) { return; }
  const double amp  = ui->id_input_amp->text().toDouble();
  const double freq = ui->id_input_freq->text().toDouble();
  const int joint_idx = ui->id_input_test_joint->text().toInt();

  controller_data_.cst_test_joint.store(joint_idx);
  controller_data_.cst_test_amp.store(amp);
  controller_data_.cst_test_freq.store(freq);
  controller_data_.cst_test_enable.store(true);
}

void MainWindow::on_id_gq_en_stateChanged(int arg1)
{
  bool state = ui->id_gq_en->isChecked();

  if (state) { changeGravityParamInputStauts(false); }
  else
  {
    changeGravityParamInputStauts(true);
  }

  // zero_force_controller->enableGravityCompensator(state);
  controller_data_.gravity_compensator_enable.store(state);
  printf("重力补偿使能状态:%d\n", state);
}

void MainWindow::on_id_tauf_en_stateChanged(int arg1)
{
  bool state = ui->id_tauf_en->isChecked();
  if (state) { changeFcInputStatus(false); }
  else
  {
    changeFcInputStatus(true);
  }

  controller_data_.friction_compensator_enable.store(state);

  printf("摩擦力补偿使能状态:%d\n", state);
}

void MainWindow::on_id_ic_en_stateChanged(int arg1)
{
  bool state = ui->id_ic_en->isChecked();

  controller_data_.impedance_enable.store(state);

  spdlog::info("关节阻抗使能状态:{}", state);
}

void MainWindow::on_id_cic_en_stateChanged(int arg1)
{
  bool state = ui->id_cic_en->isChecked();

  controller_data_.cartesian_impedance_enable.store(state);

  spdlog::info("笛卡尔阻抗使能状态:{}", state);
}

void MainWindow::on_id_run_clicked()
{
  if (m_globalData.low_freq.m_mode != OP_MODE::CSV_Mode)
  {
    printf("\n\033[31mNOT CSV MODE!\033[0m\n");
    return;
  }

  std::array<bool, 7> btn_id_status;
  btn_id_status.at(0) = ui->id_j1->isChecked();
  btn_id_status.at(1) = ui->id_j2->isChecked();
  btn_id_status.at(2) = ui->id_j3->isChecked();
  btn_id_status.at(3) = ui->id_j4->isChecked();
  btn_id_status.at(4) = ui->id_j5->isChecked();
  btn_id_status.at(5) = ui->id_j6->isChecked();
  btn_id_status.at(6) = ui->id_j7->isChecked();

  identify_joint_idx_ = 0;
  for (const bool& i : btn_id_status)
  {
    if (i == false)
    {
      identify_joint_idx_++;
      continue;
    }
    break;
  }

  auto set_ui = [this](bool cmd) {
    ui->id_j1->setEnabled(cmd);
    ui->id_j2->setEnabled(cmd);
    ui->id_j3->setEnabled(cmd);
    ui->id_j4->setEnabled(cmd);
    ui->id_run->setEnabled(cmd);
    ui->id_csv->setEnabled(cmd);
    printf("\nset_ui\n");
  };

  set_ui(false);

  bool csv_checked = ui->id_csv->isChecked();
  QtConcurrent::run([this, btn_id_status, csv_checked, set_ui]() {
    controller::Identifier id(btn_id_status, csv_checked);
    id.run();
    set_ui(true);
  });
}

void MainWindow::on_btn_saving_zero_clicked()
{
  auto& g     = controller::controller_data;
  auto q_zero = g.data_buffers[g.current_data_buffer.load()].q;

  printf("q_zero:");
  for (int i = 0; i < NUM_OF_JOINTS; ++i)
  {
    g.q_zero.at(i).store(q_zero.at(i));
    printf("%.3f ", q_zero.at(i));
  }
  printf("\n");

  myRobot->saveZeroPosition();

  zero_is_set_ = true;

  spdlog::info("\033[1;33mq_zero saving sucess!\033[0m");
  ui->btn_saving_zero->setEnabled(false);
  ui->btn_return_to_zero->setEnabled(true);
}

void MainWindow::on_id_pos_save_clicked()
{
  if (NUM_OF_JOINTS != 7)
  {
    printf("\n\033[31mon_id_pos_save_clicked: NUM_OF_JOINTS != 7\033[0m\n");
    return;
  }

  auto& g     = controller::controller_data;
  auto q_save = g.data_buffers[g.current_data_buffer.load()].q;

  ui->id_pos_save_show->setText(QString::number(q_save.at(0), 'f', 2));
  ui->id_pos_save_show_2->setText(QString::number(q_save.at(1), 'f', 2));
  ui->id_pos_save_show_3->setText(QString::number(q_save.at(2), 'f', 2));
  ui->id_pos_save_show_4->setText(QString::number(q_save.at(3), 'f', 2));
  ui->id_pos_save_show_5->setText(QString::number(q_save.at(4), 'f', 2));
  ui->id_pos_save_show_6->setText(QString::number(q_save.at(5), 'f', 2));
  ui->id_pos_save_show_7->setText(QString::number(q_save.at(6), 'f', 2));

  for (int i = 0; i < NUM_OF_JOINTS; ++i)
  {
    g.q_save.at(i).store(q_save.at(i));
  }

  // printf("\n\033[33mq saving sucess!\033[0m\n");
}

// ******************** Zhang Fan Function***************************
void MainWindow::closeEvent(QCloseEvent* event)
{
  if (canClose()) { event->accept(); }
  else
  {
    QMessageBox::warning(this, "WARNING", "请先返回零点");
    event->ignore();
  }
}

bool MainWindow::canClose()
{
  if (!is_self_encoder_) { return true; }
  if (!zero_is_set_) { return true; }

  bool is_return_to_zero = false;
  auto& g                = controller::controller_data;

  auto q_now = g.data_buffers[g.current_data_buffer.load()].q;
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    auto q_zero_i = g.q_zero.at(i).load();
    auto q_now_i  = q_now.at(i);
    bool equal    = std::fabs(q_zero_i - q_now_i) < 0.1;
    if (!equal) { return false; }
  }
  return true;
}

void MainWindow::init_ident()
{
  printf("\nMainWindow::init_ident()\n");
  ui->id_j5->setEnabled(false);
  ui->id_j6->setEnabled(false);
  ui->id_j7->setEnabled(false);

  ui->id_j1->setChecked(true);
  ui->id_csv->setChecked(true);

  ui->id_gq_en->setEnabled(false);
  ui->id_tauf_en->setEnabled(false);
  ui->id_ic_en->setEnabled(false);

  ui->id_fc->setValidator(new QDoubleValidator(this));
  ui->id_ag->setValidator(new QDoubleValidator(this));
  ui->id_pout->setValidator(new QDoubleValidator(this));

  ui->id_pout->setText(QString::number(1.63, 'f', 3));

  ui->id_ag->setText(QString::number(0, 'f', 2));
  ui->id_ag2->setText(QString::number(7.28, 'f', 2));
  ui->id_ag3->setText(QString::number(0, 'f', 2));
  ui->id_ag4->setText(QString::number(2.03, 'f', 2));
  ui->id_ag5->setText(QString::number(0, 'f', 2));
  ui->id_ag6->setText(QString::number(0.15, 'f', 2));
  ui->id_ag7->setText(QString::number(0.14, 'f', 2));  // with hand:0.78, without hand:0.14

  ui->id_rx->setText(QString::number(0, 'f', 2));
  ui->id_rx_2->setText(QString::number(0.04, 'f', 2));
  ui->id_rx_3->setText(QString::number(0, 'f', 2));
  ui->id_rx_4->setText(QString::number(0.11, 'f', 2));
  ui->id_rx_5->setText(QString::number(0, 'f', 2));
  ui->id_rx_6->setText(QString::number(0.02, 'f', 2));
  ui->id_rx_7->setText(QString::number(0.22, 'f', 2));

  ui->id_fc->setText(QString::number(4.5, 'f', 1));
  ui->id_fc2->setText(QString::number(4.0, 'f', 1));
  ui->id_fc3->setText(QString::number(4.0, 'f', 1));
  ui->id_fc4->setText(QString::number(4.0, 'f', 1));
  ui->id_fc5->setText(QString::number(0.0, 'f', 1));
  ui->id_fc6->setText(QString::number(0.0, 'f', 1));
  ui->id_fc7->setText(QString::number(0.0, 'f', 1));

  ui->id_41->setText(QString::number(100));
  ui->id_42->setText(QString::number(100));
  ui->id_43->setText(QString::number(0));
  ui->id_44->setText(QString::number(0));
  ui->id_45->setText(QString::number(0));
  ui->id_46->setText(QString::number(0));
  ui->id_47->setText(QString::number(0));

  ui->id_51->setText(QString::number(20));
  ui->id_52->setText(QString::number(20));
  ui->id_53->setText(QString::number(0));
  ui->id_54->setText(QString::number(0));
  ui->id_55->setText(QString::number(0));
  ui->id_56->setText(QString::number(0));
  ui->id_57->setText(QString::number(0));

  ui->id_input_amp->setText(QString::number(5));
  ui->id_input_freq->setText(QString::number(0.14, 'f', 2));

  updateControllerParam();
}

void MainWindow::updateIdStatus()
{
  using namespace controller;

  auto& g = controller_data_.tau_gravity;
  ui->id_gq_show->setText(QString::number(g.at(0).load(), 'f', 3));
  ui->id_gq_show_2->setText(QString::number(g.at(1).load(), 'f', 3));
  ui->id_gq_show_3->setText(QString::number(g.at(2).load(), 'f', 3));
  ui->id_gq_show_4->setText(QString::number(g.at(3).load(), 'f', 3));
  ui->id_gq_show_5->setText(QString::number(g.at(4).load(), 'f', 3));
  ui->id_gq_show_6->setText(QString::number(g.at(5).load(), 'f', 3));
  ui->id_gq_show_7->setText(QString::number(g.at(6).load(), 'f', 3));

  auto& f = controller_data_.tau_friction;
  ui->id_tauf_show->setText(QString::number(f.at(0).load(), 'f', 3));
  ui->id_tauf_show_2->setText(QString::number(f.at(1).load(), 'f', 3));
  ui->id_tauf_show_3->setText(QString::number(f.at(2).load(), 'f', 3));
  ui->id_tauf_show_4->setText(QString::number(f.at(3).load(), 'f', 3));
  ui->id_tauf_show_5->setText(QString::number(f.at(4).load(), 'f', 3));
  ui->id_tauf_show_6->setText(QString::number(f.at(5).load(), 'f', 3));
  ui->id_tauf_show_7->setText(QString::number(f.at(6).load(), 'f', 3));

  auto tau_cmd = controller_data_.control_cmd[controller_data_.current_control_cmd.load()].tau_cmd;
  ui->id_tauout_show->setText(QString::number(tau_cmd.at(0), 'f', 3));
  ui->id_tauout_show_2->setText(QString::number(tau_cmd.at(1), 'f', 3));
  ui->id_tauout_show_3->setText(QString::number(tau_cmd.at(2), 'f', 3));
  ui->id_tauout_show_4->setText(QString::number(tau_cmd.at(3), 'f', 3));
  ui->id_tauout_show_5->setText(QString::number(tau_cmd.at(4), 'f', 3));
  ui->id_tauout_show_6->setText(QString::number(tau_cmd.at(5), 'f', 3));
  ui->id_tauout_show_7->setText(QString::number(tau_cmd.at(6), 'f', 3));
}

void MainWindow::changeFcInputStatus(bool status)
{
  ui->id_fc->setEnabled(status);
  ui->id_fc2->setEnabled(status);
  ui->id_fc3->setEnabled(status);
  ui->id_fc4->setEnabled(status);
  ui->id_fc5->setEnabled(status);
  ui->id_fc6->setEnabled(status);
  ui->id_fc7->setEnabled(status);
}

void MainWindow::changeGravityParamInputStauts(bool status)
{
  ui->id_ag->setEnabled(status);
  ui->id_rx->setEnabled(status);

  ui->id_ag2->setEnabled(status);
  ui->id_rx_2->setEnabled(status);

  ui->id_ag3->setEnabled(status);
  ui->id_rx_3->setEnabled(status);

  ui->id_ag4->setEnabled(status);
  ui->id_rx_4->setEnabled(status);

  ui->id_ag5->setEnabled(status);
  ui->id_rx_5->setEnabled(status);

  ui->id_ag6->setEnabled(status);
  ui->id_rx_6->setEnabled(status);

  ui->id_ag7->setEnabled(status);
  ui->id_rx_7->setEnabled(status);
}

void MainWindow::updateSliderTorque(int32_t joint, int value)
{
  // 将滑条值转换为力矩值 (例如: 滑条范围 1-100 对应力矩 0.1-10)
  double torque = static_cast<double>(value) * 0.1;

  // 存储到共享数据区的力矩值
  m_globalData.low_freq.m_torqueValue.at(joint).store(torque);

  // 更新界面显示（如果存在标签）
  // ui->labelAmp->setText(QString("幅度: %1").arg(amplitude, 0, 'f', 0));

  spdlog::info("关节{}力矩幅度已设置为: {}", joint, torque);
}

void MainWindow::updateControllerParam()
{
  // printf("MainWindow::updateControllerParam()\n");
  if (!ui->id_drag_en->isChecked())
  {
    // zero_force_controller->p_out_.at(0).store(ui->id_pout->text().toDouble());
  }
  if (!ui->id_gq_en->isChecked())
  {
    controller_data_.m.at(0).store(ui->id_ag->text().toDouble());
    controller_data_.m.at(1).store(ui->id_ag2->text().toDouble());
    controller_data_.m.at(2).store(ui->id_ag3->text().toDouble());
    controller_data_.m.at(3).store(ui->id_ag4->text().toDouble());
    controller_data_.m.at(4).store(ui->id_ag5->text().toDouble());
    controller_data_.m.at(5).store(ui->id_ag6->text().toDouble());
    controller_data_.m.at(6).store(ui->id_ag7->text().toDouble());

    controller_data_.r_x.at(0).store(ui->id_rx->text().toDouble());
    controller_data_.r_x.at(1).store(ui->id_rx_2->text().toDouble());
    controller_data_.r_x.at(2).store(ui->id_rx_3->text().toDouble());
    controller_data_.r_x.at(3).store(ui->id_rx_4->text().toDouble());
    controller_data_.r_x.at(4).store(ui->id_rx_5->text().toDouble());
    controller_data_.r_x.at(5).store(ui->id_rx_6->text().toDouble());
    controller_data_.r_x.at(6).store(ui->id_rx_7->text().toDouble());
  }
  if (!ui->id_tauf_en->isChecked())
  {
    controller_data_.fc.at(0).store(ui->id_fc->text().toDouble());
    controller_data_.fc.at(1).store(ui->id_fc2->text().toDouble());
    controller_data_.fc.at(2).store(ui->id_fc3->text().toDouble());
    controller_data_.fc.at(3).store(ui->id_fc4->text().toDouble());
    controller_data_.fc.at(4).store(ui->id_fc5->text().toDouble());
    controller_data_.fc.at(5).store(ui->id_fc6->text().toDouble());
    controller_data_.fc.at(6).store(ui->id_fc7->text().toDouble());
  }
  controller_data_.k_gains.at(0).store(ui->id_41->text().toDouble());
  controller_data_.k_gains.at(1).store(ui->id_42->text().toDouble());
  controller_data_.k_gains.at(2).store(ui->id_43->text().toDouble());
  controller_data_.k_gains.at(3).store(ui->id_44->text().toDouble());
  controller_data_.k_gains.at(4).store(ui->id_45->text().toDouble());
  controller_data_.k_gains.at(5).store(ui->id_46->text().toDouble());
  controller_data_.k_gains.at(6).store(ui->id_47->text().toDouble());

  controller_data_.d_gains.at(0).store(ui->id_51->text().toDouble());
  controller_data_.d_gains.at(1).store(ui->id_52->text().toDouble());
  controller_data_.d_gains.at(2).store(ui->id_53->text().toDouble());
  controller_data_.d_gains.at(3).store(ui->id_54->text().toDouble());
  controller_data_.d_gains.at(4).store(ui->id_55->text().toDouble());
  controller_data_.d_gains.at(5).store(ui->id_56->text().toDouble());
  controller_data_.d_gains.at(6).store(ui->id_57->text().toDouble());
}

bool MainWindow::checkCstStatus(int this_idx)
{
  auto& g = controller::controller_data;
  auto s  = g.cst_enable_status_.load();
  if (s != 0 && s != this_idx)
  {
    printf("\n\033[1;31m无法使能, 当前CST程序(%d)运行中\033[0m\n", s);
    return false;
  }
  else if (s == 0) { g.cst_enable_status_.store(this_idx); }
  else if (s == this_idx) { g.cst_enable_status_.store(0); }
  return true;
}

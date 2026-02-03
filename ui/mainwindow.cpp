#include "mainwindow.h"

#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QMessageBox>
#include <QThread>
#include <QtConcurrent/QtConcurrentRun>
#include <csignal>

#include "./ui_mainwindow.h"
#include "config/get_config.hpp"
#include "spdlog/async.h"
#include "spdlog/sinks/basic_file_sink.h"
#include "spdlog/sinks/stdout_color_sinks.h"

static std::atomic<HumanoidRobot*> robot_stop_ptr{nullptr};
static std::atomic_flag signal_processed = ATOMIC_FLAG_INIT;

static void stop(int sig)
{
  // 使用原子标志避免重复处理同一信号
  if (signal_processed.test_and_set()) { return; }

  // 尽量只使用异步信号安全的函数
  // 这里我们只是设置标志，在主循环中处理实际的清理工作
  HumanoidRobot* robot = robot_stop_ptr.load();
  if (robot) { robot->taskStop(); }
  spdlog::info("已停止任务");
  // 对于致命信号，直接退出
  if (sig == SIGSEGV || sig == SIGABRT || sig == SIGFPE || sig == SIGBUS || sig == SIGILL)
  {
    _exit(EXIT_FAILURE);
  }
  if (sig == SIGSEGV || sig == SIGABRT || sig == SIGFPE || sig == SIGBUS || sig == SIGILL)
  {
    _exit(EXIT_FAILURE);
  }
}

// mainwindow.cpp
MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent),
      ui(new Ui::MainWindow),
      m_globalData(GlobalData::getInstance()),
      statusUpdateTimer(new QTimer(this)),
      sliderUpdateTimer(new QTimer(this)),
      com_handler(GlobalData::getInstance()),
      myRobot(std::make_unique<HumanoidRobot>(controller_data_.hr_data)),  // 创建智能指针
      controller_interface_(std::make_unique<controller::Controller>(controller_data_))
{
  ui->setupUi(this);
  // config_path_ = QString::fromStdString(config::getDeviceConfig());
  loadFromYaml(config::getDeviceConfig());

  // 设置全局日志级别为 debug（输出所有级别）
  spdlog::set_level(static_cast<spdlog::level::level_enum>(spd_log_level_));
  spdlog::set_pattern("%^[%l]%$ %v");

  // 初始化状态表
  init_status_table();
  // 初始化滑条
  init_sliders();
    initLogger();
  if (MAX_NUM_OF_JOINTS == 7) { init_ident(); }

  // 设置定时器更新状态表
  connect(statusUpdateTimer, &QTimer::timeout, this, &MainWindow::update_status_table_time);
  statusUpdateTimer->start(100);  // 每100ms更新一次（10Hz）
  // 设置定时器更新滑条
  connect(sliderUpdateTimer, &QTimer::timeout, this, &MainWindow::update_sliders_time);
  sliderUpdateTimer->start(100);  // 每100ms更新一次（10Hz）

  // 填充轨迹文件下拉框
  populateTrajectoryFiles();
  ui->combo_trajectory_file->setEnabled(false);
  if (is_self_encoder_)
  {
    ui->btn_saving_zero->setEnabled(false);
    ui->btn_return_to_zero->setEnabled(false);
  }
  else
  {
    ui->btn_saving_zero->setVisible(false);
  }

  // --- 1. 连接 RadioButtons ---
  // 将三个按钮的 toggled 信号连接到同一个槽函数，方便管理
  // connect(ui->on_filter_none, &QRadioButton::toggled, this, &MainWindow::on_filter_type_toggled);
  // connect(ui->on_filter_low_pass, &QRadioButton::toggled, this, &MainWindow::on_filter_type_toggled);
  // connect(ui->on_filter_one_euro, &QRadioButton::toggled, this, &MainWindow::on_filter_type_toggled);

  // --- 2. 连接 SpinBoxes ---
  // 使用 QDoubleSpinBox::valueChanged(double) 重载版本
  // connect(ui->filter_param_cutoff, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
  //         &MainWindow::on_filter_params_changed);
  // connect(ui->filter_param_beta, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
  //         &MainWindow::on_filter_params_changed);

  // --- 3. 初始化 UI 状态 ---
  // 默认选中低通 (与 GlobalData 默认值一致)
  // ui->on_filter_low_pass->setChecked(true);
  // 触发一次逻辑以设置 SpinBox 的禁用状态
  on_filter_type_toggled(true);
}

MainWindow::~MainWindow()
{
  delete ui;
  spdlog::info("MainWindow destroyed.");
}

void MainWindow::init_status_table()
{
  QTableWidget* statusTable = ui->statusTable;

  if (!statusTable) return;

  // 设置表格行列数
  statusTable->setRowCount(MAX_NUM_OF_JOINTS);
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
  for (int i = 0; i < MAX_NUM_OF_JOINTS; ++i)
  {
    QTableWidgetItem* item = new QTableWidgetItem(QString::number(i));
    statusTable->setVerticalHeaderItem(i, item);
  }

  // 初始化所有单元格
  for (int row = 0; row < MAX_NUM_OF_JOINTS; ++row)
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
  for (int i = 0; i < MAX_NUM_OF_JOINTS; ++i)
  {
    update_status_table_row(i, allJointData[i]);
  }

  if (MAX_NUM_OF_JOINTS == 7)
  {
    updateIdStatus();  // fan
  }
}

void MainWindow::update_status_table_row(int jointIndex,
                                         const GlobalData::MidFreqData::JointDataDisplay& data)
void MainWindow::update_status_table_row(int jointIndex,
                                         const GlobalData::MidFreqData::JointDataDisplay& data)
{
  QTableWidget* statusTable = ui->statusTable;

  if (!statusTable || jointIndex < 0 || jointIndex >= MAX_NUM_OF_JOINTS) return;

  statusTable->item(jointIndex, COL_JOINT_ID)->setText(QString::number(jointIndex));

  statusTable->item(jointIndex, COL_SLAVE_ID)->setText(QString::number(data.slave_id));

  statusTable->item(jointIndex, COL_ERROR_CODE)
      ->setText(QString("0x%1").arg(data.error_code, 4, 16, QChar('0')));
  statusTable->item(jointIndex, COL_ERROR_CODE)
      ->setText(QString("0x%1").arg(data.error_code, 4, 16, QChar('0')));

  statusTable->item(jointIndex, COL_CONTROL_WORD)
      ->setText(QString("0x%1").arg(data.control_word, 4, 16, QChar('0')));
  statusTable->item(jointIndex, COL_CONTROL_WORD)
      ->setText(QString("0x%1").arg(data.control_word, 4, 16, QChar('0')));

  statusTable->item(jointIndex, COL_STATUS_WORD)
      ->setText(QString("0x%1").arg(data.status_word, 4, 16, QChar('0')));
  statusTable->item(jointIndex, COL_STATUS_WORD)
      ->setText(QString("0x%1").arg(data.status_word, 4, 16, QChar('0')));

  statusTable->item(jointIndex, COL_MODE)->setText(QString::number(data.m_mode));

  statusTable->item(jointIndex, COL_TARGET_POSITION)->setText(QString::number(data.target_position));

  statusTable->item(jointIndex, COL_ACTUAL_POSITION)->setText(QString::number(data.position_actual_value));

  statusTable->item(jointIndex, COL_ACTUAL_DEG)->setText(QString::number(data.position_actual_value_deg));

  // 将目标速度从脉冲数每秒转换为弧度每秒
  // 一圈 = 65536 脉冲 = 2π 弧度
  double targetVelocityRadPerSec = (data.target_velocity * 2.0 * M_PI) / 65536.0;
  statusTable->item(jointIndex, COL_TARGET_VELOCITY)
      ->setText(QString::number(targetVelocityRadPerSec, 'f', 3));
  statusTable->item(jointIndex, COL_TARGET_VELOCITY)
      ->setText(QString::number(targetVelocityRadPerSec, 'f', 3));

  // statusTable->item(jointIndex, COL_TARGET_VELOCITY)->setText(QString::number(data.target_velocity));
  double actualVelocityRadPerSec = (data.velocity_actual_value * 2.0 * M_PI) / 65536.0 / 101.0f;
  statusTable->item(jointIndex, COL_ACTUAL_VELOCITY)
      ->setText(QString::number(actualVelocityRadPerSec, 'f', 3));
  statusTable->item(jointIndex, COL_ACTUAL_VELOCITY)
      ->setText(QString::number(actualVelocityRadPerSec, 'f', 3));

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
  jointSliders.reserve(MAX_NUM_OF_JOINTS);
  jointLabels.reserve(MAX_NUM_OF_JOINTS);

  for (int jointId = 0; jointId < MAX_NUM_OF_JOINTS; jointId++)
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
      connect(slider, &QSlider::valueChanged,
              [this, jointId](int value) { on_slider_moved(jointId, value); });
      connect(slider, &QSlider::valueChanged,
              [this, jointId](int value) { on_slider_moved(jointId, value); });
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
  for (int jointId = 0; jointId < MAX_NUM_OF_JOINTS; jointId++)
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

void MainWindow::on_chk_task_status_stateChanged(int arg1)
{
  if (!myRobot) return;

  // 使用底层真实状态，而不是静态变量
  bool currentlyRunning = myRobot->isRunning();

  // 用户希望开启 (Checkbox Checked) 但当前没运行
  if (arg1 == Qt::Checked && !currentlyRunning)
  {
    try
    {
      spdlog::info("正在启动机器人任务...");

      // 初始化逻辑
      myRobot->init_devicemanager(config::getDeviceConfig());
      myRobot->taskInit();

      // UI 更新
      ui->chk_task_status->setStyleSheet(
          "QPushButton { background-color: green; color: white; font-weight: bold; }");
      ui->chk_task_status->setText("任务已启动");
      spdlog::info("机器人初始化及任务启动完成");
    } catch (const std::exception& e)
    {
      spdlog::error("机器人启动失败: {}", e.what());
      // 启动失败，强制回退 UI 状态
      ui->chk_task_status->blockSignals(true);
      ui->chk_task_status->setCheckState(Qt::Unchecked);
      ui->chk_task_status->blockSignals(false);
    }
  }
  // 用户希望停止 (Checkbox Unchecked) 且当前正在运行
  else if (arg1 == Qt::Unchecked && currentlyRunning)
  {
    try
    {
      spdlog::info("正在停止机器人任务...");
      myRobot->taskStop();

      // UI 更新
      ui->chk_task_status->setStyleSheet(
          "QPushButton { background-color: red; color: white; font-weight: bold; }");
      ui->chk_task_status->setText("任务已停止");  // 既然停止了，文案也改一下比较好

      // 联动：任务停止后，使能状态UI也应该重置
      ui->chk_enable_status->setText("已下使能");
      ui->chk_enable_status->setStyleSheet("background-color: orange; color: black;");
      ui->chk_enable_status->blockSignals(true);
      ui->chk_enable_status->setCheckState(Qt::Unchecked);
      ui->chk_enable_status->blockSignals(false);

    } catch (const std::exception& e) { spdlog::error("停止任务时发生错误: {}", e.what()); }
  }
}

OP_MODE MainWindow::getSelectedModeFromUI()
{
  if (ui->radioButton_CSP->isChecked()) return OP_MODE::CSP_Mode;
  if (ui->radioButton_CSV->isChecked()) return OP_MODE::CSV_Mode;
  if (ui->radioButton_CST->isChecked()) return OP_MODE::CST_Mode;
  if (ui->radioButton_Homing->isChecked()) return OP_MODE::Homing;

  // 默认返回 CSP 或者报错
  return OP_MODE::CSP_Mode;
}
// 重构后的使能触发槽函数
void MainWindow::on_chk_enable_status_stateChanged(int arg1)
{
  if (!myRobot) return;

  bool userWantsEnable = (arg1 == Qt::Checked);

  if (userWantsEnable)
  {
    // === 1. 决定模式 ===
    OP_MODE targetMode = getSelectedModeFromUI();

    // === 2. 带参数请求使能 ===
    bool success = myRobot->requestEnable(targetMode);

    if (!success)
    {
      // 失败回滚 UI
      ui->chk_enable_status->blockSignals(true);
      ui->chk_enable_status->setCheckState(Qt::Unchecked);
      ui->chk_enable_status->blockSignals(false);
    }
    else
    {
      // 成功：锁定模式选择按钮，防止运行中切换模式导致危险
      ui->radioButton_CSP->setEnabled(false);
      ui->radioButton_CSV->setEnabled(false);
      ui->radioButton_CST->setEnabled(false);
      ui->radioButton_Homing->setEnabled(false);

      ui->chk_enable_status->setText("正在使能...");
      ui->chk_enable_status->setStyleSheet("background-color: green; color: white;");
    }
  }
  else
  {
    // === 请求下使能 ===
    myRobot->requestDisable();

    // UI 恢复
    // controller_data_.current_mode = static_cast<controller::MODE>(controller::MODE::IDEL);

    // 解锁模式选择按钮
    ui->radioButton_CSP->setEnabled(true);
    ui->radioButton_CSV->setEnabled(true);
    ui->radioButton_CST->setEnabled(true);
    ui->radioButton_Homing->setEnabled(true);

    ui->chk_enable_status->setText("已下使能");
    ui->chk_enable_status->setStyleSheet("background-color: orange; color: black;");
  }
}
// ------------------------------------------------------------------------------------------------
// 1. 离线模式 (Offline)
// ------------------------------------------------------------------------------------------------
void MainWindow::on_chk_processing_status_offline_stateChanged(int arg1)
{
  if (arg1 == Qt::Checked)
  {
    // === A. 互斥处理 (取消其他两个在线勾选) ===
    ui->chk_processing_status_online->blockSignals(true);
    ui->chk_processing_status_online->setChecked(false);
    ui->chk_processing_status_online->setText("在线模式(旧)");  // 恢复原始文本
    ui->chk_processing_status_online->setStyleSheet("");
    ui->chk_processing_status_online->blockSignals(false);

    ui->chk_processing_status_online_sw->blockSignals(true);
    ui->chk_processing_status_online_sw->setChecked(false);
    ui->chk_processing_status_online_sw->setText("在线模式(新)");
    ui->chk_processing_status_online_sw->setStyleSheet("");
    ui->chk_processing_status_online_sw->blockSignals(false);

    // === B. 资源重置 ===
    m_calculate.reset();  // 停止旧线程并释放内存

    // === C. 参数检查 ===
    std::string filePath = cur_motion_data_file_path.toStdString();
    if (filePath.empty())
    {
      spdlog::warn("离线模式启动失败：文件路径为空！");
      // 恢复勾选状态
      ui->chk_processing_status_offline->blockSignals(true);
      ui->chk_processing_status_offline->setChecked(false);
      ui->chk_processing_status_offline->blockSignals(false);
      return;
    }

    // === D. 启动新任务 (Mode 0) ===
    m_calculate = std::make_unique<CalculateClass>();
    m_calculate->startOffline(filePath);

    // === E. UI 状态更新 ===
    ui->chk_processing_status_offline->setText("离线运行中...");
    ui->chk_processing_status_offline->setStyleSheet("background-color: green; color: white;");
    spdlog::info("模式启动: [离线文件回放]");
  }
  else
  {
    // === 停止任务 ===
    m_calculate.reset();
    m_globalData.clearBodyBatchData();
    ui->chk_processing_status_offline->setText("离线模式");
    ui->chk_processing_status_offline->setStyleSheet("");
    spdlog::info("模式停止: [离线文件回放]");
  }
}

// ------------------------------------------------------------------------------------------------
// 2. 在线模式 - 旧版 (Online Legacy, Batch=4)
// ------------------------------------------------------------------------------------------------
void MainWindow::on_chk_processing_status_online_stateChanged(int arg1)
{
  if (arg1 == Qt::Checked)
  {
    // === A. 互斥处理 ===
    ui->chk_processing_status_offline->blockSignals(true);
    ui->chk_processing_status_offline->setChecked(false);
    ui->chk_processing_status_offline->setText("离线模式");
    ui->chk_processing_status_offline->setStyleSheet("");
    ui->chk_processing_status_offline->blockSignals(false);

    ui->chk_processing_status_online_sw->blockSignals(true);
    ui->chk_processing_status_online_sw->setChecked(false);
    ui->chk_processing_status_online_sw->setText("在线模式(新)");
    ui->chk_processing_status_online_sw->setStyleSheet("");
    ui->chk_processing_status_online_sw->blockSignals(false);

    // === B. 资源重置 ===
    m_calculate.reset();

    // === C. 启动新任务 (Mode 1) ===
    m_calculate = std::make_unique<CalculateClass>();
    // 假设 startOnline() 默认启动旧版，或者你可以传入参数 m_calculate->startOnline(1);
    m_calculate->startOnline();

    // === D. UI 更新 ===
    ui->chk_processing_status_online->setText("在线运行(旧)...");
    ui->chk_processing_status_online->setStyleSheet(
        "background-color: #8B8000; color: white;");  // 暗黄色区分
    ui->chk_processing_status_online->setStyleSheet(
        "background-color: #8B8000; color: white;");  // 暗黄色区分
    spdlog::info("模式启动: [在线-Batch模式]");
  }
  else
  {
    m_calculate.reset();
    m_globalData.clearBodyBatchData();
    ui->chk_processing_status_online->setText("在线模式(旧)");
    ui->chk_processing_status_online->setStyleSheet("");
    spdlog::info("模式停止: [在线-Batch模式]");
  }
}

// ------------------------------------------------------------------------------------------------
// 3. 在线模式 - 滑动窗口版 (Online Sliding Window, Batch=1)
// ------------------------------------------------------------------------------------------------
void MainWindow::on_chk_processing_status_online_sw_stateChanged(int arg1)
{
  if (arg1 == Qt::Checked)
  {
    // === A. 互斥处理 ===
    ui->chk_processing_status_offline->blockSignals(true);
    ui->chk_processing_status_offline->setChecked(false);
    ui->chk_processing_status_offline->setText("离线模式");
    ui->chk_processing_status_offline->setStyleSheet("");
    ui->chk_processing_status_offline->blockSignals(false);

    ui->chk_processing_status_online->blockSignals(true);
    ui->chk_processing_status_online->setChecked(false);
    ui->chk_processing_status_online->setText("在线模式(旧)");
    ui->chk_processing_status_online->setStyleSheet("");
    ui->chk_processing_status_online->blockSignals(false);

    // === B. 资源重置 ===
    m_calculate.reset();

    // === C. 启动新任务 (Mode 2) ===
    m_calculate = std::make_unique<CalculateClass>();

    m_calculate->startOnline_sw();

    // === D. UI 更新 ===
    ui->chk_processing_status_online_sw->setText("在线运行(新)...");
    ui->chk_processing_status_online_sw->setStyleSheet("background-color: green; color: white;");
    spdlog::info("模式启动: [在线-滑动窗口模式]");
  }
  else
  {
    m_calculate.reset();
    m_globalData.clearBodyBatchData();
    ui->chk_processing_status_online_sw->setText("在线模式(新)");
    ui->chk_processing_status_online_sw->setStyleSheet("");
    spdlog::info("模式停止: [在线-滑动窗口模式]");
  }
}

void MainWindow::on_combo_trajectory_file_currentIndexChanged(int index)
{
  if (index < 0 || index >= ui->combo_trajectory_file->count()) return;

  QString selectedFilePath = ui->combo_trajectory_file->itemData(index).toString();
  QString selectedFileName = ui->combo_trajectory_file->itemText(index);

  cur_motion_data_file_path = selectedFilePath;
  spdlog::info("UI选择了新轨迹文件: {}", selectedFileName.toStdString());

  // 动态处理：如果当前正在运行"离线模式"
  // 智能指针可以直接用 if(m_calculate) 判空
  if (m_calculate && ui->chk_processing_status_offline->isChecked())
  {
    spdlog::info("检测到在离线运行中更换文件，正在重启计算任务...");

    // 1. 销毁当前运行的实例 (停止旧线程)
    m_calculate.reset();

    // 2. 使用新路径创建新实例
    m_calculate = std::make_unique<CalculateClass>();

    // 3. 启动
    m_calculate->startOffline(selectedFilePath.toStdString());
  }
}

void MainWindow::on_filter_type_toggled(bool checked)
{
  // RadioButton 互斥时，前一个变为 false，新一个变为 true。
  // 我们只关心变为 true 的那个。
  if (!checked) return;

  int selectedType = GlobalData::FILTER_UI_NONE;

  // 根据发送信号的对象或 UI 状态判断
  if (ui->on_filter_none->isChecked())
  {
    selectedType = GlobalData::FILTER_UI_NONE;

    // UI 交互优化: 无滤波时禁用参数调整
    ui->filter_param_cutoff->setEnabled(false);
    ui->filter_param_beta->setEnabled(false);
  }
  else if (ui->on_filter_low_pass->isChecked())
  {
    selectedType = GlobalData::FILTER_UI_LOW_PASS;

    // UI 交互优化: 低通只需要 Cutoff
    ui->filter_param_cutoff->setEnabled(true);
    ui->filter_param_beta->setEnabled(false);  // Beta 对低通无效
  }
  else if (ui->on_filter_one_euro->isChecked())
  {
    selectedType = GlobalData::FILTER_UI_ONE_EURO;

    // UI 交互优化: OneEuro 需要两个参数
    ui->filter_param_cutoff->setEnabled(true);
    ui->filter_param_beta->setEnabled(true);
  }

  // 更新全局数据 (原子操作)
  m_globalData.filter_params.type.store(selectedType);

  // 可选：立即更新一下参数，防止切换类型时参数还是旧的
  on_filter_params_changed(0.0);
}

void MainWindow::on_filter_params_changed(double val)
{
  Q_UNUSED(val);  // 我们直接从 UI 控件读取，忽略信号参数

  // 获取 UI 上的数值
  double cutoff = ui->filter_param_cutoff->value();
  double beta   = ui->filter_param_beta->value();

  // 更新全局数据 (原子操作)
  m_globalData.filter_params.min_cutoff.store(cutoff);
  m_globalData.filter_params.beta.store(beta);

  // 注意：Producer 线程会在下一次循环中读取这些值并应用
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

  // 禁用 chk_processing_status_offline 复选框，防止在回零过程中被点击
  // ui->chk_processing_status_offline->setEnabled(false);

  // 启动一个定时器，在5秒后重新启用 chk_processing_status_offline
  QTimer::singleShot(5000, [this]() {
    // ui->chk_processing_status_offline->setEnabled(true);
    spdlog::info("chk_processing_status_offline 已重新启用");
    m_globalData.low_freq.resetReturnToZero();
  });
}

void MainWindow::populateTrajectoryFiles()
{
  // 清空现有项
  ui->combo_trajectory_file->clear();

  // 获取轨迹数据文件夹路径
  QString trajectoryDirPath = QCoreApplication::applicationDirPath() + "/../trajectory_data";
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

void MainWindow::on_btn_homing_method_clicked()
{
  if (!myRobot) return;

  // // 调用接口，逻辑判断由 Robot 内部处理
  // bool success = myRobot->requestHoming();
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
  auto logger =
      std::make_shared<spdlog::async_logger>("multi_sink", sinks.begin(), sinks.end(), spdlog::thread_pool(),
                                             spdlog::async_overflow_policy::overrun_oldest);
  auto logger =
      std::make_shared<spdlog::async_logger>("multi_sink", sinks.begin(), sinks.end(), spdlog::thread_pool(),
                                             spdlog::async_overflow_policy::overrun_oldest);

  spdlog::set_default_logger(logger);
  spdlog::set_pattern("[%H:%M:%S.%f] [%^%l%$] %v");
}

// ==========================================================
// TCP CheckBox 的槽函数
// ==========================================================
void MainWindow::on_chk_StartTCP_stateChanged(int arg1)
{
  Q_UNUSED(arg1);  // 防止未使用参数的警告

  if (ui->chk_StartTCP->isChecked())
  {
    // 1. 开启 TCP
    // 先禁用另一个按钮，防止在启动过程中用户乱点
    ui->chk_StartUDP->setEnabled(false);

    spdlog::info("用户操作：开启 TCP 模式...");
    com_handler.startTCP();
  }
  else
  {
    // 2. 关闭 TCP
    spdlog::info("用户操作：停止 TCP 模式...");
    com_handler.stop();

    // 只有在停止后，才解锁另一个按钮
    ui->chk_StartUDP->setEnabled(true);
  }
}

// ==========================================================
// UDP CheckBox 的槽函数
// ==========================================================
void MainWindow::on_chk_StartUDP_stateChanged(int arg1)
{
  Q_UNUSED(arg1);

  if (ui->chk_StartUDP->isChecked())
  {
    // 1. 开启 UDP
    // 禁用 TCP 按钮
    ui->chk_StartTCP->setEnabled(false);

    spdlog::info("用户操作：开启 UDP 模式...");
    com_handler.startUDP();
  }
  else
  {
    // 2. 关闭 UDP
    spdlog::info("用户操作：停止 UDP 模式...");
    com_handler.stop();

    // 解锁 TCP 按钮
    ui->chk_StartTCP->setEnabled(true);
  }
}

// ******************** Zhang Fan Slot*******************************
void MainWindow::on_radioButton_CSP_clicked()
{
  spdlog::info("UI Selected: CSP (Waiting for enable)");
}
void MainWindow::on_radioButton_CSV_clicked()
{
  spdlog::info("UI Selected: CSV (Waiting for enable)");
}
void MainWindow::on_radioButton_CST_clicked()
{
  spdlog::info("UI Selected: CST (Waiting for enable)");
}
void MainWindow::on_radioButton_Homing_clicked()
{
  spdlog::info("UI Selected: Homing (Waiting for enable)");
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

  auto& g    = controller_data_;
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
    // int write_idx = 1 - g.current_control_cmd.load();

    // g.current_control_cmd.store(write_idx);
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
  const double amp    = ui->id_input_amp->text().toDouble();
  const double freq   = ui->id_input_freq->text().toDouble();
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
  auto& g     = controller_data_;
  // auto q_zero = g.data_buffers[g.current_data_buffer.load()].q;

  // printf("q_zero:");
  // for (int i = 0; i < 14; ++i)
  // {
  //   g.q_zero.at(i).store(q_zero.at(i));
  //   printf("%.3f ", q_zero.at(i));
  // }
  // printf("\n");

  // myRobot->saveZeroPosition();

  // zero_is_set_ = true;

  // spdlog::info("\033[1;33mq_zero saving sucess!\033[0m");
  // ui->btn_saving_zero->setEnabled(false);
  // ui->btn_return_to_zero->setEnabled(true);
}

void MainWindow::on_id_pos_save_clicked()
{
  if (MAX_NUM_OF_JOINTS != 7)
  {
    printf("\n\033[31mon_id_pos_save_clicked: NUM_OF_JOINTS != 7\033[0m\n");
    return;
  }

  // auto& g     = controller_data_;
  // auto q_save = g.data_buffers[g.current_data_buffer.load()].q;

  // ui->id_pos_save_show->setText(QString::number(q_save.at(0), 'f', 2));
  // ui->id_pos_save_show_2->setText(QString::number(q_save.at(1), 'f', 2));
  // ui->id_pos_save_show_3->setText(QString::number(q_save.at(2), 'f', 2));
  // ui->id_pos_save_show_4->setText(QString::number(q_save.at(3), 'f', 2));
  // ui->id_pos_save_show_5->setText(QString::number(q_save.at(4), 'f', 2));
  // ui->id_pos_save_show_6->setText(QString::number(q_save.at(5), 'f', 2));
  // ui->id_pos_save_show_7->setText(QString::number(q_save.at(6), 'f', 2));

  // for (int i = 0; i < NUM_OF_JOINTS; ++i)
  // {
  //   g.q_save.at(i).store(q_save.at(i));
  // }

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
  auto& g                = controller_data_;

  // auto q_now = g.data_buffers[g.current_data_buffer.load()].q;
  // for (auto i = 0; i < 14; ++i)
  // {
  //   auto q_zero_i = g.q_zero.at(i).load();
  //   auto q_now_i  = q_now.at(i);
  //   bool equal    = std::fabs(q_zero_i - q_now_i) < 0.1;
  //   if (!equal) { return false; }
  // }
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

  // auto tau_cmd = controller_data_.control_cmd[controller_data_.current_control_cmd.load()].tau_cmd;
  // ui->id_tauout_show->setText(QString::number(tau_cmd.at(0), 'f', 3));
  // ui->id_tauout_show_2->setText(QString::number(tau_cmd.at(1), 'f', 3));
  // ui->id_tauout_show_3->setText(QString::number(tau_cmd.at(2), 'f', 3));
  // ui->id_tauout_show_4->setText(QString::number(tau_cmd.at(3), 'f', 3));
  // ui->id_tauout_show_5->setText(QString::number(tau_cmd.at(4), 'f', 3));
  // ui->id_tauout_show_6->setText(QString::number(tau_cmd.at(5), 'f', 3));
  // ui->id_tauout_show_7->setText(QString::number(tau_cmd.at(6), 'f', 3));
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
  // if (!ui->id_gq_en->isChecked())
  // {
  //   controller_data_.m.at(0).store(ui->id_ag->text().toDouble());
  //   controller_data_.m.at(1).store(ui->id_ag2->text().toDouble());
  //   controller_data_.m.at(2).store(ui->id_ag3->text().toDouble());
  //   controller_data_.m.at(3).store(ui->id_ag4->text().toDouble());
  //   controller_data_.m.at(4).store(ui->id_ag5->text().toDouble());
  //   controller_data_.m.at(5).store(ui->id_ag6->text().toDouble());
  //   controller_data_.m.at(6).store(ui->id_ag7->text().toDouble());

  //   controller_data_.r_x.at(0).store(ui->id_rx->text().toDouble());
  //   controller_data_.r_x.at(1).store(ui->id_rx_2->text().toDouble());
  //   controller_data_.r_x.at(2).store(ui->id_rx_3->text().toDouble());
  //   controller_data_.r_x.at(3).store(ui->id_rx_4->text().toDouble());
  //   controller_data_.r_x.at(4).store(ui->id_rx_5->text().toDouble());
  //   controller_data_.r_x.at(5).store(ui->id_rx_6->text().toDouble());
  //   controller_data_.r_x.at(6).store(ui->id_rx_7->text().toDouble());
  // }
  // if (!ui->id_tauf_en->isChecked())
  // {
  //   controller_data_.fc.at(0).store(ui->id_fc->text().toDouble());
  //   controller_data_.fc.at(1).store(ui->id_fc2->text().toDouble());
  //   controller_data_.fc.at(2).store(ui->id_fc3->text().toDouble());
  //   controller_data_.fc.at(3).store(ui->id_fc4->text().toDouble());
  //   controller_data_.fc.at(4).store(ui->id_fc5->text().toDouble());
  //   controller_data_.fc.at(5).store(ui->id_fc6->text().toDouble());
  //   controller_data_.fc.at(6).store(ui->id_fc7->text().toDouble());
  // }
  // controller_data_.k_gains.at(0).store(ui->id_41->text().toDouble());
  // controller_data_.k_gains.at(1).store(ui->id_42->text().toDouble());
  // controller_data_.k_gains.at(2).store(ui->id_43->text().toDouble());
  // controller_data_.k_gains.at(3).store(ui->id_44->text().toDouble());
  // controller_data_.k_gains.at(4).store(ui->id_45->text().toDouble());
  // controller_data_.k_gains.at(5).store(ui->id_46->text().toDouble());
  // controller_data_.k_gains.at(6).store(ui->id_47->text().toDouble());

  // controller_data_.d_gains.at(0).store(ui->id_51->text().toDouble());
  // controller_data_.d_gains.at(1).store(ui->id_52->text().toDouble());
  // controller_data_.d_gains.at(2).store(ui->id_53->text().toDouble());
  // controller_data_.d_gains.at(3).store(ui->id_54->text().toDouble());
  // controller_data_.d_gains.at(4).store(ui->id_55->text().toDouble());
  // controller_data_.d_gains.at(5).store(ui->id_56->text().toDouble());
  // controller_data_.d_gains.at(6).store(ui->id_57->text().toDouble());
}

bool MainWindow::checkCstStatus(int this_idx)
{
  auto& g = controller_data_;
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

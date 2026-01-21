#include "mainwindow.h"

#include <QDebug>
#include <QElapsedTimer>
#include <QHeaderView>
#include <QTableWidget>

#include "./ui_mainwindow.h"

// mainwindow.cpp
MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent), ui(new Ui::MainWindow), status_update_timer_(std::make_unique<QTimer>(this))
{
  ui->setupUi(this);

  // 设置QLabel属性
  ui->icon->setMinimumSize(150, 50);
  ui->icon->setScaledContents(true);  // 允许自动缩放

  // 加载并设置图片
  QPixmap pix(":/images/icon.png");
  if (!pix.isNull())
  {
    ui->icon->setPixmap(pix);
    qDebug() << "图片设置成功，QLabel尺寸:" << ui->icon->size();
  }

  // 测试QLabel是否能显示内容
  // ui->icon->setText("TEST");
  // ui->icon->setStyleSheet("background-color: red; color: white;");

  connect(status_update_timer_.get(), &QTimer::timeout, this, &MainWindow::updateUI);
  status_update_timer_->start(100);  // 每100ms更新一次（10Hz）

  initStatusTable();

  robot_ = controller::createController();

  std::array<double, 7> q_zero   = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::array<double, 6> pos_zero = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
}

MainWindow::~MainWindow()
{
  robot_->quit();
  delete ui;
}

void MainWindow::initStatusTable()
{
  auto init_status_table = [&](QTableWidget* statusTable) {
    if (!statusTable) return;

    // 设置表头标签
    QStringList headers;
    headers << "关节位置" << "关节速度" << "电机力矩" << "传感器力矩" << "状态字" << "运行模式";

    // 设置表格行列数
    statusTable->setRowCount(7);
    statusTable->setColumnCount(headers.size());
    statusTable->setHorizontalHeaderLabels(headers);

    // 设置表头行为适应内容
    statusTable->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    statusTable->verticalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);

    statusTable->setStyleSheet("QTableWidget { font-size: 9pt; }");


    // 初始化行标题（关节ID）
    for (int i = 0; i < 7; ++i)
    {
      QTableWidgetItem* item = new QTableWidgetItem(QString::number(i));
      statusTable->setVerticalHeaderItem(i, item);
    }

    // 初始化所有单元格
    for (int row = 0; row < 7; ++row)
    {
      for (int col = 0; col < headers.size(); ++col)
      {
        QTableWidgetItem* item = new QTableWidgetItem("");
        statusTable->setItem(row, col, item);
        item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
      }
    }
  };

  init_status_table(ui->statusTable_right);
  init_status_table(ui->statusTable_left);
}

void MainWindow::updateStatusTable()
{
  auto state = robot_->getRobotState();

  enum class ArmSelect { kLeft, kRight };

  auto update_status_table = [&](QTableWidget* statusTable, ArmSelect arm) {
    controller::RobotState::ArmState current_arm;
    if (arm == ArmSelect::kLeft)
    {
      current_arm = state.left_arm;
    }
    else
    {
      current_arm = state.right_arm;
    }

    for (auto i = 0; i < 7; ++i)
    {
      statusTable->item(i, 0)->setText(QString::number(current_arm.q.at(i), 'f', 3));

      statusTable->item(i, 1)->setText(QString::number(current_arm.dq.at(i), 'f', 3));

      statusTable->item(i, 2)->setText(QString::number(current_arm.tau_J.at(i), 'f', 3));

      statusTable->item(i, 3)->setText(QString::number(current_arm.tau_Js.at(i), 'f', 3));

      statusTable->item(i, 4)->setText(QString("0x%1").arg(current_arm.status_word.at(i), 4, 16, QChar('0')));

      statusTable->item(i, 5)->setText(QString::number(current_arm.mode_of_operation.at(i)));
    }
  };

  update_status_table(ui->statusTable_right, ArmSelect::kRight);
  update_status_table(ui->statusTable_left, ArmSelect::kLeft);
}

void MainWindow::updateUI()
{
  auto state = robot_->getRobotState();
  switch (state.current_mode)
  {
    case controller::CurrentMode::kNotStart:
      ui->current_mode->setText("任务未启动");
      break;

    case controller::CurrentMode::kNotEnable:
      ui->current_mode->setText("未使能");
      break;

    case controller::CurrentMode::kCSP:
      ui->current_mode->setText("CSP使能");
      break;

    case controller::CurrentMode::kCST:
      ui->current_mode->setText("CST使能");
      break;

    default:
      break;
  }

  switch (state.current_misiion)
  {
    case controller::CurrentMission::kUnavailable:
      ui->current_mission->setText("不可用");
      break;

    case controller::CurrentMission::kHoming:
      ui->current_mission->setText("标零中");
      break;

    case controller::CurrentMission::kIdle:
      ui->current_mission->setText("空闲");
      break;

    case controller::CurrentMission::kJog:
      ui->current_mission->setText("点动");
      break;

    case controller::CurrentMission::kJointImpedance:
      ui->current_mission->setText("关节阻抗");
      break;

    case controller::CurrentMission::kDrag:
      ui->current_mission->setText("零力拖动");
      break;

    default:
      break;
  }

  updateStatusTable();
}

void MainWindow::on_btn_s1_clicked()
{
  robot_->start(static_cast<controller::RobotArmMode>(ui->arm_mode->currentIndex()));
}

void MainWindow::on_btn_s2_clicked()
{
  robot_->stop();
}

void MainWindow::on_btn_s3_clicked()
{
  controller::RequestMode mode;
  if (ui->radioButton_CSP->isChecked())
  {
    mode = controller::RequestMode::kCSP;
  }
  else if (ui->radioButton_CST->isChecked())
  {
    mode = controller::RequestMode::kCST;
  }
  robot_->enable(mode);
}

void MainWindow::on_btn_s4_clicked()
{
  robot_->disable();
}

void MainWindow::on_btn_s5_clicked()
{
  robot_->setZeroPosition();
}

void MainWindow::on_btn_f1_clicked()
{
  auto motion_callback = [](const controller::RobotState& s, controller::Duration t) {
    controller::JointPositions pos{0, 0, 0, 0, 0, 0, 0};
    return pos;
  };
  robot_->runCycleJointMotion(motion_callback);
}

void MainWindow::on_btn_f2_clicked()
{
  robot_->returnToZero();
}

void MainWindow::on_btn_forward_pressed()
{
  auto joint = static_cast<controller::JointSelect>(ui->comboBox->currentIndex());
  robot_->jogControl(joint, controller::Direction::kForward);
}

void MainWindow::on_btn_forward_released()
{
  auto joint = static_cast<controller::JointSelect>(ui->comboBox->currentIndex());
  robot_->jogControl(joint, controller::Direction::kStop);
}

void MainWindow::on_btn_reverse_pressed()
{
  auto joint = static_cast<controller::JointSelect>(ui->comboBox->currentIndex());
  robot_->jogControl(joint, controller::Direction::kReverse);
}

void MainWindow::on_btn_reverse_released()
{
  auto joint = static_cast<controller::JointSelect>(ui->comboBox->currentIndex());
  robot_->jogControl(joint, controller::Direction::kStop);
}

// void MainWindow::on_btn_f4_clicked() {}

void MainWindow::on_btn_f5_clicked()
{
  robot_->runZeroForceDrag();
}

// void MainWindow::on_btn_f6_clicked()
// {
//   robot_->runJointImpedance();
// }

// void MainWindow::on_btn_f7_clicked()
// {
//   robot_->runCartesianImpedance();
// }

void MainWindow::on_btn_f8_clicked()
{
  robot_->stopCurrentMisiion();
}
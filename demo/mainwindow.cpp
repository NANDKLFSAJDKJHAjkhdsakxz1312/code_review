#include "mainwindow.h"

#include <QElapsedTimer>
#include <QHeaderView>
#include <QTableWidget>

#include "./ui_mainwindow.h"

// mainwindow.cpp
MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent), ui(new Ui::MainWindow), status_update_timer_(std::make_unique<QTimer>(this))
{
  ui->setupUi(this);

  connect(status_update_timer_.get(), &QTimer::timeout, this, &MainWindow::updateUI);
  status_update_timer_->start(100);  // 每100ms更新一次（10Hz）

  initStatusTable();

  robot_ = controller::createController();

  std::array<double, 7> q_zero   = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::array<double, 6> pos_zero = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  // robot_->runTargetJointMotion(q_zero, 0.05);  // F1: PP-J
  // robot_->runZeroForceDrag();                  // F5: 拖动示教
  // robot_->runJointImpedance();                 // F6: 关节阻抗控制
  // robot_->runCartesianImpedance();             // F7: 笛卡尔阻抗控制
  // robot_->returnToZero();                      // F8: 返回零位
  // robot_->playTraj();                          // F9: 轨迹播放

  // robot_->setZeroPosition();                          // S1: 设置零位
  // robot_->setEndEffector();                           // S2: 设置末端执行器参数
  // robot_->setDistanceBetweenArm(0.05);                // S3: 设置臂间距
  // robot_->setCollisionBehavior();                     // S4: 设置碰撞行为
  // robot_->setJointImpedance(q_zero);                  // S5: 设置关节刚度，临界阻尼
  // robot_->setJointImpedance(q_zero, q_zero);          // S6: 设置关节刚度、阻尼
  // robot_->setCartesianImpedance(pos_zero);            // S7: 设置笛卡尔刚度，临界阻尼
  // robot_->setCartesianImpedance(pos_zero, pos_zero);  // S8: 设置笛卡尔刚度、阻尼
}

MainWindow::~MainWindow()
{
  robot_->quit();
  delete ui;
}

void MainWindow::initStatusTable()
{
  QTableWidget* statusTable = ui->statusTable;

  if (!statusTable) return;

  // 设置表头标签
  QStringList headers;
  headers << "关节位置" << "关节速度" << "关节力矩";

  // 设置表格行列数
  statusTable->setRowCount(14);
  statusTable->setColumnCount(headers.size());
  statusTable->setHorizontalHeaderLabels(headers);

  // 设置表头行为适应内容
  statusTable->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
  statusTable->verticalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);

  // 初始化行标题（关节ID）
  for (int i = 0; i < 14; ++i)
  {
    QTableWidgetItem* item = new QTableWidgetItem(QString::number(i));
    statusTable->setVerticalHeaderItem(i, item);
  }

  // 初始化所有单元格
  for (int row = 0; row < 14; ++row)
  {
    for (int col = 0; col < headers.size(); ++col)
    {
      QTableWidgetItem* item = new QTableWidgetItem("");
      statusTable->setItem(row, col, item);
      item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
    }
  }
}

void MainWindow::updateStatusTable()
{
  auto state = robot_->getRobotState();

  QTableWidget* statusTable = ui->statusTable;

  for (auto i = 0; i < 7; ++i)
  {
    statusTable->item(i, 0)->setText(QString::number(state.right_arm.q.at(i), 'f', 3));
    statusTable->item(i + 7, 0)->setText(QString::number(state.left_arm.q.at(i), 'f', 3));
  }
}

void MainWindow::updateUI()
{
  auto state = robot_->getRobotState();
  switch (state.current_mode)
  {
    case controller::RobotMode::kNotStart:
      ui->current_mode->setText("任务未启动");
      break;

    case controller::RobotMode::kNotEnable:
      ui->current_mode->setText("未使能");
      break;

    case controller::RobotMode::kCSP:
      ui->current_mode->setText("CSP使能");
      break;

    case controller::RobotMode::kCST:
      ui->current_mode->setText("CST使能");
      break;

    default:
      break;
  }

  updateStatusTable();
}

void MainWindow::on_btn_s1_clicked()
{
  robot_->start();
}

void MainWindow::on_btn_s2_clicked()
{
  robot_->stop();
}

void MainWindow::on_btn_s3_clicked()
{
  controller::OperationMode mode;
  if (ui->radioButton_CSP->isChecked()) { mode = controller::OperationMode::kCSP; }
  else if (ui->radioButton_CST->isChecked()) { mode = controller::OperationMode::kCST; }
  robot_->enable(mode);
}

void MainWindow::on_btn_s4_clicked()
{
  robot_->disable();
}

void MainWindow::on_btn_forward_clicked()
{
  auto joint = static_cast<controller::JointSelect>(ui->comboBox->currentIndex());
  robot_->jogControl(joint, controller::Direction::kForward);
}

void MainWindow::on_btn_reverse_clicked() 
{
  auto joint = static_cast<controller::JointSelect>(ui->comboBox->currentIndex());
  robot_->jogControl(joint, controller::Direction::kReverse);
}
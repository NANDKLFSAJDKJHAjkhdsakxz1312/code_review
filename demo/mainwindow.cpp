#include "mainwindow.h"

#include "./ui_mainwindow.h"

// mainwindow.cpp
MainWindow::MainWindow(QWidget* parent) : QMainWindow(parent), ui(new Ui::MainWindow)
{
  ui->setupUi(this);

  robot_ = controller::createController();

  std::array<double, 7> q_zero   = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  std::array<double, 6> pos_zero = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  robot_->runTargetJointMotion(q_zero, 0.05);  // F1: PP-J
  robot_->runZeroForceDrag();                  // F5: 拖动示教
  robot_->runJointImpedance();                 // F6: 关节阻抗控制
  robot_->runCartesianImpedance();             // F7: 笛卡尔阻抗控制
  robot_->returnToZero();                      // F8: 返回零位
  robot_->playTraj();                          // F9: 轨迹播放

  robot_->setZeroPosition();                          // S1: 设置零位
  robot_->setEndEffector();                           // S2: 设置末端执行器参数
  robot_->setDistanceBetweenArm(0.05);                // S3: 设置臂间距
  robot_->setCollisionBehavior();                     // S4: 设置碰撞行为
  robot_->setJointImpedance(q_zero);                  // S5: 设置关节刚度，临界阻尼
  robot_->setJointImpedance(q_zero, q_zero);          // S6: 设置关节刚度、阻尼
  robot_->setCartesianImpedance(pos_zero);            // S7: 设置笛卡尔刚度，临界阻尼
  robot_->setCartesianImpedance(pos_zero, pos_zero);  // S8: 设置笛卡尔刚度、阻尼
}

MainWindow::~MainWindow()
{
  robot_->quit();
  delete ui;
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
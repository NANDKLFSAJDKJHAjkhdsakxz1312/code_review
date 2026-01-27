#pragma once
#include <thread>

#include "controller/controller_data.h"
#include "controller/controller_thread.h"
#include "controller/include/controller_api.h"

namespace controller {

class Controller : public ControllerInterface
{
 public:
  explicit Controller();

  explicit Controller(ControllerData& data);

  Controller(const Controller&)            = delete;
  Controller& operator=(const Controller&) = delete;

  // 功能函数
  // const bool runTargetJointMotion(const std::array<double, 7> q_goal, const double vel) override;  // F1:
  // PP-J

  const bool runCycleJointMotion(JointPositionsFunction motion_generator_callback) override;  // F2: CSP-J
  // const bool runCycleJointVelocities(JointVelocitiesFunction vel_generator_callback) override;     // F3:
  // CSV-J
  const bool runCycleTorque(TorquesFunction control_callback) override;              // F4: CST-J
  const void setZeroForceDrag(bool status) override;                                // F5: 拖动示教
  const bool runJointImpedance(const JointImpedanceParameter& p) override;          // F6: 关节阻抗控制
  const bool runCartesianImpedance(const CartesianImpedanceParameter& p) override;  // F7: 笛卡尔阻抗控制
  const bool returnToZero() override;                                               // F8: 返回零位
  void jogControl(JointSelect joint, Direction dir) override;
  void stopCurrentMisiion() override;

  // 设置函数
  void emergencyStop() override;                          // S13: 销毁任务
  void start(StartConfig config) override;               // S1: 启动任务
  void stop() override;                                   // S2: 停止任务
  bool enable(const RequestMode mode) override;           // S3: 设置模式
  void disable() override;                                // S4: 模式使能
  void setZeroPosition() override;                        // S5: 设置零位

  const RobotState& getRobotState() override;

  const bool isThreadRunning() const { return thread_running_; }
  const MODE currentControlMode() const { return MODE::IDEL; }  // TODO

  // const RobotState& getRobotState(){}

  // bool setControlMode();  // TODO

 private:
  inline const bool checkIdel() const;

  std::thread control_thread_;
  std::atomic<bool> thread_running_{false};
  ControllerData data_;
  RobotState state_;
};

}  // namespace controller
#pragma once
#include <thread>

#include "controller/controller_api.h"
#include "controller/controller_data.h"
#include "controller/controller_thread.h"

namespace controller {

class Controller : public ControllerInterface {
 public:
  explicit Controller();

  explicit Controller(ControllerData& data);

  Controller(const Controller&)            = delete;
  Controller& operator=(const Controller&) = delete;

  // 功能函数
  const bool runTargetJointMotion(const std::array<double, 7> q_goal, const double vel) override;  // F1: PP-J
  const bool runCycleJointMotion(JointPositionsFunction motion_generator_callback) override;       // F2: CSP-J
  const bool runCycleJointVelocities(JointVelocitiesFunction vel_generator_callback) override;     // F3: CSV-J
  const bool runCycleForce(TorquesFunction control_callback) override;                             // F4: CST-J
  const bool runZeroForceDrag() override;                                                          // F5: 拖动示教
  const bool runJointImpedance() override;                                                         // F6: 关节阻抗控制
  const bool runCartesianImpedance() override;                                                     // F7: 笛卡尔阻抗控制
  const bool returnToZero() override;                                                              // F8: 返回零位
  const bool playTraj() override;                                                                  // F9: 轨迹播放
  void jogControl(JointSelect joint, Direction dir)override; 

  // 设置函数
  void quit() override; //S13: 销毁任务
  void start() override;                                              // S1: 启动任务
  void stop() override;                                               // S2: 停止任务
  bool enable(const OperationMode mode) override;                     // S3: 设置模式
  void disable() override;                                            // S4: 模式使能
  void setZeroPosition() override;                                    // S5: 设置零位
  void setEndEffector() override;                                     // S6: 设置末端执行器参数
  void setDistanceBetweenArm(const double dis) override;              // S7: 设置臂间距
  void setCollisionBehavior() override;                               // S8: 设置碰撞行为
  void setJointImpedance(const std::array<double, 7>& K_x) override;  // S9: 设置关节刚度，临界阻尼
  void setJointImpedance(const std::array<double, 7>& K_x,
                         const std::array<double, 7>& D_x) override;      // S10: 设置关节刚度、阻尼
  void setCartesianImpedance(const std::array<double, 6>& K_x) override;  // S11: 设置笛卡尔刚度，临界阻尼
  void setCartesianImpedance(const std::array<double, 6>& K_x,
                             const std::array<double, 6>& D_x) override;  // S12: 设置笛卡尔刚度、阻尼
  
  const RobotState& getRobotState() override {return data_.state;} // G1

  const bool isThreadRunning() const { return thread_running_; }
  const MODE currentControlMode() const { return MODE::IDEL; }  // TODO

  // const RobotState& getRobotState(){}

  bool setControlMode();  // TODO

 private:
  inline const bool checkIdel() const;

  std::thread control_thread_;
  std::atomic<bool> thread_running_{false};
  ControllerData data_;
};

}  // namespace controller
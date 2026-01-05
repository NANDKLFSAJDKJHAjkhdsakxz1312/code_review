#pragma once

#include <array>
#include <functional>

#include "controller/control_types.h"
#include "controller/robot_state.h"

namespace controller {

/**
 * @class ControllerInterface
 * @brief 机器人控制器接口类
 *
 * 定义机器人控制的各种运动和控制模式的纯虚函数接口。
 * 所有具体控制器实现应继承此接口。
 */

class ControllerInterface {
 public:
  virtual ~ControllerInterface() = default;

  /**
   * @brief 关节目标位置运动 (PP-J)
   * @param q_goal 目标关节位置，7维数组
   * @param vel 运动速度
   * @note 底层集成控制，点到点运动
   */
  virtual void runTargetJointMotion(const std::array<double, 7> q_goal, const double vel) = 0;

  /**
   * @brief 关节周期位置运动 (CSP-J)
   * @param motion_generator_callback 位置生成回调函数
   * @note 底层集成控制，周期位置控制模式
   */
  virtual void runCycleJointMotion(
      std::function<JointPositions(const RobotState&, Duration)> motion_generator_callback) = 0;

  /**
   * @brief 关节周期速度运动 (CSV-J)
   * @param vel_generator_callback 速度生成回调函数
   * @note 底层集成控制，周期速度控制模式
   */
  virtual void runCycleJointVelocities(
      std::function<JointVelocities(const RobotState&, Duration)> vel_generator_callback) = 0;

  /**
   * @brief 关节周期力控制 (CST-J)
   * @param control_callback 力矩控制回调函数
   * @note 底层集成控制，周期力矩控制模式
   */
  virtual void runCycleForce(std::function<Torques(const RobotState&, Duration)> control_callback) = 0;

  /**
   * @brief 拖动示教
   * @note 零力拖动模式，用于手动示教
   */
  virtual void runZeroForceDrag() = 0;

  /**
   * @brief 轨迹播放
   * @note 轨迹播放模式，用于轨迹播放
   */
  virtual void playTraj() = 0;

  /**
   * @brief 关节阻抗控制
   * @note 启用关节空间阻抗控制
   */
  virtual void runJointImpedance() = 0;

  /**
   * @brief 笛卡尔阻抗控制
   * @note 启用笛卡尔空间阻抗控制
   */
  virtual void runCartesianImpedance() = 0;

  /**
   * @brief 设置零位
   * @note 设置当前关节位置为零位
   */
  virtual void setZeroPosition() = 0;

  /**
   * @brief 返回零位
   * @note 运动到预设的零位位置
   */
  virtual void returnToZero() = 0;

  /**
   * @brief 设置末端执行器参数
   * @return bool 设置是否成功
   */
  virtual bool setEndEffector() = 0;

  /**
   * @brief 设置碰撞参数
   * @return bool 设置是否成功
   */
  virtual bool setCollisionBehavior() = 0;

  /**
   * @brief 设置关节阻抗参数（刚度）
   * @param K_x 关节刚度参数，7维数组
   */
  virtual void setJointImpedance(const std::array<double, 7>& K_x) = 0;

  /**
   * @brief 设置关节阻抗参数（刚度和阻尼）
   * @param K_x 关节刚度参数，7维数组
   * @param D_x 关节阻尼参数，7维数组
   */
  virtual void setJointImpedance(const std::array<double, 7>& K_x, const std::array<double, 7>& D_x) = 0;

  /**
   * @brief 设置笛卡尔阻抗参数（刚度）
   * @param K_x 笛卡尔刚度参数，6维数组
   */
  virtual void setCartesianImpedance(const std::array<double, 6>& K_x) = 0;

  /**
   * @brief 设置笛卡尔阻抗参数（刚度和阻尼）
   * @param K_x 笛卡尔刚度参数，7维数组
   * @param D_x 笛卡尔阻尼参数，7维数组
   * @note 参数维度标注为7维，可能与实际6维笛卡尔空间不符，需确认实现
   */
  virtual void setCartesianImpedance(const std::array<double, 7>& K_x, const std::array<double, 7>& D_x) = 0;

  /**
   * @brief 设置机械臂间的距离
   * @param dis 要设置的机械臂间距值
   * @note 此为纯虚函数，需在派生类中实现
   */
  virtual void setDistanceBetweenArm(const double dis) = 0;
};

// const bool isThreadRunning() const { return controller_->isThreadRunning(); }

// const MODE currentControlMode() const { return controller_->currentControlMode(); }

// const bool setControlMode(MODE mode) const { return controller_->setControlMode(mode); }

// 4.关节力位混合运动(PT-J)(未实现)
// void runCycleJointMotion(std::function<Torques(const RobotState&, Duration)> control_callback,
//                          std::function<JointPositions(const RobotState&, Duration)> motion_generator_callback);

// 5.关节力速混合运动(VT-J)(未实现)
// void runCycleJointVelocities(std::function<Torques(const RobotState&, Duration)> control_callback,
//                              std::function<JointVelocities(const RobotState&, Duration)> vel_generator_callback);

// 6.末端目标位置运动(PP-E)(未实现)
// void runTargetEndEffectorMotion(const std::array<double, 16> o_t_ee_goal, const double vel);

// 7.末端周期位置运动(CSP-E)(未实现)
// void runCycleEndEffectorMotion(std::function<CartesianPose(const RobotState&, Duration)>
// motion_generator_callback);

// 8.末端周期速度运动(CSV-E)(未实现)
// void runCycleEndEffectorVelocities(
//     std::function<CartesianVelocities(const RobotState&, Duration)> vel_generator_callback);

// 9.末端力位混合运动(PT-E)(未实现)
// void runCycleEndEffectorMotion(std::function<Torques(const RobotState&, Duration)> control_callback,
//                                std::function<CartesianPose(const RobotState&, Duration)>
//                                motion_generator_callback);

// 10.末端力速混合运动(VT-E)(未实现)
// void runCycleEndEffectorVelocities(
//     std::function<Torques(const RobotState&, Duration)> control_callback,
//     std::function<CartesianVelocities(const RobotState&, Duration)> vel_generator_callback);

// 关节导纳
// void runJointAdmittance();

}  // namespace controller
#pragma once

#include <array>
#include <functional>

#include "controller/control_types.h"
#include "controller/robot_state.h"

namespace controller {

enum class OperationMode { kCSP = 0, kCST = 1 };
/**
 * @class ControllerInterface
 * @brief 机器人控制器接口类
 *
 * 定义机器人控制的各种运动和控制模式的纯虚函数接口。
 * 所有具体控制器实现应继承此接口。
 */

class ControllerInterface {
 public:
  using JointPositionsFunction   = std::function<JointPositions(const RobotState&, Duration)>;
  using JointVelocitiesFunction  = std::function<JointVelocities(const RobotState&, Duration)>;
  using CartesianPoseFunction    = std::function<CartesianPose(const RobotState&, Duration)>;
  using TorquesFunction          = std::function<Torques(const RobotState&, Duration)>;
  virtual ~ControllerInterface() = default;

  /************************************功能函数*********************************/
  /**
   * @brief 关节目标位置运动 (PP-J)
   * @param q_goal 目标关节位置，7维数组
   * @param vel 运动速度
   * @note 底层集成控制，点到点运动
   */
  virtual const bool runTargetJointMotion(const std::array<double, 7> q_goal, const double vel) = 0;

  /**
   * @brief 关节周期位置运动 (CSP-J)
   * @param motion_generator_callback 位置生成回调函数
   * @note 底层集成控制，周期位置控制模式
   */
  virtual const bool runCycleJointMotion(JointPositionsFunction motion_generator_callback) = 0;

  /**
   * @brief 关节周期速度运动 (CSV-J)
   * @param vel_generator_callback 速度生成回调函数
   * @note 底层集成控制，周期速度控制模式
   */
  virtual const bool runCycleJointVelocities(JointVelocitiesFunction vel_generator_callback) = 0;

  /**
   * @brief 关节周期力控制 (CST-J)
   * @param control_callback 力矩控制回调函数
   * @note 底层集成控制，周期力矩控制模式
   */
  virtual const bool runCycleForce(TorquesFunction control_callback) = 0;

  /**
   * @brief 拖动示教
   * @note 零力拖动模式，用于手动示教
   */
  virtual const bool runZeroForceDrag() = 0;

  /**
   * @brief 轨迹播放
   * @note 轨迹播放模式，用于轨迹播放
   */
  virtual const bool playTraj() = 0;

  /**
   * @brief 关节阻抗控制
   * @note 启用关节空间阻抗控制
   */
  virtual const bool runJointImpedance() = 0;

  /**
   * @brief 笛卡尔阻抗控制
   * @note 启用笛卡尔空间阻抗控制
   */
  virtual const bool runCartesianImpedance() = 0;

  /**
   * @brief 返回零位
   * @note 运动到预设的零位位置
   */
  virtual const bool returnToZero() = 0;

  /************************************设置函数*********************************/

  /**
   * @brief 销毁任务
   */
  virtual void quit() = 0;

  /**
   * @brief 启动任务
   */
  virtual void start() = 0;

  /**
   * @brief 停止任务
   */
  virtual void stop() = 0;  

  /**
   * @brief 操作模式上使能
   */
  virtual bool enable(const OperationMode mode) = 0;

  /**
   * @brief 操作模式下使能
   */
  virtual void disable() = 0;


  /**
   * @brief 设置零位
   */
  virtual void setZeroPosition() = 0;

  /**
   * @brief 设置末端执行器参数
   */
  virtual void setEndEffector() = 0;

  /**
   * @brief 设置碰撞参数
   */
  virtual void setCollisionBehavior() = 0;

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
   */
  virtual void setCartesianImpedance(const std::array<double, 6>& K_x, const std::array<double, 6>& D_x) = 0;

  /**
   * @brief 设置机械臂间的距离
   * @param dis 要设置的机械臂间距值
   */
  virtual void setDistanceBetweenArm(const double dis) = 0;

  /**
   * @brief 获取机器人状态
   */
  virtual const RobotState& getRobotState() = 0;

  /**
   * @brief 点动控制
   */
  virtual void jogControl(JointSelect joint, Direction dir) = 0;

};


[[nodiscard]] std::unique_ptr<ControllerInterface> createController();

}  // namespace controller
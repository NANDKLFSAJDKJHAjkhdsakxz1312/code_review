#pragma once

#include <array>
#include <functional>
#include <memory>

#include "controller/control_types.h"
#include "controller/robot_state.h"

namespace controller {

using JointPositionsFunction  = std::function<JointPositions(const RobotState&, Duration)>;
using JointVelocitiesFunction = std::function<JointVelocities(const RobotState&, Duration)>;
using CartesianPoseFunction   = std::function<CartesianPose(const RobotState&, Duration)>;
using TorquesFunction         = std::function<Torques(const RobotState&, Duration)>;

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

  /************************************功能函数*********************************/

  /**
   * @brief F1：关节周期位置运动 (CSP-J)
   * @param motion_generator_callback 位置生成回调函数
   * @note 底层集成控制，周期位置控制模式
   */
  virtual const bool runCycleJointMotion(JointPositionsFunction motion_generator_callback) = 0;

  /**
   * @brief F2：返回零位
   * @note 运动到预设的零位位置
   */
  virtual const bool returnToZero() = 0;

  /**
   * @brief F3：点动控制
   * @param joint 目标关节枚举值
   * @param dir 点动方向（正向/反向）
   * @note  仅在 CSP 模式下可用
   */
  virtual void jogControl(JointSelect joint, Direction dir) = 0;

  /**
   * @brief F4：关节周期力控制 (CST-J)
   * @param control_callback 力矩控制回调函数
   * @note 底层集成控制，周期力矩控制模式
   */
  virtual const bool runCycleForce(TorquesFunction control_callback) = 0;

  /**
   * @brief F5：拖动示教
   * @note 零力拖动模式，用于手动示教
   */
  virtual const bool runZeroForceDrag() = 0;

  /**
   * @brief F6：关节阻抗控制
   * @note 启用关节空间阻抗控制
   */
  virtual const bool runJointImpedance() = 0;

  /**
   * @brief F7：笛卡尔阻抗控制
   * @note 启用笛卡尔空间阻抗控制
   */
  virtual const bool runCartesianImpedance() = 0;

  /************************************设置函数*********************************/

  /**
   * @brief 销毁任务
   */
  virtual void quit() = 0;

  /**
   * @brief 启动任务
   */
  virtual void start(RobotArmMode mode) = 0;

  /**
   * @brief 停止任务
   */
  virtual void stop() = 0;

  /**
   * @brief 操作模式上使能
   */
  virtual bool enable(const RequestMode mode) = 0;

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
   * @brief 结束当前任务
   */
  virtual void stopCurrentMisiion() = 0;

  /**
   * @brief 获取机器人状态
   */
  virtual const RobotState& getRobotState() = 0;
};


[[nodiscard]] std::unique_ptr<ControllerInterface> createController();

}  // namespace controller
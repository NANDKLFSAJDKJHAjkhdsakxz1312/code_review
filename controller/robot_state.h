#pragma once

#include <controller/duration.h>

#include <array>
#include <ostream>

namespace controller {

enum class RequestMode { kCSP = 0, kCST = 1 };

enum class CurrentMode { kNotStart, kNotEnable, kCSP, kCST };

enum class CurrentMission {
  kUnavailable,
  kIdle,
  kHoming,
  kJog,
  kReturnToZero,
  kDrag,
  kJointImpedance,
  kCartImpedance,
  kUserCSP,
  kUserCST
};

enum class JointSelect {
  // 右臂关节 1-7
  kRightJoint1,
  kRightJoint2,
  kRightJoint3,
  kRightJoint4,
  kRightJoint5,
  kRightJoint6,
  kRightJoint7,

  // 左臂关节 1-7
  kLeftJoint1,
  kLeftJoint2,
  kLeftJoint3,
  kLeftJoint4,
  kLeftJoint5,
  kLeftJoint6,
  kLeftJoint7
};

enum class RobotArmMode { kDualArm, kRightArmOnly, kLeftArmOnly };

enum class Direction { kForward, kReverse, kStop };

// 错误码
enum class RobotError {
  OK = 0,
  JOINT_OVER_TEMP,       // 关节过热
  ENCODER_FAULT,         // 编码器故障
  COLLISION_DETECTED,    // 碰撞检测
  PATH_PLANNING_FAILED,  // 路径规划失败
  COMMUNICATION_LOST     // 通信丢失
};

enum class RobotArm { kLeftArm, kRightArm };

struct RobotState {
    std::array<double, 16> O_T_EE{};  // 末端位姿（反馈值）

  std::array<double, 16> O_T_EE_d{};  // 末端位姿（期望值）

  std::array<double, 16> O_T_EE_c{};  // 末端位姿（输出值）

  std::array<double, 16> F_T_EE{};  // 末端执行器法兰到末端执行器法兰

  std::array<double, 16> EE_T_K{};

  double m_total{};  // 质量（末端执行器+负载）

  std::array<double, 9> I_total{};  // 惯性张量（末端执行器+负载）

  std::array<double, 3> F_x_Ctotal{};  // 质心（末端执行器+负载）

  std::array<double, 2> elbow{};  // 臂角（反馈值）

  std::array<double, 2> elbow_d{};  // 臂角（期望值）

  std::array<double, 2> elbow_c{};  // 臂角（输出值）

  std::array<double, 2> delbow_c{};  // 臂角速度（输出值）

  std::array<double, 2> ddelbow_c{};  // 臂角加速度（输出值）

  std::array<double, 7> tau_J{};  // 关节力矩（反馈值）

  std::array<double, 7> tau_J_d{};  // 关节力矩（期望值）

  std::array<double, 7> q{};  // 关节位置（反馈值）

  std::array<double, 7> q_d{};  // 关节位置（期望值）

  std::array<double, 7> dq{};  // 关节速度（反馈值）

  std::array<double, 7> dq_d{};  // 关节速度（期望值）

  std::array<double, 7> ddq_d{};  // 关节加速度（期望值）

  std::array<double, 7> joint_contact{};  // 关节接触

  std::array<double, 6> cartesian_contact{};  // 末端接触

  std::array<double, 7> joint_collision{};  // 关节碰撞

  std::array<double, 6> cartesian_collision{};  // 末端碰撞

  std::array<double, 6> O_dP_EE_c{};  // 末端位姿速度（旋量）（输出值）

  std::array<double, 6> O_ddP_EE_c{};  // 末端位姿加速度（旋量）（输出值）

  struct ArmState {
    std::array<double, 16> O_T_EE{};  // 末端位姿（反馈值）

    std::array<double, 16> O_T_EE_d{};  // 末端位姿（期望值）

    std::array<double, 16> O_T_EE_c{};  // 末端位姿（输出值）

    std::array<double, 16> F_T_EE{};  // 末端执行器法兰到末端执行器法兰

    std::array<double, 16> EE_T_K{};

    double m_total{};  // 质量（末端执行器+负载）

    std::array<double, 9> I_total{};  // 惯性张量（末端执行器+负载）

    std::array<double, 3> F_x_Ctotal{};  // 质心（末端执行器+负载）

    std::array<double, 2> elbow{};  // 臂角（反馈值）

    std::array<double, 2> elbow_d{};  // 臂角（期望值）

    std::array<double, 2> elbow_c{};  // 臂角（输出值）

    std::array<double, 2> delbow_c{};  // 臂角速度（输出值）

    std::array<double, 2> ddelbow_c{};  // 臂角加速度（输出值）

    std::array<double, 7> tau_J{};  // 关节力矩（电机反馈值）

    std::array<double, 7> tau_Js{};  // 关节力矩（传感器反馈值）

    std::array<double, 7> tau_J_d{};  // 关节力矩（期望值）

    std::array<double, 7> q{};  // 关节位置（反馈值）

    std::array<double, 7> q_d{};  // 关节位置（期望值）

    std::array<double, 7> dq{};  // 关节速度（反馈值）

    std::array<double, 7> dq_d{};  // 关节速度（期望值）

    std::array<double, 7> ddq_d{};  // 关节加速度（期望值）

    std::array<double, 7> joint_contact{};  // 关节接触

    std::array<double, 6> cartesian_contact{};  // 末端接触

    std::array<double, 7> joint_collision{};  // 关节碰撞

    std::array<double, 6> cartesian_collision{};  // 末端碰撞

    std::array<double, 6> O_dP_EE_c{};  // 末端位姿速度（旋量）（输出值）

    std::array<double, 6> O_ddP_EE_c{};  // 末端位姿加速度（旋量）（输出值）

    std::array<uint16_t, 7> status_word{};

    std::array<int8_t, 7> mode_of_operation{};
  };

  ArmState left_arm;

  ArmState right_arm;

  RobotError current_errors{};

  RobotError last_motion_errors{};

  CurrentMode current_mode;  // 当前模式

  CurrentMission current_misiion;  // 当前状态

  // CurrentUsedArm current_used_arm;

  Duration time{};  // 当前时间
};

}  // namespace controller
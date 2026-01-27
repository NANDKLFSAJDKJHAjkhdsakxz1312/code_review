#include "controller/control_loop.h"

#include <controller/control_tools.h>  // checkFinite, checkMatrix, etc.
#include <controller/control_types_local.h>
#include <controller/lowpass_filter.h>
#include <controller/rate_limiting.h>  // kDeltaT for lowpassFilter

#include <cerrno>
#include <cmath>
#include <cstring>
#include <exception>
#include <fstream>

#include "controller/controller_data.h"
#include "controller/message.h"
#include <spdlog/spdlog.h>

namespace controller {

// public
template <typename T>
ControlLoop<T>::ControlLoop(ControlCallback control_callback, MotionGeneratorCallback motion_callback,
                            RobotStateLocal& state, bool limit_rate, double cutoff_frequency)
    : motion_callback_(std::move(motion_callback)),
      control_callback_(std::move(control_callback)),
      local_state_(state),
      limit_rate_(limit_rate),
      cutoff_frequency_(cutoff_frequency)
{
  if (!control_callback_)
  {
    error_message("ControlLoop : Invalid control callback given.");
    throw -1;
  }
  if (!motion_callback_)
  {
    error_message("ControlLoop: Invalid motion callback given.");
    throw -1;
  }
}

template <typename T>
void ControlLoop<T>::run()
try
{
  // RobotState robot_state{};
  // todo 908 这里 update robot_state,franka是从机械臂接收的state,同一函数实现控制命令发送
  // 需要给一个初值

  // info_message("ControlLoop<T>::run()");
  // local_state_.O_T_EE[0]  = 1.0;
  // local_state_.O_T_EE[5]  = 1.0;
  // local_state_.O_T_EE[10] = 1.0;
  // local_state_.O_T_EE[15] = 1.0;

  // local_state_.O_T_EE[12] = 1.1;
  // local_state_.O_T_EE[13] = 1.2;
  // local_state_.O_T_EE[14] = 1.3;

  Duration previous_time{};

  auto start_time = std::chrono::steady_clock::now();

  bool cycle_flg = true;

  if (control_callback_)
  {
    // todo 运动+控制循环

    while (cycle_flg)
    {
      // fan 设置Duration time
      local_state_.time = std::chrono::duration_cast<std::chrono::duration<uint64_t, std::milli>>(
          std::chrono::steady_clock::now() - start_time);

      // if (local_state_.time == previous_time)
      //   continue;

      bool a = spinMotion(local_state_, local_state_.time - previous_time);

      bool b = spinControl(local_state_, local_state_.time - previous_time);

      // printf("time_offset:%.3f\n", local_state_.time - previous_time);
      // todo 这里发送信号到PDO
      cycle_flg     = a && b;
      previous_time = local_state_.time;

      // todo 905 update robot_state
    }

    // robot_.finishMotion(motion_id_, &motion_command, &control_command);
  }
  else
  {
    // todo 单运动循环
    // while (spinMotion(robot_state, robot_state.time - previous_time)) {
    //   previous_time = robot_state.time;
    //   robot_state = robot_.update(&motion_command, nullptr);
    // }

    // robot_.finishMotion(motion_id_, &motion_command, nullptr);
  }

} catch (...) { throw; }

template <typename T>
bool ControlLoop<T>::spinOnce()
{
  // spdlog::trace("spinOnce()");
  if(!is_inited_)
  {
    start_time_ = std::chrono::steady_clock::now();
    is_inited_ = true;
  }
  bool cycle_flg = true;

  if (control_callback_)
  {
    local_state_.time = std::chrono::duration_cast<std::chrono::duration<uint64_t, std::milli>>(
        std::chrono::steady_clock::now() - start_time_);

    bool a = spinMotion(local_state_, local_state_.time - previous_time_);

    bool b = spinControl(local_state_, local_state_.time - previous_time_);


    cycle_flg = a && b;

    previous_time_ = local_state_.time;
  }
  else
  {
  }
  return cycle_flg;
}

template <typename T>
bool ControlLoop<T>::spinControl(RobotStateLocal &robot_state, Duration time_step)
{
  // spdlog::trace("spinControl");
  Torques control_output = control_callback_(robot_state, time_step);
  // if (cutoff_frequency_ < kMaxCutoffFrequency)
  // {
  //   for (size_t i = 0; i < 7; i++)
  //   {
  //     control_output.tau_J[i] =
  //         lowpassFilter(kDeltaT, control_output.tau_J[i], robot_state.right_arm.tau_J_d[i], cutoff_frequency_);
  //   }
  // }
  // if (limit_rate_) { control_output.tau_J = limitRate(kMaxTorqueRate, control_output.tau_J, robot_state.tau_J_d); }

  // checkFinite(control_output.tau_J); //检查是否 infinite or NaN

  // printf("spinControl control_output[0]=%.3f\n", control_output.tau_J.at(0));
  // send tau_J to controller_data
  // for (size_t i = 0; i < 14; ++i)
  // {
  //   // data_.tau_impedance.at(i) = control_output.tau_J.at(i);
  // }
  local_state_.tau_impedance = control_output.tau_J;
  return !control_output.motion_finished;
}

template <typename T>
bool ControlLoop<T>::spinMotion(RobotStateLocal &robot_state, Duration time_step)
{
  T motion_output = motion_callback_(robot_state, time_step);

  convertMotion(motion_output, robot_state);

  return !motion_output.motion_finished;
}

template <>
void ControlLoop<JointPositions>::convertMotion(const JointPositions &motion, RobotStateLocal &robot_state)
{
  // std::array<double, 7> q_c = motion.q;
  // std::array<double, 7> previous_joint_position{};
  // if (!initialized_filter_)
  // {
  //   previous_joint_position = q_c;
  //   initialized_filter_     = true;
  // }
  // else
  // {
  //   previous_joint_position = robot_state.q_d;
  // }
  // if (cutoff_frequency_ < kMaxCutoffFrequency)
  // {
  //   for (size_t i = 0; i < 7; i++)
  //   {
  //     q_c[i] = lowpassFilter(kDeltaT, q_c[i], previous_joint_position[i], cutoff_frequency_);
  //   }
  // }
  // if (limit_rate_)
  // {
  //   q_c = limitRate(computeUpperLimitsJointVelocity(robot_state.q_d), computeLowerLimitsJointVelocity(robot_state.q_d),
  //                   kMaxJointAcceleration, kMaxJointJerk, q_c, robot_state.q_d, robot_state.dq_d, robot_state.ddq_d);
  // }
  // checkFinite(q_c);
  // robot_state.q_d = q_c;
  // *pdos_->target_q = std::static_cast<int32_t>(q_c); // TODO motion set
}

template <>
void ControlLoop<JointVelocities>::convertMotion(const JointVelocities &motion, RobotStateLocal &robot_state)
{
  // std::array<double, 7> dq_c = motion.dq;
  // if (cutoff_frequency_ < kMaxCutoffFrequency)
  // {
  //   for (size_t i = 0; i < 7; i++)
  //   {
  //     dq_c[i] = lowpassFilter(kDeltaT, dq_c[i], robot_state.dq_d[i], cutoff_frequency_);
  //   }
  // }
  // if (limit_rate_)
  // {
  //   dq_c = limitRate(computeUpperLimitsJointVelocity(robot_state.q_d), computeLowerLimitsJointVelocity(robot_state.q_d),
  //                    kMaxJointAcceleration, kMaxJointJerk, dq_c, robot_state.dq_d, robot_state.ddq_d);
  // }
  // checkFinite(dq_c);
  // robot_state.dq_d = dq_c;
}

template <>
void ControlLoop<CartesianPose>::convertMotion(const CartesianPose &motion, RobotStateLocal &robot_state)
{
  std::array<double, 16> O_T_EE_c = motion.O_T_EE;

  std::array<double, 16> previous_cartesian_pose{};
  std::array<double, 2> previous_elbow_pose{};
  if (!initialized_filter_)
  {
    previous_cartesian_pose = O_T_EE_c;
    if (motion.hasElbow()) { previous_elbow_pose = motion.elbow; }
    initialized_filter_ = true;
  }
  else
  {
    previous_cartesian_pose = robot_state.right_arm.O_T_EE_c;
    if (motion.hasElbow()) { previous_elbow_pose = robot_state.right_arm.elbow_c; }
  }

  if (cutoff_frequency_ < kMaxCutoffFrequency)
  {
    O_T_EE_c = cartesianLowpassFilter(kDeltaT, O_T_EE_c, previous_cartesian_pose, cutoff_frequency_);
  }

  if (limit_rate_)
  {
    O_T_EE_c = limitRate(kMaxTranslationalVelocity, kMaxTranslationalAcceleration, kMaxTranslationalJerk,
                         kMaxRotationalVelocity, kMaxRotationalAcceleration, kMaxRotationalJerk, O_T_EE_c,
                         robot_state.right_arm.O_T_EE_c, robot_state.right_arm.O_dP_EE_c, robot_state.right_arm.O_ddP_EE_c);
  }
  checkMatrix(O_T_EE_c);  // fan 笛卡尔末端位置控制输出
  robot_state.right_arm.O_T_EE_c = O_T_EE_c;

  printf("hasElbow: %d\n", motion.hasElbow());
  if (motion.hasElbow())
  {
    // pdos_->valid_elbow            = true;
    std::array<double, 2> elbow_c = motion.elbow;
    if (cutoff_frequency_ < kMaxCutoffFrequency)
    {
      elbow_c[0] = lowpassFilter(kDeltaT, elbow_c[0], previous_elbow_pose[0], cutoff_frequency_);
    }
    if (limit_rate_)
    {
      elbow_c[0] = limitRate(kMaxElbowVelocity, kMaxElbowAcceleration, kMaxElbowJerk, elbow_c[0],
                             robot_state.right_arm.elbow_c[0], robot_state.right_arm.delbow_c[0], robot_state.right_arm.ddelbow_c[0]);
    }
    checkElbow(elbow_c);  // fan 笛卡尔臂角位置控制输出
    // todo 笛卡尔位置臂角位置控制输出1
  }
  else
  {
    std::array<double, 2> elbow_c = {};
    // todo 笛卡尔位置臂角位置控制输出2
  }
}

template <>
void ControlLoop<CartesianVelocities>::convertMotion(const CartesianVelocities &motion, RobotStateLocal &robot_state)
{
  std::array<double, 6> O_dP_EE_c = motion.O_dP_EE;
  if (cutoff_frequency_ < kMaxCutoffFrequency)
  {
    for (size_t i = 0; i < 6; i++)
    {
      O_dP_EE_c[i] = lowpassFilter(kDeltaT, O_dP_EE_c[i], robot_state.right_arm.O_dP_EE_c[i], cutoff_frequency_);
    }
  }
  if (limit_rate_)
  {
    O_dP_EE_c = limitRate(kMaxTranslationalVelocity, kMaxTranslationalAcceleration, kMaxTranslationalJerk,
                          kMaxRotationalVelocity, kMaxRotationalAcceleration, kMaxRotationalJerk, O_dP_EE_c,
                          robot_state.right_arm.O_dP_EE_c, robot_state.right_arm.O_ddP_EE_c);
  }
  checkFinite(O_dP_EE_c);

  if (motion.hasElbow())
  {
    // pdos_->valid_elbow            = true;
    std::array<double, 2> elbow_c = motion.elbow;
    if (cutoff_frequency_ < kMaxCutoffFrequency)
    {
      elbow_c[0] = lowpassFilter(kDeltaT, elbow_c[0], robot_state.right_arm.elbow_c[0], cutoff_frequency_);
    }
    if (limit_rate_)
    {
      elbow_c[0] = limitRate(kMaxElbowVelocity, kMaxElbowAcceleration, kMaxElbowJerk, elbow_c[0],
                             robot_state.right_arm.elbow_c[0], robot_state.right_arm.delbow_c[0], robot_state.right_arm.ddelbow_c[0]);
    }
    checkElbow(elbow_c);
    // todo 笛卡尔速度臂角位置控制输出1
  }
  else
  {
    // pdos_->valid_elbow            = false;
    std::array<double, 2> elbow_c = {};
    // todo 笛卡尔速度臂角位置控制输出2
  }
}

template class ControlLoop<JointPositions>;
template class ControlLoop<JointVelocities>;
template class ControlLoop<CartesianPose>;
template class ControlLoop<CartesianVelocities>;

}  // namespace controller

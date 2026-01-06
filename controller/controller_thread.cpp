#include "controller/controller_thread.h"

#include <spdlog/spdlog.h>

#include "config/get_config.hpp"
#include "controller/message.h"

namespace controller {

ControllerThread::ControllerThread(ControllerData& data, RobotState& state)
    : data_(data),
      robot_state_(state),
      zero_force_(std::make_unique<ZeroForce>(data)),
      robot_model_(std::make_unique<SelfRobotModel>(data)),
      humanoid_robot_(std::make_unique<HumanoidRobot>())
{
  spdlog::info("控制器已创建");
  run();
}

ControllerThread::~ControllerThread()
{
  humanoid_robot_->taskStop();
  spdlog::info("控制器已安全退出");
}

void ControllerThread::run()
{
  const auto loop_period = std::chrono::milliseconds(1);  // 1ms周期
  auto begin_time        = std::chrono::steady_clock::now();

  // 主循环
  while (true)
  {
    auto start_time = std::chrono::steady_clock::now();
    int elapsed_ms  = std::chrono::duration_cast<std::chrono::milliseconds>(start_time - begin_time).count();

    if (checkSignal()) { break; }

    MODE current_mode = static_cast<MODE>(data_.current_mode.load());

    switch (current_mode)
    {
      case MODE::NOT_READY: {
        not_ready_case();
        break;
      }
      case MODE::NOT_ENABLE: {
        not_enable_case();
        
        break;
      }
      case MODE::CSP: {
        CSP_case();
        break;
      }
      case MODE::CST: {
        CST_case();
        break;
      }
    }

    // 控制循环频率
    auto end_time = std::chrono::steady_clock::now();
    auto elapsed  = end_time - start_time;

    if (elapsed < loop_period) { std::this_thread::sleep_for(loop_period - elapsed); }
    // else
    // {
      // spdlog::warn("控制循环超时: {}us", std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count());
    // }
  }
}

void ControllerThread::not_ready_case()
{
  // TODO
  if (!data_.start_sig.load()) return;

  humanoid_robot_->init_devicemanager(config::getDeviceConfig());
  humanoid_robot_->taskInit();

  data_.current_mode.store(static_cast<int>(MODE::NOT_ENABLE));
  data_.start_sig.store(false);
}

void ControllerThread::not_enable_case()
{
  if (data_.stop_sig.load())
  {
    humanoid_robot_->taskStop();

    data_.current_mode.store(static_cast<int>(MODE::NOT_READY));
    data_.stop_sig.store(false);
  }
}

void ControllerThread::idel_case()
{
  update();
}

void ControllerThread::CSP_case() {}

void ControllerThread::CSV_case() {}

// CST 模式功能：补偿/阻抗
void ControllerThread::CST_case()
{
  if (data_.cst_test_enable.load()) { zero_force_->startSinTorque(); }

  const bool impedance_enabled    = data_.impedance_enable.load();
  const bool ca_impedance_enabled = data_.cartesian_impedance_enable.load();
  const bool gravity_enabled      = data_.gravity_compensator_enable.load();
  const bool friction_enabled     = data_.friction_compensator_enable.load();

  auto reset_impendance_controller = [this]() {
    robot_.reset();
    for (auto i = 0; i < 7; ++i)
    {
      data_.tau_impedance.at(i).store(0.0);
    }
  };

  // 关节阻抗控制
  if (impedance_enabled)
  {
    if (!robot_)
    {
      robot_ = std::make_unique<Robot>(data_, robot_state_, robot_model_);
      robot_->setDefaultBehavior();
    }
    if (!robot_->runJointImpedanceOnce())
    {
      data_.impedance_enable.store(false);
      reset_impendance_controller();
      spdlog::info("runJointImpedance ENDED by motion_cbk");
    }
    // spdlog::trace("tau_impedance0:{:.3f}", data_.tau_impedance.at(0).load());
  }

  // 笛卡尔阻抗控制
  if (ca_impedance_enabled)
  {
    if (!robot_)
    {
      robot_ = std::make_unique<Robot>(data_, robot_state_, robot_model_);
      robot_->setDefaultBehavior();
      robot_state_.O_T_EE_c = robot_model_->getOTEE_ColumnMajor();
    }
    if (!robot_->runCartesianImpedanceOnce())
    {
      data_.cartesian_impedance_enable.store(false);
      reset_impendance_controller();
      spdlog::info("runCartesianImpedance ENDED by motion_cbk");
    }
    // spdlog::trace("tau_impedance0:{:.3f}", data_.tau_impedance.at(0).load());
  }

  if (!impedance_enabled && !ca_impedance_enabled)
  {
    if (robot_)
    {
      reset_impendance_controller();
      spdlog::info("Impedance ENDED by user");
    }
  }

  // 重力补偿
  robot_model_->updateGravity(gravity_enabled);

  // 摩擦力补偿
  if (friction_enabled && !impedance_enabled)
  {
    if (impedance_enabled)
    {
      // zero_force_->frictionCompensatorForImpedance();
      printf("TODO: controller_interface.cpp:66");
    }
    else
    {
      zero_force_->computeFriction();
      const double f1 = data_.tau_friction.at(0).load();
      const double f2 = data_.tau_friction.at(1).load();
      const double f3 = data_.tau_friction.at(2).load();
      const double f4 = data_.tau_friction.at(3).load();
      if (fabs(f1 + f2 + f3 + f4) > 0.1) printf("tau_friction: %.3f  %.3f  %.3f  %.3f\n", f1, f2, f3, f4);
    }
  }
  else
  {
    for (auto i = 0; i < 7; ++i)
    {
      data_.tau_friction.at(i).store(0.0);
    }
  }

  // 发送控制命令
  std::array<double, 7> tau_out;
  for (auto i = 0; i < 7; ++i)
  {
    if (!data_.cst_test_is_runing.load())
    {
      const double tau_gravity_i    = data_.tau_gravity.at(i).load();
      const double tau_friction_i   = data_.tau_friction.at(i).load();
      const double tau_impendance_i = data_.tau_impedance.at(i).load();

      tau_out.at(i) = tau_gravity_i + tau_friction_i + tau_impendance_i;
    }
    else
    {
      const double tau_test_i = data_.tau_test.at(i).load();
      tau_out.at(i)           = tau_test_i;
    }
  }
  sendControlCmd(tau_out);
}

inline bool ControllerThread::checkSignal()
{
  // 发生错误退出
  if (data_.controller_error_flg.load())
  {
    spdlog::warn("发生错误，控制器线程自动结束");
    return true;
  }

  // 任务结束退出
  if (data_.controller_end_flg.load())
  {
    spdlog::debug("收到结束信号，控制器线程自动结束");
    return true;
  }

  return false;
}

inline void ControllerThread::update()
{
  if (!data_.model_parameter_is_up_to_data.load())
  {
    std::array<double, 7> m, rx;
    for (auto i = 0; i < 7; ++i)
    {
      m.at(i)  = data_.m.at(i).load();
      rx.at(i) = data_.r_x.at(i).load();
    }
    robot_model_->setModelParam(m, rx);
    data_.model_parameter_is_up_to_data.store(true);
    spdlog::info("model_parameter_is_up_to_data");
  }
  updateModelPosition();

  updateRobotState();
}

inline void ControllerThread::sendControlCmd(std::array<double, 7> tau_cmd)
{
  int write_idx = 1 - data_.current_control_cmd.load();

  // using namespace std;
  // cout << fixed << setprecision(3);
  // cout << "sendControlCmd: ";
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    if (tau_cmd.at(i) > TAU_LIMIT.at(i))
    {
      spdlog::info("tau {} limit from:{:.3f} -> max:{}", i, tau_cmd.at(i), TAU_LIMIT.at(i));
      tau_cmd.at(i) = TAU_LIMIT.at(i);
    }
    else if (tau_cmd.at(i) < -TAU_LIMIT.at(i))
    {
      spdlog::info("tau {} limit from:{:.3f} -> max:{}", i, tau_cmd.at(i), -TAU_LIMIT.at(i));
      tau_cmd.at(i) = -TAU_LIMIT.at(i);
    }
    // cout << tau_cmd.at(i) << " ";

    data_.control_cmd[write_idx].tau_cmd.at(i) = tau_cmd.at(i);
  }

  // cout << endl;

  data_.current_control_cmd.store(write_idx);
}

// TODO 更新RobotState
void ControllerThread::updateRobotState()
{
  const auto buffer   = data_.data_buffers[data_.current_data_buffer.load()];
  robot_state_.q      = buffer.q;
  robot_state_.dq     = buffer.dq;
  robot_state_.O_T_EE = robot_model_->getOTEE_ColumnMajor();
}

void ControllerThread::updateModelPosition()
{
  auto q = controller_data.data_buffers[controller_data.current_data_buffer.load()].q;
  std::array<double, NUM_OF_JOINTS> q_out;

  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    q_out.at(i) = q.at(i) - controller_data.q_zero.at(i).load();
  }

  // printf("ControllerThread::updateModelPosition  q_zero0:%.3f, q_out0:%.3f\n", controller_data.q_zero.at(0).load(),
  // q_out.at(0));

  robot_model_->updateJoints(q_out);
}

}  // namespace controller
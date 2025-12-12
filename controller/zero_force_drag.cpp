#include "controller/zero_force_drag.h"

#include <GlobalData.h>

#include <thread>

#include "controller/message.h"
#include "controller/csv_saver.hpp"

namespace controller {

ZeroForce::ZeroForce()
{
  // model_      = std::make_unique<SelfRobotModel>();
  controller_ = std::make_unique<Controller>();
  // controller_->setDefaultBehavior();
  // controller_->runCartesianPoseImpedance();
  // controller_->runJointImpedance();
  // model_->m_.at(1) = 7.28;
  // model_->r_.at(1) = {0.16, 0, 0};
  // model_->m_.at(3) = 2.03;
  // model_->r_.at(3) = {0.18, 0, 0};
  // model_->m_.at(6) = 0.78;
  // model_->r_.at(6) = {0.24, 0, 0};
  // std::array<double, 7> m = {0, 7.28, 0, 2.03, 0, 0, 0.78};
  // std::array<double, 7> r = {0, 0.16, 0, 0.18, 0, 0, 0.24};
  // model_->setModelParam(m, r);
}

void ZeroForce::loadParameters() {}

void ZeroForce::setGravity(int value)
{
  for (auto &g : gravity_value_)
  {
    g.store(value);
  }
}

void ZeroForce::setGravity(std::array<double, NUM_OF_JOINTS> values)
{
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    gravity_value_.at(i).store(values.at(i));
  }
}

void ZeroForce::setFriction(int value)
{
  for (auto &f : friction_value_)
  {
    f.store(value);
  }
}

void ZeroForce::setFriction(std::array<double, NUM_OF_JOINTS> values)
{
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    friction_value_.at(i).store(values.at(i));
  }
}

bool ZeroForce::enableController(bool cmd)
{
  printf("enableController cmd:%d\n",cmd);
  zero_force_drag_enable_.store(cmd);
  bool res = true;
  if(cmd)
  {
   res = startThread();
  }
  return res;
}

void ZeroForce::enableImpedanceController(bool cmd)
{
  if (cmd)
  {
    startJointImpedanceThread();
  }

  controller_data.impedance_enable.store(cmd);
  impedance_controller_enable_.store(cmd);
}

void ZeroForce::enableGravityCompensator(bool cmd)
{
  gravity_compensator_enable_.store(cmd);
}

void ZeroForce::enableFrictionCompensator(bool cmd)
{
  friction_compensator_enable_.store(cmd);
}

bool ZeroForce::startThread()
{
  if (sin_torque_runing_flg_.load())
  {
    printf(RED "无法运行，请先关闭正弦测试函数！" RESET);
    return false;
  }
  printf("ZeroForce::startThread()\n");
  std::thread t(&ZeroForce::run, this);
  t.detach();
  return true;
}

void ZeroForce::startJointImpedanceThread()
{
  std::thread t([this]() { controller_->runJointImpedance(); });
  t.detach();
}

void ZeroForce::run()
{
  while (true)
  {
    updateModelPosition();

    runGravityCompensator();

    runFrictionCompensator();

    if (!setControlCmd())
    {
      printf("ZeroForce::run() return 1\n");
      return;
    }
      

    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

void ZeroForce::updateModelPosition()
{
  auto q = controller_data.data_buffers[controller_data.current_data_buffer.load()].q;

  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    current_q_.at(i) = q.at(i) - controller_data.q_zero.at(i).load();
  }
  // model_->updateJoints(current_q_);
  controller_->updateJoints(current_q_);

  // printf(COLOR_YELLOW "JointZAxis");
  // for(auto i = 0; i < NUM_OF_JOINTS; ++i)
  // {
  //    double z = model_->getJointZAxisIntersectionAngle(i);
  //    printf(" z%d:%.3f ", i, z);
  // }
  // printf("\n  " COLOR_RESET);
}

void ZeroForce::updateModelParam()
{
  // printf("ZeroForce::updateModelParam\n");
  if (NUM_OF_JOINTS != 7)
  {
    printf(RED "\nNUM_OF_JOINTS != 7\n" RESET);
    return;
  }

  std::array<double, 7> m;
  std::array<double, 7> r;
  std::array<double, 7> k_gains;
  std::array<double, 7> d_gains;

  for (int i = 0; i < 7; ++i)
  {
    m.at(i)       = m_.at(i).load();
    r.at(i)       = r_x_.at(i).load();
    k_gains.at(i) = k_gains_.at(i).load();
    d_gains.at(i) = d_gains_.at(i).load();
  }
  // model_->setModelParam(m, r);
  controller_->setModelParam(m, r);
  // controller_->setJointImpedance(k_gains);
  controller_->setJointImpedance(k_gains, d_gains);
}

void ZeroForce::runGravityCompensator()
{
  if (gravity_compensator_enable_)
  {
    gravityCompensator();
  }
  else
  {
    for (auto &v : gravity_value_)
    {
      v.store(0.0);
    }
  }
}

void ZeroForce::runFrictionCompensator()
{
  if (friction_compensator_enable_)
  {
    if (impedance_controller_enable_.load())
    {
      frictionCompensatorForImpedance();
    }
    else
    {
      frictionCompensator();
    }
  }
  else
  {
    for (auto &f : friction_value_)
    {
      f.store(0.0);
    }
  }
}

inline bool ZeroForce::setControlCmd()
{
  if (!zero_force_drag_enable_)
  {
    setFriction(0.0);
    setGravity(0.0);
    printf(RED "\nZeroForce::run() return \n" RESET);
    return false;
  }
  else
  {
    sendControlCmd();
  }
  return true;
}

inline void ZeroForce::sendControlCmd()
{
  int write_idx = 1 - controller_data.current_control_cmd.load();
  // printf("tau_out:\t");
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    const double tau_friction = gravity_value_.at(i).load();
    const double tau_grvaity  = friction_value_.at(i).load();

    double tau_out = tau_friction + tau_grvaity;

    if (impedance_controller_enable_.load())
    {
      tau_out += controller_data.tau_impedance.at(i).load();
    }
    // if (i == 0)
    // {
    //   printf("joint%d: tau_offset%.3f\n", i, tau_out - controller_data.control_cmd[1 - write_idx].tau_cmd.at(i));
    // }

    controller_data.control_cmd[write_idx].tau_cmd.at(i) = tau_out;
  }

  // printf("\n");
  controller_data.current_control_cmd.store(write_idx);
}

void ZeroForce::gravityCompensator()
{
  // printf("\n" COLOR_BLUE);
  constexpr double a_g = 24.0;
  for (int32_t i = 0; i < NUM_OF_JOINTS; ++i)
  {
    double gravity_value;

    // gravity_value = model_->getJointGravityTorque(i);
    gravity_value = controller_->getJointGravityTorque(i);

    gravity_value_.at(i).store(gravity_value);
  }
}

void ZeroForce::frictionCompensator()
{
  auto tau = controller_data.data_buffers[controller_data.current_data_buffer.load()].tau;
  auto dq  = controller_data.data_buffers[controller_data.current_data_buffer.load()].dq;
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    double taui       = tau.at(i) / p_out_.at(0) - friction_value_.at(i).load();
    double gi         = gravity_value_.at(i).load();
    double tau_offset = gi - taui;  // if move positive, than tau_offset > 0.
    double dqi        = dq.at(i);
    double tau_threshold;
    if (i == 5 & i == 6)
    {
      tau_threshold = 1.0;
    }
    else
    {
      tau_threshold = 3.0;
    }

    if (tau_offset > 3.0)
    {
      if (i == 2)
        printf(YELLOW "\n+++   , joint:%d, tau:%.3f, g:%.3f, tau_offset:%.3f, fc:%.3f" RESET, i, taui, gi,
               tau_offset, fc_.at(i).load());
      friction_value_.at(i).store(fc_.at(i).load());
    }
    else if (tau_offset < -3.0)
    {
      if (i == 2)
        printf(BLUE "\n---   , joint:%d, tau:%.3f, g:%.3f, tau_offset:%.3f, fc:%.3f" RESET, i, taui, gi,
               tau_offset, fc_.at(i).load());
      friction_value_.at(i).store(-fc_.at(i).load());
    }
    else if (std::abs(dqi) < 0.1)
    {
      friction_value_.at(i).store(0.0);
    }
  }
}

void ZeroForce::frictionCompensatorForImpedance()
{
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    double tau_imp = controller_data.tau_impedance.at(i).load();
    double fc      = fc_.at(i).load();
    if (tau_imp > 2.0)
    {
      friction_value_.at(i).store(fc);
    }
    else if (tau_imp < -2.0)
    {
      friction_value_.at(i).store(-fc);
    }
    else if (tau_imp > 1.0 || tau_imp < -1.0)
    {
      double t     = std::abs(tau_imp) - 1.0;  // 在 [0, 1] 范围内
      double blend = 10 * std::pow(t, 3) - 15 * std::pow(t, 4) + 6 * std::pow(t, 5);
      double sign  = (tau_imp > 0) ? 1.0 : -1.0;
      friction_value_.at(i).store(sign * fc * blend);
    }
    else
    {
      friction_value_.at(i).store(0.0);
    }
  }
}

void ZeroForce::runSinTorque(const double amp, const double freq) noexcept
{
  if (zero_force_drag_enable_.load())
  {
    printf(RED "无法运行，请先关闭控制器！" RESET);
    return;
  }

  auto sin_cycle = [this, amp, freq]() {
    const int col_size = 6;
    constexpr int JOINT_USING = 0;
    CsvSaver<col_size> csv_saver("/home/root/cst_test_data.csv");
    std::array<std::string, col_size> headers{"time_ms", "q", "dq", "tau_sensor", "tau_motor", "tau_send"};
    csv_saver.writeHeaders(headers);

    auto start_time = std::chrono::steady_clock::now();
    auto &g         = controller::controller_data;

    std::array<double, 7> torque_zero{0.0};
    controller_data.control_cmd[0].tau_cmd = torque_zero;
    controller_data.control_cmd[1].tau_cmd = torque_zero;

    while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(10))
    {
      double t      = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
      double torque = amp * std::sin(2 * M_PI * freq * t);
      // 设置力矩
      int write_idx = 1 - controller_data.current_control_cmd.load();

      controller_data.control_cmd[write_idx].tau_cmd.at(JOINT_USING) = torque;
      controller_data.current_control_cmd.store(write_idx);
      printf("sin_tau:%.3f\n", torque);

      // save as csv
      bool has_data = g.data_buffers[g.current_data_buffer.load()].has_data;
      if (has_data)
      {
        long long time_ms = g.data_buffers[g.current_data_buffer.load()].time_ms;
        double q          = g.data_buffers[g.current_data_buffer.load()].q.at(JOINT_USING);
        double dq         = g.data_buffers[g.current_data_buffer.load()].dq.at(JOINT_USING);
        double tau        = g.data_buffers[g.current_data_buffer.load()].tau.at(JOINT_USING);
        double tau_motor  = g.data_buffers[g.current_data_buffer.load()].tau_motor.at(JOINT_USING);
        double tau_send   = g.control_cmd[g.current_control_cmd.load()].tau_cmd.at(JOINT_USING);
        g.data_buffers[g.current_data_buffer.load()].has_data = false;

        std::array<double, col_size> row_data = {static_cast<double>(time_ms), q, dq, tau, tau_motor, tau_send};
        csv_saver.writeRow(row_data);
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    controller_data.control_cmd[0].tau_cmd = torque_zero;
    controller_data.control_cmd[1].tau_cmd = torque_zero;
    g.cst_enable_status_.store(0);
    g.cst_test_enable.store(false);
    printf(YELLOW "runSinTorque finished\n" RESET);
  };
  std::thread t(sin_cycle);
  t.detach();
}

}  // namespace controller
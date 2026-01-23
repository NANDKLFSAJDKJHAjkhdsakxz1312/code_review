#include "controller/zero_force_drag.h"

#include <spdlog/spdlog.h>

#include <iostream>
#include <thread>

#include "controller/controller_data.h"
#include "controller/csv_saver.hpp"
#include "controller/message.h"

namespace controller {
void ZeroForce::loadParameters() {}

void ZeroForce::setGravity(int value)
{
  for (auto& g : gravity_value_)
  {
    g.store(value);
  }
}

void ZeroForce::setGravity(std::array<double, JOINT_SIZE> values)
{
  for (auto i = 0; i < JOINT_SIZE; ++i)
  {
    gravity_value_.at(i).store(values.at(i));
  }
}

void ZeroForce::setFriction(int value)
{
  for (auto& f : friction_value_)
  {
    f.store(value);
  }
}

void ZeroForce::setFriction(std::array<double, JOINT_SIZE> values)
{
  for (auto i = 0; i < JOINT_SIZE; ++i)
  {
    friction_value_.at(i).store(values.at(i));
  }
}

bool ZeroForce::enableController(bool cmd)
{
  printf("enableController cmd:%d\n", cmd);
  zero_force_drag_enable_.store(cmd);
  bool res = true;
  if (cmd) { res = startThread(); }
  return res;
}

void ZeroForce::enableImpedanceController(bool cmd)
{
  if (cmd) { startJointImpedanceThread(); }

  data_.impedance_enable.store(cmd);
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
  auto q = data_.hr_data.data_buffers[data_.hr_data.current_data_buffer.load()].q;

  // for (auto i = 0; i < JOINT_SIZE; ++i)
  // {
  //   current_q_.at(i) = q.at(i) - data_.q_zero.at(i).load();
  // }
  // model_->updateJoints(current_q_);
  controller_->updateJoints(current_q_);

  // printf(COLOR_YELLOW "JointZAxis");
  // for(auto i = 0; i < JOINT_SIZE; ++i)
  // {
  //    double z = model_->getJointZAxisIntersectionAngle(i);
  //    printf(" z%d:%.3f ", i, z);
  // }
  // printf("\n  " COLOR_RESET);
}

void ZeroForce::updateModelParam()
{
  // printf("ZeroForce::updateModelParam\n");
  if (JOINT_SIZE != 7)
  {
    printf(RED "\nJOINT_SIZE != 7\n" RESET);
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
  if (gravity_compensator_enable_) { gravityCompensator(); }
  else
  {
    for (auto& v : gravity_value_)
    {
      v.store(0.0);
    }
  }
}

void ZeroForce::runFrictionCompensator()
{
  if (friction_compensator_enable_)
  {
    if (impedance_controller_enable_.load()) { frictionCompensatorForImpedance(); }
    else
    {
      frictionCompensator();
    }
  }
  else
  {
    for (auto& f : friction_value_)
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
  int write_idx = 1 - data_.hr_data.current_control_cmd.load();
  // printf("tau_out:\t");
  for (auto i = 0; i < JOINT_SIZE; ++i)
  {
    const double tau_friction = gravity_value_.at(i).load();
    const double tau_grvaity  = friction_value_.at(i).load();

    double tau_out = tau_friction + tau_grvaity;

    if (impedance_controller_enable_.load()) { tau_out += data_.tau_impedance.at(i).load(); }
    // if (i == 0)
    // {
    //   printf("joint%d: tau_offset%.3f\n", i, tau_out - controller_data.control_cmd[1 - write_idx].tau_cmd.at(i));
    // }

    data_.hr_data.control_cmd[write_idx].tau_d.at(i) = tau_out;
  }

  // printf("\n");
  // data_.hr_data.control_cmd[write_idx].control_type = HumanoidRobotData::ControlType::kCST;
  data_.hr_data.current_control_cmd.store(write_idx);
}

void ZeroForce::gravityCompensator()
{
  // printf("\n" COLOR_BLUE);
  constexpr double a_g = 24.0;
  for (int32_t i = 0; i < JOINT_SIZE; ++i)
  {
    double gravity_value;

    // gravity_value = model_->getJointGravityTorque(i);
    gravity_value = controller_->getJointGravityTorque(i);

    gravity_value_.at(i).store(gravity_value);
  }
}

void ZeroForce::computeFriction()
{
  const auto tau = data_.hr_data.data_buffers[data_.hr_data.current_data_buffer.load()].tau;
  const auto dq  = data_.hr_data.data_buffers[data_.hr_data.current_data_buffer.load()].dq;
  const auto& fc = data_.left_arm.fc;
  const auto& g  = data_.tau_gravity;
  auto& f_out    = data_.tau_friction;

  std::array<double, 7> tau_f;

  // TODO tau_filted
  std::array<double, 7> tau_filted;

  for (auto i = 0; i < 7; ++i)
  {
    const double taui       = tau.at(i) / 1.63 - data_.tau_friction.at(i).load();
    const double gi         = g.at(i);
    const double tau_offset = gi - taui;  // if move positive, than tau_offset > 0.
    const double dqi        = dq.at(i);
    double tau_threshold;
    if (i == 2 || i == 5 || i == 6) { tau_threshold = 1.0; }
    else
    {
      tau_threshold = 3.0;
    }

    if (tau_offset > tau_threshold)
    {
      tau_f.at(i) = fc.at(i).load();

      // if (i == 5)
      // {
      //   spdlog::info("+++joint:{}, tau_sensor:{:.3f}, tau_offset:{:.3f}, tau_f: {:.3f}", i, tau.at(0), tau_offset,
      //   tau_f.at(0));
      // }
    }
    else if (tau_offset < -tau_threshold) { tau_f.at(i) = -fc.at(i).load(); }
    else if (std::abs(dqi) < 0.1) { tau_f.at(i) = 0.0; }

    f_out.at(i).store(tau_f.at(i));
  }
}

void ZeroForce::frictionCompensator()
{
  auto tau = data_.hr_data.data_buffers[data_.hr_data.current_data_buffer.load()].tau;
  auto dq  = data_.hr_data.data_buffers[data_.hr_data.current_data_buffer.load()].dq;

  std::array<double, JOINT_SIZE> tau_filted;

  // if (cutoff_frequency_ < kMaxCutoffFrequency)
  // {
  //   for (size_t i = 0; i < 7; i++)
  //   {
  //     tau_filted[i] = lowpassFilter(kDeltaT, tau[i], previous_joint_position[i], cutoff_frequency_);
  //   }
  // }

  for (auto i = 0; i < JOINT_SIZE; ++i)
  {
    double taui       = tau.at(i) / p_out_.at(0) - friction_value_.at(i).load();
    double gi         = gravity_value_.at(i).load();
    double tau_offset = gi - taui;  // if move positive, than tau_offset > 0.
    double dqi        = dq.at(i);
    double tau_threshold;
    if (i == 5 & i == 6) { tau_threshold = 1.0; }
    else
    {
      tau_threshold = 3.0;
    }

    if (tau_offset > tau_threshold)
    {
      if (i == 2)
        printf(YELLOW "\n+++   , joint:%d, tau:%.3f, g:%.3f, tau_offset:%.3f, fc:%.3f" RESET, i, taui, gi, tau_offset,
               fc_.at(i).load());
      friction_value_.at(i).store(fc_.at(i).load());
    }
    else if (tau_offset < -tau_threshold)
    {
      if (i == 2)
        printf(BLUE "\n---   , joint:%d, tau:%.3f, g:%.3f, tau_offset:%.3f, fc:%.3f" RESET, i, taui, gi, tau_offset,
               fc_.at(i).load());
      friction_value_.at(i).store(-fc_.at(i).load());
    }
    else if (std::abs(dqi) < 0.1) { friction_value_.at(i).store(0.0); }
  }
}

void ZeroForce::frictionCompensatorForImpedance()
{
  for (auto i = 0; i < JOINT_SIZE; ++i)
  {
    double tau_imp = data_.tau_impedance.at(i).load();
    double fc      = fc_.at(i).load();
    if (tau_imp > 2.0) { friction_value_.at(i).store(fc); }
    else if (tau_imp < -2.0) { friction_value_.at(i).store(-fc); }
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

void ZeroForce::startSinTorque()
{
  if (!cst_test_is_runing_)
  {
    cst_test_is_runing_ = true;
    data_.cst_test_is_runing.store(true);
    const double amp  = data_.cst_test_amp.load();
    const double freq = data_.cst_test_freq.load();
    runSinTorque(amp, freq);
  }
  // else
  // {
  // spdlog::warn("cst_test_is_runing");
  // }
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
    int joint_idx      = data_.cst_test_joint.load();
    CsvSaver<col_size> csv_saver("/home/root/cst_test_data.csv");
    std::array<std::string, col_size> headers{"time_ms", "q", "dq", "tau_sensor", "tau_motor", "tau_send"};
    csv_saver.writeHeaders(headers);

    auto& data_buffer = data_.hr_data.data_buffers;
    auto& current_data = data_.hr_data.current_data_buffer;
    auto& cmd_buffer = data_.hr_data.control_cmd;
    auto& current_cmd = data_.hr_data.current_control_cmd;
    auto start_time          = std::chrono::steady_clock::now();
    long long time_ms_beging = data_buffer[current_data.load()].time_ms;

    while (std::chrono::steady_clock::now() - start_time < std::chrono::seconds(10))
    {
      double t      = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
      double torque = amp * std::sin(2 * M_PI * freq * t);
      // 设置力矩
      data_.tau_test.at(joint_idx).store(torque);
      // printf("sin_tau:%.3f\n", torque);

      // save as csv
      bool has_data = data_buffer[current_data].has_data;
      if (has_data)
      {
        long long time_ms = data_buffer[current_data.load()].time_ms;
        double q          = data_buffer[current_data.load()].q.at(joint_idx);
        double dq         = data_buffer[current_data.load()].dq.at(joint_idx);
        double tau        = data_buffer[current_data.load()].tau.at(joint_idx);
        double tau_motor  = data_buffer[current_data.load()].tau_motor.at(joint_idx);
        double tau_send   = cmd_buffer[current_cmd.load()].tau_d.at(joint_idx);
        data_buffer[current_cmd.load()].has_data = false;

        std::cout << time_ms << " " << static_cast<double>(time_ms - time_ms_beging) << "\n";

        std::array<double, col_size> row_data = {
            static_cast<double>(time_ms - time_ms_beging), q, dq, tau, tau_motor, tau_send};
        csv_saver.writeRow(row_data);
      }

      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    for (auto i = 0; i < 7; ++i)
    {
      data_.tau_test.at(i).store(0.0);
    }

    data_.cst_enable_status_.store(false);
    data_.cst_test_enable.store(false);
    data_.cst_test_is_runing.store(false);
    cst_test_is_runing_ = false;
    printf(YELLOW "runSinTorque finished\n" RESET);
  };
  std::thread t(sin_cycle);
  t.detach();
}

}  // namespace controller
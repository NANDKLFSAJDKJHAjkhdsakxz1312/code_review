#include "controller/identifier.h"

#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

#include "GlobalData.h"
#include "controller/csv_saver.hpp"

#define COLOR_RED    "\033[31m"
#define COLOR_YELLOW "\033[33m"
#define COLOR_RESET  "\033[0m"

namespace controller {
Identifier::Identifier(const std::array<bool, JOINT_COUNTS> joint_control_status, const bool csv_saving)
    : joint_control_status_(joint_control_status), csv_saving_(csv_saving),m_globalData(GlobalData::getInstance())
{
  int count = 0;
  for (const bool &i : joint_control_status)
  {
    count++;
    if (i == 0)
      continue;
    joint_idx_ = count - 1;
    break;
  }
}

void Identifier::run()
{
  const int col_size = 5;
  CsvSaver<col_size> csv_saver("/home/root/identify_data.csv");
  auto start_time = std::chrono::steady_clock::now();
  double elapsed_time;

  int count = 0;
  for (auto &i : m_globalData.low_freq.joint_control_status)
  {
    i = joint_control_status_.at(count);
    count++;
  }

  if (csv_saving_)
  {
    std::array<std::string, col_size> headers{"time_ms", "q", "dq", "tau_sensor", "tau_motor"};
    csv_saver.writeHeaders(headers);
    // file_.open(csv_saving_path);
    // if (!file_.is_open())
    // {
    //   printf(COLOR_RED "\npath: %s open filed!\n" COLOR_RESET, csv_saving_path);
    //   return;
    // }
    // else
    // {
    //   file_ << "time_ms,q,dq,tau_sensor,tau_motor\n";
    //   file_ << std::fixed << std::setprecision(4);
    // }
  }

  cycle_info_.clear();
  total_time_ = 0;
  for (const double &v_max : v_max_vector)
  {
    CycleInfo info;
    info.v_max      = v_max;
    info.cycle_time = (rad_max_vector.at(joint_idx_) / v_max) * 2.0 + 2.0;
    info.end_time   = total_time_ + info.cycle_time;
    total_time_     = info.end_time;
    std::cout << info.v_max << " " << info.cycle_time << " " << info.end_time << std::endl;
    cycle_info_.push_back(std::move(info));
  }
  while (true)
  {
    // auto current_time = std::chrono::steady_clock::now();
    // elapsed_time      = std::chrono::duration<double>(current_time - start_time).count();
    // auto &g           = data_;

    // double vel = computeVelocity(elapsed_time);
    // // printf("vel:%.3f, elapsed_time%.3f\n",vel, elapsed_time);

    // m_globalData.high_freq.target_vel_rad.at(joint_idx_) = vel;

    // bool has_data = g.data_buffers[g.current_data_buffer.load()].has_data;
    // if (has_data)
    // {
    //   long long time_ms = g.data_buffers[g.current_data_buffer.load()].time_ms;
    //   double q          = g.data_buffers[g.current_data_buffer.load()].q.at(joint_idx_);
    //   double dq         = g.data_buffers[g.current_data_buffer.load()].dq.at(joint_idx_);
    //   double tau        = g.data_buffers[g.current_data_buffer.load()].tau.at(joint_idx_);
    //   double tau_motor  = g.data_buffers[g.current_data_buffer.load()].tau_motor.at(joint_idx_);
    //   g.data_buffers[g.current_data_buffer.load()].has_data = false;
    //   // if(q >= 0.99 && q <= 1.01)
    //   // {
    //   //   printf("elapsed_time: %.4f, time_ms:%lld, q0:%.4f, dq0:%.4f, tau_sensor0:%.4f, tau_motor0:%.4f\n",
    //   //     elapsed_time, time_ms, q, dq, tau, tau_motor);
    //   // }

    //   if (csv_saving_)
    //   {
    //     std::array<double, col_size> row_data = {static_cast<double>(time_ms), q, dq, tau, tau_motor};
    //     csv_saver.writeRow(row_data);
    //     // file_ << time_ms << "," << q << "," << dq << "," << tau << "," << tau_motor << "\n";
    //   }
    // }

    // if (elapsed_time > total_time_)
    // {
    //   m_globalData.high_freq.target_vel_rad.at(joint_idx_) = 0;
    //   break;
    // }

    // std::this_thread::sleep_for(std::chrono::milliseconds(1));
  } // TODO

  printf(COLOR_YELLOW "\nrun finish: joint_idx:%d  csv_sav:%d\n" COLOR_RESET, joint_idx_, csv_saving_);

  if (csv_saving_)
  {
    file_.close();
    printf(COLOR_YELLOW "csv saving at: :%s\n" COLOR_RESET, csv_saving_path);
  }
}

double Identifier::computeVelocity(const double &time)
{
  if (cycle_info_.front().end_time <= time)
  {
    std::cout << "push " << cycle_info_.front().v_max << std::endl;
    cycle_info_.pop_front();
  }
  if (cycle_info_.empty())
  {
    return 0.0;
  }
  const CycleInfo &info = cycle_info_.front();
  double cycle_time     = info.cycle_time;
  double v_max          = info.v_max;
  double mod_time       = time - info.end_time + cycle_time;
  // std::cout << "time:" << time << " end_time:" << info.end_time << " mod_time:" << mod_time << std::endl;

  const double T_ramp       = 0.5;                       // 启停阶段
  const double T_steady     = (cycle_time - 2.0) / 2.0;  // 匀速阶段
  const double T_transition = 1.0;                       // 切换阶段

  if (mod_time < T_ramp)
  {
    // 启动阶段
    double normalized_t = mod_time / T_ramp;
    double blend = 10 * std::pow(normalized_t, 3) - 15 * std::pow(normalized_t, 4) + 6 * std::pow(normalized_t, 5);
    printf("start: v= %.3f, time=%.3f, info.end_time=%.3f, info.cycle_time=%.3f\n", v_max * blend, time, info.end_time,
           info.cycle_time);
    return v_max * blend;  // 0 → +0.5
  }
  else if (mod_time < T_ramp + T_steady)
  {
    // 正向匀速阶段
    return v_max;
  }
  else if (mod_time < T_ramp + T_steady + T_transition)
  {
    // 正向→反向切换阶段
    double t_transition = mod_time - T_ramp - T_steady;
    double normalized_t = t_transition / T_transition;
    double blend = 10 * std::pow(normalized_t, 3) - 15 * std::pow(normalized_t, 4) + 6 * std::pow(normalized_t, 5);
    return v_max * (1.0 - 2.0 * blend);  // +0.5 → -0.5
  }
  else if (mod_time < T_ramp + T_steady + T_transition + T_steady)
  {
    // 反向匀速阶段
    return -v_max;
  }
  else
  {
    // 停止阶段
    double t_ramp       = mod_time - (T_ramp + T_steady + T_transition + T_steady);
    double normalized_t = t_ramp / T_ramp;
    double blend = 10 * std::pow(normalized_t, 3) - 15 * std::pow(normalized_t, 4) + 6 * std::pow(normalized_t, 5);
    return -v_max * (1.0 - blend);  // -0.5 → 0
  }
}

void Identifier::dataLog() {}

}  // namespace controller
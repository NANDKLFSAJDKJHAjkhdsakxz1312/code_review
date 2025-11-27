#include "controller/zero_force_drag.h"

#include <thread>

#define COLOR_RED    "\033[31m"
#define COLOR_YELLOW "\033[33m"
#define COLOR_BLUE   "\033[34m"
#define COLOR_RESET  "\033[0m"

namespace controller {

ZeroForce::ZeroForce()
{
  model_ = std::make_unique<SelfRobotModel>();
  controller_ = std::make_unique<Controller>();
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
  printf(COLOR_YELLOW "\nZeroForce::ZeroForce()\n" COLOR_RESET);
}

void ZeroForce::loadParameters() {}

void ZeroForce::startThread()
{
  std::thread t(&ZeroForce::run, this);
  t.detach();
}

void ZeroForce::startJointImpedanceThread()
{
  std::thread t([this](){controller_->runJointImpedance();});
  t.detach();
}

void ZeroForce::run()
{
  // std::array<std::deque<double>, NUM_OF_JOINTS> tau_deque;
  // int                                           delay_count = 0;

  // auto tau = data_buffers[current_data_buffer.load()].tau;
  // for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  // {
  //   tau_deque.at(i).assign(100, tau.at(i));
  // }

  while (true)
  {
    // updateTauDeque(tau_deque, delay_count);

    updateModelPosition();

    setGravityCompensator();

    setFrictionCompensator();

    if (setControlCmd())
      return;

    usleep(4000);  // 4000: 4ms, 250Hz
  }
}

void ZeroForce::updateModelPosition()
{
  auto q = controller_data.data_buffers[controller_data.current_data_buffer.load()].q;

  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    current_q_.at(i) = q.at(i) - q_offset_.at(i);
  }
  model_->updateJoints(current_q_);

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
  if (NUM_OF_JOINTS != 7)
  {
    printf(COLOR_RED "\nNUM_OF_JOINTS != 7\n" COLOR_RESET);
    return;
  }

  std::array<double, 7> m;
  std::array<double, 7> r;

  for (int i = 0; i < 7; ++i)
  {
    m.at(i) = a_g_.at(i).load();
    r.at(i) = r_x_.at(i).load();
  }
  model_->setModelParam(m, r);
}

void ZeroForce::updateTauDeque(std::array<std::deque<double>, NUM_OF_JOINTS> &tau_deque, int &delay_count)
{
  auto tau = controller_data.data_buffers[controller_data.current_data_buffer.load()].tau;
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    tau_deque.at(i).pop_front();
    tau_deque.at(i).push_back(tau.at(i));
  }

  // if(delay_count == 500)
  // {
  //     delay_count = 0;
  // }

  // if(delay_count != 0)
  // {
  //     delay_count++;
  //     printf("%d ",delay_count);
  //     return;
  // }

  double tau_offset = tau_deque.at(0).back() - tau_deque.at(0).front();
  double v          = controller_data.data_buffers[controller_data.current_data_buffer.load()].dq.at(0);
  // if(tau_offset > 2.0)
  // {
  //     friction_compensation_coeff_.store(-(tau_offset - 2.0));
  // } else if(tau_offset < -2.0)
  // {
  //     friction_compensation_coeff_.store(-(tau_offset + 2.0));
  // } else {
  //     friction_compensation_coeff_.store(0.0);
  // }

  // printf(COLOR_YELLOW "\n tau_offset=%.3f, v=%.3f" COLOR_RESET, tau_offset, v);

  // if(v > 0.04)
  // {
  //     return;
  // }

  // if(tau_offset > 1.0)
  // {
  //     if(friction_compensation_status_.load() == 0) // 0 -> -1
  //     {
  //         friction_compensation_status_.store(-1);
  //         printf(COLOR_YELLOW "\n0 -> -1      tau_offset=%.3f, v=%.3f" COLOR_RESET, tau_offset, v);
  //     }
  //     else if(friction_compensation_status_.load() == 1) // 1 -> 0
  //     {
  //         friction_compensation_status_.store(0);
  //         delay_count = 1;
  //         printf(COLOR_BLUE "\n1 -> 0   tau_offset=%.3f, v=%.3f" COLOR_RESET, tau_offset, v);
  //     }
  // }
  // else if(tau_offset < -1.0)
  // {
  //     if(friction_compensation_status_.load() == -1) // -1 -> 0
  //     {
  //         friction_compensation_status_.store(0);
  //         delay_count = 1;
  //         printf(COLOR_BLUE "\n-1 -> 0   tau_offset=%.3f, v=%.3f" COLOR_RESET, tau_offset, v);
  //     }
  //     else if(friction_compensation_status_.load() == 0) // 0 -> 1
  //     {
  //         friction_compensation_status_.store(1);
  //         printf(COLOR_YELLOW "\n0 -> 1   tau_offset=%.3f, v=%.3f" COLOR_RESET, tau_offset, v);
  //     }
  // }
}

void ZeroForce::setGravityCompensator()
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

void ZeroForce::setFrictionCompensator()
{
  if (friction_compensator_enable_)
  {
    frictionCompensator();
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
    printf(COLOR_RED "\nZeroForce::run() return \n" COLOR_RESET);
    return true;
  }
  else
  {
    // printf(COLOR_YELLOW "sendControlCmd \n" COLOR_RESET);
    sendControlCmd();
  }
  return false;
}

inline void ZeroForce::sendControlCmd()
{
  int write_idx = 1 - controller_data.current_control_cmd.load();
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    const double &tau_f = gravity_value_.at(i).load();
    const double &tau_g = friction_value_.at(i).load();
    // const double& p_out = p_out_.at(i).load();
    double tau_out = (tau_f + tau_g) / p_out_.at(0).load();
    // if(i == 6)
    // {
    //     const double tau_sensor6 = data_buffers[current_data_buffer].tau.at(6);
    //     tau_out = tau_sensor6 / (-(0.2));
    //     printf(COLOR_BLUE "\n joint:%d, tau_in:%.3f, tau_out:%.3f" COLOR_RESET, i, tau_sensor6, tau_out);
    // }
    controller_data.control_cmd[write_idx].tau_cmd.at(i) = tau_out;

    // if(i == 3)
    //     printf(COLOR_YELLOW "\n joint:%d, tau_f:%.3f, tau_g:%.3f, tau_out:%.3f" COLOR_RESET, i, tau_f, tau_g,
    //     tau_out);
  }
  controller_data.current_control_cmd.store(write_idx);
}

void ZeroForce::gravityCompensator()
{
  // printf("\n" COLOR_BLUE);
  constexpr double a_g = 24.0;
  for (int32_t i = 0; i < NUM_OF_JOINTS; ++i)
  {
    double gravity_value;
    // const double    &q     = data_buffers[current_data_buffer.load()].q.at(i);
    // const double     phi_g = phi_g_.at(i).load();
    // const double q_mod = q + phi_g;
    // if (i == 0)
    // {
    //   const double q2     = data_buffers[current_data_buffer.load()].q.at(1);
    //   const double phi_g2 = phi_g_.at(1).load();
    //   const double k_q2   = std::cos(q2 + phi_g2);
    //   gravity_value       = k_q2 * a_g * std::sin(q_mod);
    // }
    // else if (i == 1)
    // {
    //   auto   rot    = model_->getJointPoseInWorld(i);
    //   double g_c    = a_g * rot(0, 2) * std::sin(q_mod);  // rot(1,2) always = 0
    //   gravity_value = g_c;
    // }
    // else
    {
      gravity_value = model_->getJointGravityTorque(i);
    }

    gravity_value_.at(i).store(gravity_value);
  }
}

void ZeroForce::frictionCompensator()
{
  // double tau_offset = tau_deque.at(0).back() - tau_deque.at(0).front();

  // double coeff = friction_compensation_coeff_.load();
  // if(coeff != 0.0)
  //     printf("\n coeff:%.3f", coeff);
  // if(coeff > 1)
  // {
  //     coeff = 1;
  // } else if(coeff < -1)
  // {
  //     coeff = -1;
  // }
  // friction_value_.at(0).store( coeff * fc_.at(0));
  // int s = friction_compensation_status_.load();

  // if(s == 1)
  // {
  //     printf(COLOR_YELLOW "\nset to %d" COLOR_RESET, s);
  //     friction_value_.at(0).store(fc_.at(0));
  // } else if (s == -1)
  // {
  //     printf(COLOR_YELLOW "\nset to %d" COLOR_RESET, s);
  //     friction_value_.at(0).store(-fc_.at(0));
  // } else {
  //     friction_value_.at(0).store(0.0);
  // }

  auto tau = controller_data.data_buffers[controller_data.current_data_buffer.load()].tau;
  auto dq  = controller_data.data_buffers[controller_data.current_data_buffer.load()].dq;
  for (auto i = 0; i < NUM_OF_JOINTS; ++i)
  {
    double taui       = tau.at(i) - friction_value_.at(i).load();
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
        printf(COLOR_YELLOW "\n+++   , joint:%d, tau:%.3f, g:%.3f, tau_offset:%.3f, fc:%.3f" COLOR_RESET, i, taui, gi,
               tau_offset, fc_.at(i).load());
      friction_value_.at(i).store(fc_.at(i).load());
    }
    else if (tau_offset < -3.0)
    {
      if (i == 2)
        printf(COLOR_BLUE "\n---   , joint:%d, tau:%.3f, g:%.3f, tau_offset:%.3f, fc:%.3f" COLOR_RESET, i, taui, gi,
               tau_offset, fc_.at(i).load());
      friction_value_.at(i).store(-fc_.at(i).load());
    }
    else if (std::abs(dqi) < 0.1)
    {
      friction_value_.at(i).store(0.0);
    }
  }
}

}  // namespace controller
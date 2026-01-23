#include "controller/controller_thread.h"

#include <spdlog/spdlog.h>

#include "config/get_config.hpp"
#include "controller/message.h"
#include "controller/robot_model_pino.h"
#include "controller/robot_model_self.h"

namespace controller {

ControllerThread::ControllerThread(ControllerData& data)
    : data_(data),
      robot_state_(data.state),
      zero_force_(std::make_unique<ZeroForce>(data)),
      // robot_model_(std::make_unique<SelfRobotModel>(data)),
      humanoid_robot_(std::make_unique<HumanoidRobot>(data_.hr_data)),
      jog_controller_(std::make_unique<JogControl>(data))
{
  spdlog::info("控制器已创建");
  // 读取URDF文件内容
  std::string urdf_content = readUrdfFile("../data/duo_arm.urdf");

  // std::cout << urdf_content << std::endl;

  robot_model_ = std::make_unique<PinoRobotModel>(urdf_content);

  // std::cout << urdf_content << std::endl;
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

    if(data_.current_mode.load() != CurrentMode::kNotReady)
    {
      update();
    }

    switch (data_.current_mode.load())
    {
      case CurrentMode::kNotReady: {
        not_ready_case();
        break;
      }
      case CurrentMode::kNotEnable: {
        not_enable_case();
        break;
      }
      case CurrentMode::kCSP: {
        CSP_case();
        break;
      }
      case CurrentMode::kCST: {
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
    // spdlog::warn("控制循环超时: {}us",
    // std::chrono::duration_cast<std::chrono::microseconds>(elapsed).count());
    // }
  }
}

void ControllerThread::not_ready_case()
{
  // TODO
  if (!data_.start_sig.load()) return;

  humanoid_robot_->init_devicemanager(config::getDeviceConfig());
  humanoid_robot_->taskInit();

  data_.current_mode.store(CurrentMode::kNotEnable);
  data_.state.current_mode = RobotMode::kNotEnable;
  data_.start_sig.store(false);
}

void ControllerThread::not_enable_case()
{
  // printf("not_enable_case: stop_sig:%d, enable_sig:%d\n",data_.stop_sig.load(),data_.enable_sig.load());
  // 停止任务信号
  if (data_.stop_sig.load())
  {
    printf("data_.stop_sig.load()\n");
    humanoid_robot_->taskStop();

    data_.current_mode.store(CurrentMode::kNotReady);
    data_.state.current_mode = RobotMode::kNotStart;
    data_.stop_sig.store(false);
    return;
  }

  // 使能信号
  if (data_.enable_sig.load())
  {
    // printf("data_.enable_sig.load()\n");
    bool return_value = false;
    if (data_.enable_mode.load() == RequsetMode::kCSP)
    {
      printf("RequsetMode::kCSP\n");
      return_value = humanoid_robot_->requestEnable(OP_MODE::CSP_Mode);
      if(return_value)
      {
        printf("当前模式: CSP\n");
         data_.current_mode.store(CurrentMode::kCSP);
         data_.state.current_mode = RobotMode::kCSP;
      }
    }
    else if (data_.enable_mode.load() == RequsetMode::kCST)
    {
      printf("RequsetMode::kCST\n");
      return_value = humanoid_robot_->requestEnable(OP_MODE::CST_Mode);
       if(return_value)
      {
        printf("当前模式: CST\n");
         data_.current_mode.store(CurrentMode::kCST);
         data_.state.current_mode = RobotMode::kCST;
      }
    }

    if (!return_value) { spdlog::warn("硬件未就绪，禁止使能"); }

    data_.enable_sig.store(false);
    data_.enable_sus.store(return_value);
    return;
  }
}

bool ControllerThread::defaultOpBehavior()
{
  if (data_.disable_flg.load())
  {
    humanoid_robot_->requestDisable();
    data_.disable_flg.store(false);
    data_.current_mode.store(CurrentMode::kNotEnable);
    data_.state.current_mode = RobotMode::kNotEnable;
    printf("已下使能\n");
    return false;
  }
  return true;
}

void ControllerThread::CSP_case()
{
  if (!defaultOpBehavior()) { return; }
  // 点动超时检查
  if (data_.jog_sig.load())
  {
    auto now       = std::chrono::steady_clock::now();
    auto last_call = data_.jog_last_call.load();
    auto elapsed   = std::chrono::duration_cast<std::chrono::milliseconds>(now - last_call);

    if (elapsed > std::chrono::milliseconds(100))
    {  // 100ms超时
      data_.jog_sig.store(false);
      // printf("点动超时停止\n");
    }
    else
    {
      auto joint = data_.jog_joint.load();
      auto direction = data_.jog_direction.load();
      jog_controller_->move(joint, direction);
      // printf("点动已请求\n");
    }

  }
}

void ControllerThread::CSV_case()
{
  if (!defaultOpBehavior()) { return; }
}

// CST 模式功能：补偿/阻抗
void ControllerThread::CST_case()
{
  if (!defaultOpBehavior()) { return; }
  if (data_.cst_test_enable.load()) { zero_force_->startSinTorque(); }

  const bool impedance_enabled    = data_.impedance_enable.load();
  const bool ca_impedance_enabled = data_.cartesian_impedance_enable.load();
  const bool gravity_enabled      = data_.gravity_compensator_enable.load();
  const bool friction_enabled     = data_.friction_compensator_enable.load();

  auto reset_impendance_controller = [this]() {
    robot_.reset();
    for (auto i = 0; i < JOINT_SIZE; ++i)
    {
      data_.tau_impedance.at(i).store(0.0);
    }
  };

  // 关节阻抗控制
  // if (impedance_enabled)
  // {
  //   if (!robot_)
  //   {
  //     robot_ = std::make_unique<Robot>(data_, robot_state_, robot_model_);
  //     robot_->setDefaultBehavior();
  //   }
  //   if (!robot_->runJointImpedanceOnce())
  //   {
  //     data_.impedance_enable.store(false);
  //     reset_impendance_controller();
  //     spdlog::info("runJointImpedance ENDED by motion_cbk");
  //   }
  //   // spdlog::trace("tau_impedance0:{:.3f}", data_.tau_impedance.at(0).load());
  // }

  // 笛卡尔阻抗控制
  // if (ca_impedance_enabled)
  // {
  //   if (!robot_)
  //   {
  //     robot_ = std::make_unique<Robot>(data_, robot_state_, robot_model_);
  //     robot_->setDefaultBehavior();
  //     robot_state_.O_T_EE_c = robot_model_->getOTEE_ColumnMajor();
  //   }
  //   if (!robot_->runCartesianImpedanceOnce())
  //   {
  //     data_.cartesian_impedance_enable.store(false);
  //     reset_impendance_controller();
  //     spdlog::info("runCartesianImpedance ENDED by motion_cbk");
  //   }
  //   // spdlog::trace("tau_impedance0:{:.3f}", data_.tau_impedance.at(0).load());
  // }

  // if (!impedance_enabled && !ca_impedance_enabled)
  // {
  //   if (robot_)
  //   {
  //     reset_impendance_controller();
  //     spdlog::info("Impedance ENDED by user");
  //   }
  // }

  // 重力补偿
  // robot_model_->updateGravity(gravity_enabled);

  // 摩擦力补偿
  // if (friction_enabled && !impedance_enabled)
  // {
  //   if (impedance_enabled)
  //   {
  //     // zero_force_->frictionCompensatorForImpedance();
  //     printf("TODO: controller_interface.cpp:66");
  //   }
  //   else
  //   {
  //     zero_force_->computeFriction();
  //     const double f1 = data_.tau_friction.at(0).load();
  //     const double f2 = data_.tau_friction.at(1).load();
  //     const double f3 = data_.tau_friction.at(2).load();
  //     const double f4 = data_.tau_friction.at(3).load();
  //     if (fabs(f1 + f2 + f3 + f4) > 0.1) printf("tau_friction: %.3f  %.3f  %.3f  %.3f\n", f1, f2, f3, f4);
  //   }
  // }
  // else
  // {
  //   for (auto i = 0; i < JOINT_SIZE; ++i)
  //   {
  //     data_.tau_friction.at(i).store(0.0);
  //   }
  // }

  // 发送控制命令
  // std::array<double, JOINT_SIZE> tau_out;
  // for (auto i = 0; i < JOINT_SIZE; ++i)
  // {
  //   if (!data_.cst_test_is_runing.load())
  //   {
  //     const double tau_gravity_i    = data_.tau_gravity.at(i).load();
  //     const double tau_friction_i   = data_.tau_friction.at(i).load();
  //     const double tau_impendance_i = data_.tau_impedance.at(i).load();

  //     tau_out.at(i) = tau_gravity_i + tau_friction_i + tau_impendance_i;
  //   }
  //   else
  //   {
  //     const double tau_test_i = data_.tau_test.at(i).load();
  //     tau_out.at(i)           = tau_test_i;
  //   }
  // }
  // sendControlCmd(tau_out);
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
    std::array<double, JOINT_SIZE> m, rx;
    // for (auto i = 0; i < JOINT_SIZE; ++i)
    // {
    //   m.at(i)  = data_.m.at(i).load();
    //   rx.at(i) = data_.r_x.at(i).load();
    // }
    // robot_model_->setModelParam(m, rx);
    data_.model_parameter_is_up_to_data.store(true);
    spdlog::info("model_parameter_is_up_to_data");
  }
  updateModelPosition();

  updateRobotState();
}

inline void ControllerThread::sendControlCmd(std::array<double, JOINT_SIZE> tau_cmd)
{
  int write_idx = 1 - data_.hr_data.current_control_cmd.load();

  // cout << fixed << setprecision(3);
  // cout << "sendControlCmd: ";
  for (auto i = 0; i < JOINT_SIZE; ++i)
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

    data_.hr_data.control_cmd[write_idx].tau_d.at(i) = tau_cmd.at(i);
  }

  // cout << endl;
  data_.hr_data.control_cmd[write_idx].control_type = HumanoidRobotData::ControlType::kCST;
  data_.hr_data.current_control_cmd.store(write_idx);
}

// TODO 更新RobotState
void ControllerThread::updateRobotState()
{
  const auto buffer = data_.hr_data.data_buffers[data_.hr_data.current_data_buffer.load()];
  std::copy_n(buffer.q.begin(), 7, data_.state.right_arm.q.begin());
  std::copy_n(buffer.q.begin() + 7, 7, data_.state.left_arm.q.begin());
  std::copy_n(buffer.dq.begin(), 7, data_.state.right_arm.dq.begin());
  std::copy_n(buffer.dq.begin() + 7, 7, data_.state.left_arm.dq.begin());
}

// TODO
void ControllerThread::updateModelPosition()
{
  auto q = data_.hr_data.data_buffers[data_.hr_data.current_data_buffer.load()].q;
  std::array<double, JOINT_SIZE> q_out;

  // for (auto i = 0; i < JOINT_SIZE; ++i)
  // {
  //   q_out.at(i) = q.at(i) - controller_data.q_zero.at(i).load();
  // }

  // printf("ControllerThread::updateModelPosition  q_zero0:%.3f, q_out0:%.3f\n",
  // controller_data.q_zero.at(0).load(), q_out.at(0));

  // robot_model_->updateJoints(q_out);
}

std::string ControllerThread::readUrdfFile(const std::string& filepath)
{
  std::ifstream file(filepath);
  if (!file.is_open()) { throw std::runtime_error("无法打开URDF文件: " + filepath); }

  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

}  // namespace controller
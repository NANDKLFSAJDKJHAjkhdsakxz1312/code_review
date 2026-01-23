#include "controller/controller_thread.h"

#include <spdlog/spdlog.h>

#include "config/get_config.hpp"
#include "controller/control_tools.h"
#include "controller/lowpass_filter.h"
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
      jog_controller_(std::make_unique<JogControl>(data)),
      return_zero_controller_(std::make_unique<ReturnZeroControl>(data))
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

    if (checkSignal())
    {
      break;
    }

    if (data_.current_mode.load() != CurrentModeLocal::kNotReady)
    {
      update();
    }

    if (++print_count == 100)
    {
      print_sig = true;
      print_count = 0;
    }else if
    (print_count == 1)
    {
       print_sig = false;
    }

    switch (data_.current_mode.load())
    {
      case CurrentModeLocal::kNotReady: {
        not_ready_case();
        break;
      }
      case CurrentModeLocal::kNotEnable: {
        not_enable_case();
        break;
      }
      case CurrentModeLocal::kCSP: {
        CSP_case();
        break;
      }
      case CurrentModeLocal::kCST: {
        CST_case();
        break;
      }
    }

    // 控制循环频率
    auto end_time = std::chrono::steady_clock::now();
    auto elapsed  = end_time - start_time;

    if (elapsed < loop_period)
    {
      std::this_thread::sleep_for(loop_period - elapsed);
    }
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

  data_.current_mode.store(CurrentModeLocal::kNotEnable);
  data_.state.current_mode = CurrentMode::kNotEnable;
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

    data_.current_mode.store(CurrentModeLocal::kNotReady);
    data_.state.current_mode = CurrentMode::kNotStart;
    data_.stop_sig.store(false);
    return;
  }

  // 设置零位信号
  auto if_return_false = [&]() {
    data_.homing_request.store(false);
    data_.current_mission.store(CurrentMission::kUnavailable);
    data_.state.current_misiion = CurrentMission::kUnavailable;
  };

  if (data_.homing_request.load())
  {
    data_.current_mission.store(CurrentMission::kHoming);
    data_.state.current_misiion = CurrentMission::kHoming;

    bool return_value = data_.hr_data.state_cmd.hardware_ready.load();
    if (!return_value)
    {
      spdlog::warn("硬件未就绪，禁止设置零点");
      if_return_false();
      return;
    }

    data_.hr_data.state_cmd.control_type.store(HumanoidRobotData::ControlType::kHoming);
    data_.hr_data.state_cmd.enable_req.store(true);

    // return_value = humanoid_robot_->requestHoming();
    // if (!return_value)
    // {
    //   spdlog::warn("设置零点失败");
    //   if_return_false();
    //   return;
    // }

    // 延迟1秒
    std::thread([this]() {
      std::this_thread::sleep_for(std::chrono::seconds(1));
      data_.hr_data.state_cmd.control_type.store(HumanoidRobotData::ControlType::kNotEnable);
      data_.hr_data.state_cmd.enable_req.store(false);
      data_.current_mission.store(CurrentMission::kUnavailable);
      data_.state.current_misiion = CurrentMission::kUnavailable;
      spdlog::info("设置零点完成");
    }).detach();

    data_.homing_request.store(false);  // 清除请求标志
  }

  // 使能信号
  if (data_.enable_sig.load())
  {
    // printf("data_.enable_sig.load()\n");
    bool return_value = data_.hr_data.state_cmd.hardware_ready.load();
    if (!return_value)
    {
      spdlog::warn("硬件未就绪，禁止使能");
      return;
    }

    if (data_.enable_mode.load() == RequsetMode::kCSP)
    {
      setDefaultHRData();
      data_.hr_data.state_cmd.control_type.store(HumanoidRobotData::ControlType::kCSP);
      data_.hr_data.state_cmd.enable_req.store(true);
      printf("当前模式: CSP\n");

      data_.current_mission.store(CurrentMission::kIdle);
      data_.state.current_misiion = CurrentMission::kIdle;

      data_.current_mode.store(CurrentModeLocal::kCSP);
      data_.state.current_mode = CurrentMode::kCSP;
    }
    else if (data_.enable_mode.load() == RequsetMode::kCST)
    {
      setDefaultHRData();
      data_.hr_data.state_cmd.control_type.store(HumanoidRobotData::ControlType::kCST);
      data_.hr_data.state_cmd.enable_req.store(true);
      printf("当前模式: CST\n");

      data_.current_mission.store(CurrentMission::kIdle);
      data_.state.current_misiion = CurrentMission::kIdle;

      data_.current_mode.store(CurrentModeLocal::kCST);
      data_.state.current_mode = CurrentMode::kCST;
    }

    data_.enable_sig.store(false);
    data_.enable_sus.store(return_value);
    return;
  }
}

bool ControllerThread::defaultOpBehavior()
{
  // 1/2 下使能
  if (data_.disable_flg.load())
  {
    data_.hr_data.state_cmd.control_type.store(HumanoidRobotData::ControlType::kNotEnable);
    data_.hr_data.state_cmd.enable_req.store(false);
    data_.disable_flg.store(false);
    data_.current_mission.store(CurrentMission::kUnavailable);
    data_.state.current_misiion = CurrentMission::kUnavailable;

    data_.current_mode.store(CurrentModeLocal::kNotEnable);
    data_.state.current_mode = CurrentMode::kNotEnable;

    printf("已下使能\n");
    return false;
  }

  // 2/2 停止任务
  if(data_.stop_mission_sig.load())
  {
    for (auto i = 0; i < 14; ++i)
    {
      data_.tau_impedance.at(i).store(0.0);
    }
    if (robot_)
    {
      robot_.reset();
    }

    data_.current_mission.store(CurrentMission::kIdle);
    data_.state.current_misiion = CurrentMission::kIdle;

    data_.current_mission.store(CurrentMission::kIdle);
    data_.state.current_misiion = CurrentMission::kIdle;
    spdlog::info("任务已停止");
    data_.stop_mission_sig.store(false);
  }

  return true;
}

void ControllerThread::setDefaultHRData()
{
  printf("setDefaultHRData\n");
  auto& hr_data           = data_.hr_data;
  const auto current_data = hr_data.data_buffers[hr_data.current_data_buffer.load()];
  const auto& current_q   = current_data.q;
  std::array<double, JOINT_SIZE> zero{0.0};

  int index = 1 - hr_data.current_control_cmd.load();

  hr_data.control_cmd[index].q_d   = current_q;
  hr_data.control_cmd[index].dq_d  = zero;
  hr_data.control_cmd[index].tau_d = zero;

  hr_data.current_control_cmd.store(index);

  hr_data.control_cmd[1 - index].q_d   = current_q;
  hr_data.control_cmd[1 - index].dq_d  = zero;
  hr_data.control_cmd[1 - index].tau_d = zero;
}

void ControllerThread::CSP_case()
{
  if (!defaultOpBehavior())
  {
    return;
  }

  auto current_mission = data_.current_mission.load();
  switch (current_mission)
  {
    case CurrentMission::kJog: {
      auto joint     = data_.jog_joint.load();
      auto direction = data_.jog_direction.load();
      jog_controller_->move(joint, direction);
      break;
    }

    case CurrentMission::kReturnToZero: {
      if (!return_zero_controller_->isCompleted())
      {
        return_zero_controller_->updatePos();
      }
      else
      {
        data_.current_mission.store(CurrentMission::kIdle);
        data_.state.current_misiion = CurrentMission::kIdle;
        return_zero_controller_->reset();
      }
      break;
    }

    default:
      break;
  }
}

void ControllerThread::CSV_case()
{
  if (!defaultOpBehavior())
  {
    return;
  }
}

// CST 模式功能：补偿/阻抗
void ControllerThread::CST_case()
{
  if (!defaultOpBehavior())
  {
    return;
  }

  auto current_mission = data_.current_mission.load();
  switch (current_mission)
  {
    case CurrentMission::kDrag: {
      break;
    }

    case CurrentMission::kJointImpedance: {
      if (!robot_)
      {
        robot_state_.left_arm.q_d = robot_state_.left_arm.q;
        robot_state_.right_arm.q_d = robot_state_.right_arm.q;
        robot_ = std::make_unique<Robot>(data_, robot_model_);
      }
      bool running_end = robot_->runJointImpedanceOnce();
      if (print_count == 0)
      {
        printf("kJointImpedance:");
        for (auto i = 0; i < 14; ++i)
        {
          printf(" %.2f", data_.tau_impedance.at(i).load());
        }
        printf("\n");
      }

      if (running_end)
      {
        // resetMission();
      }
      break;
    }

    case CurrentMission::kCartImpedance: {  // mark CurrentMission::kCartImpedance
      if (!robot_)
      {
        std::array<double, 14> current_q;
        for (size_t i = 0; i < 7; ++i)
        {
          current_q[i]     = robot_state_.left_arm.q[i];
          current_q[i + 7] = robot_state_.right_arm.q[i];
        }
        auto ee_data                    = robot_model_->getEEData(current_q);
        robot_state_.left_arm.O_T_EE_d  = ee_data.left_o_t_ee;
        robot_state_.right_arm.O_T_EE_d = ee_data.right_o_t_ee;
        robot_                          = std::make_unique<Robot>(data_, robot_model_);
      }
      bool running_end = robot_->runCartesianImpedanceOnce();
      // if(print_count == 0)
      // {
      //   printf("kCartImpedance:");
      //   for (auto i = 0; i < 14; ++i)
      //   {
      //     printf(" %.2f", data_.tau_impedance.at(i).load());
      //   }
      //   printf("\n");
      // }

      break;
    }

    default:
      break;
  }

  std::array<double, JOINT_SIZE> tau_cmd{0.0};

  for (auto i = 0; i < JOINT_SIZE; ++i)
  {
    tau_cmd.at(i) = data_.tau_impedance.at(i).load();
  }

  // 重力补偿
  if (data_.zero_force_drag_enable.load())
  {
    if (current_mission != CurrentMission::kJointImpedance ||
        current_mission != CurrentMission::kCartImpedance)
    {
      data_.state.current_misiion = CurrentMission::kDrag;
    }
    auto tau_gravity = zeroForceDrag();
    for (auto i = 0; i < JOINT_SIZE; ++i)
    {
      tau_cmd.at(i) += tau_gravity.at(i);
    }
  }

  sendTauCmd(tau_cmd);
}

const std::array<double, JOINT_SIZE> ControllerThread::zeroForceDrag()
{
  return robot_model_->gravity_14(data_.state);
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
  // updateModelPosition();
  // spdlog::info("updateModelPosition()");
  updateRobotState();
  // spdlog::info("updateRobotState()");
}

inline void ControllerThread::sendTauCmd(std::array<double, JOINT_SIZE>& tau_cmd)
{
  // 1.低通滤波
  // auto last_tau_cmd = data_.hr_data.control_cmd[data_.hr_data.current_control_cmd.load()].tau_d;
  // for (size_t i = 0; i < 14; i++)
  // {
  //   tau_cmd.at(i) = lowpassFilter(delta_t_, tau_cmd[i], last_tau_cmd[i], cutoff_frequency_);
  // }

  // 2. 检查有效性
  checkFinite(tau_cmd);

  // if (print_sig)
  // {
  //   printf("tau_cmd_after_fit:left/right:");
  //   for (auto i = 0; i < 14; ++i)
  //   {
  //     printf(" %.2f", tau_cmd.at(i));
  //   }
  //   printf("\n");
  // }

  // 3. 力矩限幅+数据发送
  int write_idx = 1 - data_.hr_data.current_control_cmd.load();
  auto current_arm_mode = data_.current_arm_mode.load();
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
    int target_idx = i;

    if (current_arm_mode != RobotArmMode::kLeftArmOnly)
    {
      target_idx = (i < 7) ? (i + 7) : (i - 7);
    }

    data_.hr_data.control_cmd[write_idx].tau_d.at(target_idx) = tau_cmd.at(i);
  }

  // if (print_sig)
  // {
  //   printf("tau_send:");
  //   for (auto i = 0; i < 14; ++i)
  //   {
  //     printf(" %.2f", data_.hr_data.control_cmd[write_idx].tau_d.at(i));
  //   }
  //   printf(" write_idx:%d\n",write_idx);
  // }

  data_.hr_data.current_control_cmd.store(write_idx);
}

// mark ControllerThread::updateRobotState
void ControllerThread::updateRobotState()
{
  const auto buffer           = data_.hr_data.data_buffers[data_.hr_data.current_data_buffer.load()];
  const auto current_arm_mode = data_.current_arm_mode.load();
  if (current_arm_mode == RobotArmMode::kDualArm)
  {
    std::copy_n(buffer.q.begin(), 7, data_.state.right_arm.q.begin());
    std::copy_n(buffer.q.begin() + 7, 7, data_.state.left_arm.q.begin());

    std::copy_n(buffer.dq.begin(), 7, data_.state.right_arm.dq.begin());
    std::copy_n(buffer.dq.begin() + 7, 7, data_.state.left_arm.dq.begin());

    std::copy_n(buffer.tau_motor.begin(), 7, data_.state.right_arm.tau_J.begin());
    std::copy_n(buffer.tau_motor.begin() + 7, 7, data_.state.left_arm.tau_J.begin());

    std::copy_n(buffer.tau.begin(), 7, data_.state.right_arm.tau_Js.begin());
    std::copy_n(buffer.tau.begin() + 7, 7, data_.state.left_arm.tau_Js.begin());

    std::copy_n(buffer.status_words.begin(), 7, data_.state.right_arm.status_word.begin());
    std::copy_n(buffer.status_words.begin() + 7, 7, data_.state.left_arm.status_word.begin());

    std::copy_n(buffer.mode_of_operation.begin(), 7, data_.state.right_arm.mode_of_operation.begin());
    std::copy_n(buffer.mode_of_operation.begin() + 7, 7, data_.state.left_arm.mode_of_operation.begin());
  }
  else if (current_arm_mode == RobotArmMode::kLeftArmOnly)
  {
    std::copy_n(buffer.q.begin(), 7, data_.state.left_arm.q.begin());

    std::copy_n(buffer.dq.begin(), 7, data_.state.left_arm.dq.begin());

    std::copy_n(buffer.tau_motor.begin(), 7, data_.state.left_arm.tau_J.begin());

    std::copy_n(buffer.tau.begin(), 7, data_.state.left_arm.tau_Js.begin());

    std::copy_n(buffer.status_words.begin(), 7, data_.state.left_arm.status_word.begin());

    std::copy_n(buffer.mode_of_operation.begin(), 7, data_.state.left_arm.mode_of_operation.begin());
  }
  else if (current_arm_mode == RobotArmMode::kRightArmOnly)
  {
    std::copy_n(buffer.q.begin(), 7, data_.state.right_arm.q.begin());

    std::copy_n(buffer.dq.begin(), 7, data_.state.right_arm.dq.begin());

    std::copy_n(buffer.tau_motor.begin(), 7, data_.state.right_arm.tau_J.begin());

    std::copy_n(buffer.tau.begin(), 7, data_.state.right_arm.tau_Js.begin());

    std::copy_n(buffer.status_words.begin(), 7, data_.state.right_arm.status_word.begin());

    std::copy_n(buffer.mode_of_operation.begin(), 7, data_.state.right_arm.mode_of_operation.begin());
  }
}

std::string ControllerThread::readUrdfFile(const std::string& filepath)
{
  std::ifstream file(filepath);
  if (!file.is_open())
  {
    throw std::runtime_error("无法打开URDF文件: " + filepath);
  }

  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

}  // namespace controller
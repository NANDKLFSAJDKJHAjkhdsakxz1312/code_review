#pragma once

#include <spdlog/spdlog.h>

#include <array>
#include <atomic>

#include "controller/controller_data.h"

namespace controller {

class JogControl {
 public:
  explicit JogControl(ControllerData& data) : data_(data) {}
  ~JogControl() = default;

  // 建议传入调用频率 dt，或者确保外部调用频率固定
  void move(JointSelect joint, Direction dir)
  {
    ++cmd_count_;
    if ((cmd_count_ - 1) % 10 != 0)
    {
        return;
    }

    // 参数定义建议移到类成员或配置中，1 rad/s 对于点动非常快(约57度/秒)，建议减小
    constexpr double speed_rad_s = 3;
    constexpr double call_freq   = 100.0;  // 假设调用频率
    constexpr double offset      = speed_rad_s / call_freq;

    int joint_idx         = static_cast<int>(joint);
    auto current_arm_mode = data_.current_arm_mode.load();
    if (current_arm_mode == RobotArmMode::kLeftArmOnly)
    {
      joint_idx = static_cast<int>(joint) - 7;
      if (joint_idx < 0)
      {
        return;
      }
    }
    else if (current_arm_mode == RobotArmMode::kRightArmOnly)
    {
      if (joint_idx > 6)
      {
        return;
      }
    }

    double step = 0.0;
    switch (dir)
    {
      case Direction::kForward:
        step = offset;
        break;
      case Direction::kReverse:
        step = -offset;
        break;
      case Direction::kStop:
        step = 0.0;
        break;
    }

    auto& hr_data = data_.hr_data;

    // 1. 获取反馈数据的读索引 (使用 acquire 语义)
    int read_idx = hr_data.current_data_buffer.load(std::memory_order_acquire);
    if (read_idx < 0 || read_idx >= 2)
    {
      // 容错处理
      read_idx = 0;
    }
    // 获取当前实际位置作为基准
    const auto& current_q_array = hr_data.data_buffers[read_idx].q;

    // 2. 检查关节索引越界
    if (joint_idx < 0 || joint_idx >= static_cast<int>(current_q_array.size()))
    {
      // 限制日志频率，防止刷屏
      static int log_limit = 0;
      if (log_limit++ % 1000 == 0)
      {
        spdlog::error("JogControl: 关节索引越界: {}", joint_idx);
      }
      return;
    }

    // 3. 计算写入缓冲区的索引
    int current_cmd_idx = hr_data.current_control_cmd.load(std::memory_order_acquire);
    int write_idx       = 1 - current_cmd_idx;

    // 4. 获取写入缓冲区的引用
    auto& target_cmd = hr_data.control_cmd[write_idx];

    // ============================================================
    // 关键修正 A: 数据清理 (防止脏数据导致飞车)
    // ============================================================
    target_cmd.dq_d.fill(0.0);   // 必须清除速度前馈
    target_cmd.tau_d.fill(0.0);  // 必须清除力矩前馈

    // ============================================================
    // 关键修正 B: 目标位置计算
    // ============================================================
    // 策略：以当前实际位置为基础叠加。
    // 注意：如果想让运动更平滑，应该用上一次的 q_d 做基准，但需要处理切模式时的跳变。
    // 这里保持你原有的逻辑：Copy all -> Modify one
    target_cmd.q_d = current_q_array;
    target_cmd.q_d.at(joint_idx) += step;

    // ============================================================
    // 关键修正 C: 内存序发布
    // ============================================================
    hr_data.current_control_cmd.store(write_idx, std::memory_order_release);

    // 5. 日志打印 (修正 printf 参数错误)
    if (++count > 1000)
    {  // 降频打印，假设1kHz调用，每秒打一次
      count = 0;
      // 注意：这里打印 current_q_array[joint_idx]
      printf("Jog: Joint=%d, Dir=%d, Step=%.5f, Target=%.5f, Actual=%.5f\n",
             joint_idx,
             static_cast<int>(dir),
             step,
             target_cmd.q_d[joint_idx],
             current_q_array[joint_idx]);
    }
  }

  ControllerData& data_;
  uint cmd_count_ = 0;
  uint32_t count = 0;
};

}  // namespace controller
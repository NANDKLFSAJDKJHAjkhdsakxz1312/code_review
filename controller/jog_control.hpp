#pragma once

#include <spdlog/spdlog.h>

#include "controller/controller_data.h"

namespace controller {

class JogControl {
 public:
  explicit JogControl(ControllerData& data) : data_(data) {}
  ~JogControl() = default;

  void move(JointSelect joint, Direction dir)
  {
    constexpr double offset = 0.01;

    auto joint_idx = static_cast<int>(joint);
    double step    = (dir == Direction::kForward) ? offset : -offset;
    auto& hr_data  = data_.hr_data;

    // 1. 安全加载索引
    int current_data = hr_data.current_data_buffer.load();
    if (current_data != 0 && current_data != 1)
    {
      spdlog::error("JogControl: 无效的 current_data 索引: {}", current_data);
      return;
    }
    const auto& current_q = hr_data.data_buffers[current_data].q;

    // 2. 检查关节索引
    if (joint_idx < 0 || joint_idx >= static_cast<int>(current_q.size()))
    {
      spdlog::error("JogControl: 关节索引越界: {}，允许范围: 0~{}", joint_idx, current_q.size() - 1);
      return;
    }

    // 3. 安全计算写入索引
    int current_cmd = hr_data.current_control_cmd.load();
    if (current_cmd != 0 && current_cmd != 1)
    {
      spdlog::error("JogControl: 无效的 current_cmd 索引: {}", current_cmd);
      return;
    }
    int write_idx = 1 - current_cmd;

    // 4. 执行更新
    hr_data.control_cmd[write_idx].control_type = HumanoidRobotData::ControlType::kCSP;
    hr_data.control_cmd[write_idx].q_d = current_q;
    hr_data.control_cmd[write_idx].q_d.at(joint_idx) += step;
    hr_data.current_control_cmd.store(write_idx);
    // printf("执行点动控制: 关节索引=%d, 方向=%s\n",
    //               joint_idx,
    //               (dir == Direction::kForward) ? "正向" : "反向");
  }

  ControllerData& data_;
};

}  // namespace controller
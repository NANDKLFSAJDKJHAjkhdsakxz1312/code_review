#pragma once

#include <spdlog/spdlog.h>
#include <array>
#include <atomic>
#include <algorithm>
#include <cmath>
#include "controller/robot_state_local.h"

namespace controller {

class ReturnZeroControl {
 public:
  explicit ReturnZeroControl(RobotStateLocal& state) : local_state_(state) {
    reset(); // 构造时初始化状态
  }
  ~ReturnZeroControl() = default;

  // 重置回零状态 (建议在切换到 kReturnToZero 任务前调用一次)
  void reset() {
    is_active_ = false;
    is_completed_ = false;
    current_tick_ = 0;
    // 可以在这里重置 start_pos_, 但实际上在首次运行时捕获更安全
  }

  // 核心控制函数，需在 1kHz 循环中调用
  [[nodiscard]] std::array<double, 14> updatePos() {


    // 1. 获取反馈数据 (读)
    const auto current_q_array = local_state_.getCurrentPos();


    // 状态初始化 (如果是任务开始的第一帧)
    if (!is_active_) {
      start_pos_ = current_q_array; // 捕获当前位置作为起点
      target_pos_.fill(0.0);        // 设定目标为全0 (弧度)
      is_active_ = true;
      is_completed_ = false;
      current_tick_ = 0;
      spdlog::info("ReturnZero: 开始回零操作，计划耗时 {:.1f}s", TOTAL_TIME_S);
    }


    // 计算插值 (S-Curve)
    // 计算进度 [0.0, 1.0]
    double progress = static_cast<double>(current_tick_) / static_cast<double>(TOTAL_TICKS);
    if (progress > 1.0) progress = 1.0;

    // S形曲线: s(t) = 3t^2 - 2t^3 (平滑起步和平滑停止)
    double s_factor = 3.0 * progress * progress - 2.0 * progress * progress * progress;

    // 计算每个关节的目标位置
    std::array<double, 14> target_q;
    for (size_t i = 0; i < NUM_OF_DUAL_ARMS_JOINTS; ++i) {
      // 公式: q_target = q_start + s * (q_end - q_start)
      target_q[i] = start_pos_[i] + s_factor * (target_pos_[i] - start_pos_[i]);
    }

    // 状态更新与日志
    if (current_tick_ < TOTAL_TICKS) {
      current_tick_++;
    } else {
      if (!is_completed_) {
        is_completed_ = true;
        spdlog::info("ReturnZero: 回零动作完成，进入位置保持状态。");
        // 可以在这里检查最终误差是否在容差范围内
        checkFinalError(current_q_array);
      }
    }
    return target_q;
  }

  // 检查回零是否完成 (可供外部查询)
  bool isCompleted() const {
    return is_completed_;
  }

 private:
  void checkFinalError(const std::array<double, NUM_OF_DUAL_ARMS_JOINTS>& current_q) {
    constexpr double ERROR_TOLERANCE_RAD = 0.005; // 约0.3度
    bool all_ok = true;
    for (size_t i = 0; i < NUM_OF_DUAL_ARMS_JOINTS; ++i) {
      if (std::abs(current_q[i] - target_pos_[i]) > ERROR_TOLERANCE_RAD) {
        spdlog::warn("ReturnZero: 关节 {} 未完全归零, 误差: {:.5f}", i, current_q[i]);
        all_ok = false;
      }
    }
    if (all_ok) {
      spdlog::info("ReturnZero: 所有关节精度检查通过。");
    }
  }

  RobotStateLocal& local_state_;

  // 配置常量
  static constexpr double FREQ_HZ = 1000.0;
  static constexpr double TOTAL_TIME_S = 5.0;
  static constexpr long long TOTAL_TICKS = static_cast<long long>(TOTAL_TIME_S * FREQ_HZ);

  // 运行时状态
  bool is_active_ = false;
  bool is_completed_ = false;
  long long current_tick_ = 0;
  uint32_t log_count_ = 0;

  // 位置记录
  std::array<double, NUM_OF_DUAL_ARMS_JOINTS> start_pos_{};
  std::array<double, NUM_OF_DUAL_ARMS_JOINTS> target_pos_{};
};

}  // namespace controller
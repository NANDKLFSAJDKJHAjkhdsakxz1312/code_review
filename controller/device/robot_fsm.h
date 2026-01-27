#ifndef ROBOT_FSM_H
#define ROBOT_FSM_H

#include <spdlog/spdlog.h>

#include <cstdint>
#include <vector>

#include "device/device_manager.h"

// --- 状态定义：移除 HOMING，回归标准链路状态 ---
enum class FsmState { IDLE, ENABLING, ACTIVE, DISABLING, ERROR };

// --- 指令结构 (保持不变) ---
struct FsmCommand {
  bool enable_req    = false;
  bool disable_req   = false;
  bool home_req      = false;  // 若为真，control_type 通常也是 kHoming
  bool reset_err_req = false;

  // 0x08(CSP), 0x09(CSV), 0x0A(CST), 0x06(Homing)
  int operation_mode = 0;
};

class RobotFSM {
 public:
  explicit RobotFSM(DeviceManager* device_manager);
  ~RobotFSM() = default;

  void reset();
  void update(const FsmCommand& cmd);  // 1kHz 周期调用
  FsmState getCurrentState() const { return current_state_; }
  bool is_hardware_ready();

 private:
  // --- 逻辑分层 ---
  void check_transitions(const FsmCommand& cmd);
  void run_state_actions(const FsmCommand& cmd);

  // --- 状态动作 ---
  void action_idle();
  void action_enabling(const FsmCommand& cmd);
  void action_active(const FsmCommand& cmd);  // 核心调度器
  void action_disabling();
  void action_error();

  // --- Active 下的子业务逻辑 ---
  void action_active_homing();   // 执行回零序列
  void action_active_running();  // 执行 CSP/CSV/CST (保持 Enable)

  // --- 辅助功能 ---
  void set_operation_mode(int8_t mode);  // 设置 0x6060 并更新内部状态
  void helper_hand_enable();
  void helper_hand_disable();
  void reset_counters();

 private:
  DeviceManager* dm_;
  FsmState current_state_ = FsmState::IDLE;

  // --- 基础计数器 ---
  uint32_t state_timer_   = 0;
  uint32_t sequence_step_ = 0;

  // --- 模式管理 (关键) ---
  int8_t current_op_mode_ = 0;  // 当前生效的模式

  // --- Homing 业务逻辑专用变量 ---
  // 用于在 Active 状态下非阻塞地执行回零步骤
  int homing_sequence_step_ = 0;
  int homing_joint_index_   = 0;

  // --- 常量序列 ---
  static const std::vector<uint16_t> ENABLE_SEQUENCE_Ti5;
  static const std::vector<uint16_t> ENABLE_SEQUENCE_SELF;
  static const uint16_t DISABLE_TI5_MODULE;
  static const uint16_t DISABLE_SELF_MODULE;
};

#endif  // ROBOT_FSM_H
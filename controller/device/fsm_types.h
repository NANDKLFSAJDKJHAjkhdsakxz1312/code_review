#pragma once
#include <cstdint>

// 状态机的所有可能状态
enum class FsmState {
    IDLE,           // [初始] 下使能状态
    ENABLING,       // [过渡] 正在执行上使能序列
    ACTIVE,         // [稳定] 已使能，正常运行控制模式
    DISABLING,      // [过渡] 正在执行下使能序列
    HOMING,         // [特殊] 正在执行回零/校准
    ERROR           // [保护] 错误停机
};

// 状态机的输入指令 (来自 Brain/UI)
struct FsmCommand {
    bool enable_req = false;        // 请求上使能
    bool disable_req = false;       // 请求下使能 (急停)
    bool home_req = false;          // 请求回零
    bool reset_err_req = false;     // 请求复位错误
    
    // 期望的控制模式 (仅在 ACTIVE 状态有效)
    int operation_mode = 0; // 0x08(CSP), 0x09(CSV), 0x0A(CST)
};
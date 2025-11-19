// GlobalData.cpp
#include "GlobalData.h"

// 全局实例定义
GlobalData global_data_instance;

// 构造函数实现
GlobalData::GlobalData()
{
    // 初始化低频数据中的原子数组
    for (auto& pos : low_freq.slider_target_position) {
        pos.store(0);
    }
    for (auto& updated : low_freq.slider_position_updated) {
        updated.store(false);
    }
    
    // 初始化高频数据
    for (int i = 0; i < NUM_OF_JOINTS; ++i) {
        high_freq.targetPositions[i] = 0;
        high_freq.targetVelocity[i] = 0;
        high_freq.targetAcceleration[i] = 0;
    }
    high_freq.start_time = std::chrono::steady_clock::now();
    high_freq.timestamp = 0.0;
    high_freq.sequenceId.store(0);
    high_freq.dataReady.store(false);
}

namespace controller{

std::array<RealtimeData, 2> data_buffers;
std::atomic<int> current_data_buffer = 0;

std::array<ControlCmd, 2> control_cmd;
std::atomic<int> current_control_cmd = 0;

}// namespace controller
// GlobalData.cpp
#include "GlobalData.h"
#include <iostream>

GlobalData& GlobalData::getInstance() {
    static GlobalData instance;
    return instance;
}

bool GlobalData::initialize() {
    if (initialized_) {
        return true;
    }
    
    try {
        // 初始化原子变量
        high_freq_.sequenceId = 0;
        high_freq_.dataReady = false;
        
        // 初始化低频数据区的原子数组
        for (auto& pos : low_freq_.slider_target_position) {
            pos.store(0);
        }
        for (auto& updated : low_freq_.slider_position_updated) {
            updated.store(false);
        }
        
        // 可以添加更多的初始化逻辑
        initialized_ = true;
        std::cout << "GlobalData initialized successfully" << std::endl;
        return true;
    }
    catch (const std::exception& e) {
        std::cerr << "GlobalData initialization failed: " << e.what() << std::endl;
        return false;
    }
}

void GlobalData::shutdown() {
    if (initialized_) {
        // 清理资源
        initialized_ = false;
        std::cout << "GlobalData shutdown" << std::endl;
    }
}

bool GlobalData::validateDataConsistency() const {
    // 实现数据一致性检查
    return initialized_ && high_freq_.sequenceId >= 0;
}

namespace controller{
ControllerData controller_data;
}// namespace controller
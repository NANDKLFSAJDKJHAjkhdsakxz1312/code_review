#ifndef JOINT_MANAGER_H
#define JOINT_MANAGER_H

#include <array>
#include <algorithm>

#include <spdlog/spdlog.h>
#include "basic_struct.h"
// PDO数据读取模板函数
template<typename T>
T readPdoData(const T* ptr) {
    if (!ptr) {
        return T{};
    }
    
    // 根据数据类型使用相应的EC_READ宏
    if constexpr (std::is_same_v<T, uint8_t>) {
        return EC_READ_U8(reinterpret_cast<const uint8_t*>(ptr));
    } else if constexpr (std::is_same_v<T, uint16_t>) {
        return EC_READ_U16(reinterpret_cast<const uint8_t*>(ptr));
    } else if constexpr (std::is_same_v<T, uint32_t>) {
        return EC_READ_U32(reinterpret_cast<const uint8_t*>(ptr));
    } else if constexpr (std::is_same_v<T, int8_t>) {
        return EC_READ_S8(reinterpret_cast<const uint8_t*>(ptr));
    } else if constexpr (std::is_same_v<T, int16_t>) {
        return EC_READ_S16(reinterpret_cast<const uint8_t*>(ptr));
    } else if constexpr (std::is_same_v<T, int32_t>) {
        return EC_READ_S32(reinterpret_cast<const uint8_t*>(ptr));
    } else {
        // 对于其他类型，直接访问
        return *ptr;
    }
}

// PDO数据写入模板函数
template<typename T>
void writePdoData(T* ptr, const T& value) {
    if (!ptr) {
        return;
    }
    
    // 根据数据类型使用相应的EC_WRITE宏
    if constexpr (std::is_same_v<T, uint8_t>) {
        EC_WRITE_U8(reinterpret_cast<uint8_t*>(ptr), value);
    } else if constexpr (std::is_same_v<T, uint16_t>) {
        EC_WRITE_U16(reinterpret_cast<uint8_t*>(ptr), value);
    } else if constexpr (std::is_same_v<T, uint32_t>) {
        EC_WRITE_U32(reinterpret_cast<uint8_t*>(ptr), value);
    } else if constexpr (std::is_same_v<T, int8_t>) {
        EC_WRITE_S8(reinterpret_cast<uint8_t*>(ptr), value);
    } else if constexpr (std::is_same_v<T, int16_t>) {
        EC_WRITE_S16(reinterpret_cast<uint8_t*>(ptr), value);
    } else if constexpr (std::is_same_v<T, int32_t>) {
        EC_WRITE_S32(reinterpret_cast<uint8_t*>(ptr), value);
    } else {
        // 对于其他类型，直接写入
        *ptr = value;
    }
    // spdlog::debug("给地址0x{:x}写入数据{}", reinterpret_cast<uintptr_t>(ptr), value);
        // 使用标准的内存屏障
    std::atomic_thread_fence(std::memory_order_release);
}

// 特化版本，处理volatile指针
template<typename T>
void writePdoData(volatile T* ptr, const T& value) {
    if (!ptr) {
        return;
    }
    
    // 移除volatile限定符后调用原始函数
    writePdoData(const_cast<T*>(ptr), value);
}


// // 添加一个辅助函数，用于从std::atomic中提取值并写入
// template<typename T>
// void writePdoDataFromAtomic(T* ptr, const std::atomic<T>& atomic_value) {
//     if (!ptr) {
//         return;
//     }
//     T value = atomic_value.load();
//     writePdoData(ptr, value);
// }

// // 特化版本，处理volatile指针和std::atomic值
// template<typename T>
// void writePdoDataFromAtomic(volatile T* ptr, const std::atomic<T>& atomic_value) {
//     if (!ptr) {
//         return;
//     }
//     T value = atomic_value.load();
//     writePdoData(const_cast<T*>(ptr), value);
// }
/**
 * @brief 关节管理器，负责统一管理所有关节模块
 * 关节ID必须依次排列(0,1,2,...)，slaveID可以乱序但不能重复
 */
class JointManager
{
private:
    std::array<JointModule, NUM_OF_JOINTS> joints_;    // 预分配固定大小数组
    // std::array<int, 512> slaveIdToIndexMap_;           // slaveID到索引的映射数组
    // std::array<bool, NUM_OF_JOINTS> jointValid_;       // 标记关节是否有效
    
    size_t jointCount_;                                // 实际关节数量
    bool initialized_;

    // 预分配状态字和控制字数组
    std::array<uint16_t, NUM_OF_JOINTS> statusWords_;
    std::atomic<uint16_t> controlWords_{0};
    std::atomic<int8_t> mode_;

public:
    JointManager() : jointCount_(0), initialized_(false)
    {
        // 初始化所有关节为无效状态
        // jointValid_.fill(false);
        // slaveIdToIndexMap_.fill(-1);
        statusWords_.fill(0);
    }

    // 实时安全的状态字获取（从实际关节数据中读取）
    const std::array<uint16_t, NUM_OF_JOINTS> &getStatusWords()
    {
        // 从实际关节数据中读取状态字
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
        {
            if (joints_[i].isValid && joints_[i].data.status_word)
            {
                statusWords_[i] = *(joints_[i].data.status_word);
            }
            else
            {
                statusWords_[i] = 0; // 无效关节或空指针时设为0
            }
        }
        return statusWords_;
    }

    // 实时安全的控制字设置
    void setControlWord(const uint16_t &newControlWords)
    {
        controlWords_ = newControlWords;
        for (size_t i = 0; i < jointCount_; ++i)
        {
            if (joints_[i].isValid)
            {
                // 使用正确的写入方式，直接从atomic变量加载值
                writePdoData(joints_[i].data.control_word, controlWords_.load());
            }
        }
    }

    void setOperationWord(const int8_t &newMode)
    {
        mode_ = newMode;
        for (size_t i = 0; i < jointCount_; ++i)
        {
            if (joints_[i].isValid)
            {
                // 使用正确的写入方式，直接从atomic变量加载值
                writePdoData(joints_[i].data.mode_of_operation, mode_.load());
                // spdlog::debug("尝试给地址0x{:x}写入数据:{}", joints_[i].data.mode_of_operation, mode_.load());
            }
        }
    }
       /**
     * @brief 从YAML配置文件加载关节配置
     */
    bool loadFromYaml(const std::string &config_path)
    {
        try
        {
            YAML::Node config = YAML::LoadFile(config_path);

            if (!config["joints"] || !config["joints"].IsSequence())
            {
                spdlog::error("YAML配置文件格式错误:未找到有效的joints节点");
                return false;
            }

            clearJoints();
            spdlog::debug("清理完成,jointCount_={}", jointCount_);

            const YAML::Node &joints_node = config["joints"];

            if (joints_node.size() > NUM_OF_JOINTS)
            {
                spdlog::error("joint_config.xml 关节数量超过预分配大小: {}", NUM_OF_JOINTS);
                return false;
            }

            for (size_t i = 0; i < joints_node.size(); ++i)
            {
                
                const YAML::Node &joint_node = joints_node[i];

                int expected_joint_id = static_cast<int>(i);
                int actual_joint_id = joint_node["joint_id"].as<int>(-1);
                spdlog::debug("关节索引{}: 期望ID={}, 实际ID={}", i, expected_joint_id, actual_joint_id);
                
                if (actual_joint_id != expected_joint_id)
                {
                    spdlog::error("错误:关节ID必须依次排列,索引{}处期望joint_ID为{}，实际为{}",
                                  i, expected_joint_id, actual_joint_id);
                    return false;
                }

                int slave_id = joint_node["slave_id"].as<int>(-1);
                int sub_id = joint_node["sub_id"].as<int>(0); // 子ID，用于区分同一slave下的不同joint
                int card_slave_id = joint_node["card_slave_id"].as<int>(-1); // 电机控制卡的slaveID
                int16_t brake_addr = joint_node["brake_addr"].as<int16_t>(-1); // 刹车PDO在控制卡的地址

                // 直接使用实例而非指针
                JointModule &joint_module = joints_[i];
                joint_module.joint_id = actual_joint_id;
                joint_module.slave_id = slave_id;
                joint_module.sub_id = sub_id;   // 保存子ID
                joint_module.card_slave_id = card_slave_id; // 保存控制卡ID
                joint_module.brake_addr = brake_addr; // 保存刹车地址
                joint_module.torque_addr = torque_addr;
                //spdlog::debug("加载关节: ID={}, SlaveID={}", joint_module.joint_id, joint_module.slave_id);

                // 加载关节参数到实例
                if (joint_node["joint_params"])
                {
                    loadJointParams(joint_node["joint_params"], joint_module.jointParams);
                }
                joints_[i].isValid = true;
                jointCount_++;
                
                spdlog::debug("关节{}处理完成: jointValid_[{}]={}, slave_id={}, sub_id={}, card_slave_id={}, brake_addr={}, jointCount_={}\n", 
                             actual_joint_id, i, joints_[i].isValid, slave_id, sub_id, card_slave_id, brake_addr, jointCount_);
            }

            // Log all loaded joints
            spdlog::info("成功加载{}个关节配置", jointCount_);
            
            // 详细检查jointValid_状态
            size_t validCount = 0;
            for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
            {
                if (joints_[i].isValid)
                {
                    validCount++;
                    spdlog::info("遍历有效关节: 关节 {}: ID={}, SlaveID={}, SubID={}, CardID={}, BrakeAddr={}", 
                                i, joints_[i].joint_id, joints_[i].slave_id, joints_[i].sub_id, 
                                joints_[i].card_slave_id, joints_[i].brake_addr);
                }
                else
                {
                    spdlog::debug("关节索引{}: 无效", i);
                }
            }
            spdlog::info("统计: jointCount_={}, validCount_={}", jointCount_, validCount);

            initialized_ = true;
            return true;
        }
        catch (const YAML::Exception &e)
        {
            spdlog::error("YAML解析错误: {}", e.what());
            return false;
        }
        catch (const std::exception &e)
        {
            spdlog::error("加载关节时发生未知错误: {}", e.what());
            return false;
        }
    }

    /*
     * @brief 加载关节参数到实例
     */
    void loadJointParams(const YAML::Node &params_node, JointParam &jointParams)
    {
        if (params_node["offset"])
        {
            jointParams.offset = params_node["offset"].as<int>(0);
        }
        if (params_node["ratio"])
        {
            jointParams.ratio = params_node["ratio"].as<int>(1);
        }
        if (params_node["round_flag"])
        {
            jointParams.round_flag = params_node["round_flag"].as<bool>(false);
        }
        if (params_node["upper_limit"])
        {
            jointParams.upper_limit = params_node["upper_limit"].as<int>(999999);
        }
        if (params_node["lower_limit"])
        {
            jointParams.lower_limit = params_node["lower_limit"].as<int>(-999999);
        }
        
    }
    
    void setActualPosition(int joint_id, int32_t actual_position)
    { 
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
        {
            spdlog::warn("无效的关节ID: {}", joint_id);
            return;
        }

        if (!joints_[joint_id].isValid)
        {
            spdlog::warn("关节 {} 无效", joint_id);
            return;
        }

        // 检查指针有效性
        if (!joints_[joint_id].data.target_position)
        {
            spdlog::warn("关节 {} 的目标位置指针为空", joint_id);
            return;
        }

        if (joints_[joint_id].data.position_actual_value)
        {
            int32_t actual_position = *joints_[joint_id].data.position_actual_value;
            *joints_[joint_id].data.target_position = actual_position;
            spdlog::debug("关节 {} 设置目标位置为实际位置: {}", joint_id, actual_position);
        }
    }

    void setTargetPosition(int joint_id, int32_t target_position)
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
        {
            spdlog::warn("无效的关节ID: {}", joint_id);
            return;
        }

        if (!joints_[joint_id].isValid)
        if (!joints_[joint_id].isValid)
        {
            spdlog::warn("关节 {} 无效", joint_id);
            return;
        }

        // 检查指针有效性
        if (!joints_[joint_id].data.target_position)
        {
            spdlog::warn("关节 {} 的目标位置指针为空", joint_id);
            return;
        }

        // // 检查实际位置是否超出限位范围
        // if (joints_[joint_id].data.position_actual_value)
        // {
        //     int32_t actual_position = *joints_[joint_id].data.position_actual_value;
            
        //     if (isPositionExceedingLimits(joint_id, actual_position)) {
        //         spdlog::warn("关节 {} 实际位置 {} 超出限位范围，停止发送目标位置",
        //                      joint_id, actual_position);
        //         return;
        //     }
        // }

        // // 检查实际位置是否超出限位范围
        // if (joints_[joint_id].data.position_actual_value)
        // {
        //     int32_t actual_position = *joints_[joint_id].data.position_actual_value;
            
        //     if (isPositionExceedingLimits(joint_id, actual_position)) {
        //         spdlog::warn("关节 {} 实际位置 {} 超出限位范围，停止发送目标位置",
        //                      joint_id, actual_position);
        //         return;
        //     }
        // }

        // 限制目标位置在允许范围内
        int32_t limited_position = limitTargetPosition(joint_id, target_position);

        spdlog::debug("关节 {} 目标位置 {} ",joint_id, target_position);
        // 设置目标位置
        *joints_[joint_id].data.target_position = limited_position;
    }

    void setTargetVelocityCNT(int joint_id, int32_t target_velocity)
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
        {
            spdlog::warn("无效的关节ID: {}", joint_id);
            return;
        }

        if (!joints_[joint_id].isValid)
        {
            spdlog::warn("关节 {} 无效", joint_id);
            return;
        }

        // 检查指针有效性
        if (!joints_[joint_id].data.target_velocity)
        {
            spdlog::warn("关节 {} 的目标速度指针为空", joint_id);
            return;
        }

        // 检查实际位置是否超出限位范围
        if (joints_[joint_id].data.position_actual_value)
        {
            int32_t actual_position = *joints_[joint_id].data.position_actual_value;

            if (isPositionExceedingLimits(joint_id, actual_position)) {
                spdlog::warn("关节 {} 实际位置 {} 超出限位范围，目标速度归零",
                             joint_id, actual_position);
                *joints_[joint_id].data.target_velocity = 0;
                return;
            }
        }

        // 设置目标速度
        *joints_[joint_id].data.target_velocity = target_velocity;
    }
    
    void setTargetVelocity_RAD(int joint_id, double target_velocity)
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
        {
            spdlog::warn("无效的关节ID: {}", joint_id);
            return;
        }

        if (!joints_[joint_id].isValid)
        {
            spdlog::warn("关节 {} 无效", joint_id);
            return;
        }

        // 检查指针有效性
        if (!joints_[joint_id].data.target_velocity)
        {
            spdlog::warn("关节 {} 的目标速度指针为空", joint_id);
            return;
        }

        // 检查实际位置是否超出限位范围
        if (joints_[joint_id].data.position_actual_value)
        {
            int32_t actual_position = *joints_[joint_id].data.position_actual_value;
            
            if (isPositionExceedingLimits(joint_id, actual_position)) {
                spdlog::warn("关节 {} 实际位置 {} 超出限位范围，目标速度归零",
                             joint_id, actual_position);
                *joints_[joint_id].data.target_velocity = 0;
                return;
            }

        }

        double target_velocity_CNT = 101*(target_velocity / (2.0 * M_PI)) * FULL_ROTATION_PULSES ;
        spdlog::debug("关节 {} 设置目标速度为 {} rad/s )", joint_id, target_velocity);
        // 设置目标速度
        *joints_[joint_id].data.target_velocity = static_cast<int32_t>(target_velocity_CNT);
    }
    
    void setTargetTorque_NM(int joint_id, double target_torque)
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
        {
            spdlog::warn("无效的关节ID: {}", joint_id);
            return;
        }

        if (!joints_[joint_id].isValid)
        {
            spdlog::warn("关节 {} 无效", joint_id);
            return;
        }

        // 检查指针有效性
        if (!joints_[joint_id].data.target_torque)
        {
            spdlog::warn("关节 {} 的目标力矩指针为空", joint_id);
            return;
        }

        // 检查实际位置是否超出限位范围
        if (joints_[joint_id].data.position_actual_value)
        {
            int32_t actual_position = *joints_[joint_id].data.position_actual_value;
            
            if (isPositionExceedingLimits(joint_id, actual_position)) {
                spdlog::warn("关节 {} 实际位置 {} 超出限位范围，目标力矩归零",
                             joint_id, actual_position);
                *joints_[joint_id].data.target_torque = 0;
                return;
            }
        }
        
        spdlog::debug("关节 {} 设置目标力矩为 {} (N*m)", joint_id, target_torque);
        double target_torque_corrected = target_torque * 100 ;
        // 设置目标力矩
        *joints_[joint_id].data.target_torque = static_cast<int32_t>(target_torque_corrected);
    
}
    size_t getJointCount() const { return jointCount_; }
    bool isInitialized() const { return initialized_; }

    // 通过索引访问关节
    JointModule *getJoint(size_t index)
    {
        return (index < NUM_OF_JOINTS && joints_[index].isValid) ? &joints_[index] : nullptr;
    }

    const JointModule *getJoint(size_t index) const
    {
        return (index < NUM_OF_JOINTS && joints_[index].isValid) ? &joints_[index] : nullptr;
    }

    // 通过关节ID查找关节
    JointModule* getJointById(int joint_id)
    {
        return getJoint(static_cast<size_t>(joint_id));
    }

    const JointModule* getJointById(int joint_id) const
    {
        return getJoint(static_cast<size_t>(joint_id));
    }

    // // 通过从站ID查找关节
    // JointModule *getJointBySlaveId(int slave_id)
    // {
    //     if (slave_id < 0 || slave_id >= static_cast<int>(slaveIdToIndexMap_.size()))
    //         return nullptr;
    // // 通过从站ID查找关节
    // JointModule *getJointBySlaveId(int slave_id)
    // {
    //     if (slave_id < 0 || slave_id >= static_cast<int>(slaveIdToIndexMap_.size()))
    //         return nullptr;

    //     int index = slaveIdToIndexMap_[slave_id];
    //     return (index >= 0) ? getJoint(index) : nullptr;
    // }
    //     int index = slaveIdToIndexMap_[slave_id];
    //     return (index >= 0) ? getJoint(index) : nullptr;
    // }

    // const JointModule *getJointBySlaveId(int slave_id) const
    // {
    //     if (slave_id < 0 || slave_id >= static_cast<int>(slaveIdToIndexMap_.size()))
    //         return nullptr;
    // const JointModule *getJointBySlaveId(int slave_id) const
    // {
    //     if (slave_id < 0 || slave_id >= static_cast<int>(slaveIdToIndexMap_.size()))
    //         return nullptr;

    //     int index = slaveIdToIndexMap_[slave_id];
    //     return (index >= 0) ? getJoint(index) : nullptr;
    // }
    //     int index = slaveIdToIndexMap_[slave_id];
    //     return (index >= 0) ? getJoint(index) : nullptr;
    // }

    /**
     * @brief 获取关节参数（返回实例引用）
     */
    JointParam &getJointParamsRef(size_t index)
    {
        return joints_[index].jointParams;
    }

    const JointParam &getJointParamsRef(size_t index) const
    {
        return joints_[index].jointParams;
    }

    /**
     * @brief 获取电机数据（返回实例引用）
     */
    MotorDatagram &getMotorDataRef(size_t index)
    {
        return joints_[index].data;
    }

    const MotorDatagram &getMotorDataRef(size_t index) const
    {
        return joints_[index].data;
    }

    const double getJointPosRad(size_t index) const
    {
        const auto &data = getJointById(index)->data;
        auto qi = static_cast<double>(*data.position_actual_value);
        return (qi / FULL_ROTATION_PULSES) * 2.0f * M_PI;
    }

    const double getJointVelRad(size_t index) const
    {
        const auto &data = getJointById(index)->data;
        auto dqi = static_cast<double>(*data.velocity_actual_value);
        return (dqi / FULL_ROTATION_PULSES) * 2.0f * M_PI / 101.0f;
    }

    const double getJointTau(size_t index) const
    {
        const auto &data = getJointById(index)->data;
        auto taui = static_cast<double>(*data.torque_actual_value);
        // if(index == 0)
        // {
            // printf("joints_manager.h->getJointTau->tau0=%d\n",*data.torque_actual_value);
        // }
        
        return taui / -1000.0f;
    }

    const double getJointTauMotor(size_t index) const
    {
        const auto &data = getJointById(index)->data;
        auto taui = static_cast<double>(*data.torque_motor_value);
        return taui / 1000.0f;
    }

    /**
     * @brief 清理所有关节资源
     */
    void clearJoints()
    {
        spdlog::debug("开始清理关节数据，当前jointCount_={}", jointCount_);
        size_t clearedCount = 0;
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
        {
            if (joints_[i].isValid)
            if (joints_[i].isValid)
            {
                // 不需要手动释放内存，只需重置状态
                joints_[i].isValid = false;
                joints_[i].isValid = false;
                clearedCount++;
                spdlog::debug("清理关节索引{}", i);
            }
        }
        // slaveIdToIndexMap_.fill(-1);
        // slaveIdToIndexMap_.fill(-1);
        jointCount_ = 0;
        initialized_ = false;
        spdlog::debug("清理完成，清除了{}个关节, jointCount_已重置为0", clearedCount);
    }

    // 遍历有效关节的辅助方法
    template <typename Func>
    void forEachJoint(Func func)
    {
        size_t validJointCount = 0;
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
        {
            if (jointValid_[i])
            {
                validJointCount++;
                func(joints_[i], i);
            }
            else
            {
                spdlog::debug("跳过无效关节: 索引 {}", i);
            }
        }
    }

    template <typename Func>
    void forEachJoint(Func func) const
    {
        size_t validJointCount = 0;
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
        {
            if (jointValid_[i])
            {
                validJointCount++;
                func(joints_[i], i);
            }
            else
            {
                spdlog::debug("跳过无效关节: 索引 {}", i);
            }
        }
    }

    // 遍历有效手部的辅助方法
    template <typename Func>
    void forEachHand(Func func)
    {
        size_t validHandCount = 0;
        for (size_t i = 0; i < NUM_OF_HANDS; ++i)
        {
            if (hands_[i].isValid)
            {
                validHandCount++;
                func(hands_[i], i);
            }
            else
            {
                spdlog::debug("跳过无效手部: 索引 {}", i);
            }
        }
    }

    template <typename Func>
    void forEachHand(Func func) const
    {
        size_t validHandCount = 0;
        for (size_t i = 0; i < NUM_OF_HANDS; ++i)
        {
            if (hands_[i].isValid)
            {
                validHandCount++;
                func(hands_[i], i);
            }
            else
            {
                spdlog::debug("跳过无效手部: 索引 {}", i);
            }
        }
    }
    void debugJointStatus() const
    {
        spdlog::info("=== 关节状态调试信息 ===");
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
        {
            spdlog::info("关节索引 {}: 有效={}, ID={}, SlaveID={}",
                         i, joints_[i].isValid,
                         joints_[i].isValid ? joints_[i].joint_id : -1,
                         joints_[i].isValid ? joints_[i].slave_id : -1);
        }
        spdlog::info("========================");
    }
    int32_t getZeroPosition(int joint_id) const
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(NUM_OF_JOINTS))
        {
            spdlog::warn("无效的关节ID: {}", joint_id);
            return 0;
        }

        if (!joints_[joint_id].isValid)
        {
            spdlog::warn("关节 {} 无效", joint_id);
            return 0;
        }

        return joints_[joint_id].jointParams.offset;
    }


    /**
     * @brief 检查位置是否超出关节限位范围
     * @param joint_id 关节ID
     * @param position 要检查的位置值
     * @return true表示超出限位范围，false表示在限位范围内
     */
    bool isPositionExceedingLimits(int joint_id, int32_t position) const
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_) || !joints_[joint_id].isValid)
        {
            return false; // 无效关节不进行限位检查
        }
        
        return (position > joints_[joint_id].jointParams.upper_limit) || 
               (position < joints_[joint_id].jointParams.lower_limit);
    }
    
    /**
     * @brief 限制目标位置在关节允许范围内
     * @param joint_id 关节ID
     * @param target_position 目标位置
     * @return 限制后的位置值
     */
    int32_t limitTargetPosition(int joint_id, int32_t target_position) const
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_) || !joints_[joint_id].isValid)
        {
            return target_position; // 无效关节直接返回原值
        }
        
        int32_t limited_position = target_position;
        bool limited = false;
        
        if (target_position > joints_[joint_id].jointParams.upper_limit)
        {
            limited_position = joints_[joint_id].jointParams.upper_limit;
            limited = true;
        }
        else if (target_position < joints_[joint_id].jointParams.lower_limit)
        {
            limited_position = joints_[joint_id].jointParams.lower_limit;
            limited = true;
        }
        
        bool status_check = statusWords_.at(joint_id) == 0x250 || statusWords_.at(joint_id) == 0x000; // zhang fan
        if (limited && !status_check)
        {
            spdlog::warn("内部检测:关节 {} 目标位置 {} 超出限位范围，限制为 {}",
                         joint_id, target_position, limited_position);
        }
        
        return limited_position;
    }
};

// /**
//  * @brief Robot类 - 控制逻辑与硬件对象分离
//  */
// class Robot {
// private:
//     JointManager jointManager_;
//     // 添加其他子系统（如传感器管理器、运动规划器等）

// public:
//     bool init_jointmanager(const std::string& configPath) {
//         return jointManager_.loadFromYaml(configPath);
//     }

//     void executeControlCycle() {
//         // 1. 更新关节状态
//         updateJointStates();

//         // 2. 运行控制算法
//         runControlAlgorithm();

//         // 3. 应用控制输出
//         applyControlOutputs();
//     }

//     JointManager& getJointManager() { return jointManager_; }
//     const JointManager& getJointManager() const { return jointManager_; }

// private:
//     void updateJointStates() {
//         // 从硬件读取状态字并更新
//         // 伪代码：auto statusWords = hardwareInterface.readStatus();
//         // jointManager_.updateStatus(statusWords);
//     }

//     void runControlAlgorithm() {
//         // 实现核心控制逻辑，例如：
//         jointManager_.forEachJoint([](JointModule& joint, size_t index) {
//             // 基于目标位置和当前位置计算控制量
//             double error = joint.targetPosition - joint.currentPosition;
//             joint.controlOutput = kp * error + kd * (error - joint.prevError);
//             joint.prevError = error;
//         });
//     }

//     void applyControlOutputs() {
//         // 准备控制字
//         std::array<uint16_t, NUM_OF_JOINTS> controlWords;
//         jointManager_.forEachJoint([&](const JointModule& joint, size_t index) {
//             controlWords[index] = static_cast<uint16_t>(joint.controlOutput);
//         });

//         // 发送到硬件
//         jointManager_.setControlWord(controlWords);
//     }
// };

#endif // JOINT_MANAGER_H
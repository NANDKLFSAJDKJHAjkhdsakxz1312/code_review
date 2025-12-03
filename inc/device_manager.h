#ifndef DEVICE_MANAGER_NEW_H
#define DEVICE_MANAGER_NEW_H

#include "device.h"
#include "basic_struct.h"
#include <array>
#include <atomic>
#include <yaml-cpp/yaml.h>
#include <spdlog/spdlog.h>

// // 实际上需要连接和读取的关节数量
// static const size_t NUM_OF_JOINTS = 16;
// static const size_t NUM_OF_HANDS = 2;

class JointManager {
private:
    std::array<Joint, NUM_OF_JOINTS> joints_;
    size_t jointCount_;
    bool initialized_;
    JointBrand primary_brand_;                         // 主要关节品牌

    // 预分配状态字和控制字数组
    std::array<uint16_t, NUM_OF_JOINTS> statusWords_;
    std::atomic<uint16_t> controlWords_{0};
    std::atomic<int8_t> mode_;    

public:
    JointManager() : jointCount_(0), initialized_(false) , primary_brand_(JointBrand::SELF){
        statusWords_.fill(0);
        
        // 初始化关节数组
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i) {
            joints_[i] = Joint(static_cast<int>(i), -1);
        }
    }

    // 实时安全的状态字获取（从实际关节数据中读取）
    const std::array<uint16_t, NUM_OF_JOINTS> &getStatusWords() {
        // 从实际关节数据中读取状态字
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i) {
            if (joints_[i].isValid() && joints_[i].data.status_word) {
                statusWords_[i] = *(joints_[i].data.status_word);
            } else {
                statusWords_[i] = 0; // 无效关节或空指针时设为0
            }
        }
        return statusWords_;
    }

    // 实时安全的控制字设置
    void setControlWord(const uint16_t &newControlWords) {
        controlWords_ = newControlWords;
        for (size_t i = 0; i < jointCount_; ++i) {
            if (joints_[i].isValid()) {
                *joints_[i].data.control_word = controlWords_;
            }
        }
    }
    
    void setOperationWord(const int8_t &newMode) {
        mode_ = newMode;
        for (size_t i = 0; i < jointCount_; ++i) {
            if (joints_[i].isValid()) {
                *joints_[i].data.mode_of_operation = mode_;
            }
        }
    }


    bool loadFromYaml(const std::string &config_path) {
        try {
            YAML::Node config = YAML::LoadFile(config_path);

            if (!config["joints"] || !config["joints"].IsSequence()) {
                spdlog::error("YAML配置文件格式错误:未找到有效的joints节点");
                return false;
            }

            clearJoints();
            spdlog::debug("清理完成,jointCount_={}", jointCount_);

            const YAML::Node &joints_node = config["joints"];

            if (joints_node.size() > NUM_OF_JOINTS) {
                spdlog::error("joint_config.xml 关节数量超过预分配大小: {}", NUM_OF_JOINTS);
                return false;
            }

            for (size_t i = 0; i < joints_node.size(); ++i) {
                const YAML::Node &joint_node = joints_node[i];

                int expected_joint_id = static_cast<int>(i);
                int actual_joint_id = joint_node["joint_id"].as<int>(-1);
                spdlog::debug("关节索引{}: 期望ID={}, 实际ID={}", i, expected_joint_id, actual_joint_id);
                
                if (actual_joint_id != expected_joint_id) {
                    spdlog::error("错误:关节ID必须依次排列,索引{}处期望joint_ID为{}，实际为{}",
                                  i, expected_joint_id, actual_joint_id);
                    return false;
                }

                int slave_id = joint_node["slave_id"].as<int>(-1);
                int sub_id = joint_node["sub_id"].as<int>(0); // 子ID，用于区分同一slave下的不同joint
                int card_slave_id = joint_node["card_slave_id"].as<int>(-1); // 电机控制卡的slaveID
                int16_t brake_addr = joint_node["brake_addr"].as<int16_t>(-1); // 刹车PDO在控制卡的地址
                int brand = joint_node["brand"].as<int>(0); // 电机品牌
                int16_t torque_addr = joint_node["torque_addr"].as<int16_t>(-1); // 刹车PDO在控制卡的地址
                // 直接使用实例而非指针
                Joint &joint = joints_[i];
                joint = Joint(actual_joint_id, slave_id); // 重新构造
                joint.sub_id = sub_id;   // 保存子ID
                joint.card_slave_id = card_slave_id; // 保存控制卡ID
                joint.brake_addr = brake_addr; // 保存刹车地址
                joint.brand = static_cast<JointBrand>(brand); // 保存品牌信息
                joint.torque_addr = torque_addr;

                // 加载关节参数到实例
                if (joint_node["joint_params"]) {
                    loadJointParams(joint_node["joint_params"], joint.params);
                }
                joint.setValid(true);
                jointCount_++;
                
                spdlog::debug("关节{}处理完成: isValid={}, slave_id={}, sub_id={}, card_slave_id={}, brake_addr={}, brand={}, jointCount_={}\n", 
                             actual_joint_id, joint.isValid(), slave_id, sub_id, card_slave_id, brake_addr, static_cast<int>(joint.brand), jointCount_);
            }

            // Log all loaded joints
            spdlog::info("成功加载{}个关节配置", jointCount_);

            // 确定主要关节品牌（基于第一个有效关节）
            primary_brand_ = JointBrand::SELF;
            for (size_t i = 0; i < NUM_OF_JOINTS; ++i) {
                if (joints_[i].isValid()) {
                    primary_brand_ = joints_[i].brand;
                    break;
                }
            }
            spdlog::info("确定关节品牌为: {}", static_cast<int>(primary_brand_));

            // 详细检查状态
            size_t validCount = 0;
            for (size_t i = 0; i < NUM_OF_JOINTS; ++i) {
                if (joints_[i].isValid()) {
                    validCount++;
                    spdlog::info("遍历有效关节: 关节 {}: ID={}, SlaveID={}, SubID={}, CardID={}, BrakeAddr={}, Brand={}", 
                                i, joints_[i].getId(), joints_[i].getSlaveId(), joints_[i].sub_id, 
                                joints_[i].card_slave_id, joints_[i].brake_addr, static_cast<int>(joints_[i].brand));
                } else {
                    spdlog::debug("关节索引{}: 无效", i);
                }
            }
            
            spdlog::info("统计: 关节数量={}, 有效关节数量={}", jointCount_, validCount);

            initialized_ = true;
            return true;
        }
        catch (const YAML::Exception &e) {
            spdlog::error("YAML解析错误: {}", e.what());
            return false;
        }
        catch (const std::exception &e) {
            spdlog::error("加载关节时发生未知错误: {}", e.what());
            return false;
        }
    }

    /*
     * @brief 加载关节参数到实例
     */
    void loadJointParams(const YAML::Node &params_node, JointParam &jointParams) {
        if (params_node["offset"]) {
            jointParams.offset = params_node["offset"].as<int>(0);
        }
        if (params_node["ratio"]) {
            jointParams.ratio = params_node["ratio"].as<int>(1);
        }
        if (params_node["round_flag"]) {
            jointParams.round_flag = params_node["round_flag"].as<bool>(false);
        }
        if (params_node["upper_limit"]) {
            jointParams.upper_limit = params_node["upper_limit"].as<int>(999999);
        }
        if (params_node["lower_limit"]) {
            jointParams.lower_limit = params_node["lower_limit"].as<int>(-999999);
        }
    }
    void setActualPosition(int joint_id)
    { 
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
        {
            spdlog::warn("无效的关节ID: {}", joint_id);
            return;
        }

        if (!joints_[joint_id].isValid())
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

        if (!joints_[joint_id].isValid())
        if (!joints_[joint_id].isValid())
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

        if (!joints_[joint_id].isValid())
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

        if (!joints_[joint_id].isValid())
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

        if (!joints_[joint_id].isValid())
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
        
        if(joint_id == 0)
        {
            // spdlog::info("关节 {} 设置目标力矩为 {} (N*m)", joint_id, target_torque);
        }
        
        double target_torque_corrected = target_torque * 100 ;
        // 设置目标力矩
        *joints_[joint_id].data.target_torque = static_cast<int32_t>(target_torque_corrected);

}

    size_t getJointCount() const { return jointCount_; }
    bool isInitialized() const { return initialized_; }

    // 通过索引访问关节
    Joint *getJoint(size_t index) {
        return (index < NUM_OF_JOINTS && joints_[index].isValid()) ? &joints_[index] : nullptr;
    }

    const Joint *getJoint(size_t index) const {
        return (index < NUM_OF_JOINTS && joints_[index].isValid()) ? &joints_[index] : nullptr;
    }

    // 通过关节ID查找关节
    Joint *getJointById(int joint_id) {
        return getJoint(static_cast<size_t>(joint_id));
    }

    const Joint *getJointById(int joint_id) const {
        return getJoint(static_cast<size_t>(joint_id));
    }

    /**
     * @brief 获取关节参数（返回实例引用）
     */
    JointParam &getJointParamsRef(size_t index) {
        return joints_[index].params;
    }

    const JointParam &getJointParamsRef(size_t index) const {
        return joints_[index].params;
    }

    /**
     * @brief 获取电机数据（返回实例引用）
     */
    MotorDatagram &getMotorDataRef(size_t index) {
        return joints_[index].data;
    }

    const MotorDatagram &getMotorDataRef(size_t index) const {
        return joints_[index].data;
    }

    /**
     * @brief 清理所有关节资源
     */
    void clearJoints() {
        spdlog::debug("开始清理关节数据, 当前jointCount_={}", jointCount_);
        size_t clearedCount = 0;
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i) {
            if (joints_[i].isValid()) {
                joints_[i].setValid(false);
                clearedCount++;
                spdlog::debug("清理关节索引{}", i);
            }
        }
        jointCount_ = 0;
        initialized_ = false;
        spdlog::debug("清理完成，清除了{}个关节, jointCount_已重置为0", clearedCount);
    }

    // 遍历有效关节的辅助方法
    template <typename Func>
    void forEachJoint(Func func) {
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i) {
            if (joints_[i].isValid()) {
                func(joints_[i], i);
            } else {
                spdlog::debug("跳过无效关节: 索引 {}", i);
            }
        }
    }

    template <typename Func>
    void forEachJoint(Func func) const {
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i) {
            if (joints_[i].isValid()) {
                func(joints_[i], i);
            } else {
                spdlog::debug("跳过无效关节: 索引 {}", i);
            }
        }
    }
    

    void debugJointStatus() const {
        spdlog::info("=== 关节状态调试信息 ===");
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i) {
            spdlog::info("关节索引 {}: 有效={}, ID={}, SlaveID={}, Brand={}",
                         i, joints_[i].isValid(),
                         joints_[i].isValid() ? joints_[i].getId() : -1,
                         joints_[i].isValid() ? joints_[i].getSlaveId() : -1,
                         joints_[i].isValid() ? static_cast<int>(joints_[i].brand) : -1);
        }
        spdlog::info("========================");
    }
    
    int32_t getZeroPosition(int joint_id) const {
        if (joint_id < 0 || joint_id >= static_cast<int>(NUM_OF_JOINTS)) {
            spdlog::warn("无效的关节ID: {}", joint_id);
            return 0;
        }

        if (!joints_[joint_id].isValid()) {
            spdlog::warn("关节 {} 无效", joint_id);
            return 0;
        }

        return joints_[joint_id].params.offset;
    }
    
    

    JointBrand getPrimaryBrand() const {
        return primary_brand_;
    }
    
    /**
     * @brief 检查位置是否超出关节限位范围
     * @param joint_id 关节ID
     * @param position 要检查的位置值
     * @return true表示超出限位范围，false表示在限位范围内
     */
    bool isPositionExceedingLimits(int joint_id, int32_t position) const
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_) || !joints_[joint_id].isValid())
        {
            return false; // 无效关节不进行限位检查
        }
        
        return (position > joints_[joint_id].params.upper_limit) || 
               (position < joints_[joint_id].params.lower_limit);
    }
    
    const double getJointPosRad(size_t index) const
    {
        const auto &data = getJointById(index)->data;
        const auto &ratio = getJointById(index)->params.ratio;
        auto qi = static_cast<double>(*data.position_actual_value);
        return (qi / FULL_ROTATION_PULSES / ratio) * 2.0f * M_PI;
    }

    const double getJointVelRad(size_t index) const
    {
        const auto &data = getJointById(index)->data;
        const auto &ratio = getJointById(index)->params.ratio;
        auto dqi = static_cast<double>(*data.velocity_actual_value);
        return (dqi / FULL_ROTATION_PULSES / ratio) * 2.0f * M_PI;
    }

    const double getJointTau(size_t index) const
    {
        const auto &data = getJointById(index)->data;
        if(!data.torque_actual_value)
        {
            printf("[ERROR] joint %d torque_actual_value = nullptr!!\n", index);
            return 0;
        }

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
        return taui / 100.0f;
    }
    /**
     * @brief 限制目标位置在关节允许范围内
     * @param joint_id 关节ID
     * @param target_position 目标位置
     * @return 限制后的位置值
     */
    int32_t limitTargetPosition(int joint_id, int32_t target_position) const
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_) || !joints_[joint_id].isValid())
        {
            return target_position; // 无效关节直接返回原值
        }
        
        int32_t limited_position = target_position;
        bool limited = false;
        
        if (target_position > joints_[joint_id].params.upper_limit)
        {
            limited_position = joints_[joint_id].params.upper_limit;
            limited = true;
        }
        else if (target_position < joints_[joint_id].params.lower_limit)
        {
            limited_position = joints_[joint_id].params.lower_limit;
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




class HandManager {
private:
    std::array<Hand, NUM_OF_HANDS> hands_;
    size_t handCount_;
    bool initialized_;

public:
    HandManager() : handCount_(0), initialized_(false) {
        // 初始化手部数组
        for (size_t i = 0; i < NUM_OF_HANDS; ++i) {
            hands_[i] = Hand(static_cast<int>(i), -1);
        }
    }

    /**
     * @brief 从YAML配置文件加载手部配置
     */
    bool loadFromYaml(const std::string &config_path) {
        try {
            YAML::Node config = YAML::LoadFile(config_path);

            clearHands();
            
            if (!config["hands"] || !config["hands"].IsSequence()) {
                spdlog::info("YAML配置文件中未找到hands节点, 跳过手部配置加载");
                return true;
            }

            const YAML::Node &hands_node = config["hands"];

            if (hands_node.size() > NUM_OF_HANDS) {
                spdlog::error("hands配置数量超过预分配大小: {}", NUM_OF_HANDS);
                return false;
            }

            for (size_t i = 0; i < hands_node.size(); ++i) {
                const YAML::Node &hand_node = hands_node[i];
                
                int hand_id = hand_node["hand_id"].as<int>(-1);
                int slave_id = hand_node["slave_id"].as<int>(-1);
                
                if (hand_id < 0 || hand_id >= static_cast<int>(NUM_OF_HANDS)) {
                    spdlog::error("无效的hand_id: {}", hand_id);
                    return false;
                }
                
                Hand &hand = hands_[hand_id];
                hand = Hand(hand_id, slave_id); // 重新构造
                hand.setValid(true);
                handCount_++;
                
                spdlog::debug("手部{}处理完成: slave_id={}, handCount_={}", 
                             hand_id, slave_id, handCount_);
            }

            // Log all loaded hands
            spdlog::info("成功加载{}个手部配置", handCount_);
            
            // 详细检查状态
            size_t validCount = 0;
            for (size_t i = 0; i < NUM_OF_HANDS; ++i) {
                if (hands_[i].isValid()) {
                    validCount++;
                    spdlog::info("遍历有效手部: 手部 {}: ID={}, SlaveID={}",
                                i, hands_[i].getId(), hands_[i].getSlaveId());
                } else {
                    spdlog::debug("手部索引{}: 无效", i);
                }
            }
            
            spdlog::info("统计: 手部数量={}, 有效手部数量={}", handCount_, validCount);

            initialized_ = true;
            return true;
        }
        catch (const YAML::Exception &e) {
            spdlog::error("YAML解析错误: {}", e.what());
            return false;
        }
        catch (const std::exception &e) {
            spdlog::error("加载手部时发生未知错误: {}", e.what());
            return false;
        }
    }
    size_t getHandCount() const { return handCount_; }
    bool isInitialized() const { return initialized_; }

    // 通过索引访问手部
    Hand *getHand(size_t index) {
        return (index < NUM_OF_HANDS && hands_[index].isValid()) ? &hands_[index] : nullptr;
    }

    const Hand *getHand(size_t index) const {
        return (index < NUM_OF_HANDS && hands_[index].isValid()) ? &hands_[index] : nullptr;
    }

    // 通过手部ID查找手部
    Hand *getHandById(int hand_id) {
        return getHand(static_cast<size_t>(hand_id));
    }

    const Hand *getHandById(int hand_id) const {
        return getHand(static_cast<size_t>(hand_id));
    }

    /**
     * @brief 清理所有手部资源
     */
    void clearHands() {
        spdlog::debug("开始清理手部数据, 当前handCount_={}", handCount_);
        size_t clearedCount = 0;
        for (size_t i = 0; i < NUM_OF_HANDS; ++i) {
            if (hands_[i].isValid()) {
                hands_[i].setValid(false);
                clearedCount++;
                spdlog::debug("清理手部索引{}", i);
            }
        }
        handCount_ = 0;
        initialized_ = false;
        spdlog::debug("清理完成，清除了{}个手部, handCount_已重置为0", clearedCount);
    }

    // 遍历有效手部的辅助方法
    template <typename Func>
    void forEachHand(Func func) {
        for (size_t i = 0; i < NUM_OF_HANDS; ++i) {
            if (hands_[i].isValid()) {
                func(hands_[i], i);
            } else {
                spdlog::debug("跳过无效手部: 索引 {}", i);
            }
        }
    }

    template <typename Func>
    void forEachHand(Func func) const {
        for (size_t i = 0; i < NUM_OF_HANDS; ++i) {
            if (hands_[i].isValid()) {
                func(hands_[i], i);
            } else {
                spdlog::debug("跳过无效手部: 索引 {}", i);
            }
        }
    }
    
    void debugHandStatus() const {
        spdlog::info("=== 手部状态调试信息 ===");
        for (size_t i = 0; i < NUM_OF_HANDS; ++i) {
            spdlog::info("手部索引 {}: 有效={}, ID={}, SlaveID={}",
                         i, hands_[i].isValid(),
                         hands_[i].isValid() ? hands_[i].getId() : -1,
                         hands_[i].isValid() ? hands_[i].getSlaveId() : -1);
        }
        spdlog::info("========================");
    }
};

class DeviceManager {
private:
    JointManager jointManager_;
    HandManager handManager_;
    bool initialized_;

public:
    DeviceManager() : initialized_(false) {}

    /**
     * @brief 从YAML配置文件加载所有设备配置
     */
    bool loadFromYaml(const std::string &config_path) {
        try {
            // 先加载关节配置
            if (!jointManager_.loadFromYaml(config_path)) {
                spdlog::error("加载关节配置失败");
                return false;
            }

            // 再加载手部配置
            if (!handManager_.loadFromYaml(config_path)) {
                spdlog::error("加载手部配置失败");
                return false;
            }

            initialized_ = true;
            spdlog::info("设备管理器初始化完成: 关节{}个, 手部{}个", 
                        jointManager_.getJointCount(), handManager_.getHandCount());
            
            return true;
        }
        catch (const YAML::Exception &e) {
            spdlog::error("YAML解析错误: {}", e.what());
            return false;
        }
        catch (const std::exception &e) {
            spdlog::error("加载设备时发生未知错误: {}", e.what());
            return false;
        }
    }

    bool isInitialized() const { return initialized_; }

    JointManager& getJointManager() { return jointManager_; }
    const JointManager& getJointManager() const { return jointManager_; }

    HandManager& getHandManager() { return handManager_; }
    const HandManager& getHandManager() const { return handManager_; }

    // /**
    //  * @brief 统一更新所有设备状态
    //  */
    // void updateAllDevices() {
    //     // 更新所有关节
    //     jointManager_.forEachJoint([](Joint& joint, size_t index) {
    //         joint.update();
    //     });

    //     // 更新所有手部
    //     handManager_.forEachHand([](Hand& hand, size_t index) {
    //         hand.update();
    //     });
    // }

    // /**
    //  * @brief 统一控制所有设备
    //  */
    // void controlAllDevices() {
    //     // 控制所有关节
    //     jointManager_.forEachJoint([](Joint& joint, size_t index) {
    //         joint.control();
    //     });

    //     // 控制所有手部
    //     handManager_.forEachHand([](Hand& hand, size_t index) {
    //         hand.control();
    //     });
    // }

    /**
     * @brief 调试所有设备状态
     */
    void debugAllDeviceStatus() const {
        spdlog::info("=== 所有设备状态调试信息 ===");
        jointManager_.debugJointStatus();
        handManager_.debugHandStatus();
        spdlog::info("==============================");
    }
};

#endif // JOINT_MANAGER_NEW_H
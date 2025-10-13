#ifndef JOINT_MANAGER_H
#define JOINT_MANAGER_H

#include <array>
#include <algorithm>
#include <yaml-cpp/yaml.h>
#include <spdlog/spdlog.h>
#include "basic_struct.h"

/**
 * @brief 关节管理器，负责统一管理所有关节模块
 * 关节ID必须依次排列(0,1,2,...)，slaveID可以乱序但不能重复
 */
class JointManager
{
private:
    std::array<JointModule, NUM_OF_JOINTS> joints_;    // 预分配固定大小数组
    std::array<int, 256> slaveIdToIndexMap_; // slaveID到索引的映射数组
    std::array<bool, NUM_OF_JOINTS> jointValid_;       // 标记关节是否有效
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
        jointValid_.fill(false);
        slaveIdToIndexMap_.fill(-1);
        statusWords_.fill(0);
    }

    // 实时安全的状态字获取（从实际关节数据中读取）
    const std::array<uint16_t, NUM_OF_JOINTS> &getStatusWords()
    {
        // 从实际关节数据中读取状态字
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
        {
            if (jointValid_[i] && joints_[i].data.status_word)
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
            if (jointValid_[i])
            {
                *joints_[i].data.control_word = controlWords_;
            }
        }
    }
    void setOperationWord(const int8_t &newMode)
    {
        mode_ = newMode;
        for (size_t i = 0; i < jointCount_; ++i)
        {
            if (jointValid_[i])
            {
                *joints_[i].data.mode_of_operation = mode_;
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
            //spdlog::debug("开始清理旧关节数据");
            clearJoints();
            spdlog::debug("清理完成,jointCount_={}", jointCount_);

            const YAML::Node &joints_node = config["joints"];
            //spdlog::debug("检测到{}个关节配置", joints_node.size());

            if (joints_node.size() > NUM_OF_JOINTS)
            {
                spdlog::error("joint_config.xml 关节数量超过预分配大小: {}", NUM_OF_JOINTS);
                return false;
            }

            std::array<bool, 256> slaveIdUsed = {false};

            for (size_t i = 0; i < joints_node.size(); ++i)
            {
                
                const YAML::Node &joint_node = joints_node[i];

                int expected_joint_id = static_cast<int>(i);
                int actual_joint_id = joint_node["joint_id"].as<int>(-1);
                spdlog::debug("关节索引{}: 期望ID={}, 实际ID={}", i, expected_joint_id, actual_joint_id);
                
                if (actual_joint_id != expected_joint_id)
                {
                    spdlog::error("错误:关节ID必须依次排列,索引{}处期望ID为{}，实际为{}",
                                  i, expected_joint_id, actual_joint_id);
                    return false;
                }

                int slave_id = joint_node["slave_id"].as<int>(-1);
                // spdlog::debug("关节{}: 从站ID={}", actual_joint_id, slave_id);
                
                if (slave_id < 0 || slave_id >= static_cast<int>(slaveIdUsed.size()))
                {
                    spdlog::error("错误:无效的slaveID: {}", slave_id);
                    return false;
                }

                if (slaveIdUsed[slave_id])
                {
                    spdlog::error("错误:发现重复的slaveID: {}", slave_id);
                    return false;
                }
                slaveIdUsed[slave_id] = true;

                // 直接使用实例而非指针
                JointModule &joint_module = joints_[i];
                joint_module.body_part = joint_node["body_part"].as<int>(0);
                joint_module.motor_trade = joint_node["motor_trade"].as<int>(0);
                joint_module.joint_id = actual_joint_id;
                joint_module.slave_id = slave_id;

                //spdlog::debug("加载关节: ID={}, SlaveID={}", joint_module.joint_id, joint_module.slave_id);

                // 加载关节参数到实例
                if (joint_node["joint_params"])
                {
                    loadJointParams(joint_node["joint_params"], joint_module.jointParams);
                }

                slaveIdToIndexMap_[slave_id] = static_cast<int>(i);
                jointValid_[i] = true;
                jointCount_++;
                
                spdlog::debug("关节{}处理完成: jointValid_[{}]={}, slave_id={}, jointCount_={}\n", 
                             actual_joint_id, i, jointValid_[i], slave_id, jointCount_);
            }

            // Log all loaded joints
            spdlog::info("成功加载{}个关节配置", jointCount_);
            
            // 详细检查jointValid_状态
            size_t validCount = 0;
            for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
            {
                if (jointValid_[i])
                {
                    validCount++;
                    spdlog::info("遍历有效关节: 关节 {}: ID={}, SlaveID={}", i, joints_[i].joint_id, joints_[i].slave_id);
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
    } /**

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
        // 添加更多参数加载...
    }
    void setTargetPosition(int joint_id, int32_t target_position)
    {
        if (joint_id < 0 || joint_id >= static_cast<int>(jointCount_))
        {
            spdlog::warn("无效的关节ID: {}", joint_id);
            return;
        }

        if (!jointValid_[joint_id])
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

        // 限制目标位置在允许范围内
        int32_t limited_position = target_position;

        if (target_position > joints_[joint_id].jointParams.upper_limit)
        {
            limited_position = joints_[joint_id].jointParams.upper_limit;
            spdlog::warn("关节 {} 目标位置 {} 超出上限，限制为 {}",
                         joint_id, target_position, limited_position);
        }

        if (target_position < joints_[joint_id].jointParams.lower_limit)
        {
            limited_position = joints_[joint_id].jointParams.lower_limit;
            spdlog::warn("关节 {} 目标位置 {} 超出下限，限制为 {}",
                         joint_id, target_position, limited_position);
        }

        // 设置目标位置
        *joints_[joint_id].data.target_position = limited_position;
    }
    size_t getJointCount() const { return jointCount_; }
    bool isInitialized() const { return initialized_; }

    // 通过索引访问关节
    JointModule *getJoint(size_t index)
    {
        return (index < NUM_OF_JOINTS && jointValid_[index]) ? &joints_[index] : nullptr;
    }

    const JointModule *getJoint(size_t index) const
    {
        return (index < NUM_OF_JOINTS && jointValid_[index]) ? &joints_[index] : nullptr;
    }

    // 通过关节ID查找关节
    JointModule *getJointById(int joint_id)
    {
        return getJoint(static_cast<size_t>(joint_id));
    }

    const JointModule *getJointById(int joint_id) const
    {
        return getJoint(static_cast<size_t>(joint_id));
    }

    // 通过从站ID查找关节
    JointModule *getJointBySlaveId(int slave_id)
    {
        if (slave_id < 0 || slave_id >= static_cast<int>(slaveIdToIndexMap_.size()))
            return nullptr;

        int index = slaveIdToIndexMap_[slave_id];
        return (index >= 0) ? getJoint(index) : nullptr;
    }

    const JointModule *getJointBySlaveId(int slave_id) const
    {
        if (slave_id < 0 || slave_id >= static_cast<int>(slaveIdToIndexMap_.size()))
            return nullptr;

        int index = slaveIdToIndexMap_[slave_id];
        return (index >= 0) ? getJoint(index) : nullptr;
    }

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

    /**
     * @brief 清理所有关节资源
     */
    void clearJoints()
    {
        spdlog::debug("开始清理关节数据，当前jointCount_={}", jointCount_);
        size_t clearedCount = 0;
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
        {
            if (jointValid_[i])
            {
                // 不需要手动释放内存，只需重置状态
                jointValid_[i] = false;
                clearedCount++;
                spdlog::debug("清理关节索引{}", i);
            }
        }
        slaveIdToIndexMap_.fill(-1);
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
        // spdlog::info("forEachJoint processed {} valid joints out of {} total slots", validJointCount, NUM_OF_JOINTS);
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
        // spdlog::info("forEachJoint processed {} valid joints out of {} total slots", validJointCount, NUM_OF_JOINTS);
    }
    void debugJointStatus() const
    {
        spdlog::info("=== 关节状态调试信息 ===");
        for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
        {
            spdlog::info("关节索引 {}: 有效={}, ID={}, SlaveID={}",
                         i, jointValid_[i],
                         jointValid_[i] ? joints_[i].joint_id : -1,
                         jointValid_[i] ? joints_[i].slave_id : -1);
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

        if (!jointValid_[joint_id])
        {
            spdlog::warn("关节 {} 无效", joint_id);
            return 0;
        }

        return joints_[joint_id].jointParams.offset;
    }

private:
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
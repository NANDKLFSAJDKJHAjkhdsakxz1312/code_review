#ifndef DEVICE_MANAGER_NEW_H
#define DEVICE_MANAGER_NEW_H

#include <spdlog/spdlog.h>
#include <yaml-cpp/yaml.h>

#include <array>
#include <atomic>
#include <cmath>

#include "basic_struct.h"
#include "device.h"

// 实际上需要连接和读取的关节数量
// static const size_t NUM_OF_JOINTS = 16;
// static const size_t NUM_OF_HANDS = 2;
static const int8_t TORQUE_SCALE_SENSOR = 100;
static const int16_t TORQUE_SCALE_MOTOR = 1000;

class JointManager {
 public:
  JointManager() : jointCount_(0), initialized_(false), primary_brand_(JointBrand::SELF)
  {
    statusWords_.fill(0);

    // 初始化关节数组
    for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
    {
      joints_[i] = Joint(static_cast<int>(i), -1);
    }
  }


  bool loadFromYaml(const std::string &config_path);
  void debugJointStatus() const;
  bool saveZeroPosition(); //fan
  const std::array<double, NUM_OF_JOINTS> getZeroPositionRAD()
  {
    std::array<double, NUM_OF_JOINTS> zero;
    for (auto i = 0; i < NUM_OF_JOINTS; ++i)
    {
      zero.at(i) = joints_.at(i).params.zero_position_deg / 180 * M_PI; 
    }
    return zero;
  } // fan

  /*
   * @brief 加载关节参数到实例
   * @return 如果成功加载所有安全关键参数则返回true，否则返回false
   */
  bool loadJointParams(const YAML::Node &params_node, JointParam &jointParams);

  // 实时安全的控制字设置
  void setControlWord(const uint16_t &newControlWords);
  void setOperationWord(const int8_t &newMode);
  void setIsZeroPositionSaved(bool status) { is_zero_position_saved_.store(status); }
  void setActualPosition(int joint_id);
  void setTargetPosition_CNT(int joint_id, int32_t target_position);
  void setTargetPosition_RAD(int joint_id, double target_position_rad);
  void setTargetVelocity_CNT(int joint_id, int32_t target_velocity);
  void setTargetVelocity_RAD(int joint_id, double target_velocity);
  void setTargetTorque_NM(int joint_id, double target_torque);

  // 实时安全的状态字获取（从实际关节数据中读取）
  const std::array<uint16_t, NUM_OF_JOINTS> &getStatusWords();
  const bool isInitialized() const { return initialized_; }
  const size_t getJointCount() const { return jointCount_; }
  const double getZeroPosition_DEG(int joint_id) const;
  const std::array<double, NUM_OF_JOINTS> getZeroPositionRAD() const; // fan, zero pos for controller
  const JointBrand getPrimaryBrand() const { return primary_brand_; }
  const bool getIsZeroPositionSaved() const { return is_zero_position_saved_.load(); }
  const double getJointPosRad(size_t index) const;
  const double getJointVelRad(size_t index) const;
  const double getJointTau(size_t index) const;
  const double getJointTauMotor(size_t index) const;

  int32_t convertRadToCNT(Joint *joint_, double target_rad)
  {
    return static_cast<int32_t>((target_rad / (2 * M_PI)) * joint_->roundNum_CNT);
  }

  void setTargetPosition_DEG(int joint_id, double target_position_deg);

  int32_t convertDegToCNT(Joint *joint_, double target_deg)
  {
    return static_cast<int32_t>((target_deg / (FULL_CIRCLE_DEG)) * joint_->roundNum_CNT);
  }

  // 通过索引访问关节
  Joint *getJoint(size_t index)
  {
    return (index < NUM_OF_JOINTS && joints_[index].isValid()) ? &joints_[index] : nullptr;
  }

  const Joint *getJoint(size_t index) const
  {
    return (index < NUM_OF_JOINTS && joints_[index].isValid()) ? &joints_[index] : nullptr;
  }

  // 通过关节ID查找关节
  Joint *getJointById(int joint_id) { return getJoint(static_cast<size_t>(joint_id)); }

  const Joint *getJointById(int joint_id) const { return getJoint(static_cast<size_t>(joint_id)); }

  /**
   * @brief 获取关节参数（返回实例引用）
   */
  JointParam &getJointParamsRef(size_t index) { return joints_[index].params; }

  const JointParam &getJointParamsRef(size_t index) const { return joints_[index].params; }

  /**
   * @brief 获取电机数据（返回实例引用）
   */
  MotorDatagram &getMotorDataRef(size_t index) { return joints_[index].data; }

  const MotorDatagram &getMotorDataRef(size_t index) const { return joints_[index].data; }

  /**
   * @brief 清理所有关节资源
   */
  void clearJoints();

  // 遍历有效关节的辅助方法
  template <typename Func>
  void forEachJoint(Func func)
  {
    for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
    {
      if (joints_[i].isValid())
      {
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
    for (size_t i = 0; i < NUM_OF_JOINTS; ++i)
    {
      if (joints_[i].isValid())
      {
        func(joints_[i], i);
      }
      else
      {
        spdlog::debug("跳过无效关节: 索引 {}", i);
      }
    }
  }

  /**
   * @brief 检查位置是否超出关节限位范围
   * @param joint_id 关节ID
   * @param position 要检查的位置值
   * @return true表示超出限位范围，false表示在限位范围内
   */
  bool isPositionExceedingLimits(int joint_id, int32_t position) const;

  /**
   * @brief 限制目标位置在关节允许范围内
   * @param joint_id 关节ID
   * @param target_position 目标位置
   * @return 限制后的位置值
   */
  int32_t limitTargetPosition_CNT(int joint_id, int32_t target_position) const;

 private:
  std::array<Joint, NUM_OF_JOINTS> joints_;
  size_t jointCount_;
  bool initialized_;
  JointBrand primary_brand_;  // 主要关节品牌

  // 预分配状态字和控制字数组
  std::array<uint16_t, NUM_OF_JOINTS> statusWords_;
  std::atomic<uint16_t> controlWords_{0};
  std::atomic<int8_t> mode_;

  std::atomic<bool> is_zero_position_saved_;
};

class HandManager {
 private:
  std::array<Hand, NUM_OF_HANDS> hands_;
  size_t handCount_;
  bool initialized_;

 public:
  HandManager() : handCount_(0), initialized_(false)
  {
    // 初始化手部数组
    for (size_t i = 0; i < NUM_OF_HANDS; ++i)
    {
      hands_[i] = Hand(static_cast<int>(i), -1);
    }
  }

  /**
   * @brief 从YAML配置文件加载手部配置
   */
  bool loadFromYaml(const std::string &config_path)
  {
    try
    {
      YAML::Node config = YAML::LoadFile(config_path);

      clearHands();

      if (!config["hands"] || !config["hands"].IsSequence())
      {
        spdlog::info("YAML配置文件中未找到hands节点, 跳过手部配置加载");
        return true;
      }

      const YAML::Node &hands_node = config["hands"];

      if (hands_node.size() > NUM_OF_HANDS)
      {
        spdlog::error("hands配置数量超过预分配大小: {}", NUM_OF_HANDS);
        return false;
      }

      for (size_t i = 0; i < hands_node.size(); ++i)
      {
        const YAML::Node &hand_node = hands_node[i];

        int hand_id  = hand_node["hand_id"].as<int>(-1);
        int slave_id = hand_node["slave_id"].as<int>(-1);

        if (hand_id < 0 || hand_id >= static_cast<int>(NUM_OF_HANDS))
        {
          spdlog::error("无效的hand_id: {}", hand_id);
          return false;
        }

        Hand &hand = hands_[hand_id];
        hand       = Hand(hand_id, slave_id);  // 重新构造
        hand.setValid(true);
        handCount_++;

        spdlog::debug("手部{}处理完成: slave_id={}, handCount_={}", hand_id, slave_id, handCount_);
      }

      // Log all loaded hands
      spdlog::info("成功加载{}个手部配置", handCount_);

      // 详细检查状态
      size_t validCount = 0;
      for (size_t i = 0; i < NUM_OF_HANDS; ++i)
      {
        if (hands_[i].isValid())
        {
          validCount++;
          spdlog::info("遍历有效手部: 手部 {}: ID={}, SlaveID={}", i, hands_[i].getId(), hands_[i].getSlaveId());
        }
        else
        {
          spdlog::debug("手部索引{}: 无效", i);
        }
      }

      spdlog::info("统计: 手部数量={}, 有效手部数量={}", handCount_, validCount);

      initialized_ = true;
      return true;
    } catch (const YAML::Exception &e)
    {
      spdlog::error("YAML解析错误: {}", e.what());
      return false;
    } catch (const std::exception &e)
    {
      spdlog::error("加载手部时发生未知错误: {}", e.what());
      return false;
    }
  }
  size_t getHandCount() const { return handCount_; }
  bool isInitialized() const { return initialized_; }

  // 通过索引访问手部
  Hand *getHand(size_t index) { return (index < NUM_OF_HANDS && hands_[index].isValid()) ? &hands_[index] : nullptr; }

  const Hand *getHand(size_t index) const
  {
    return (index < NUM_OF_HANDS && hands_[index].isValid()) ? &hands_[index] : nullptr;
  }

  // 通过手部ID查找手部
  Hand *getHandById(int hand_id) { return getHand(static_cast<size_t>(hand_id)); }

  const Hand *getHandById(int hand_id) const { return getHand(static_cast<size_t>(hand_id)); }

  /**
   * @brief 清理所有手部资源
   */
  void clearHands()
  {
    spdlog::debug("开始清理手部数据, 当前handCount_={}", handCount_);
    size_t clearedCount = 0;
    for (size_t i = 0; i < NUM_OF_HANDS; ++i)
    {
      if (hands_[i].isValid())
      {
        hands_[i].setValid(false);
        clearedCount++;
        spdlog::debug("清理手部索引{}", i);
      }
    }
    handCount_   = 0;
    initialized_ = false;
    spdlog::debug("清理完成，清除了{}个手部, handCount_已重置为0", clearedCount);
  }

  // 遍历有效手部的辅助方法
  template <typename Func>
  void forEachHand(Func func)
  {
    for (size_t i = 0; i < NUM_OF_HANDS; ++i)
    {
      if (hands_[i].isValid())
      {
        func(hands_[i], i);
      }
      else
      {
        // spdlog::trace("跳过无效手部: 索引 {}", i);
      }
    }
  }

  template <typename Func>
  void forEachHand(Func func) const
  {
    for (size_t i = 0; i < NUM_OF_HANDS; ++i)
    {
      if (hands_[i].isValid())
      {
        func(hands_[i], i);
      }
      else
      {
        // spdlog::trace("跳过无效手部: 索引 {}", i);
      }
    }
  }

  void debugHandStatus() const
  {
    spdlog::info("=== 手部状态调试信息 ===");
    for (size_t i = 0; i < NUM_OF_HANDS; ++i)
    {
      spdlog::info("手部索引 {}: 有效={}, ID={}, SlaveID={}", i, hands_[i].isValid(),
                   hands_[i].isValid() ? hands_[i].getId() : -1, hands_[i].isValid() ? hands_[i].getSlaveId() : -1);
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

  void saveZeroPosition(){jointManager_.saveZeroPosition();} // fan
  const std::array<double, NUM_OF_JOINTS> getZeroPositionRAD()
  {
    return jointManager_.getZeroPositionRAD();
  }

  /**
   * @brief 从YAML配置文件加载所有设备配置
   */
  bool loadFromYaml(const std::string &config_path)
  {
    try
    {
      // 先加载关节配置
      if (!jointManager_.loadFromYaml(config_path))
      {
        spdlog::error("加载关节配置失败");
        return false;
      }

      // 再加载手部配置
      if (!handManager_.loadFromYaml(config_path))
      {
        spdlog::error("加载手部配置失败");
        return false;
      }

      initialized_ = true;
      spdlog::info("设备管理器初始化完成: 关节{}个, 手部{}个", jointManager_.getJointCount(),
                   handManager_.getHandCount());

      return true;
    } catch (const YAML::Exception &e)
    {
      spdlog::error("YAML解析错误: {}", e.what());
      return false;
    } catch (const std::exception &e)
    {
      spdlog::error("加载设备时发生未知错误: {}", e.what());
      return false;
    }
  }

  bool isInitialized() const { return initialized_; }

  JointManager &getJointManager() { return jointManager_; }
  const JointManager &getJointManager() const { return jointManager_; }

  HandManager &getHandManager() { return handManager_; }
  const HandManager &getHandManager() const { return handManager_; }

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
  void debugAllDeviceStatus() const
  {
    spdlog::info("=== 所有设备状态调试信息 ===");
    jointManager_.debugJointStatus();
    handManager_.debugHandStatus();
    spdlog::info("==============================");
  }
};

#endif  // JOINT_MANAGER_NEW_H
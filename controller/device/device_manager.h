#ifndef DEVICE_MANAGER_H
#define DEVICE_MANAGER_H

#include "joint_manager.h"
#include "hand_manager.h"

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
  bool loadFromYaml(const std::string& config_path)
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
      spdlog::info("设备管理器初始化完成: 关节{}个, 手部{}个",
                   jointManager_.getJointCount(),
                   handManager_.getHandCount());

      return true;
    } catch (const YAML::Exception& e)
    {
      spdlog::error("YAML解析错误: {}", e.what());
      return false;
    } catch (const std::exception& e)
    {
      spdlog::error("加载设备时发生未知错误: {}", e.what());
      return false;
    }
  }

  bool isInitialized() const { return initialized_; }

  JointManager& getJointManager() { return jointManager_; }
  // const JointManager& getJointManager() const { return jointManager_; }

  HandManager& getHandManager() { return handManager_; }
  // const HandManager& getHandManager() const { return handManager_; }

  void saveZeroPosition() { jointManager_.saveZeroPosition(); }

  [[nodiscard]] const std::array<double, MAX_NUM_OF_JOINTS> getZeroPositionRAD()
  {
    return jointManager_.getZeroPositionRAD();
  }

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